"""Read the two upstream U-Arm servo variants without ROS or follower-specific SDKs."""

import re
import time
from typing import TYPE_CHECKING, Protocol

from lerobot.motors import Motor, MotorNormMode
from lerobot.utils.import_utils import _serial_available, require_package

from .config_uarm import UArmConfig

# LeRobot replaced the SDK-specific bus in its current development version.
# Import neither SDK internals nor optional hardware dependencies for Zhonglin/mock use.
try:
    from lerobot.motors import SerialMotorsBus
except ImportError:  # LeRobot 0.6.2 before the shared serial bus.
    from lerobot.motors.feetech import FeetechMotorsBus as SerialMotorsBus

if TYPE_CHECKING or _serial_available:
    import serial


class ServoReader(Protocol):
    """Transport boundary; all values are raw encoder readings keyed by physical ID."""

    @property
    def is_connected(self) -> bool: ...
    def connect(self) -> None: ...
    def disable_torque(self) -> None: ...
    def read_positions(self) -> dict[int, int]: ...
    def close(self) -> None: ...


class MockReader:
    """In-memory encoders for setup checks; this transport never opens hardware."""

    def __init__(self, config: UArmConfig) -> None:
        center = 1500 if config.backend == "zhonglin" else 2048
        self.positions = dict.fromkeys(config.all_servo_ids, center)
        self.is_connected = False
        self.torque_disabled = False

    def connect(self) -> None:
        self.is_connected = True

    def disable_torque(self) -> None:
        if not self.is_connected:
            raise ConnectionError("Mock encoder reader is not connected")
        self.torque_disabled = True

    def read_positions(self) -> dict[int, int]:
        if not self.is_connected:
            raise ConnectionError("Mock encoder reader is not connected")
        return dict(self.positions)

    def close(self) -> None:
        self.is_connected = False


class ZhonglinReader:
    """Upstream ASCII protocol: PULK releases torque and PRAD reads PWM positions."""

    def __init__(self, config: UArmConfig) -> None:
        self.config = config
        self._serial: serial.Serial | None = None

    @property
    def is_connected(self) -> bool:
        return self._serial is not None and self._serial.is_open

    def connect(self) -> None:
        require_package("pyserial", extra="hardware", import_name="serial")
        self._serial = serial.Serial(
            port=self.config.port,
            baudrate=self.config.baudrate,
            timeout=min(self.config.read_timeout_s, 0.01),
            write_timeout=self.config.read_timeout_s,
            exclusive=True,
        )

    def _write(self, command: str) -> None:
        if self._serial is None:
            raise ConnectionError("Serial port is not open")
        payload = command.encode("ascii")
        if self._serial.write(payload) != len(payload):
            raise ConnectionError("Incomplete serial command write")
        time.sleep(self.config.command_delay_s)

    def disable_torque(self) -> None:
        for servo_id in self.config.all_servo_ids:
            self._write(f"#{servo_id:03d}PULK!")

    @staticmethod
    def parse_position(response: bytes, servo_id: int, *, allow_unterminated: bool = True) -> int | None:
        # A read() chunk boundary is not a frame boundary: a fifth PWM digit may
        # arrive in the next chunk. Only allow a bare final frame after timeout.
        boundary = rb"(?=[!\r\n#]|$)" if allow_unterminated else rb"(?=[!\r\n#])"
        pattern = rb"#%03dP([0-9]{4})" % servo_id + boundary
        matches = list(re.finditer(pattern, response))
        return int(matches[-1].group(1)) if matches else None

    def _validate_position(self, servo_id: int, position: int) -> int:
        if not self.config.raw_min <= position <= self.config.raw_max:
            raise ValueError(f"Servo {servo_id} returned out-of-range PWM {position}")
        return position

    def _read_one(self, servo_id: int) -> int:
        if self._serial is None:
            raise ConnectionError("Serial port is not open")
        for _ in range(self.config.read_retries + 1):
            self._serial.reset_input_buffer()
            self._write(f"#{servo_id:03d}PRAD!")
            deadline = time.monotonic() + self.config.read_timeout_s
            response = bytearray()
            while time.monotonic() < deadline:
                remaining_capacity = 4097 - len(response)
                response.extend(self._serial.read(min(remaining_capacity, max(1, self._serial.in_waiting))))
                if len(response) > 4096:
                    raise ConnectionError("Excessive unexpected data on the serial bus")
                position = self.parse_position(bytes(response), servo_id, allow_unterminated=False)
                if position is not None:
                    return self._validate_position(servo_id, position)
            # Some Zhonglin firmware omits the terminator. Preserve compatibility
            # without prematurely accepting an incomplete, overlong numeric field.
            position = self.parse_position(bytes(response), servo_id)
            if position is not None:
                return self._validate_position(servo_id, position)
        raise TimeoutError(f"No complete position response from servo {servo_id}")

    def read_positions(self) -> dict[int, int]:
        # Publish nothing if even one servo fails: never mix old and new joint values.
        return {servo_id: self._read_one(servo_id) for servo_id in self.config.all_servo_ids}

    def close(self) -> None:
        connection, self._serial = self._serial, None
        if connection is not None:
            connection.close()


class FeetechReader:
    """Use LeRobot's existing STS3215 bus and its optional dependency checks."""

    def __init__(self, config: UArmConfig) -> None:
        self.config = config
        self._bus: SerialMotorsBus | None = None
        self._names = {servo_id: f"servo_{servo_id}" for servo_id in config.all_servo_ids}

    @property
    def is_connected(self) -> bool:
        return self._bus is not None and self._bus.is_connected

    def connect(self) -> None:
        self._bus = SerialMotorsBus(
            port=self.config.port,
            motors={
                name: Motor(servo_id, "sts3215", MotorNormMode.DEGREES)
                for servo_id, name in self._names.items()
            },
        )
        try:
            # The current bus consumes these when opening the port. The legacy
            # SDK also needs explicit host-side configuration after connect().
            self._bus.default_baudrate = self.config.baudrate
            self._bus.default_timeout = max(1, round(self.config.read_timeout_s * 1000))
            self._bus.connect(handshake=False)
            self._bus.set_baudrate(self.config.baudrate)
            if hasattr(self._bus, "set_timeout"):
                self._bus.set_timeout(self._bus.default_timeout)
        except Exception:
            self.close()
            raise

    def disable_torque(self) -> None:
        if self._bus is None:
            raise ConnectionError("Servo bus is not open")
        self._bus.disable_torque(num_retry=self.config.read_retries)

    def read_positions(self) -> dict[int, int]:
        if self._bus is None:
            raise ConnectionError("Servo bus is not open")
        values = self._bus.sync_read("Present_Position", normalize=False, num_retry=self.config.read_retries)
        # Legacy SDK sync_read may synthesize zero for an unavailable motor;
        # inspect its availability flags. The modern bus raises for missing IDs.
        if hasattr(self._bus, "sync_reader"):
            address, length = self._bus.model_ctrl_table["sts3215"]["Present_Position"]
            for servo_id in self._names:
                available = self._bus.sync_reader.isAvailable(servo_id, address, length)
                if isinstance(available, tuple):
                    valid, error = available
                else:
                    valid, error = available, 0
                if not valid or error:
                    raise ConnectionError(f"Missing or erroneous STS3215 reading for servo {servo_id}")
        if set(values) != set(self._names.values()):
            raise ConnectionError("Incomplete STS3215 encoder sweep")
        if any(isinstance(value, bool) or not isinstance(value, int) for value in values.values()):
            raise ValueError("STS3215 raw encoder values must be integers")
        return {servo_id: values[name] for servo_id, name in self._names.items()}

    def close(self) -> None:
        bus, self._bus = self._bus, None
        if bus is not None and bus.is_connected:
            bus.disconnect(disable_torque=False)


def make_reader(config: UArmConfig) -> ServoReader:
    if config.mock:
        return MockReader(config)
    return ZhonglinReader(config) if config.backend == "zhonglin" else FeetechReader(config)
