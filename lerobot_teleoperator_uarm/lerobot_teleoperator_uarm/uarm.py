"""LeRobot Teleoperator implementation for the MINT-SJTU U-Arm leader hardware."""

import logging
import math
import threading
import time
from collections import deque
from dataclasses import replace
from typing import Any

from lerobot.lerobot_types import RobotAction
from lerobot.motors import MotorCalibration
from lerobot.teleoperators import Teleoperator
from lerobot.utils.constants import HF_LEROBOT_CALIBRATION, TELEOPERATORS
from lerobot.utils.decorators import check_if_already_connected, check_if_not_connected

from .config_uarm import UArmConfig
from .readers import ServoReader, make_reader

logger = logging.getLogger(__name__)


class UArm(Teleoperator):
    """Sample complete encoder sweeps in the background and map them to flat actions."""

    config_class = UArmConfig
    name = "uarm"

    def __init__(self, config: UArmConfig) -> None:
        if config.mock:
            # Never create or overwrite a real leader's calibration during a dry run.
            directory = config.calibration_dir or HF_LEROBOT_CALIBRATION / TELEOPERATORS / self.name
            config = replace(config, calibration_dir=directory / "mock")
        self.config = config
        super().__init__(config)
        self._reader: ServoReader | None = None
        self._connected = False
        self._io_lock = threading.Lock()
        self._state_lock = threading.Lock()
        self._stop = threading.Event()
        self._worker: threading.Thread | None = None
        self._raw: dict[int, int] = {}
        self._positions: dict[int, float] = {}
        self._history: dict[int, deque[float]] = {}
        self._smoothed: dict[int, float] = {}
        self._deadband_pos: dict[int, float] = {}
        self._zero: dict[str, float] = {}
        self._sample_time = 0.0
        self._sequence = 0
        self._last_error: Exception | None = None
        self._gripper_start_ratio: float | None = None
        self._gripper_active = self.config.gripper_startup_threshold == 0.0
        self._gripper_closed_state = False

    @property
    def action_features(self) -> dict[str, type]:
        features: dict[str, type] = dict.fromkeys(self.config.joint_names or [], float)
        if self.config.gripper_servo_id is not None:
            features[self.config.gripper_key] = float
        return features

    @property
    def feedback_features(self) -> dict[str, type]:
        """This passive leader exposes no actuated feedback channel."""
        return {}

    @property
    def is_connected(self) -> bool:
        return self._connected and self._reader is not None and self._reader.is_connected

    @property
    def is_calibrated(self) -> bool:
        names, ids = self.config.joint_names or [], self.config.servo_ids or []
        if set(self.calibration) != set(names):
            return False
        return all(
            self.calibration[name].id == servo_id
            and self.calibration[name].range_min == self.config.raw_min
            and self.calibration[name].range_max == self.config.raw_max
            and self.config.raw_min <= self.calibration[name].homing_offset <= self.config.raw_max
            for name, servo_id in zip(names, ids, strict=True)
        )

    @check_if_already_connected
    def connect(self, calibrate: bool = True) -> None:
        if self._reader is not None or (self._worker is not None and self._worker.is_alive()):
            raise RuntimeError("Disconnect the previous U-Arm reader before reconnecting")
        self._stop.clear()
        self._raw, self._positions, self._zero = {}, {}, {}
        self._history, self._smoothed, self._deadband_pos = {}, {}, {}
        self._sample_time, self._sequence = 0.0, 0
        self._last_error = None
        self._reset_gripper_startup()
        try:
            self._reader = make_reader(self.config)
            self._reader.connect()
            self._connected = True
            self.configure()
            self._read_sample()
            if self.config.gripper_servo_id is not None:
                with self._state_lock:
                    self._reset_gripper_startup(self._raw[self.config.gripper_servo_id])
            if self.is_calibrated:
                self._restore_zero()
            elif calibrate:
                self.calibrate()
            # calibrate=False is used by lerobot-calibrate before it calls calibrate().
            self._worker = threading.Thread(target=self._poll, daemon=True, name="uarm-servo-reader")
            self._worker.start()
        except BaseException:
            try:
                self.disconnect()
            except Exception:
                logger.exception("Cleanup after U-Arm connection failure failed")
            raise

    @check_if_not_connected
    def configure(self) -> None:
        with self._io_lock:
            if self._reader is None:
                raise RuntimeError("No servo reader")
            if self.config.release_torque:
                self._reader.disable_torque()

    def _read_sample(self) -> None:
        with self._io_lock:
            started = time.monotonic()
            reader = self._reader
            if reader is None:
                raise RuntimeError("No servo reader")
            raw = reader.read_positions()
        if set(raw) != set(self.config.all_servo_ids):
            raise ValueError("Incomplete U-Arm encoder sweep")
        if any(
            isinstance(value, bool)
            or not isinstance(value, int)
            or not self.config.raw_min <= value <= self.config.raw_max
            for value in raw.values()
        ):
            raise ValueError("Invalid or out-of-range U-Arm encoder reading")
        with self._state_lock:
            positions: dict[int, float] = {}
            for servo_id, value in raw.items():
                if servo_id not in self._raw:
                    positions[servo_id] = float(value)
                    continue
                difference = value - self._raw[servo_id]
                if self.config.backend == "feetech":
                    difference = (difference + 2048) % 4096 - 2048
                if servo_id in (self.config.servo_ids or []):
                    if abs(difference) * self.config.radians_per_tick > self.config.max_joint_jump_rad:
                        raise ValueError(f"Unexpected encoder jump on servo {servo_id}")
                positions[servo_id] = self._positions[servo_id] + difference
            alpha = self.config.smoothing_alpha
            deadband_ticks = (
                self.config.joint_deadband_rad / self.config.radians_per_tick
                if self.config.joint_deadband_rad > 0.0
                else 0.0
            )
            for servo_id, pos in positions.items():
                hist = self._history.get(servo_id)
                if hist is None or alpha == 1.0:
                    hist = deque([pos, pos, pos], maxlen=3)
                    self._history[servo_id] = hist
                    median_pos = pos
                else:
                    hist.append(pos)
                    median_pos = sorted(hist)[1]
                prev_smooth = self._smoothed.get(servo_id)
                if prev_smooth is None or alpha == 1.0:
                    smooth_pos = median_pos
                else:
                    smooth_pos = prev_smooth + alpha * (median_pos - prev_smooth)
                self._smoothed[servo_id] = smooth_pos
                prev_out = self._deadband_pos.get(servo_id)
                if prev_out is None or deadband_ticks == 0.0 or abs(smooth_pos - prev_out) >= deadband_ticks:
                    self._deadband_pos[servo_id] = smooth_pos
            # Timestamp the oldest reading in the sweep, not publication time.
            self._raw, self._positions, self._sample_time = dict(raw), positions, started
            self._sequence += 1
            self._last_error = None

    def _poll(self) -> None:
        while not self._stop.is_set():
            started = time.monotonic()
            try:
                self._read_sample()
            except Exception as error:
                with self._state_lock:
                    self._last_error = error
            self._stop.wait(max(0.0, 1 / self.config.poll_hz - (time.monotonic() - started)))

    def _snapshot(self) -> tuple[dict[int, int], dict[int, float]]:
        with self._state_lock:
            age = time.monotonic() - self._sample_time
            if not self._raw or age > self.config.max_sample_age_s:
                raise TimeoutError(f"No fresh complete U-Arm sample ({age:.3f}s old)") from self._last_error
            return dict(self._raw), dict(self._positions)

    @check_if_not_connected
    def get_raw_sample(self) -> dict[str, Any]:
        """Read diagnostics without calibration or converting raw encoder units.

        ``sequence`` increases once per complete sweep, not per consumer call.
        Sample age includes the duration of the serial sweep.
        """
        with self._state_lock:
            age = time.monotonic() - self._sample_time
            if not self._raw or age > self.config.max_sample_age_s:
                raise TimeoutError(f"No fresh complete U-Arm sample ({age:.3f}s old)") from self._last_error
            return {"positions": dict(self._raw), "age_s": age, "sequence": self._sequence}

    def _restore_zero(self) -> None:
        _, positions = self._snapshot()
        zero = {}
        for name, servo_id in zip(self.config.joint_names or [], self.config.servo_ids or [], strict=True):
            value = float(self.calibration[name].homing_offset)
            if self.config.backend == "feetech":
                value += round((positions[servo_id] - value) / 4096) * 4096
            zero[name] = value
        with self._state_lock:
            self._zero = zero

    @check_if_not_connected
    def calibrate(self) -> None:
        """Capture the current leader pose as software zero; never write servo EEPROM."""
        raw, positions = self._snapshot()
        calibration = {}
        zero = {}
        for name, servo_id in zip(self.config.joint_names or [], self.config.servo_ids or [], strict=True):
            calibration[name] = MotorCalibration(
                id=servo_id,
                drive_mode=0,
                homing_offset=raw[servo_id],
                range_min=self.config.raw_min,
                range_max=self.config.raw_max,
            )
            zero[name] = positions[servo_id]
        with self._state_lock:
            self.calibration, self._zero = calibration, zero
            for servo_id, pos in positions.items():
                self._history[servo_id] = deque([pos, pos, pos], maxlen=3)
                self._smoothed[servo_id] = pos
                self._deadband_pos[servo_id] = pos
            if self.config.gripper_servo_id is not None:
                self._reset_gripper_startup(raw[self.config.gripper_servo_id])
        self._save_calibration()

    def _gripper_ratio(self, raw_value: int) -> float:
        closed, opened = self.config.gripper_closed_raw, self.config.gripper_open_raw
        if closed is None or opened is None:
            raise RuntimeError("Gripper endpoints are not configured")
        ratio = (raw_value - closed) / (opened - closed)
        return max(0.0, min(1.0, ratio))

    def _reset_gripper_startup(self, raw_value: int | None = None) -> None:
        self._gripper_closed_state = False
        if self.config.gripper_servo_id is None:
            self._gripper_start_ratio = None
            self._gripper_active = False
            return
        self._gripper_start_ratio = None if raw_value is None else self._gripper_ratio(raw_value)
        self._gripper_active = self.config.gripper_startup_threshold == 0.0

    @check_if_not_connected
    def get_action(self) -> RobotAction:
        if not self.is_calibrated:
            raise RuntimeError("Calibrate the U-Arm neutral pose before requesting actions")
        raw, positions = self._snapshot()
        with self._state_lock:
            zero = dict(self._zero)
            filtered = {sid: self._deadband_pos.get(sid, pos) for sid, pos in positions.items()}
        factor = self.config.radians_per_tick
        if self.config.position_unit == "deg":
            factor = math.degrees(factor)
        action: RobotAction = {}
        for name, servo_id, sign, scale, offset in zip(
            self.config.joint_names or [],
            self.config.servo_ids or [],
            self.config.joint_signs,
            self.config.joint_scales,
            self.config.joint_offsets,
            strict=True,
        ):
            value = float((filtered[servo_id] - zero[name]) * factor * sign * scale + offset)
            if not math.isfinite(value):
                raise ValueError(f"Mapped joint action is not finite: {name}")
            action[name] = value
        if self.config.gripper_servo_id is not None:
            ratio = self._gripper_ratio(raw[self.config.gripper_servo_id])
            with self._state_lock:
                if not self._gripper_active:
                    if self._gripper_start_ratio is None:
                        self._gripper_start_ratio = ratio
                    if abs(ratio - self._gripper_start_ratio) >= self.config.gripper_startup_threshold:
                        self._gripper_active = True
                active = self._gripper_active
                if active and self.config.gripper_mode == "threshold":
                    if not self._gripper_closed_state and ratio <= self.config.gripper_close_threshold:
                        self._gripper_closed_state = True
                    elif self._gripper_closed_state and ratio >= self.config.gripper_open_threshold:
                        self._gripper_closed_state = False
                closed_state = self._gripper_closed_state
            if not active:
                action[self.config.gripper_key] = float(self.config.gripper_output_open)
            elif self.config.gripper_mode == "threshold":
                action[self.config.gripper_key] = float(
                    self.config.gripper_output_closed if closed_state else self.config.gripper_output_open
                )
            else:
                action[self.config.gripper_key] = float(
                    self.config.gripper_output_closed
                    + ratio * (self.config.gripper_output_open - self.config.gripper_output_closed)
                )
        return action

    @check_if_not_connected
    def send_feedback(self, feedback: dict[str, Any]) -> None:
        if feedback:
            raise NotImplementedError("Passive U-Arm does not support actuated feedback")

    def disconnect(self) -> None:
        self._connected = False
        self._stop.set()
        worker = self._worker
        reader, self._reader = self._reader, None
        try:
            if worker is not None:
                worker.join(timeout=2.0)
        finally:
            try:
                if reader is not None:
                    reader.close()
            finally:
                if worker is not None and worker.is_alive():
                    worker.join(timeout=1.0)
                self._worker = worker if worker is not None and worker.is_alive() else None
        if worker is not None and worker.is_alive():
            raise RuntimeError("U-Arm reader thread did not stop after closing the serial port")
