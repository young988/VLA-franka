"""Exercise the actual ASCII parser and LeRobot Feetech adapter."""

from types import SimpleNamespace

import pytest

from lerobot_teleoperator_uarm import UArmConfig
from lerobot_teleoperator_uarm.readers import FeetechReader, MockReader, ZhonglinReader, make_reader


@pytest.mark.parametrize(
    "reply,servo_id,expected",
    [
        (b"#003P1500!", 3, 1500),
        (b"noise#002P1700!#003P1600!", 3, 1600),
        (b"#003PRAD!#003P1500", 3, 1500),
        (b"#003P150", 3, None),
        (b"#003P15000!", 3, None),
        (b"#002P1500!", 3, None),
        (b"#003P1500x", 3, None),
        (b"#003P1500\r\n", 3, 1500),
        (b"#003P1500#004P1700!", 3, 1500),
    ],
)
def test_ascii_parser(reply, servo_id, expected):
    assert ZhonglinReader.parse_position(reply, servo_id) == expected


def test_ascii_fragmentation_torque_release_and_close(serial_port):
    config = UArmConfig(servo_ids=[0, 3], command_delay_s=0, read_timeout_s=0.003)
    reader = ZhonglinReader(config)
    reader.connect()
    serial_port.responses[3] = [b"#003PRAD!#002P1700!#00", b"3P1", b"600!"]
    reader.disable_torque()
    assert reader.read_positions() == {0: 1500, 3: 1600}
    assert serial_port.kwargs["baudrate"] == 115200
    assert serial_port.kwargs["exclusive"]
    assert serial_port.writes == [b"#000PULK!", b"#003PULK!", b"#000PRAD!", b"#003PRAD!"]
    reader.close()
    assert not reader.is_connected


def test_ascii_timeout_retries_and_invalid_range(serial_port):
    config = UArmConfig(servo_ids=[0], command_delay_s=0, read_timeout_s=0.002, read_retries=1)
    reader = ZhonglinReader(config)
    reader.connect()
    try:
        serial_port.responses[0] = [b"#000P15"]
        with pytest.raises(TimeoutError, match="servo 0"):
            reader.read_positions()
        assert serial_port.writes == [b"#000PRAD!", b"#000PRAD!"]
        serial_port.responses[0] = [b"#000P9999!"]
        with pytest.raises(ValueError, match="out-of-range"):
            reader.read_positions()
    finally:
        reader.close()


def test_ascii_fragmented_fifth_digit_is_not_a_valid_four_digit_response(serial_port):
    config = UArmConfig(servo_ids=[3], command_delay_s=0, read_timeout_s=0.002, read_retries=0)
    reader = ZhonglinReader(config)
    reader.connect()
    serial_port.responses[3] = [b"#003P1500", b"0!"]
    try:
        with pytest.raises(TimeoutError, match="servo 3"):
            reader.read_positions()
        assert ZhonglinReader.parse_position(b"#003P1500", 3, allow_unterminated=False) is None
    finally:
        reader.close()


def test_ascii_bare_response_is_accepted_only_after_receive_window(serial_port, monkeypatch):
    import lerobot_teleoperator_uarm.readers as module

    now = [10.0]
    monkeypatch.setattr(module.time, "monotonic", lambda: now[0])
    original_read = serial_port.read

    def delayed_read(length):
        now[0] += 0.001
        return original_read(length)

    monkeypatch.setattr(serial_port, "read", delayed_read)
    config = UArmConfig(servo_ids=[3], command_delay_s=0, read_timeout_s=0.005, read_retries=0)
    reader = ZhonglinReader(config)
    reader.connect()
    serial_port.responses[3] = [b"#003P1500"]
    try:
        assert reader.read_positions() == {3: 1500}
        assert now[0] >= 10.005
    finally:
        reader.close()


def test_ascii_bounds_unexpected_response_size(serial_port):
    config = UArmConfig(servo_ids=[0], command_delay_s=0, read_timeout_s=0.01, read_retries=0)
    reader = ZhonglinReader(config)
    reader.connect()
    serial_port.responses[0] = [b"x" * 5000 + b"#000P1500!"]
    try:
        with pytest.raises(ConnectionError, match="Excessive"):
            reader.read_positions()
    finally:
        reader.close()


def test_feetech_uses_raw_sync_read_without_eeprom_changes(monkeypatch):
    import lerobot_teleoperator_uarm.readers as module

    calls = []
    bus = SimpleNamespace(is_connected=False)

    def connect(**kwargs):
        calls.append(("connect", kwargs))
        bus.is_connected = True

    def disconnect(**kwargs):
        calls.append(("disconnect", kwargs))
        bus.is_connected = False

    def sync_read(register, **kwargs):
        calls.append((register, kwargs))
        return {"servo_1": 2048, "servo_2": 2050}

    bus.connect = connect
    bus.disconnect = disconnect
    bus.set_baudrate = lambda value: calls.append(("baudrate", value))
    bus.set_timeout = lambda value: calls.append(("timeout", value))
    bus.disable_torque = lambda **kwargs: calls.append(("disable_torque", kwargs))
    bus.sync_read = sync_read
    bus.model_ctrl_table = {"sts3215": {"Present_Position": (56, 2)}}
    bus.sync_reader = SimpleNamespace(isAvailable=lambda *args: True)
    monkeypatch.setattr(module, "SerialMotorsBus", lambda **kwargs: bus)
    reader = FeetechReader(UArmConfig(backend="feetech", servo_ids=[1, 2]))
    reader.connect()
    reader.disable_torque()
    assert reader.read_positions() == {1: 2048, 2: 2050}
    assert ("Present_Position", {"normalize": False, "num_retry": 1}) in calls
    bus.sync_reader.isAvailable = lambda *args: False
    with pytest.raises(ConnectionError, match="Missing"):
        reader.read_positions()
    reader.close()
    assert ("disconnect", {"disable_torque": False}) in calls
    assert not reader.is_connected


def test_feetech_current_serial_bus_applies_timeout_before_connect(monkeypatch):
    import lerobot_teleoperator_uarm.readers as module

    calls = []
    bus = SimpleNamespace(is_connected=False)

    def connect(**kwargs):
        calls.append(("connect", kwargs, bus.default_baudrate, bus.default_timeout))
        bus.is_connected = True

    def disconnect(**kwargs):
        calls.append(("disconnect", kwargs))
        bus.is_connected = False

    bus.connect = connect
    bus.disconnect = disconnect
    bus.set_baudrate = lambda value: calls.append(("baudrate", value))
    bus.disable_torque = lambda **kwargs: calls.append(("disable_torque", kwargs))
    bus.sync_read = lambda *args, **kwargs: {"servo_1": 2048, "servo_2": 2050}
    monkeypatch.setattr(module, "SerialMotorsBus", lambda **kwargs: bus)
    reader = FeetechReader(
        UArmConfig(backend="feetech", servo_ids=[1, 2], baudrate=500_000, read_timeout_s=0.037)
    )
    try:
        reader.connect()
        assert ("connect", {"handshake": False}, 500_000, 37) in calls
        assert reader.read_positions() == {1: 2048, 2: 2050}
        bus.sync_read = lambda *args, **kwargs: {"servo_1": 2048}
        with pytest.raises(ConnectionError, match="Incomplete"):
            reader.read_positions()
        bus.sync_read = lambda *args, **kwargs: {"servo_1": 2048.5, "servo_2": 2050}
        with pytest.raises(ValueError, match="integers"):
            reader.read_positions()
    finally:
        reader.close()
    assert ("disconnect", {"disable_torque": False}) in calls


def test_feetech_connection_failure_closes_open_port(monkeypatch):
    import lerobot_teleoperator_uarm.readers as module

    bus = SimpleNamespace(is_connected=False)

    def connect(**kwargs):
        bus.is_connected = True

    def fail_baudrate(value):
        raise OSError("adapter rejected baudrate")

    def disconnect(**kwargs):
        bus.is_connected = False

    bus.connect = connect
    bus.set_baudrate = fail_baudrate
    bus.disconnect = disconnect
    monkeypatch.setattr(module, "SerialMotorsBus", lambda **kwargs: bus)
    reader = FeetechReader(UArmConfig(backend="feetech"))
    with pytest.raises(OSError, match="baudrate"):
        reader.connect()
    assert not bus.is_connected
    assert not reader.is_connected


@pytest.mark.parametrize("backend,center", [("zhonglin", 1500), ("feetech", 2048)])
def test_mock_reader_never_opens_hardware(backend, center, monkeypatch):
    import lerobot_teleoperator_uarm.readers as module

    def forbidden_hardware(*args, **kwargs):
        raise AssertionError("Mock reader accessed hardware")

    monkeypatch.setattr(module.serial, "Serial", forbidden_hardware)
    monkeypatch.setattr(module, "SerialMotorsBus", forbidden_hardware)
    config = UArmConfig(mock=True, backend=backend, servo_ids=[1, 2])
    reader = make_reader(config)
    assert isinstance(reader, MockReader)
    with pytest.raises(ConnectionError):
        reader.read_positions()
    reader.connect()
    reader.disable_torque()
    assert reader.torque_disabled
    assert reader.read_positions() == {1: center, 2: center}
    reader.positions[2] += 1
    snapshot = reader.read_positions()
    assert snapshot == {1: center, 2: center + 1}
    snapshot[1] = 0
    assert reader.read_positions()[1] == center
    reader.close()
    assert not reader.is_connected
