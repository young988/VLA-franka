"""Verify LeRobot registration, calibration, joint/gripper mapping and freshness."""

import inspect
import math
import time

import pytest

from lerobot.teleoperators import Teleoperator, TeleoperatorConfig, make_teleoperator_from_config
from lerobot.utils.errors import DeviceAlreadyConnectedError, DeviceNotConnectedError
from lerobot.utils.import_utils import register_third_party_plugins
from lerobot_teleoperator_uarm import UArm, UArmConfig


def test_discovery_factory_and_features_without_hardware(tmp_path):
    register_third_party_plugins()
    assert TeleoperatorConfig.get_choice_class("uarm") is UArmConfig
    device = make_teleoperator_from_config(UArmConfig(calibration_dir=tmp_path))
    assert isinstance(device, Teleoperator)
    assert isinstance(device, UArm)
    assert not inspect.isabstract(UArm)
    assert device.name == "uarm"
    assert device.config.servo_ids == [0, 1, 2, 3, 4, 5, 6]
    assert UArmConfig(backend="feetech").servo_ids == [1, 2, 3, 4, 5, 6, 7]
    assert len(device.action_features) == 7
    assert device.feedback_features == {}
    assert not device.is_connected


@pytest.mark.parametrize(
    "backend,first_id,center,ticks", [("zhonglin", 0, 1500, 100), ("feetech", 1, 2048, 100)]
)
@pytest.mark.parametrize("unit", ["rad", "deg"])
def test_mapping_units_and_persistent_calibration(uarm_factory, backend, first_id, center, ticks, unit):
    device, reader = uarm_factory(
        backend=backend,
        servo_ids=[first_id],
        joint_names=["elbow.pos"],
        joint_signs=[-1],
        joint_scales=[1.5],
        joint_offsets=[0.2],
        position_unit=unit,
    )
    with pytest.raises(DeviceNotConnectedError):
        device.get_action()
    device.connect()
    assert reader.torque_disabled
    assert device.is_calibrated
    assert device.calibration_fpath.is_file()
    assert device.get_action() == {"elbow.pos": 0.2}
    reader.positions = {first_id: center + ticks}
    device._read_sample()
    factor = device.config.radians_per_tick
    if unit == "deg":
        factor = math.degrees(factor)
    expected = 0.2 - ticks * factor * 1.5
    assert device.get_action()["elbow.pos"] == pytest.approx(expected)
    with pytest.raises(DeviceAlreadyConnectedError):
        device.connect()
    device.disconnect()
    device.connect()
    assert device.get_action()["elbow.pos"] == pytest.approx(expected)


def test_standard_calibrate_false_workflow(uarm_factory):
    device, _ = uarm_factory()
    device.connect(calibrate=False)
    assert not device.is_calibrated
    with pytest.raises(RuntimeError, match="Calibrate"):
        device.get_action()
    device.calibrate()
    assert device.is_calibrated
    assert all(value == 0 for value in device.get_action().values())


def test_passive_diagnostics_do_not_release_torque_or_save_calibration(uarm_factory):
    device, reader = uarm_factory(release_torque=False)
    device.connect(calibrate=False)
    assert not reader.torque_disabled
    assert not device.calibration_fpath.exists()
    sample = device.get_raw_sample()
    assert sample["positions"] == reader.positions
    assert sample["sequence"] >= 1
    assert 0 <= sample["age_s"] <= device.config.max_sample_age_s
    sample["positions"][0] = 0
    assert device.get_raw_sample()["positions"][0] == 1500
    device._stop.set()
    device._worker.join()
    with device._state_lock:
        device._sample_time -= 1
    with pytest.raises(TimeoutError):
        device.get_raw_sample()


def test_mock_calibration_cannot_overwrite_real_calibration(tmp_path):
    real_file = tmp_path / "same_id.json"
    # Invalid JSON is intentional: mock must neither load nor overwrite it.
    real_file.write_text("real calibration sentinel")
    device = UArm(UArmConfig(mock=True, id="same_id", calibration_dir=tmp_path))
    try:
        device.connect()
        assert device.is_calibrated
        assert device.calibration_fpath == tmp_path / "mock" / "same_id.json"
        assert device.calibration_fpath.is_file()
        assert real_file.read_text() == "real calibration sentinel"
    finally:
        device.disconnect()


def test_interrupted_connect_releases_resources(uarm_factory, monkeypatch):
    device, reader = uarm_factory()

    def interrupted_read():
        raise KeyboardInterrupt

    monkeypatch.setattr(reader, "read_positions", interrupted_read)
    with pytest.raises(KeyboardInterrupt):
        device.connect()
    assert not reader.is_connected
    assert not device.is_connected


def test_seven_joints_and_separate_gripper(uarm_factory):
    device, reader = uarm_factory(
        gripper_servo_id=7,
        gripper_closed_raw=1000,
        gripper_open_raw=2000,
        gripper_key="gripper.width",
        gripper_output_open=0.08,
    )
    device.connect()
    action = device.get_action()
    assert len(action) == 8
    assert action["joint_7.pos"] == 0
    # Default gripper_startup_threshold=0.1 keeps the hand safely open at startup.
    assert action["gripper.width"] == pytest.approx(0.08)
    # Small jitter within 10% of stroke (100 ticks) does not activate gripper tracking.
    reader.positions[7] = 1420
    device._read_sample()
    assert device.get_action()["gripper.width"] == pytest.approx(0.08)
    # Moving >= 10% of stroke activates linear tracking.
    reader.positions[7] = 1350
    device._read_sample()
    assert device.get_action()["gripper.width"] == pytest.approx(0.028)
    reader.positions[7] = 2500
    device._read_sample()
    assert device.get_action()["gripper.width"] == 0.08


def test_gripper_startup_threshold_zero_tracks_immediately(uarm_factory):
    device, reader = uarm_factory(
        gripper_servo_id=7,
        gripper_closed_raw=1000,
        gripper_open_raw=2000,
        gripper_output_open=0.08,
        gripper_startup_threshold=0.0,
    )
    device.connect()
    assert device.get_action()["gripper.pos"] == pytest.approx(0.04)
    reader.positions[7] = 1250
    device._read_sample()
    assert device.get_action()["gripper.pos"] == pytest.approx(0.02)


def test_smoothing_and_deadband_suppress_jitter_and_track_motion(uarm_factory):
    device, reader = uarm_factory(
        servo_ids=[0],
        joint_names=["joint_1.pos"],
        smoothing_alpha=0.35,
        joint_deadband_rad=0.005,
    )
    device.connect()
    assert device.get_action()["joint_1.pos"] == 0.0
    # A single-sample 15-tick ADC spike followed by return to baseline is rejected by Median-3 + deadband.
    reader.positions = {0: 1515}
    device._read_sample()
    reader.positions = {0: 1501}
    device._read_sample()
    assert device.get_action()["joint_1.pos"] == 0.0
    # Sustained movement past the deadband smoothly updates the output.
    for _ in range(8):
        reader.positions = {0: 1540}
        device._read_sample()
    moved = device.get_action()["joint_1.pos"]
    assert moved > 0.05
    # Subsequent +-1 tick stationary jitter keeps the output completely constant.
    for raw_val in (1541, 1539, 1540, 1541):
        reader.positions = {0: raw_val}
        device._read_sample()
        assert device.get_action()["joint_1.pos"] == moved


def test_feetech_encoder_wrap_is_continuous(uarm_factory):
    device, reader = uarm_factory(backend="feetech", servo_ids=[1])
    reader.positions = {1: 4090}
    device.connect()
    reader.positions = {1: 10}
    device._read_sample()
    assert device.get_action()["joint_1.pos"] == pytest.approx(16 * 2 * math.pi / 4096)
    device.disconnect()
    device.connect()
    assert device.get_action()["joint_1.pos"] == pytest.approx(16 * 2 * math.pi / 4096)


def test_incomplete_sweep_does_not_mix_samples(uarm_factory):
    device, reader = uarm_factory()
    device.connect()
    before = device.get_action()
    reader.positions = {0: 1600}
    with pytest.raises(ValueError, match="Incomplete"):
        device._read_sample()
    assert device.get_action() == before
    with device._state_lock:
        device._sample_time -= 1
    with pytest.raises(TimeoutError, match="fresh complete"):
        device.get_action()


def test_encoder_jump_is_rejected(uarm_factory):
    device, reader = uarm_factory()
    device.connect()
    reader.positions[0] = 2500
    with pytest.raises(ValueError, match="jump"):
        device._read_sample()
    assert device.get_action()["joint_1.pos"] == 0


def test_failure_and_disconnect_release_resources(uarm_factory):
    device, reader = uarm_factory()
    reader.error = TimeoutError("missing servo")
    with pytest.raises(TimeoutError):
        device.connect()
    assert not reader.is_connected
    assert not device.is_connected
    reader.error = None
    device.connect()
    worker = device._worker
    device.send_feedback({})
    with pytest.raises(NotImplementedError):
        device.send_feedback({"joint_1.pos": 1})
    device.disconnect()
    assert worker is not None and not worker.is_alive()
    assert not reader.is_connected
    device.disconnect()


def test_background_updates_and_failure_expires_sample(uarm_factory):
    device, reader = uarm_factory(poll_hz=100, max_sample_age_s=0.05)
    device.connect()
    reader.positions[0] = 1501
    deadline = time.monotonic() + 2
    while device.get_action()["joint_1.pos"] == 0:
        assert time.monotonic() < deadline, "Background reader did not update the action"
        time.sleep(0.005)
    reader.error = TimeoutError("serial failure")
    deadline = time.monotonic() + 2
    while True:
        try:
            device.get_action()
        except TimeoutError:
            break
        assert time.monotonic() < deadline, "A failed reader kept returning old data indefinitely"
        time.sleep(0.005)
    device.disconnect()


@pytest.mark.parametrize(
    "kwargs",
    [
        {"backend": "unknown"},
        {"servo_ids": []},
        {"servo_ids": [1, 1]},
        {"joint_signs": [0] * 7},
        {"joint_scales": [-1] * 7},
        {"joint_names": ["one"]},
        {"poll_hz": 0},
        {"max_sample_age_s": float("nan")},
        {"read_timeout_s": -1},
        {"baudrate": True},
        {"baudrate": 115200.5},
        {"mock": "false"},
        {"release_torque": "false"},
        {"read_retries": True},
        {"joint_offsets": [True] * 7},
        {"gripper_servo_id": 7, "gripper_closed_raw": 500.5, "gripper_open_raw": 2500},
        {"servo_ids": [0], "gripper_servo_id": 0},
        {"gripper_servo_id": 7},
        {"gripper_servo_id": 7, "gripper_closed_raw": 1000, "gripper_open_raw": 1000},
        {"gripper_startup_threshold": -0.1},
        {"gripper_startup_threshold": 1.0},
        {"gripper_startup_threshold": float("nan")},
        {"gripper_startup_threshold": True},
        {"smoothing_alpha": 0.0},
        {"smoothing_alpha": 1.1},
        {"smoothing_alpha": float("nan")},
        {"smoothing_alpha": True},
        {"joint_deadband_rad": -0.001},
        {"joint_deadband_rad": float("nan")},
        {"joint_deadband_rad": True},
        {"gripper_mode": "binary"},
        {"gripper_close_threshold": -0.1},
        {"gripper_open_threshold": 1.1},
        {"gripper_close_threshold": 0.7, "gripper_open_threshold": 0.3},
        {"gripper_close_threshold": True},
        {"clutch_mode": "disabled"},
    ],
)
def test_invalid_configs(kwargs):
    with pytest.raises(ValueError):
        UArmConfig(**kwargs)


def test_clutch_mode_defaults_to_auto():
    assert UArmConfig().clutch_mode == "auto"
    assert UArmConfig(clutch_mode="always").clutch_mode == "always"
    assert UArmConfig(clutch_mode="never").clutch_mode == "never"


def test_gripper_threshold_mode_hysteresis(uarm_factory):
    device, reader = uarm_factory(
        servo_ids=[0],
        gripper_servo_id=7,
        gripper_closed_raw=954,
        gripper_open_raw=1354,
        gripper_output_closed=0.0,
        gripper_output_open=0.08,
        gripper_mode="threshold",
        gripper_close_threshold=0.45,
        gripper_open_threshold=0.65,
        gripper_startup_threshold=0.1,
    )
    reader.positions = {0: 1500, 7: 1354}
    device.connect()
    assert device.get_action()["gripper.pos"] == pytest.approx(0.08)

    # Halfway press above close threshold stays open.
    reader.positions[7] = 1160  # ratio = 0.515 > 0.45
    device._read_sample()
    assert device.get_action()["gripper.pos"] == pytest.approx(0.08)

    # Pressing to/below close threshold snaps cleanly to closed (0.0).
    reader.positions[7] = 1134  # ratio = 0.45
    device._read_sample()
    assert device.get_action()["gripper.pos"] == pytest.approx(0.0)

    # Jitter/release inside hysteresis band (0.45..0.65) keeps closed state.
    for raw_val in (954, 1050, 1180, 1210):
        reader.positions[7] = raw_val
        device._read_sample()
        assert device.get_action()["gripper.pos"] == pytest.approx(0.0)

    # Releasing past open threshold snaps cleanly back to open (0.08).
    reader.positions[7] = 1214  # ratio = 0.65
    device._read_sample()
    assert device.get_action()["gripper.pos"] == pytest.approx(0.08)

    # Returning into hysteresis band stays open.
    reader.positions[7] = 1150  # ratio = 0.49
    device._read_sample()
    assert device.get_action()["gripper.pos"] == pytest.approx(0.08)
    device.disconnect()
