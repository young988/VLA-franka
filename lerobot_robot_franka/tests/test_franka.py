"""Hardware-free checks of the Franka plugin's public LeRobot contract."""

import sys
from dataclasses import dataclass
from types import SimpleNamespace

import draccus
import numpy as np
import pytest
from lerobot.cameras.opencv import OpenCVCameraConfig
from lerobot.cameras.realsense import RealSenseCameraConfig
from lerobot.robots import Robot, RobotConfig, make_robot_from_config
from lerobot.utils.errors import DeviceAlreadyConnectedError, DeviceNotConnectedError
from lerobot.utils.feature_utils import build_dataset_frame, hw_to_dataset_features

from lerobot_robot_franka import FrankaRobot, FrankaRobotConfig
from lerobot_robot_franka.config_franka import JOINT_NAMES, MOCK_INITIAL_Q, MOCK_JOINT_LOWER, MOCK_JOINT_UPPER


@pytest.fixture
def robot_factory(tmp_path, monkeypatch):
    """Every robot created here is a mock; fail on accidental hardware creation."""

    def unexpected_hardware(*args, **kwargs):
        pytest.fail("A mock operation attempted to create a hardware connection")

    monkeypatch.setitem(
        sys.modules,
        "pylibfranka",
        SimpleNamespace(Robot=unexpected_hardware, Gripper=unexpected_hardware),
    )
    created = []

    def create(**kwargs):
        config = FrankaRobotConfig(mock=True, calibration_dir=tmp_path, **kwargs)
        robot = FrankaRobot(config)
        created.append(robot)
        return robot

    yield create
    for robot in created:
        if robot.is_connected:
            robot.disconnect()


def joint_action(**updates):
    action = dict(zip(JOINT_NAMES, MOCK_INITIAL_Q, strict=True))
    action.update(updates)
    return action


def test_config_registry_cli_and_factory(tmp_path):
    @dataclass
    class Command:
        robot: RobotConfig

    command = draccus.parse(
        Command,
        args=[
            "--robot.type=franka",
            "--robot.mock=true",
            "--robot.use_gripper=false",
            "--robot.robot_ip=192.0.2.1",
            f"--robot.calibration_dir={tmp_path}",
        ],
    )
    assert isinstance(command.robot, FrankaRobotConfig)
    assert command.robot.type == "franka"
    assert command.robot.robot_ip == "192.0.2.1"
    assert command.robot.mock and not command.robot.use_gripper
    robot = make_robot_from_config(command.robot)
    assert isinstance(robot, FrankaRobot)
    assert isinstance(robot, Robot)
    assert not robot.is_connected


def test_workbench_camera_defaults_and_explicit_opt_out():
    config = FrankaRobotConfig()
    assert config.id == "fr3"
    assert config.cameras == {
        "front": RealSenseCameraConfig(serial_number_or_name="420122071571", width=640, height=480, fps=30),
        "wrist": RealSenseCameraConfig(serial_number_or_name="044322073013", width=640, height=480, fps=30),
    }
    assert FrankaRobotConfig(cameras={}).cameras == {}
    assert FrankaRobotConfig(mock=True).cameras == {}
    assert FrankaRobotConfig(read_only=True).cameras == {}


@pytest.mark.parametrize("use_gripper", [False, True])
def test_features_exist_before_connection_and_match_observations(robot_factory, use_gripper):
    robot = robot_factory(use_gripper=use_gripper)
    expected = [*JOINT_NAMES, *(["gripper.pos"] if use_gripper else [])]
    assert list(robot.action_features) == expected
    assert list(robot.observation_features) == expected
    assert all(value is float for value in robot.action_features.values())
    robot.connect()
    observation = robot.get_observation()
    assert list(observation) == expected
    assert all(isinstance(value, float) and np.isfinite(value) for value in observation.values())
    assert [observation[name] for name in JOINT_NAMES] == pytest.approx(MOCK_INITIAL_Q)
    if use_gripper:
        assert 0 <= observation["gripper.pos"] <= robot.config.gripper_max_width


def test_mock_lifecycle_does_not_home_or_write_calibration(robot_factory, tmp_path):
    robot = robot_factory(use_gripper=False)
    assert robot.is_calibrated
    robot.calibrate()
    robot.setup_motors()
    robot.connect(calibrate=False)
    before = robot.get_observation()
    robot.configure()
    robot.calibrate()
    assert robot.get_observation() == before
    with pytest.raises(DeviceAlreadyConnectedError):
        robot.connect()
    robot.disconnect()
    assert not robot.is_connected
    assert not list(tmp_path.glob("*.json"))


def test_disconnected_operations_fail_before_acting(robot_factory):
    robot = robot_factory(use_gripper=False)
    with pytest.raises(DeviceNotConnectedError):
        robot.get_observation()
    with pytest.raises(DeviceNotConnectedError):
        robot.send_action(joint_action())


def test_context_manager_cleans_up_after_user_error(robot_factory):
    robot = robot_factory(use_gripper=False)
    with pytest.raises(RuntimeError, match="user error"):
        with robot:
            assert robot.is_connected
            raise RuntimeError("user error")
    assert not robot.is_connected


def test_joint_targets_are_radians_and_return_the_applied_action(robot_factory):
    robot = robot_factory(use_gripper=False)
    robot.connect()
    requested = {name: value + 0.01 for name, value in joint_action().items()}
    applied = robot.send_action(requested)
    assert applied == pytest.approx(requested)
    assert robot.get_observation() == pytest.approx(applied)
    assert requested == {name: value + 0.01 for name, value in joint_action().items()}


def test_default_targets_are_not_clipped_or_restricted_to_old_conservative_range(robot_factory):
    robot = robot_factory(use_gripper=False)
    assert robot.config.max_relative_target is None
    assert robot.config.maximum_joint_velocities == [0.6, 0.6, 0.6, 0.6, 1.2, 0.6, 1.2]
    assert robot.config.maximum_joint_acceleration == 1.5
    assert robot.config.joint_lower_limits is None
    assert robot.config.joint_upper_limits is None
    robot.connect()
    # Both exceed the former software range, but are inside the nominal FR3
    # mock range. A large delta must also survive the former 0.05-rad clamp.
    requested = joint_action(**{"joint_1.pos": 2.8, "joint_6.pos": 0.5})
    assert robot.send_action(requested) == requested
    assert robot.get_observation() == requested


@pytest.mark.parametrize("scalar_type", [np.float32, np.float64])
def test_numpy_dataset_scalars_are_accepted(robot_factory, scalar_type):
    robot = robot_factory(use_gripper=False)
    robot.connect()
    requested = {name: scalar_type(value + 0.01) for name, value in joint_action().items()}
    applied = robot.send_action(requested)
    assert applied == pytest.approx(requested)
    assert all(isinstance(value, float) for value in applied.values())


def test_replay_accepts_zero_dimensional_torch_actions(robot_factory):
    import torch

    robot = robot_factory(use_gripper=True)
    robot.connect()
    observation = robot.get_observation()
    frame = torch.tensor([observation[name] for name in robot.action_features], dtype=torch.float32)
    # lerobot_replay uses the indexed tensor scalar for each action feature.
    action = {name: frame[index] for index, name in enumerate(robot.action_features)}
    applied = robot.send_action(action)
    assert applied == pytest.approx(observation)
    assert all(isinstance(value, float) for value in applied.values())


@pytest.mark.parametrize("array", [np.array([0.0]), np.array([[0.0]]), np.array([0.0, 0.0])])
def test_action_vectors_are_rejected_even_when_single_element(robot_factory, array):
    robot = robot_factory(use_gripper=False)
    robot.connect()
    before = robot.get_observation()
    action = {**before, "joint_1.pos": array}
    with pytest.raises((TypeError, ValueError)):
        robot.send_action(action)
    assert robot.get_observation() == before


def test_relative_limit_uses_latest_measured_state_on_every_action(robot_factory):
    robot = robot_factory(use_gripper=False, max_relative_target=0.02)
    robot.connect()
    requested = joint_action(**{"joint_1.pos": MOCK_INITIAL_Q[0] + 0.2})
    first = robot.send_action(requested)
    second = robot.send_action(requested)
    assert first["joint_1.pos"] == pytest.approx(MOCK_INITIAL_Q[0] + 0.02)
    assert second["joint_1.pos"] == pytest.approx(MOCK_INITIAL_Q[0] + 0.04)
    assert robot.get_observation() == pytest.approx(second)
    assert requested["joint_1.pos"] == pytest.approx(MOCK_INITIAL_Q[0] + 0.2)


@pytest.mark.parametrize("invalid", [float("nan"), float("inf"), -float("inf"), "0.0", None, True])
def test_nonfinite_or_nonnumeric_actions_leave_all_joints_unchanged(robot_factory, invalid):
    robot = robot_factory(use_gripper=False)
    robot.connect()
    before = robot.get_observation()
    action = dict(before)
    action["joint_1.pos"] += 0.01
    action["joint_7.pos"] = invalid
    with pytest.raises((TypeError, ValueError)):
        robot.send_action(action)
    assert robot.get_observation() == before


@pytest.mark.parametrize("mutation", ["missing", "extra", "below_limit", "above_limit"])
def test_invalid_actions_are_rejected_atomically(robot_factory, mutation):
    robot = robot_factory(use_gripper=True)
    robot.connect()
    before = robot.get_observation()
    action = dict(before)
    action["joint_1.pos"] += 0.01
    action["gripper.pos"] = 0.04
    if mutation == "missing":
        action.pop("joint_7.pos")
    elif mutation == "extra":
        action["unexpected"] = 0.0
    elif mutation == "below_limit":
        action["joint_7.pos"] = MOCK_JOINT_LOWER[6] - 0.001
    else:
        action["joint_7.pos"] = MOCK_JOINT_UPPER[6] + 0.001
    with pytest.raises(ValueError):
        robot.send_action(action)
    assert robot.get_observation() == before


@pytest.mark.parametrize("width", [-0.001, 0.082, float("nan"), float("inf")])
def test_strict_invalid_gripper_width_cannot_move_arm(robot_factory, width):
    robot = robot_factory(use_gripper=True, clamp_gripper_width=False)
    robot.connect()
    before = robot.get_observation()
    action = dict(before)
    action["joint_1.pos"] += 0.01
    action["gripper.pos"] = width
    with pytest.raises(ValueError):
        robot.send_action(action)
    assert robot.get_observation() == before


@pytest.mark.parametrize("width, expected", [(-0.001, 0.0), (0.082, 0.08)])
def test_default_gripper_width_clamps_finite_predictions(robot_factory, width, expected):
    robot = robot_factory(use_gripper=True, gripper_binarize=False)
    robot.connect()
    action = robot.get_observation()
    action["gripper.pos"] = width
    accepted = robot.send_action(action)
    assert accepted["gripper.pos"] == pytest.approx(expected)


def test_gripper_position_is_full_width_in_metres(robot_factory):
    robot = robot_factory(use_gripper=True, gripper_binarize=False)
    robot.connect()
    action = robot.get_observation()
    action["gripper.pos"] = 0.04
    applied = robot.send_action(action)
    assert applied["gripper.pos"] == pytest.approx(0.04)
    assert robot.get_observation()["gripper.pos"] == pytest.approx(0.04)


def test_gripper_binarize_applies_hysteresis_debounce_and_moving_lock_by_default(robot_factory):
    robot = robot_factory(use_gripper=True)
    robot.connect()
    # Starts open (0.08 m); small drops above close_threshold keep it open.
    for noisy_open in (0.0704, 0.04):
        applied = robot.send_action(joint_action(**{"gripper.pos": noisy_open}))
        assert applied["gripper.pos"] == pytest.approx(0.08)
    # Fewer than debounce_steps (default 5) frames below close_threshold do not flip.
    for _ in range(4):
        applied = robot.send_action(joint_action(**{"gripper.pos": 0.03}))
        assert applied["gripper.pos"] == pytest.approx(0.08)
    # A rebound resets the debounce counter.
    applied = robot.send_action(joint_action(**{"gripper.pos": 0.05}))
    assert applied["gripper.pos"] == pytest.approx(0.08)
    # 5 consecutive frames below close_threshold commit closed (0.0 m).
    for _ in range(4):
        applied = robot.send_action(joint_action(**{"gripper.pos": 0.03}))
        assert applied["gripper.pos"] == pytest.approx(0.08)
    applied = robot.send_action(joint_action(**{"gripper.pos": 0.03}))
    assert applied["gripper.pos"] == pytest.approx(0.0)
    # While moving is True, sustained open spikes cannot queue an immediate reversal.
    robot._gripper.moving = True
    for _ in range(8):
        applied = robot.send_action(joint_action(**{"gripper.pos": 0.073}))
        assert applied["gripper.pos"] == pytest.approx(0.0)
    robot._gripper.moving = False
    # Mid-band jitter below open_threshold keeps it closed.
    for _ in range(6):
        applied = robot.send_action(joint_action(**{"gripper.pos": 0.045}))
        assert applied["gripper.pos"] == pytest.approx(0.0)
    # 5 consecutive frames above open_threshold open back to 0.08 m.
    for _ in range(4):
        applied = robot.send_action(joint_action(**{"gripper.pos": 0.06}))
        assert applied["gripper.pos"] == pytest.approx(0.0)
    applied = robot.send_action(joint_action(**{"gripper.pos": 0.06}))
    assert applied["gripper.pos"] == pytest.approx(0.08)


def test_read_only_refuses_joint_and_gripper_commands(robot_factory):
    robot = robot_factory(read_only=True, use_gripper=True)
    robot.connect()
    before = robot.get_observation()
    with pytest.raises(RuntimeError, match="[Rr]ead.only"):
        robot.send_action(before)
    assert robot.get_observation() == before


@pytest.mark.parametrize("use_gripper", [False, True])
def test_lerobot_dataset_frames_have_aligned_action_and_state(robot_factory, use_gripper):
    robot = robot_factory(use_gripper=use_gripper)
    features = {
        **hw_to_dataset_features(robot.action_features, "action"),
        **hw_to_dataset_features(robot.observation_features, "observation"),
    }
    assert features["action"]["names"] == features["observation.state"]["names"]
    robot.connect()
    action = robot.send_action(robot.get_observation())
    observation = robot.get_observation()
    frame = {
        **build_dataset_frame(features, action, "action"),
        **build_dataset_frame(features, observation, "observation"),
    }
    size = 8 if use_gripper else 7
    assert frame["action"].shape == (size,)
    assert frame["observation.state"].shape == (size,)
    assert frame["action"].dtype == np.float32
    np.testing.assert_allclose(frame["action"], frame["observation.state"])


@pytest.mark.parametrize(
    "kwargs",
    [
        {"robot_ip": " "},
        {"max_relative_target": 0},
        {"max_relative_target": float("nan")},
        {"command_timeout": -0.1},
        {"connection_timeout": float("inf")},
        {"maximum_joint_velocities": [0.2] * 6},
        {"maximum_joint_velocities": [0.0] * 7},
        {"maximum_joint_velocities": [float("nan")] * 7},
        {"maximum_joint_velocities": [True] * 7},
        {"maximum_joint_acceleration": 0.0},
        {"maximum_joint_acceleration": float("inf")},
        {"joint_lower_limits": [-10.0] * 7},
        {"joint_upper_limits": [10.0] * 7},
        {"joint_lower_limits": [0.0] * 7, "joint_upper_limits": [0.0] * 7},
        {"joint_lower_limits": [float("nan")] * 7, "joint_upper_limits": [1.0] * 7},
        {"joint_impedance": [100.0] * 6},
        {"collision_torque_thresholds": [20.0] * 6},
        {"collision_torque_thresholds": None},
        {"gripper_max_width": 0.09},
        {"gripper_speed": 0.2},
    ],
)
def test_invalid_configs_rejected_before_connection(kwargs):
    with pytest.raises(ValueError):
        FrankaRobotConfig(**kwargs)


def test_explicit_application_limits_are_still_enforced_atomically(robot_factory):
    lower, upper = list(MOCK_JOINT_LOWER), list(MOCK_JOINT_UPPER)
    upper[0] = 0.1
    robot = robot_factory(use_gripper=True, joint_lower_limits=lower, joint_upper_limits=upper)
    robot.connect()
    before = robot.get_observation()
    target = {**before, "joint_1.pos": 0.2, "gripper.pos": 0.04}
    with pytest.raises(ValueError, match="configured limits"):
        robot.send_action(target)
    assert robot.get_observation() == before


def test_camera_feature_collision_rejected():
    camera = OpenCVCameraConfig(index_or_path=0, fps=30, width=640, height=480)
    with pytest.raises(ValueError, match="Duplicate observation feature"):
        FrankaRobotConfig(cameras={"joint_1.pos": camera})


def test_camera_features_can_be_built_without_opening_a_camera(robot_factory):
    camera = OpenCVCameraConfig(index_or_path=0, fps=30, width=640, height=480)
    robot = robot_factory(use_gripper=False, cameras={"front": camera})
    assert robot.observation_features["front"] == (480, 640, 3)
    features = hw_to_dataset_features(robot.observation_features, "observation")
    assert features["observation.images.front"]["shape"] == (480, 640, 3)
    assert features["observation.images.front"]["info"] == {"is_depth_map": False}
    assert "front" not in robot.action_features


class FakeCamera:
    """RGB+depth device stub, including LeRobot's runtime DepthCamera protocol."""

    height = 4
    width = 6
    use_rgb = True
    use_depth = True

    def __init__(self, fail_connect=False, fail_read=False):
        self.is_connected = False
        self.fail_connect = fail_connect
        self.fail_read = fail_read
        self.disconnect_calls = 0

    def connect(self):
        self.is_connected = True
        if self.fail_connect:
            raise RuntimeError("camera connect failed")

    def disconnect(self):
        self.disconnect_calls += 1
        self.is_connected = False

    def read_latest(self):
        if self.fail_read:
            raise TimeoutError("camera frame stale")
        return np.zeros((self.height, self.width, 3), dtype=np.uint8)

    def read_latest_depth(self):
        return np.ones((self.height, self.width, 1), dtype=np.uint16)


def test_rgb_depth_frames_match_declared_features(robot_factory, monkeypatch):
    camera = FakeCamera()
    monkeypatch.setattr("lerobot_robot_franka.franka.make_cameras_from_configs", lambda _: {"front": camera})
    robot = robot_factory(use_gripper=False)
    assert robot.observation_features["front_depth"] == (4, 6, 1)
    robot.connect()
    observation = robot.get_observation()
    assert set(observation) == set(robot.observation_features)
    assert observation["front"].dtype == np.uint8
    assert observation["front_depth"].dtype == np.uint16
    features = hw_to_dataset_features(robot.observation_features, "observation")
    frame = build_dataset_frame(features, observation, "observation")
    assert features["observation.images.front_depth"]["info"] == {"is_depth_map": True}
    assert frame["observation.images.front_depth"].shape == (4, 6, 1)
    robot.disconnect()
    assert not camera.is_connected


def test_failed_camera_connect_releases_arm_and_every_camera(robot_factory, monkeypatch):
    good = FakeCamera()
    bad = FakeCamera(fail_connect=True)
    monkeypatch.setattr(
        "lerobot_robot_franka.franka.make_cameras_from_configs", lambda _: {"first": good, "second": bad}
    )
    robot = robot_factory(use_gripper=True)
    with pytest.raises(RuntimeError, match="camera connect failed"):
        robot.connect()
    assert not robot.is_connected
    assert not robot._backend.is_connected
    assert good.disconnect_calls == bad.disconnect_calls == 1
    assert not good.is_connected and not bad.is_connected


def test_failed_observation_stops_arm_and_gripper(robot_factory, monkeypatch):
    camera = FakeCamera(fail_read=True)
    monkeypatch.setattr("lerobot_robot_franka.franka.make_cameras_from_configs", lambda _: {"front": camera})
    robot = robot_factory(use_gripper=True)
    robot.connect()
    calls = []
    monkeypatch.setattr(robot._backend, "stop", lambda: calls.append("arm"))
    monkeypatch.setattr(robot._gripper, "stop", lambda: calls.append("gripper"))
    with pytest.raises(TimeoutError, match="camera frame stale"):
        robot.get_observation()
    assert calls == ["arm", "gripper"]


def test_diagnostics_do_not_expand_dataset_state(robot_factory):
    robot = robot_factory(use_gripper=True)
    robot.connect()
    state = robot.get_robot_state()
    assert len(state["q"]) == 7
    assert len(state["dq"]) == 7
    assert len(state["O_T_EE"]) == 16
    assert "gripper" in state
    assert "q" not in robot.observation_features
    assert "O_T_EE" not in robot.observation_features


def test_lost_gripper_connection_is_reported_and_stops_arm(robot_factory, monkeypatch):
    robot = robot_factory(use_gripper=True)
    robot.connect()
    calls = []
    monkeypatch.setattr(robot._backend, "stop", lambda: calls.append("arm"))
    monkeypatch.setattr(robot._gripper, "stop", lambda: calls.append("gripper"))
    robot._gripper.is_connected = False
    assert not robot.is_connected
    with pytest.raises(DeviceNotConnectedError):
        robot.get_observation()
    assert calls == ["arm", "gripper"]
    robot.disconnect()


def test_gripper_error_while_validating_action_stops_arm(robot_factory, monkeypatch):
    robot = robot_factory(use_gripper=True)
    robot.connect()
    calls = []
    monkeypatch.setattr(robot._backend, "stop", lambda: calls.append("arm"))
    monkeypatch.setattr(robot._gripper, "stop", lambda: calls.append("gripper"))

    def fail():
        raise RuntimeError("gripper communication failed")

    monkeypatch.setattr(robot._gripper, "get_state", fail)
    with pytest.raises(RuntimeError, match="gripper communication failed"):
        robot.send_action(joint_action(**{"gripper.pos": 0.04}))
    assert calls == ["arm", "gripper"]


def test_grasp_rejects_excess_continuous_force_before_arm_stop(robot_factory, monkeypatch):
    robot = robot_factory(use_gripper=True)
    robot.connect()
    calls = []
    monkeypatch.setattr(robot._backend, "stop", lambda: calls.append("arm"))
    with pytest.raises(ValueError, match="continuous force"):
        robot.grasp(0.02, force=71)
    assert not calls


def test_homed_gripper_current_pose_above_nominal_width_is_bounded(robot_factory):
    robot = robot_factory(use_gripper=True)
    robot.connect()
    robot._gripper.max_width = 0.08035
    robot._gripper.width = 0.08033
    action = robot.get_observation()
    assert action["gripper.pos"] > robot.config.gripper_max_width
    accepted = robot.send_action(action)
    assert accepted["gripper.pos"] == 0.08


def test_gripper_tolerance_does_not_allow_arbitrary_oversize_commands(robot_factory):
    robot = robot_factory(use_gripper=True)
    robot.connect()
    robot._gripper.max_width = 0.08035
    with pytest.raises(ValueError, match="width limits"):
        robot.send_action(joint_action(**{"gripper.pos": 0.085}))


@pytest.mark.parametrize("mode,expected_grasp", [("grasp", True), ("move", False)])
def test_streaming_gripper_mode_closes_holds_and_opens(robot_factory, mode, expected_grasp):
    robot = robot_factory(use_gripper=True, gripper_mode=mode, gripper_binarize_debounce_steps=1)
    robot.connect()
    close_action = joint_action(**{"gripper.pos": 0.02})
    robot.send_action(close_action)
    assert robot.get_robot_state()["gripper"]["is_grasped"] == expected_grasp
    robot.send_action(close_action)
    assert robot.get_robot_state()["gripper"]["is_grasped"] == expected_grasp
    robot.send_action(joint_action(**{"gripper.pos": 0.08}))
    assert not robot.get_robot_state()["gripper"]["is_grasped"]


@pytest.mark.parametrize(
    "overrides",
    [
        {"gripper_mode": "unknown"},
        {"gripper_grasp_force": 71},
        {"gripper_grasp_force": float("nan")},
        {"gripper_epsilon_outer": -0.1},
        {"gripper_binarize": "yes"},
        {"gripper_close_threshold": -0.01},
        {"gripper_close_threshold": 0.06, "gripper_open_threshold": 0.04},
        {"gripper_open_threshold": 0.09},
        {"gripper_binarize_debounce_steps": 0},
        {"gripper_binarize_debounce_steps": -2},
        {"gripper_binarize_debounce_steps": True},
        {"gripper_binarize_debounce_steps": 1.5},
    ],
)
def test_streaming_grasp_configuration_is_validated(overrides):
    with pytest.raises(ValueError):
        FrankaRobotConfig(**overrides)


def test_recorded_mock_episode_round_trips_through_lerobot_dataset(robot_factory, tmp_path, monkeypatch):
    import datasets.config
    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    monkeypatch.setattr(datasets.config, "HF_DATASETS_CACHE", tmp_path / "hf-cache")
    robot = robot_factory(use_gripper=True)
    features = {
        **hw_to_dataset_features(robot.action_features, "action"),
        **hw_to_dataset_features(robot.observation_features, "observation"),
    }
    dataset_root = tmp_path / "dataset"
    dataset = LeRobotDataset.create(
        repo_id="local/franka_mock_test",
        fps=10,
        features=features,
        root=dataset_root,
        robot_type=robot.name,
        use_videos=False,
    )
    robot.connect()
    try:
        for index in range(2):
            action = robot.get_observation()
            action["joint_1.pos"] += index * 0.01
            applied = robot.send_action(action)
            dataset.add_frame(
                {
                    **build_dataset_frame(features, applied, "action"),
                    **build_dataset_frame(features, robot.get_observation(), "observation"),
                    "task": "mock FR3 dataset integration",
                }
            )
        dataset.save_episode()
    finally:
        dataset.finalize()
    loaded = LeRobotDataset(repo_id="local/franka_mock_test", root=dataset_root)
    assert len(loaded) == 2
    assert loaded.meta.robot_type == "franka"
    assert loaded.features["action"]["names"] == loaded.features["observation.state"]["names"]
    np.testing.assert_allclose(loaded[1]["action"], loaded[1]["observation.state"])


def test_return_to_initial_position_does_not_reclose_gripper_on_stale_opening_width(
    robot_factory, monkeypatch
):
    from lerobot.rollout.context import HardwareContext
    from lerobot.rollout.robot_wrapper import ThreadSafeRobot
    from lerobot.rollout.strategies.core import RolloutStrategy

    monkeypatch.setattr("lerobot.rollout.strategies.core.precise_sleep", lambda _: None)
    robot = robot_factory(use_gripper=True, gripper_binarize_debounce_steps=1)
    robot.connect()
    wrapper = ThreadSafeRobot(robot)
    initial_position = {k: float(v) for k, v in wrapper.get_observation().items() if k.endswith(".pos")}
    assert initial_position["gripper.pos"] == pytest.approx(0.08)

    # Simulate episode end: policy just commanded open (0.08), _gripper_closed is False,
    # while blocking move(0.08) is still running so measured width remains stale at 0.01 m.
    robot._gripper_closed = False
    robot._gripper.width = 0.01
    robot._gripper.moving = True

    steps_seen = 0
    orig_send = wrapper.send_action

    def send_with_mid_return_finish(action):
        nonlocal steps_seen
        steps_seen += 1
        if steps_seen == 15:
            # Physical move(0.08) finishes partway through the 50-step return.
            robot._gripper.width = 0.08
            robot._gripper.moving = False
        return orig_send(action)

    monkeypatch.setattr(wrapper, "send_action", send_with_mid_return_finish)
    hw = HardwareContext(robot_wrapper=wrapper, teleop=None, initial_position=initial_position)
    assert RolloutStrategy.return_to_initial_position(hw, duration_s=1.0, fps=50)
    assert not robot._gripper_closed
    assert robot._gripper.width == pytest.approx(0.08)


def test_return_to_initial_position_queues_open_when_closing_grasp_stays_moving(
    robot_factory, monkeypatch
):
    from lerobot.rollout.context import HardwareContext
    from lerobot.rollout.robot_wrapper import ThreadSafeRobot
    from lerobot.rollout.strategies.core import RolloutStrategy

    monkeypatch.setattr("lerobot.rollout.strategies.core.precise_sleep", lambda _: None)
    robot = robot_factory(use_gripper=True, gripper_binarize_debounce_steps=1)
    robot.connect()
    wrapper = ThreadSafeRobot(robot)
    initial_position = {k: float(v) for k, v in wrapper.get_observation().items() if k.endswith(".pos")}

    # Simulate episode end: blocking grasp(0.0) started right before reset and remains
    # moving=True across the entire 1.0s return interpolation.
    wrapper.send_action(joint_action(**{"gripper.pos": 0.0}))
    assert robot._gripper_closed
    assert robot._gripper.width == pytest.approx(0.0)
    robot._gripper.moving = True

    hw = HardwareContext(robot_wrapper=wrapper, teleop=None, initial_position=initial_position)
    assert RolloutStrategy.return_to_initial_position(hw, duration_s=1.0, fps=50)
    assert not robot._gripper_closed
    assert robot._gripper.width == pytest.approx(0.08)
