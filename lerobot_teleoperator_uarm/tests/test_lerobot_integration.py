"""Run LeRobot's public control loops and dataset writer using only fake hardware."""

from typing import Any

import numpy as np
import pytest

from lerobot.datasets import LeRobotDataset
from lerobot.processor import make_default_processors
from lerobot.robots import Robot, RobotConfig
from lerobot.scripts import lerobot_calibrate, lerobot_teleoperate
from lerobot.utils.feature_utils import hw_to_dataset_features

JOINT_NAMES = [f"joint_{i}.pos" for i in range(1, 8)]
# Both asymmetric FR3 limits matter: J4 must be negative and J6 positive.
JOINT_OFFSETS = [0.0, 0.0, 0.0, -1.0, 0.0, 1.0, 0.0]
ACTION_NAMES = [*JOINT_NAMES, "gripper.pos"]


class LocalJointRobot(Robot):
    """Deterministic follower for testing without an optional Franka installation."""

    config_class = RobotConfig
    name = "uarm_test_follower"

    def __init__(self, config: RobotConfig) -> None:
        super().__init__(config)
        self._connected = False
        self.state = dict(zip(JOINT_NAMES, JOINT_OFFSETS, strict=True))
        self.state["gripper.pos"] = 0.08
        self.cameras = {}

    @property
    def action_features(self) -> dict[str, type]:
        return dict.fromkeys(ACTION_NAMES, float)

    @property
    def observation_features(self) -> dict[str, type]:
        return self.action_features

    @property
    def is_connected(self) -> bool:
        return self._connected

    @property
    def is_calibrated(self) -> bool:
        return True

    def connect(self, calibrate: bool = True) -> None:
        self._connected = True

    def calibrate(self) -> None:
        pass

    def configure(self) -> None:
        pass

    def get_observation(self) -> dict[str, float]:
        assert self.is_connected
        return dict(self.state)

    def send_action(self, action: dict[str, float]) -> dict[str, float]:
        assert self.is_connected
        assert list(action) == ACTION_NAMES
        assert all(np.isfinite(value) for value in action.values())
        assert 0.0 <= action["gripper.pos"] <= 0.08
        self.state = dict(action)
        return dict(self.state)

    def disconnect(self) -> None:
        self._connected = False


@pytest.fixture(params=["local", "franka_mock"])
def follower(request, monkeypatch, tmp_path):
    """Exercise the real Franka mock when that independent plugin is available."""
    if request.param == "franka_mock":
        franka = pytest.importorskip("lerobot_robot_franka")
        robot = franka.FrankaRobot(
            franka.FrankaRobotConfig(
                id="integration_follower",
                calibration_dir=tmp_path / "franka",
                mock=True,
                use_gripper=True,
                cameras={},
            )
        )
    else:
        robot = LocalJointRobot(RobotConfig(id="integration_follower", calibration_dir=tmp_path))

    # Capture commands at the public API boundary, preserving the real follower's
    # validation and clipping. In particular, never replace a Franka backend.
    actions: list[dict[str, Any]] = []
    send_action = robot.send_action

    def capture_action(action):
        accepted = send_action(action)
        actions.append(dict(action))
        return accepted

    monkeypatch.setattr(robot, "send_action", capture_action)
    try:
        yield robot, actions
    finally:
        robot.disconnect()


@pytest.fixture
def mapped_leader(uarm_factory):
    leader, reader = uarm_factory(
        servo_ids=list(range(7)),
        joint_offsets=JOINT_OFFSETS,
        joint_signs=[1, 1, 1, -1, 1, 1, 1],
        gripper_servo_id=7,
        gripper_closed_raw=500,
        gripper_open_raw=2500,
        gripper_output_closed=0.0,
        gripper_output_open=0.08,
        gripper_startup_threshold=0.0,
        poll_hz=50,
    )
    leader.connect()
    # Calibration captured raw=1500. Move each joint one tick, with J4 reversed
    # and the hand half open (0.04 m).
    reader.positions = dict.fromkeys(range(8), 1501)
    reader.positions[7] = 1500
    leader._read_sample()
    return leader, reader


def test_standard_calibration_entry_point(uarm_factory, monkeypatch):
    leader, reader = uarm_factory()
    monkeypatch.setattr(lerobot_calibrate, "make_teleoperator_from_config", lambda config: leader)
    lerobot_calibrate.calibrate(lerobot_calibrate.CalibrateConfig(teleop=leader.config))
    assert leader.is_calibrated
    assert leader.calibration_fpath.is_file()
    assert not reader.is_connected


def test_standard_teleoperate_loop(mapped_leader, follower):
    leader, _ = mapped_leader
    robot, actions = follower
    assert leader.action_features == robot.action_features
    robot.connect()
    teleop_processor, action_processor, observation_processor = make_default_processors()
    lerobot_teleoperate.teleop_loop(
        robot=robot,
        teleop=leader,
        fps=30,
        teleop_action_processor=teleop_processor,
        robot_action_processor=action_processor,
        robot_observation_processor=observation_processor,
        duration=0.06,
    )
    assert actions
    for action in actions:
        assert action == pytest.approx(leader.get_action())
        assert list(action) == ACTION_NAMES
        assert action["joint_4.pos"] == pytest.approx(-1.0 - leader.config.radians_per_tick)
        assert action["gripper.pos"] == pytest.approx(0.04)


def test_standard_recording_dataset_round_trip(mapped_leader, follower, tmp_path):
    # Import the actual recording entry point; optional policy dependencies must
    # not be stubbed or used to silently skip a broken recording installation.
    from lerobot.scripts import lerobot_record

    leader, _ = mapped_leader
    robot, actions = follower
    assert leader.action_features == robot.action_features
    features = {
        **hw_to_dataset_features(robot.observation_features, "observation"),
        **hw_to_dataset_features(robot.action_features, "action"),
    }
    root = tmp_path / "recorded"
    dataset = LeRobotDataset.create(
        repo_id="test/uarm_integration",
        root=root,
        fps=30,
        features=features,
        robot_type=robot.name,
        use_videos=False,
        video_backend="pyav",
    )
    teleop_processor, action_processor, observation_processor = make_default_processors()
    robot.connect()
    initial_observation = robot.get_observation()
    try:
        lerobot_record.record_loop(
            robot=robot,
            teleop=leader,
            events={"exit_early": False},
            fps=30,
            teleop_action_processor=teleop_processor,
            robot_action_processor=action_processor,
            robot_observation_processor=observation_processor,
            dataset=dataset,
            control_time_s=0.06,
            single_task="simulated uarm demonstration",
        )
        dataset.save_episode()
    finally:
        robot.disconnect()
        leader.disconnect()
        dataset.finalize()

    recorded = LeRobotDataset(repo_id="test/uarm_integration", root=root, video_backend="pyav")
    assert recorded.num_episodes == 1
    assert recorded.num_frames == len(actions) > 0
    assert recorded.features["action"]["names"] == ACTION_NAMES
    assert recorded.features["observation.state"]["names"] == ACTION_NAMES
    np.testing.assert_allclose(
        recorded[0]["observation.state"].numpy(),
        [initial_observation[name] for name in ACTION_NAMES],
        atol=1e-7,
    )
    for index, action in enumerate(actions):
        frame = recorded[index]
        np.testing.assert_allclose(frame["action"].numpy(), [action[name] for name in ACTION_NAMES])
        assert frame["action"][3].item() == pytest.approx(-1.0 - leader.config.radians_per_tick)
        assert frame["action"][-1].item() == pytest.approx(0.04)
        assert frame["task"] == "simulated uarm demonstration"
