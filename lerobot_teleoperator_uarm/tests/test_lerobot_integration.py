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


def test_franka_uarm_dagger_auto_clutch_skips_alignment_and_reanchors(uarm_factory, monkeypatch, tmp_path):
    franka = pytest.importorskip("lerobot_robot_franka")
    import threading
    from types import SimpleNamespace
    from unittest.mock import MagicMock

    import torch

    from lerobot.rollout import DAggerStrategyConfig
    from lerobot.rollout.context import (
        DatasetContext,
        HardwareContext,
        PolicyContext,
        ProcessorContext,
        RolloutContext,
        RuntimeContext,
    )
    from lerobot.rollout.robot_wrapper import ThreadSafeRobot
    from lerobot.rollout.strategies import DAggerStrategy
    from lerobot.utils.action_interpolator import ActionInterpolator

    # Leader calibrated at 1500, physically resting far from the robot's autonomous pose.
    leader, reader = uarm_factory(
        servo_ids=list(range(7)),
        joint_offsets=[0.0] * 7,
        joint_signs=[1, 1, 1, -1, 1, 1, 1],
        gripper_servo_id=7,
        gripper_closed_raw=500,
        gripper_open_raw=2500,
        gripper_output_closed=0.0,
        gripper_output_open=0.08,
        gripper_startup_threshold=0.0,
        smoothing_alpha=1.0,
        joint_deadband_rad=0.0,
    )
    leader.connect()
    reader.positions = {i: 1650 for i in range(7)}
    reader.positions[7] = 2500
    leader._read_sample()

    robot = franka.FrankaRobot(
        franka.FrankaRobotConfig(
            id="dagger_franka",
            calibration_dir=tmp_path / "franka",
            mock=True,
            use_gripper=True,
            gripper_binarize=False,
            cameras={},
        )
    )
    robot.connect()
    wrapper = ThreadSafeRobot(robot)
    wrapper.configure_hold()

    teleop_proc, robot_proc, obs_proc = make_default_processors(robot=robot, teleop=leader, fps=30)

    # Policy drives FR3 to a distinct pose during ticks 1-2 before operator pauses & takes over.
    policy_target = [0.25, -0.7, 0.15, -2.2, 0.1, 1.8, 0.5, 0.08]
    shutdown_event = threading.Event()
    tick_counter = {"n": 0}
    strategy = DAggerStrategy(DAggerStrategyConfig(record_autonomous=True, num_episodes=1))

    real_get_obs = wrapper.get_observation

    def tracked_get_obs():
        tick_counter["n"] += 1
        n = tick_counter["n"]
        if n == 2:
            strategy._events.request_transition("pause_resume")
        elif n == 3:
            strategy._events.request_transition("correction")
        elif n == 5:
            # Move leader joint_1 by +10 ticks on the second correcting frame; gripper to 0.04.
            reader.positions[0] = 1660
            reader.positions[7] = 1500
            leader._read_sample()
            shutdown_event.set()
        return real_get_obs()

    monkeypatch.setattr(wrapper, "get_observation", tracked_get_obs)
    smooth_spy = MagicMock(
        side_effect=AssertionError("follower_smooth_move_to should be skipped for U-Arm in DAgger")
    )
    monkeypatch.setattr("lerobot.rollout.strategies.dagger.follower_smooth_move_to", smooth_spy)

    engine = MagicMock()
    engine.dispatched_task = "pick"
    engine.control_thread_owns_policy = True
    engine.failed = False
    engine.get_action.return_value = torch.tensor(policy_target, dtype=torch.float32)

    features = {
        **hw_to_dataset_features(robot.observation_features, "observation"),
        **hw_to_dataset_features(robot.action_features, "action"),
    }
    features.update(strategy.config.extra_dataset_features())
    dataset = MagicMock()
    dataset.num_episodes = 0
    dataset.root = tmp_path / "nonexistent"

    cfg = SimpleNamespace(
        fps=30.0,
        interpolation_multiplier=1,
        duration=0.0,
        dataset=SimpleNamespace(single_task="pick"),
        task="pick",
        play_sounds=False,
        display_data=False,
        display_mode="rerun",
        display_compressed_images=False,
        display_ip=None,
        display_port=None,
        use_torch_compile=False,
    )
    ctx = RolloutContext(
        runtime=RuntimeContext(cfg=cfg, shutdown_event=shutdown_event),
        hardware=HardwareContext(robot_wrapper=wrapper, teleop=leader),
        policy=PolicyContext(policy=None, preprocessor=None, postprocessor=None, inference=engine),
        processors=ProcessorContext(teleop_proc, robot_proc, obs_proc),
        data=DatasetContext(
            dataset=dataset,
            dataset_features=features,
            ordered_action_keys=ACTION_NAMES,
        ),
    )

    try:
        strategy._engine = engine
        strategy._interpolator = ActionInterpolator(multiplier=1)
        strategy._episode_duration_s = 1e9
        strategy._run_continuous(ctx)
    finally:
        robot.disconnect()
        leader.disconnect()

    smooth_spy.assert_not_called()
    recorded_frames = [call.args[0] for call in dataset.add_frame.call_args_list]
    interventions = [frame for frame in recorded_frames if frame["intervention"].item()]
    assert len(interventions) == 2
    # First correction frame stays at policy_target (zero jump despite leader resting at 1650).
    np.testing.assert_allclose(interventions[0]["action"][:7], policy_target[:7], atol=1e-6)
    # Second correction frame adds exact +10 ticks delta to joint_1 while gripper uses U-Arm directly.
    expected_j1 = policy_target[0] + 10 * leader.config.radians_per_tick
    assert float(interventions[1]["action"][0]) == pytest.approx(expected_j1, abs=1e-6)
    assert float(interventions[1]["action"][7]) == pytest.approx(0.04, abs=1e-6)
