"""Official keyboard and control loops exercise the plugin without a display or hardware."""

from contextlib import nullcontext
from enum import Enum, auto
from types import SimpleNamespace

import numpy as np
import pytest
from lerobot.datasets import (
    LeRobotDataset,
    aggregate_pipeline_dataset_features,
    create_initial_features,
)
from lerobot.processor import make_default_processors
from lerobot.scripts import lerobot_record, lerobot_teleoperate
from lerobot.teleoperators.keyboard import teleop_keyboard
from lerobot.teleoperators.keyboard.configuration_keyboard import KeyboardEndEffectorTeleopConfig

from lerobot_robot_franka import FrankaRobot, FrankaRobotConfig
from lerobot_robot_franka.config_franka import JOINT_NAMES


class _Key(Enum):
    up = auto()
    down = auto()
    left = auto()
    right = auto()
    shift = auto()
    shift_r = auto()
    ctrl_l = auto()
    ctrl_r = auto()
    esc = auto()


class _Listener:
    """Replace only OS key capture; keep the official teleoperator key processing."""

    def __init__(self, on_press, on_release):
        self.on_press = on_press
        self.on_release = on_release
        self.alive = False

    def start(self):
        self.alive = True

    def stop(self):
        self.alive = False

    def is_alive(self):
        return self.alive


class _Clock:
    def __init__(self):
        self.elapsed = 0.0

    def perf_counter(self):
        return self.elapsed


class _Timer:
    """Advance only loop pacing; robot kinematics and actions remain real mock operations."""

    def __init__(self, clock, fps):
        self.clock = clock
        self.fps = fps

    def tick(self):
        pass

    def section(self, _name):
        return nullcontext()

    def wait(self):
        self.clock.elapsed += 1 / self.fps

    def log_run_summary(self):
        pass


@pytest.fixture
def device_pair(tmp_path, monkeypatch):
    monkeypatch.setattr(teleop_keyboard, "PYNPUT_AVAILABLE", True)
    monkeypatch.setattr(teleop_keyboard, "keyboard", SimpleNamespace(Key=_Key, Listener=_Listener))
    monkeypatch.setattr(teleop_keyboard, "pynput_can_capture", lambda: True)
    pairs = []

    def create(use_gripper):
        robot = FrankaRobot(
            FrankaRobotConfig(
                mock=True,
                use_gripper=use_gripper,
                gripper_binarize_debounce_steps=1,
                calibration_dir=tmp_path,
                command_timeout=10.0,
            )
        )
        teleop = teleop_keyboard.KeyboardEndEffectorTeleop(
            KeyboardEndEffectorTeleopConfig(use_gripper=use_gripper, calibration_dir=tmp_path)
        )
        pairs.append((robot, teleop))
        # Match standard entry points: select the adapter before connecting.
        processors = make_default_processors(robot=robot, teleop=teleop, fps=30)
        robot.connect()
        teleop.connect()
        return robot, teleop, processors

    yield create
    for robot, teleop in pairs:
        if teleop.is_connected:
            teleop.disconnect()
        robot.disconnect()


def _capture_neutral_press_release(robot, teleop, monkeypatch):
    sent = []
    original_send = robot.send_action

    def send(action):
        accepted = original_send(action)
        sent.append(dict(accepted))
        if len(sent) == 1:
            teleop.listener.on_press(_Key.shift_r)
            if teleop.config.use_gripper:
                teleop.listener.on_press(_Key.ctrl_l)
        elif len(sent) == 2:
            teleop.listener.on_release(_Key.shift_r)
            if teleop.config.use_gripper:
                teleop.listener.on_release(_Key.ctrl_l)
        return accepted

    monkeypatch.setattr(robot, "send_action", send)
    return sent


def _assert_three_joint_actions(sent, initial, use_gripper):
    expected_names = [*JOINT_NAMES, *(["gripper.pos"] if use_gripper else [])]
    assert len(sent) == 3
    assert all(list(action) == expected_names for action in sent)
    assert sent[0] == pytest.approx(initial)
    assert any(abs(sent[1][name] - sent[0][name]) > 1e-6 for name in JOINT_NAMES)
    assert sent[2] == pytest.approx(sent[1])
    if use_gripper:
        assert sent[0]["gripper.pos"] > 0
        assert sent[1]["gripper.pos"] == 0
        assert sent[2]["gripper.pos"] == 0


@pytest.mark.parametrize("use_gripper", [False, True])
def test_official_keyboard_teleop_loop_moves_mock_then_holds_on_release(
    device_pair, monkeypatch, use_gripper
):
    robot, teleop, processors = device_pair(use_gripper)
    initial = robot.get_observation()
    initial_pose = np.array(robot.get_kinematics()["O_T_EE"]).reshape(4, 4, order="F")
    sent = _capture_neutral_press_release(robot, teleop, monkeypatch)
    clock = _Clock()
    timer = _Timer(clock, fps=30)
    monkeypatch.setattr(lerobot_teleoperate, "time", clock)
    monkeypatch.setattr(lerobot_teleoperate, "CycleTimer", lambda *_args, **_kwargs: timer)

    lerobot_teleoperate.teleop_loop(
        teleop=teleop,
        robot=robot,
        fps=30,
        teleop_action_processor=processors[0],
        robot_action_processor=processors[1],
        robot_observation_processor=processors[2],
        duration=2.5 / 30,
    )

    _assert_three_joint_actions(sent, initial, use_gripper)
    final_pose = np.array(robot.get_kinematics()["O_T_EE"]).reshape(4, 4, order="F")
    translation = final_pose[:3, 3] - initial_pose[:3, 3]
    assert translation[2] == pytest.approx(robot.config.teleop_translation_speed / 30, rel=0.02)
    assert np.linalg.norm(translation[:2]) < 1e-5


@pytest.mark.parametrize("use_gripper", [False, True])
def test_official_record_loop_saves_joint_actions_and_dataset_round_trips(
    device_pair, tmp_path, monkeypatch, use_gripper
):
    import datasets.config

    monkeypatch.setattr(datasets.config, "HF_DATASETS_CACHE", tmp_path / "hf-cache")
    robot, teleop, processors = device_pair(use_gripper)
    initial = robot.get_observation()
    sent = _capture_neutral_press_release(robot, teleop, monkeypatch)
    features = {
        **aggregate_pipeline_dataset_features(
            pipeline=processors[0],
            initial_features=create_initial_features(action=robot.action_features),
            use_videos=False,
        ),
        **aggregate_pipeline_dataset_features(
            pipeline=processors[2],
            initial_features=create_initial_features(observation=robot.observation_features),
            use_videos=False,
        ),
    }
    names = [*JOINT_NAMES, *(["gripper.pos"] if use_gripper else [])]
    assert features["action"]["names"] == names
    assert features["action"]["shape"] == (len(names),)
    assert features["observation.state"]["names"] == names
    dataset_root = tmp_path / "keyboard-recording"
    dataset = LeRobotDataset.create(
        repo_id="local/franka_keyboard_flow",
        fps=30,
        features=features,
        root=dataset_root,
        robot_type=robot.name,
        use_videos=False,
    )
    clock = _Clock()
    monkeypatch.setattr(lerobot_record, "time", clock)
    try:
        lerobot_record.record_loop(
            robot=robot,
            events={"exit_early": False},
            fps=30,
            teleop_action_processor=processors[0],
            robot_action_processor=processors[1],
            robot_observation_processor=processors[2],
            dataset=dataset,
            teleop=teleop,
            control_time_s=2.5 / 30,
            single_task="Move the FR3 end effector upward",
            timer=_Timer(clock, fps=30),
        )
        dataset.save_episode()
    finally:
        dataset.finalize()

    _assert_three_joint_actions(sent, initial, use_gripper)
    loaded = LeRobotDataset(repo_id="local/franka_keyboard_flow", root=dataset_root)
    assert len(loaded) == 3
    assert loaded.features["action"]["names"] == names
    for index, action in enumerate(sent):
        np.testing.assert_allclose(
            loaded[index]["action"].numpy(), [action[name] for name in names], rtol=1e-6, atol=1e-7
        )
        assert loaded[index]["task"] == "Move the FR3 end effector upward"
    np.testing.assert_allclose(
        loaded[0]["observation.state"].numpy(), [initial[name] for name in names], rtol=1e-6, atol=1e-7
    )
