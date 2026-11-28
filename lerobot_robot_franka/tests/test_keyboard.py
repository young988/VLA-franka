import io
import json
from dataclasses import replace

import numpy as np
import pytest

from lerobot_robot_franka import FrankaRobot, FrankaRobotConfig
from lerobot_robot_franka.cartesian import mock_kinematics
from lerobot_robot_franka.config_franka import JOINT_NAMES, MOCK_INITIAL_Q
from lerobot_robot_franka.keyboard import run_keyboard_loop
from lerobot_robot_franka.keyboard_input import KeyboardCommand

IDLE = KeyboardCommand((0, 0, 0), (0, 0, 0), False, False, False)
FORWARD = replace(IDLE, enabled=True, translation=(1, 0, 0))
QUIT = replace(IDLE, quit=True)


class SequenceKeyboard:
    def __init__(self, commands):
        self.commands = iter(commands)

    def snapshot(self):
        command = next(self.commands)
        if isinstance(command, Exception):
            raise command
        return command


class FakeRobot:
    def __init__(self):
        self.q = list(MOCK_INITIAL_Q)
        self.actions = []
        self.calls = []

    def get_kinematics(self):
        pose, jacobian = mock_kinematics(self.q)
        return {
            "q": self.q,
            "jacobian": jacobian.flatten(order="F").tolist(),
            "O_T_EE": pose.flatten(order="F").tolist(),
            "robot_mode": "Idle",
            "fault": None,
        }

    def send_action(self, action):
        self.calls.append("send")
        self.actions.append(action)
        self.q = [action[key] for key in JOINT_NAMES]

    def hold(self):
        self.calls.append("hold")

    def stop(self):
        self.calls.append("stop")


def test_disabled_input_never_starts_motion():
    robot = FakeRobot()
    run_keyboard_loop(robot, SequenceKeyboard([IDLE, IDLE, QUIT]), show_status=False)
    assert robot.calls == ["stop"]


def test_diagnostics_distinguish_target_hold_and_disabled_with_pre_action_state(capsys):
    robot = FakeRobot()
    output = io.StringIO()
    hold = replace(IDLE, enabled=True)
    run_keyboard_loop(
        robot,
        SequenceKeyboard([FORWARD, FORWARD, hold, hold, IDLE, IDLE, QUIT]),
        diagnostics=output,
    )
    frames = [json.loads(line) for line in output.getvalue().splitlines()]
    assert [frame["input"] for frame in frames] == ["+X", "HOLD", "OFF"]
    assert [frame["operation"] for frame in frames] == ["target", "hold", "idle"]
    assert [frame["sent_targets"] for frame in frames] == [1, 1, 1]
    assert frames[0]["state_before_action"]["q"] == list(MOCK_INITIAL_Q)
    assert frames[0]["action"] == robot.actions[0]
    assert frames[1]["action"] is None
    assert "input=+X sent=1" in capsys.readouterr().out


def test_diagnostic_write_failure_stops_control():
    class BrokenOutput:
        def write(self, text):
            raise OSError("disk full")

    robot = FakeRobot()
    with pytest.raises(OSError, match="disk full"):
        run_keyboard_loop(
            robot,
            SequenceKeyboard([FORWARD, FORWARD]),
            diagnostics=BrokenOutput(),
            show_status=False,
        )
    assert robot.calls == ["send", "stop"]


def test_release_stops_and_reenable_uses_current_pose():
    robot = FakeRobot()
    run_keyboard_loop(
        robot, SequenceKeyboard([FORWARD, FORWARD, IDLE, IDLE, FORWARD, FORWARD, QUIT]), show_status=False
    )
    assert robot.calls == ["send", "stop", "send", "stop"]
    assert len(robot.actions) == 2
    assert robot.actions[0] != robot.actions[1]


def test_space_without_direction_holds_instead_of_generating_targets():
    robot = FakeRobot()
    run_keyboard_loop(robot, SequenceKeyboard([replace(IDLE, enabled=True)] * 2 + [QUIT]), show_status=False)
    assert robot.calls == ["hold", "stop"]


def test_keyboard_failure_stops_control():
    robot = FakeRobot()
    with pytest.raises(RuntimeError, match="listener lost"):
        run_keyboard_loop(
            robot, SequenceKeyboard([FORWARD, FORWARD, RuntimeError("listener lost")]), show_status=False
        )
    assert robot.calls == ["send", "stop"]


@pytest.mark.parametrize("command", [QUIT, replace(IDLE, stop=True)])
def test_stop_keys_exit_before_any_robot_command(command):
    robot = FakeRobot()
    assert run_keyboard_loop(robot, SequenceKeyboard([command]), show_status=False) == 0
    assert robot.calls == ["stop"]


def test_mock_process_keyboard_loop_moves_cartesian_and_stops():
    with FrankaRobot(FrankaRobotConfig(mock=True, use_gripper=False)) as robot:
        before = np.array(robot.get_kinematics()["O_T_EE"]).reshape(4, 4, order="F")
        samples = run_keyboard_loop(
            robot, SequenceKeyboard([FORWARD] * 12 + [IDLE, IDLE, QUIT]), show_status=False
        )
        state = robot.get_kinematics()
        after = np.array(state["O_T_EE"]).reshape(4, 4, order="F")
        assert samples == 7
        assert after[0, 3] - before[0, 3] == pytest.approx(0.004, abs=1e-4)
        np.testing.assert_allclose(after[1:3, 3], before[1:3, 3], atol=1e-4)
        assert state["robot_mode"] == "Idle"
        assert not state["active"] and state["fault"] is None


def test_known_space_release_stops_before_reading_another_state():
    class TracedRobot(FakeRobot):
        def get_kinematics(self):
            self.calls.append("read")
            return super().get_kinematics()

    robot = TracedRobot()
    run_keyboard_loop(robot, SequenceKeyboard([FORWARD, FORWARD, IDLE, IDLE, QUIT]), show_status=False)
    assert robot.calls == ["read", "send", "stop", "read", "stop"]


@pytest.mark.parametrize("changed_command", [IDLE, replace(IDLE, stop=True), QUIT])
@pytest.mark.parametrize("already_active", [False, True])
def test_input_changed_during_state_query_never_sends_old_command(changed_command, already_active):
    class MutableKeyboard:
        command = FORWARD

        def snapshot(self):
            command = self.command
            if command == IDLE:
                self.command = QUIT
            return command

    keyboard = MutableKeyboard()

    class InputChangesDuringReadRobot(FakeRobot):
        reads = 0

        def get_kinematics(self):
            self.reads += 1
            # Simulate an input event while the caller is awaiting this SDK
            # query, without timing-dependent threads or hardware.
            if self.reads == (2 if already_active else 1):
                keyboard.command = changed_command
            return super().get_kinematics()

    robot = InputChangesDuringReadRobot()
    run_keyboard_loop(robot, keyboard, show_status=False)
    assert len(robot.actions) == int(already_active)
    assert "hold" not in robot.calls
    assert robot.calls[-1] == "stop"
    assert robot.reads == (2 if already_active else 1)
