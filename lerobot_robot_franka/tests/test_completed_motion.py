"""Regression coverage for a native PTP controller that ends at its target.

The fake deliberately accepts UDP writes after completion without changing the
robot's trajectory, reproducing the real log rather than an ideal live stream.
"""

import math
from types import SimpleNamespace

import pytest

from lerobot_robot_franka.backend import _CONFIG_FIELDS, _MOCK_Q, _ArmSession
from lerobot_robot_franka.config_franka import FrankaRobotConfig


class _CompletedMotionRobot:
    def __init__(self):
        self.state = SimpleNamespace(
            q=list(_MOCK_Q),
            q_d=list(_MOCK_Q),
            dq=[0.0] * 7,
            dq_d=[0.0] * 7,
            tau_J=[0.0] * 7,
            O_T_EE=[0.0] * 16,
            current_errors=False,
            last_motion_errors=False,
            control_command_success_rate=0.0,
            robot_mode="Idle",
            time=SimpleNamespace(to_sec=lambda: 1.0),
        )
        self.handlers = []
        self.stop_count = 0
        self.stop_error = None
        self.joint_impedance = None

    def read_once(self):
        return self.state

    def set_joint_impedance(self, values):
        self.joint_impedance = list(values)

    def set_collision_behavior(self, *_thresholds):
        pass

    def stop(self):
        self.stop_count += 1
        if self.stop_error:
            raise RuntimeError(self.stop_error)
        self.state.robot_mode = "Idle"


class _CompletedMotionHandler:
    def __init__(self, robot, tolerance):
        self.robot = robot
        self.tolerance = tolerance
        self.target = None
        self.sent_targets = []
        self.applied_targets = []
        self.finished = False
        self.released = False
        self.stop_count = 0
        self.feedback_error = None
        self.finish_before_write = False

    def set_joint_position_target(self, command):
        if self.finish_before_write:
            self.complete()
        self.target = list(command.joint_positions)
        self.sent_targets.append(list(self.target))
        if not self.finished:
            self.applied_targets.append(list(self.target))
        # A successful socket write is not proof of robot-side acceptance.
        return SimpleNamespace(was_successful=True, error_message=None)

    def get_target_feedback(self, state):
        reached = (
            self.target is not None
            and math.dist(state.q_d, self.target) < self.tolerance
            and math.hypot(*state.dq_d) < 0.01
        )
        return SimpleNamespace(
            status=SimpleNamespace(name="kTargetReached" if reached else "kExecuting"),
            error_message=self.feedback_error,
        )

    def complete(self):
        assert self.target is not None
        self.robot.state.q_d = list(self.target)
        self.robot.state.q = list(self.target)
        self.robot.state.dq_d = [0.0] * 7
        self.robot.state.robot_mode = "Idle"
        self.finished = True

    def stop_control(self):
        self.stop_count += 1
        self.released = True


def _session():
    robot = _CompletedMotionRobot()

    class HandlerType:
        Configuration = SimpleNamespace
        JointPositionTarget = SimpleNamespace

        @staticmethod
        def configure(robot_argument, configuration):
            assert robot_argument is robot
            assert not robot.handlers or robot.handlers[-1].released
            handler = _CompletedMotionHandler(robot, configuration.goal_tolerance)
            robot.handlers.append(handler)
            robot.state.robot_mode = "Move"
            return SimpleNamespace(handler=handler, error_message=None)

    sdk = SimpleNamespace(
        Robot=lambda *_args: robot,
        RealtimeConfig=SimpleNamespace(kEnforce="enforce", kIgnore="ignore"),
        AsyncPositionControlHandler=HandlerType,
    )
    config = FrankaRobotConfig(use_gripper=False, control_mode="async")
    session = _ArmSession({name: getattr(config, name) for name in _CONFIG_FIELDS}, sdk=sdk)
    session.connect()
    return session, robot


def test_completed_hold_releases_handler_and_new_small_target_gets_fresh_controller():
    session, robot = _session()
    initial = session.hold()
    first = robot.handlers[0]
    first.complete()
    state = session.get_state()
    assert not state["active"]
    assert state["target_status"] == "kTargetReached"
    assert state["last_joint_target"] == initial
    assert first.released and first.stop_count == 1
    assert robot.stop_count == 1
    target = list(initial)
    target[3] += 0.0001  # Below goal tolerance; still a different commanded target.
    assert session.send_target(target) == target
    assert len(robot.handlers) == 2
    assert first.sent_targets == [initial]
    assert robot.handlers[1].applied_targets == [target]
    session.disconnect()


def test_completion_is_also_handled_before_a_new_send_without_intervening_observation():
    session, robot = _session()
    session.hold()
    robot.handlers[0].complete()
    target = list(_MOCK_Q)
    target[3] += 0.002
    session.send_target(target)
    assert len(robot.handlers) == 2
    assert robot.handlers[0].released
    assert robot.handlers[1].applied_targets == [target]
    session.disconnect()


def test_completed_hold_does_not_reconfigure_for_measurement_noise_or_repeated_reads():
    session, robot = _session()
    target = session.hold()
    robot.handlers[0].complete()
    session.get_state()
    robot.state.q[0] += 0.00001
    for _ in range(3):
        assert session.hold() == target
        state = session.get_state()
        assert not state["active"]
        assert state["target_status"] == "kTargetReached"
    assert len(robot.handlers) == 1
    assert robot.handlers[0].sent_targets == [target]
    session.stop()
    assert session.get_state()["last_joint_target"] is None
    assert session.get_state()["target_status"] is None
    session.hold()
    assert len(robot.handlers) == 2
    assert robot.handlers[1].applied_targets == [robot.state.q]
    session.disconnect()


def test_same_completed_target_requires_new_controller_if_desired_state_has_changed():
    session, robot = _session()
    target = session.hold()
    robot.handlers[0].complete()
    session.get_state()
    robot.state.q_d[0] += 0.002
    assert session.get_state()["target_status"] is None
    session.send_target(target)
    assert len(robot.handlers) == 2
    assert robot.handlers[1].applied_targets == [target]
    session.disconnect()


def test_move_with_target_reached_feedback_does_not_end_the_native_motion_early():
    session, robot = _session()
    target = session.hold()
    robot.state.q_d = list(target)
    robot.state.dq_d[3] = 0.005
    state = session.get_state()
    assert state["target_status"] == "kTargetReached"
    assert state["active"]
    assert robot.handlers[0].stop_count == 0
    assert robot.stop_count == 0
    session.disconnect()


def test_idle_before_target_completion_faults_without_replaying_the_command():
    session, robot = _session()
    target = list(_MOCK_Q)
    target[3] += 0.002
    session.send_target(target)
    robot.state.robot_mode = "Idle"
    with pytest.raises(RuntimeError):
        session.get_state()
    assert session.get_state()["fault"]
    with pytest.raises(RuntimeError, match="latched"):
        session.send_target(target)
    assert len(robot.handlers) == 1
    assert robot.handlers[0].sent_targets == [target]
    session.disconnect()


@pytest.mark.parametrize("field,invalid", [("q_d", float("nan")), ("dq_d", float("inf"))])
def test_invalid_desired_state_cannot_count_as_successful_completion(field, invalid):
    session, robot = _session()
    session.hold()
    robot.handlers[0].complete()
    getattr(robot.state, field)[0] = invalid
    with pytest.raises(RuntimeError):
        session.get_state()
    assert session._fault
    assert not session._active
    assert session._completed_target is None
    session.disconnect()


def test_failed_completion_cleanup_latches_fault_and_never_rearms():
    session, robot = _session()
    session.hold()
    robot.handlers[0].complete()
    robot.stop_error = "stop acknowledgement unavailable"
    with pytest.raises(RuntimeError, match="stop acknowledgement unavailable"):
        session.get_state()
    assert not session._active
    assert session._completed_target is None
    with pytest.raises(RuntimeError, match="latched"):
        session.hold()
    assert len(robot.handlers) == 1
    session.disconnect()


def test_native_feedback_error_is_not_suppressed_by_idle_at_target():
    session, robot = _session()
    session.hold()
    robot.handlers[0].complete()
    robot.handlers[0].feedback_error = "native protocol fault"
    with pytest.raises(RuntimeError, match="native protocol fault"):
        session.get_state()
    assert session._completed_target is None
    assert session._fault
    session.disconnect()


@pytest.mark.parametrize("delta", [0.002, 0.0001])
def test_move_to_idle_race_retires_handler_without_replaying_silently_ignored_target(delta):
    session, robot = _session()
    session.hold()
    first = robot.handlers[0]
    first.finish_before_write = True
    target = list(_MOCK_Q)
    target[3] += delta
    session.send_target(target)
    assert first.sent_targets == [_MOCK_Q, target]
    assert first.applied_targets == [_MOCK_Q]
    for _ in range(3):
        state = session.get_state()
        assert not state["active"]
        assert state["fault"] is None
        assert state["target_status"] == "kIdle"
        assert state["last_joint_target"] == target
        assert state["q_d"] == _MOCK_Q
    assert first.released and first.stop_count == 1
    assert robot.stop_count == 1
    assert len(robot.handlers) == 1
    assert first.sent_targets == [_MOCK_Q, target]
    # An explicit new action, even the same absolute target, may start a fresh
    # session. Observations above never retried it or advanced the trajectory.
    session.send_target(target)
    assert len(robot.handlers) == 2
    assert robot.handlers[1].applied_targets == [target]
    session.disconnect()


def test_stop_discards_unexecuted_target_after_move_to_idle_race():
    session, robot = _session()
    session.hold()
    first = robot.handlers[0]
    first.finish_before_write = True
    target = list(_MOCK_Q)
    target[3] += 0.002
    session.send_target(target)
    session.get_state()
    session.stop()
    state = session.get_state()
    assert state["last_joint_target"] is None
    assert state["target_status"] is None
    assert session._previous_target is None
    assert session._completed_target is None
    # A later hold uses the present robot position, not the discarded goal.
    session.hold()
    assert robot.handlers[1].applied_targets == [_MOCK_Q]
    session.disconnect()


def test_explicit_return_to_prior_completed_target_does_not_rearm_after_race():
    session, robot = _session()
    session.hold()
    first = robot.handlers[0]
    first.finish_before_write = True
    target = list(_MOCK_Q)
    target[3] += 0.002
    session.send_target(target)
    session.get_state()
    session.send_target(list(_MOCK_Q))
    state = session.get_state()
    assert state["last_joint_target"] == _MOCK_Q
    assert state["target_status"] == "kTargetReached"
    assert len(robot.handlers) == 1
    session.disconnect()


@pytest.mark.parametrize("field", ["q_d", "dq_d"])
def test_idle_near_previous_goal_is_insufficient_evidence_for_completion_race(field):
    session, robot = _session()
    session.hold()
    robot.handlers[0].finish_before_write = True
    target = list(_MOCK_Q)
    target[3] += 0.002
    session.send_target(target)
    getattr(robot.state, field)[0] += 0.0001
    with pytest.raises(RuntimeError, match="Idle before reaching"):
        session.get_state()
    assert session._fault
    assert len(robot.handlers) == 1
    assert session._previous_target is None
    session.disconnect()


def test_completed_latest_target_takes_precedence_when_close_to_previous_target():
    session, robot = _session()
    session.hold()
    target = list(_MOCK_Q)
    target[3] += 0.0001
    session.send_target(target)
    robot.handlers[0].complete()
    state = session.get_state()
    assert not state["active"]
    assert state["target_status"] == "kTargetReached"
    assert session._completed_target == target
    session.disconnect()


def test_new_controller_never_uses_previous_controller_goal_as_race_evidence():
    session, robot = _session()
    session.hold()
    robot.handlers[0].complete()
    session.get_state()
    target = list(_MOCK_Q)
    target[3] += 0.002
    session.send_target(target)
    robot.state.robot_mode = "Idle"
    # The new session never accepted the old controller's completed endpoint.
    with pytest.raises(RuntimeError, match="Idle before reaching"):
        session.get_state()
    assert session._fault
    assert len(robot.handlers) == 2
    session.disconnect()


def test_repeated_new_target_during_prior_completion_race_retires_cleanly():
    session, robot = _session()
    session.hold()
    first = robot.handlers[0]
    target = list(_MOCK_Q)
    target[3] += 0.002
    # Prior target (_MOCK_Q) completes right before the new target is written,
    # and then the same new target is written again before completion is observed.
    session.send_target(target)
    first.target = list(_MOCK_Q)
    first.finish_before_write = True
    # Sending the same target again (e.g. stationary teleop) must not erase the
    # earlier session target that just finished on the robot side.
    session.send_target(target)
    state = session.get_state()
    assert not state["active"]
    assert state["fault"] is None
    assert state["target_status"] == "kIdle"
    assert state["last_joint_target"] == target
    session.send_target(target)
    assert len(robot.handlers) == 2
    assert robot.handlers[1].applied_targets == [target]
    session.disconnect()


def test_second_async_session_reconnects_robot_transport():
    robots = []

    class HandlerType:
        Configuration = SimpleNamespace
        JointPositionTarget = SimpleNamespace

        @staticmethod
        def configure(robot_argument, configuration):
            handler = _CompletedMotionHandler(robot_argument, configuration.goal_tolerance)
            robot_argument.handlers.append(handler)
            robot_argument.state.robot_mode = "Move"
            return SimpleNamespace(handler=handler, error_message=None)

    def make_robot(*_args):
        robot = _CompletedMotionRobot()
        robots.append(robot)
        return robot

    sdk = SimpleNamespace(
        Robot=make_robot,
        RealtimeConfig=SimpleNamespace(kEnforce="enforce", kIgnore="ignore"),
        AsyncPositionControlHandler=HandlerType,
    )
    config = FrankaRobotConfig(use_gripper=False, control_mode="async")
    session = _ArmSession({name: getattr(config, name) for name in _CONFIG_FIELDS}, sdk=sdk)
    session.connect()
    assert len(robots) == 1
    session.hold()
    robots[0].handlers[0].complete()
    session.get_state()
    assert len(robots) == 1
    target = list(_MOCK_Q)
    target[0] += 0.005
    session.send_target(target)
    assert len(robots) == 2
    assert robots[1].handlers[0].applied_targets == [target]
    session.disconnect()


def test_earlier_session_target_completion_after_multiple_writes_retires_cleanly():
    session, robot = _session()
    session.hold()
    first = robot.handlers[0]
    t2 = list(_MOCK_Q)
    t2[3] += 0.002
    t3 = list(_MOCK_Q)
    t3[3] += 0.004
    session.send_target(t2)
    first.target = list(_MOCK_Q)
    first.finish_before_write = True
    session.send_target(t3)
    state = session.get_state()
    assert not state["active"]
    assert state["fault"] is None
    assert state["target_status"] == "kIdle"
    assert state["last_joint_target"] == t3
    session.send_target(t3)
    assert len(robot.handlers) == 2
    assert robot.handlers[1].applied_targets == [t3]
    session.disconnect()
