"""Offline tests of the SDK contract and the independent process watchdog."""

import time
from types import SimpleNamespace

import pytest

from lerobot_robot_franka.backend import _CONFIG_FIELDS, _MOCK_Q, ArmBackend, _ArmSession
from lerobot_robot_franka.config_franka import FrankaRobotConfig


def _values(**overrides):
    overrides.setdefault("control_mode", "async")
    config = FrankaRobotConfig(use_gripper=False, **overrides)
    return {name: getattr(config, name) for name in _CONFIG_FIELDS}


class _FakeRobot:
    def __init__(self):
        self.calls = []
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

    def read_once(self):
        self.calls.append("read")
        return self.state

    def stop(self):
        self.calls.append("stop")
        self.state.robot_mode = "Idle"

    def automatic_error_recovery(self):
        self.calls.append("recover")
        self.state.current_errors = False
        self.state.robot_mode = "Idle"

    def set_joint_impedance(self, values):
        self.calls.append(("impedance", values))

    def set_collision_behavior(self, *values):
        self.calls.append(("collision", values))


def _fake_sdk():
    robot = _FakeRobot()
    handler = SimpleNamespace(
        targets=[],
        feedback_states=[],
        stopped=0,
        error=None,
        rejected=False,
        status=SimpleNamespace(name="kExecuting"),
    )

    def feedback(state):
        handler.feedback_states.append(state)
        return SimpleNamespace(error_message=handler.error, status=handler.status)

    def send(command):
        handler.targets.append(command.joint_positions)
        return SimpleNamespace(was_successful=not handler.rejected, error_message=handler.error)

    def stop():
        handler.stopped += 1

    handler.get_target_feedback = feedback
    handler.set_joint_position_target = send
    handler.stop_control = stop

    class HandlerType:
        Configuration = SimpleNamespace
        JointPositionTarget = SimpleNamespace
        configurations = []

        @classmethod
        def configure(cls, robot_argument, configuration):
            assert robot_argument is robot
            cls.configurations.append(configuration)
            # Match the actual variable-rate Move::Request precondition. A
            # writable optional Python property does not imply valid startup.
            if configuration.maximum_joint_velocities is None:
                return SimpleNamespace(
                    handler=None,
                    error_message="libfranka: Maximum velocities must be provided for variable rate.",
                )
            robot_argument.state.robot_mode = "Move"
            return SimpleNamespace(handler=handler, error_message=None)

    sdk = SimpleNamespace(
        Robot=lambda *args: robot,
        RealtimeConfig=SimpleNamespace(kEnforce="enforce", kIgnore="ignore"),
        AsyncPositionControlHandler=HandlerType,
    )
    return sdk, robot, handler, HandlerType


def test_connect_and_read_only_never_configure_or_mutate():
    sdk, robot, _, handler_type = _fake_sdk()
    session = _ArmSession(_values(read_only=True, joint_impedance=[100.0] * 7), sdk=sdk)
    session.connect()
    assert session.get_state()["q"] == _MOCK_Q
    with pytest.raises(PermissionError, match="read_only"):
        session.send_target(_MOCK_Q)
    with pytest.raises(PermissionError, match="read_only"):
        session.recover()
    session.stop()
    session.disconnect()
    assert handler_type.configurations == []
    assert set(robot.calls) == {"read"}


def test_state_diagnostics_distinguish_measured_desired_and_last_accepted_target():
    sdk, robot, handler, handler_type = _fake_sdk()
    session = _ArmSession(_values(), sdk=sdk)
    session.connect()
    idle = session.get_state()
    assert idle["target_status"] is None
    assert idle["last_joint_target"] is None
    assert handler.feedback_states == []
    assert handler_type.configurations == []
    target = [q + 0.002 for q in _MOCK_Q]
    session.send_target(target)
    robot.state.q_d = [q + 0.001 for q in _MOCK_Q]
    robot.state.dq_d = [0.01] * 7
    robot.state.last_motion_errors = "previous_motion_error"
    robot.state.control_command_success_rate = 0.75
    reads_before = robot.calls.count("read")
    feedback_before = len(handler.feedback_states)
    active = session.get_state()
    assert robot.calls.count("read") == reads_before + 1
    assert len(handler.feedback_states) == feedback_before + 1
    assert handler.feedback_states[-1] is robot.state
    assert active["q"] == _MOCK_Q
    assert active["q_d"] == robot.state.q_d
    assert active["dq_d"] == robot.state.dq_d
    assert active["last_joint_target"] == target
    assert active["target_status"] == "kExecuting"
    assert active["last_motion_errors"] == "previous_motion_error"
    assert active["control_command_success_rate"] == 0.75
    assert active["current_errors"] == ""
    assert active["fault"] is None
    assert "q_c" not in active  # RobotState has no q_c in the installed binding.
    active["last_joint_target"][0] = 9.0
    active["q_d"][0] = 9.0
    assert session._last_target == target
    assert robot.state.q_d[0] != 9.0
    handler.status = SimpleNamespace(name="kTargetReached")
    assert session.get_state()["target_status"] == "kTargetReached"
    session.stop()
    stopped = session.get_state()
    assert stopped["target_status"] is None
    assert stopped["last_joint_target"] is None
    session.disconnect()


def test_mock_state_diagnostics_report_instantaneous_targets_without_renewing_watchdog():
    now = [0.0]
    session = _ArmSession(_values(mock=True), clock=lambda: now[0])
    session.connect()
    idle = session.get_state()
    assert idle["q_d"] == idle["q"]
    assert idle["dq_d"] == [0.0] * 7
    assert idle["last_joint_target"] is None
    assert idle["target_status"] is None
    target = [q + 0.001 for q in _MOCK_Q]
    session.send_target(target)
    now[0] = 0.4
    active = session.get_state()
    assert active["q_d"] == active["q"] == active["last_joint_target"] == target
    assert active["target_status"] == "kTargetReached"
    assert session._last_command_at == 0.0
    now[0] = 0.6
    session.check_watchdog()
    expired = session.get_state()
    assert "watchdog" in expired["fault"]
    assert expired["last_joint_target"] is None
    assert expired["target_status"] is None
    session.disconnect()


def test_native_async_is_lazy_and_clips_against_fresh_measured_joints():
    sdk, robot, handler, handler_type = _fake_sdk()
    session = _ArmSession(_values(max_relative_target=0.05), sdk=sdk)
    session.connect()
    assert not handler_type.configurations
    target = list(_MOCK_Q)
    target[0] += 0.5
    first = session.send_target(target)
    assert first[0] == pytest.approx(_MOCK_Q[0] + 0.05)
    # No movement in the fake robot: repeating the target must not accumulate.
    assert session.send_target(target) == first
    robot.state.q[0] += 0.02
    second = session.send_target(target)
    assert second[0] == pytest.approx(_MOCK_Q[0] + 0.07)
    assert len(handler_type.configurations) == 1
    session.get_state()
    assert handler.feedback_states[-1] is robot.state
    assert handler.targets[-1] == second
    session.disconnect()


def test_default_targets_are_not_clipped_and_velocity_is_fr3_nominal():
    sdk, _, handler, handler_type = _fake_sdk()
    session = _ArmSession(_values(), sdk=sdk)
    session.connect()
    assert not handler_type.configurations
    target = list(_MOCK_Q)
    target[0] = 2.8  # Outside the previous software range and > 0.05 rad from q.
    assert session.send_target(target) == target
    assert handler.targets[-1] == target
    assert handler_type.configurations[0].maximum_joint_velocities == [
        2.62,
        2.62,
        2.62,
        2.62,
        5.26,
        4.18,
        5.26,
    ]
    session.disconnect()


def test_default_hold_satisfies_variable_rate_startup_velocity_requirement():
    sdk, _, handler, handler_type = _fake_sdk()
    session = _ArmSession(_values(), sdk=sdk)
    session.connect()
    assert session.hold() == _MOCK_Q
    assert handler.targets == [_MOCK_Q]
    assert handler_type.configurations[0].maximum_joint_velocities == [
        2.62,
        2.62,
        2.62,
        2.62,
        5.26,
        4.18,
        5.26,
    ]
    assert session.get_state()["active"]
    session.stop()
    session.disconnect()


def test_explicit_velocity_setting_reaches_native_controller_unchanged():
    sdk, _, _, handler_type = _fake_sdk()
    velocity = [0.3] * 7
    session = _ArmSession(_values(maximum_joint_velocities=velocity), sdk=sdk)
    session.connect()
    session.send_target(_MOCK_Q)
    assert handler_type.configurations[0].maximum_joint_velocities == velocity
    session.disconnect()


def test_native_rejection_still_stops_and_latches_fault():
    sdk, robot, handler, _ = _fake_sdk()
    session = _ArmSession(_values(), sdk=sdk)
    session.connect()
    handler.rejected = True
    handler.error = "joint position limits violation"
    with pytest.raises(RuntimeError, match="limits violation"):
        session.send_target([9.0] * 7)
    assert "stop" in robot.calls
    assert not session.get_state()["active"]
    assert "limits violation" in session.get_state()["fault"]
    session.disconnect()


def test_existing_reflex_prevents_even_the_first_motion_configuration():
    sdk, robot, handler, handler_type = _fake_sdk()
    robot.state.current_errors = "joint_reflex"
    session = _ArmSession(_values(), sdk=sdk)
    session.connect()  # Read-only transport setup remains useful for diagnostics.
    with pytest.raises(RuntimeError, match="joint_reflex"):
        session.send_target(_MOCK_Q)
    assert handler_type.configurations == []
    assert handler.targets == []
    assert "recover" not in robot.calls
    session.disconnect()


@pytest.mark.parametrize("target", [[0.0] * 6, [float("nan")] * 7, [float("inf")] * 7])
def test_invalid_targets_do_not_start_a_motion(target):
    sdk, _, handler, handler_type = _fake_sdk()
    session = _ArmSession(_values(), sdk=sdk)
    session.connect()
    with pytest.raises(ValueError):
        session.send_target(target)
    assert handler.targets == []
    assert handler_type.configurations == []
    session.disconnect()


@pytest.mark.parametrize("condition", ["errors", "mode", "feedback"])
def test_faults_stop_and_latch_until_explicit_recovery(condition):
    sdk, robot, handler, _ = _fake_sdk()
    session = _ArmSession(_values(), sdk=sdk)
    session.connect()
    session.send_target(_MOCK_Q)
    if condition == "errors":
        robot.state.current_errors = "joint_reflex"
    elif condition == "mode":
        robot.state.robot_mode = "Reflex"
    else:
        handler.error = "native motion aborted"
    with pytest.raises(RuntimeError):
        session.get_state()
    assert "stop" in robot.calls
    with pytest.raises(RuntimeError, match="latched"):
        session.send_target(_MOCK_Q)
    handler.error = None
    session.recover()
    assert session.get_state()["fault"] is None
    session.send_target(_MOCK_Q)
    session.disconnect()


def test_watchdog_ignores_observations_and_normal_stop_can_restart():
    now = [0.0]
    session = _ArmSession(_values(mock=True, command_timeout=0.5), clock=lambda: now[0])
    session.connect()
    now[0] = 10.0
    session.check_watchdog()  # Camera warmup without actions does not arm watchdog.
    assert session.get_state()["fault"] is None
    session.send_target(_MOCK_Q)
    now[0] = 10.4
    session.get_state()
    now[0] = 10.6
    session.check_watchdog()
    assert "watchdog" in session.get_state()["fault"]
    assert not session.get_state()["active"]
    session.recover()
    session.hold()
    session.stop()
    session.send_target(_MOCK_Q)
    assert session.get_state()["active"]
    session.disconnect()


def test_stop_control_always_has_explicit_robot_stop_fallback():
    sdk, robot, handler, _ = _fake_sdk()
    session = _ArmSession(_values(), sdk=sdk)
    session.connect()
    session.send_target(_MOCK_Q)
    session.stop()
    assert handler.stopped == 1
    assert robot.calls.count("stop") == 1
    session.disconnect()
    assert robot.calls.count("stop") == 1


def test_stop_failure_is_not_reported_as_confirmed():
    sdk, robot, _, _ = _fake_sdk()
    session = _ArmSession(_values(), sdk=sdk)
    session.connect()
    session.send_target(_MOCK_Q)

    def failed_stop():
        raise RuntimeError("network unavailable")

    robot.stop = failed_stop
    with pytest.raises(RuntimeError, match="could not be confirmed"):
        session.stop()
    assert "network unavailable" in session.get_state()["fault"]
    session.disconnect()


def test_spawn_worker_watchdog_runs_while_parent_is_blocked():
    backend = ArmBackend(FrankaRobotConfig(mock=True, use_gripper=False, command_timeout=0.15))
    try:
        backend.connect()
        assert backend.is_connected
        assert backend._process.pid != __import__("os").getpid()
        time.sleep(0.2)
        assert backend.get_state()["fault"] is None
        backend.send_target(_MOCK_Q)
        # No RPC, no camera callback, and no parent thread drives this stop.
        time.sleep(0.3)
        state = backend.get_state()
        assert "watchdog" in state["fault"]
        assert not state["active"]
        with pytest.raises(RuntimeError, match="latched"):
            backend.hold()
        backend.recover()
        backend.send_target(_MOCK_Q)
        backend.stop()
        assert backend.get_state()["fault"] is None
    finally:
        backend.disconnect()
        backend.disconnect()
    assert not backend.is_connected


def test_read_only_rpc_error_preserves_connection():
    backend = ArmBackend(FrankaRobotConfig(mock=True, use_gripper=False, read_only=True))
    try:
        backend.connect()
        with pytest.raises(PermissionError):
            backend.send_target(_MOCK_Q)
        assert backend.is_connected
        assert backend.get_state()["q"] == _MOCK_Q
    finally:
        backend.disconnect()


def test_rpc_timeout_discards_connection_and_cleans_up_worker():
    class SilentConnection:
        closed = False

        def send(self, _request):
            pass

        def poll(self, _timeout):
            return False

        def close(self):
            self.closed = True

    class FakeProcess:
        pid = 123
        alive = True
        terminated = False

        def is_alive(self):
            return self.alive

        def join(self, timeout):
            pass

        def terminate(self):
            self.terminated = True
            self.alive = False

        def close(self):
            pass

    backend = ArmBackend(FrankaRobotConfig(mock=True, use_gripper=False))
    connection, process = SilentConnection(), FakeProcess()
    backend._connection = connection
    backend._process = process
    backend._connected = True
    with pytest.raises(TimeoutError, match="physical stop is unconfirmed"):
        backend.get_state()
    assert connection.closed and process.terminated
    assert not backend.is_connected
    assert backend._connection is None and backend._process is None


def test_inactive_observation_rejects_nonfinite_measured_positions():
    sdk, robot, _, _ = _fake_sdk()
    session = _ArmSession(_values(read_only=True), sdk=sdk)
    session.connect()
    robot.state.q[0] = float("nan")
    with pytest.raises(RuntimeError, match="invalid measured"):
        session.get_state()
    assert set(robot.calls) == {"read"}


def test_hold_after_stop_captures_new_measured_pose():
    sdk, robot, handler, _ = _fake_sdk()
    session = _ArmSession(_values(), sdk=sdk)
    session.connect()
    session.send_target(_MOCK_Q)
    session.stop()
    robot.state.q[0] += 0.01
    session.hold()
    assert handler.targets[-1] == robot.state.q
    session.disconnect()
