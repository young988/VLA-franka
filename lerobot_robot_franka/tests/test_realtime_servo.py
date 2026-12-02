"""Offline tests for the 1 kHz real-time joint-position servo backend."""

import threading
import time
from types import SimpleNamespace

import pytest

from lerobot_robot_franka.backend import (
    _CONFIG_FIELDS,
    _MOCK_Q,
    _ArmSession,
    _fr3_velocity_bounds,
    _step_realtime_servo,
)
from lerobot_robot_franka.config_franka import FR3_MAX_JOINT_VELOCITIES, FrankaRobotConfig


class _FakeJointPositions:
    def __init__(self, q):
        self.q = list(q)
        self.motion_finished = False


class _FakeActiveControl:
    def __init__(self, robot):
        self.robot = robot
        self.writes = []
        self.finished = False
        self.error = None
        self.period = 0.001
        self.tick_event = threading.Event()

    def readOnce(self):
        if self.error is not None:
            raise RuntimeError(self.error)
        time.sleep(0.0005)
        st = SimpleNamespace(
            q=list(self.robot.state.q),
            q_d=list(self.robot.state.q_d),
            dq=list(self.robot.state.dq),
            dq_d=list(self.robot.state.dq_d),
            ddq_d=list(self.robot.state.ddq_d),
            tau_J=[0.0] * 7,
            O_T_EE=[0.0] * 16,
            F_T_EE=[1.0 if i % 5 == 0 else 0.0 for i in range(16)],
            current_errors=self.robot.state.current_errors,
            last_motion_errors=False,
            control_command_success_rate=1.0,
            robot_mode=self.robot.state.robot_mode,
            time=SimpleNamespace(to_sec=lambda: 1.0),
        )
        return st, SimpleNamespace(to_sec=lambda: self.period)

    def writeOnce(self, cmd):
        if self.error is not None:
            raise RuntimeError(self.error)
        prev = list(self.robot.state.q_d)
        prev_dq = self.robot.state.dq_d
        self.robot.state.dq_d = [(a - b) / 0.001 for a, b in zip(cmd.q, prev, strict=True)]
        self.robot.state.ddq_d = [
            (a - b) / 0.001 for a, b in zip(self.robot.state.dq_d, prev_dq, strict=True)
        ]
        self.robot.state.dq = list(self.robot.state.dq_d)
        self.robot.state.q_d = list(cmd.q)
        self.robot.state.q = list(cmd.q)
        self.writes.append((list(cmd.q), bool(cmd.motion_finished)))
        if cmd.motion_finished:
            self.finished = True
            self.robot.state.robot_mode = "Idle"
        self.tick_event.set()


class _FakeRealtimeRobot:
    def __init__(self):
        self.state = SimpleNamespace(
            q=list(_MOCK_Q),
            q_d=list(_MOCK_Q),
            dq=[0.0] * 7,
            dq_d=[0.0] * 7,
            ddq_d=[0.0] * 7,
            tau_J=[0.0] * 7,
            O_T_EE=[0.0] * 16,
            F_T_EE=[1.0 if i % 5 == 0 else 0.0 for i in range(16)],
            current_errors=False,
            last_motion_errors=False,
            control_command_success_rate=0.0,
            robot_mode="Idle",
            time=SimpleNamespace(to_sec=lambda: 1.0),
        )
        self.controls = []
        self.read_once_calls = 0
        self.stop_calls = 0
        self.joint_impedance = None
        self.collision_behavior = None

    def read_once(self):
        self.read_once_calls += 1
        return self.state

    def set_joint_impedance(self, values):
        self.joint_impedance = list(values)

    def set_collision_behavior(self, *thresholds):
        self.collision_behavior = thresholds

    def start_joint_position_control(self, mode):
        assert mode == "JointImpedance"
        self.state.robot_mode = "Move"
        ctrl = _FakeActiveControl(self)
        self.controls.append(ctrl)
        return ctrl

    def stop(self):
        self.stop_calls += 1
        self.state.robot_mode = "Idle"


def _rt_session(*, inline_realtime: bool = False, **overrides):
    robot = _FakeRealtimeRobot()
    robots = []

    def make_robot(*_args):
        robots.append(robot)
        return robot

    sdk = SimpleNamespace(
        Robot=make_robot,
        RealtimeConfig=SimpleNamespace(kEnforce="enforce", kIgnore="ignore"),
        ControllerMode=SimpleNamespace(JointImpedance="JointImpedance"),
        JointPositions=_FakeJointPositions,
    )
    config = FrankaRobotConfig(use_gripper=False, **overrides)
    assert config.control_mode == "realtime"
    session = _ArmSession(
        {name: getattr(config, name) for name in _CONFIG_FIELDS},
        sdk=sdk,
        inline_realtime=inline_realtime,
    )
    session.connect()
    return session, robot, robots


def test_step_realtime_servo_respects_velocity_accel_jerk_and_converges():
    q = list(_MOCK_Q)
    dq = [0.0] * 7
    ddq = [0.0] * 7
    target = list(_MOCK_Q)
    target[0] += 0.2
    v_max = [0.5] * 7
    peak_v = 0.0
    peak_a = 0.0
    peak_j = 0.0
    for _ in range(2000):
        prev_a = list(ddq)
        q, dq, ddq = _step_realtime_servo(q, dq, ddq, target, v_max)
        peak_v = max(peak_v, abs(dq[0]))
        peak_a = max(peak_a, abs(ddq[0]))
        peak_j = max(peak_j, abs(ddq[0] - prev_a[0]) / 0.001)
    assert peak_v <= 0.5 + 1e-6
    assert peak_a == pytest.approx(1.0)
    assert peak_j <= 200.0 + 1e-3
    assert q[0] == pytest.approx(target[0], abs=1e-4)
    assert abs(dq[0]) < 1e-4


def test_fr3_velocity_bounds_shrink_near_joint_limits():
    lower, upper = _fr3_velocity_bounds([2.74, 0.0, 0.0, -1.5, 0.0, 2.0, 0.0], list(FR3_MAX_JOINT_VELOCITIES))
    assert upper[0] < 0.2
    assert lower[0] < -2.0


def test_realtime_servo_resumes_from_fci_state_after_missed_cycles():
    session, robot, _ = _rt_session(inline_realtime=True, command_timeout=2.0)
    try:
        target = list(_MOCK_Q)
        target[0] += 0.2
        session.send_target(target)
        for _ in range(120):
            assert session.step_realtime()

        control = robot.controls[0]
        control.period = 0.003
        # Extrapolate the two missed setpoints at constant acceleration, as FCI does.
        for _ in range(2):
            robot.state.dq_d[0] += robot.state.ddq_d[0] * 0.001
            robot.state.q_d[0] += robot.state.dq_d[0] * 0.001
        previous_acceleration = robot.state.ddq_d[0]
        previous_position = robot.state.q_d[0]

        assert session.step_realtime()

        assert 0 < robot.state.q_d[0] - previous_position <= 0.4 * 0.001
        assert abs(robot.state.ddq_d[0]) <= 1.0 + 1e-6
        assert abs(robot.state.ddq_d[0] - previous_acceleration) <= 0.2 + 1e-6
    finally:
        session.disconnect()


def test_realtime_session_streams_continuously_and_stops_cleanly_without_reconnecting():
    session, robot, robots = _rt_session(command_timeout=2.0)
    try:
        t1 = list(_MOCK_Q)
        t1[0] += 0.01
        session.send_target(t1)
        assert robot.joint_impedance == [600.0, 600.0, 600.0, 600.0, 250.0, 150.0, 50.0]
        assert robot.collision_behavior == ([100.0] * 7, [100.0] * 7, [100.0] * 6, [100.0] * 6)
        reads_after_start = robot.read_once_calls
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            st = session.get_state()
            assert st["active"]
            assert st["robot_mode"] == "Move"
            if st["target_status"] == "kTargetReached":
                break
            session.send_target(t1)
            time.sleep(0.01)
        assert session.get_state()["target_status"] == "kTargetReached"
        # Active 1 kHz state reads never contend on Robot.read_once().
        assert robot.read_once_calls == reads_after_start
        # Moving to a second target reuses the exact same 1 kHz session (no Idle/reconnect).
        t2 = list(_MOCK_Q)
        t2[0] -= 0.005
        session.send_target(t2)
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            st = session.get_state()
            if st["target_status"] == "kTargetReached":
                break
            session.send_target(t2)
            time.sleep(0.01)
        assert session.get_state()["target_status"] == "kTargetReached"
        assert len(robot.controls) == 1
        assert len(robots) == 1

        # Clean stop sends motion_finished=True and allows starting a second session on same Robot.
        session.stop()
        assert robot.controls[0].finished
        assert robot.stop_calls == 0
        assert not session.get_state()["active"]
        session.send_target(_MOCK_Q)
        assert len(robot.controls) == 2
        assert len(robots) == 1
    finally:
        session.disconnect()


def test_realtime_watchdog_and_servo_error_latch_fault():
    session, robot, _ = _rt_session(command_timeout=0.05)
    try:
        session.send_target(_MOCK_Q)
        time.sleep(0.12)
        session.check_watchdog()
        state = session.get_state()
        assert not state["active"]
        assert "watchdog" in state["fault"]
    finally:
        session.disconnect()

    session2, robot2, _ = _rt_session(command_timeout=2.0)
    try:
        session2.send_target(_MOCK_Q)
        robot2.controls[0].error = "simulated reflex"
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline:
            try:
                session2.get_state()
            except RuntimeError as exc:
                assert "simulated reflex" in str(exc)
                break
            time.sleep(0.01)
        else:
            pytest.fail("Expected servo error to propagate")
        assert "simulated reflex" in session2.get_state()["fault"]
    finally:
        session2.disconnect()


def test_inline_realtime_session_steps_and_stops_cleanly():
    session, robot, robots = _rt_session(
        inline_realtime=True, command_timeout=2.0, maximum_joint_acceleration=0.5
    )
    try:
        assert not session.realtime_active
        t1 = list(_MOCK_Q)
        t1[0] += 0.005
        session.send_target(t1)
        assert session.realtime_active
        assert session._rt_thread is None
        reads_after_start = robot.read_once_calls
        peak_acceleration = abs(session._rt_ddq_cmd[0])
        for _ in range(400):
            assert session.step_realtime()
            peak_acceleration = max(peak_acceleration, abs(session._rt_ddq_cmd[0]))
            st = session.get_state()
            assert st["active"]
            assert st["robot_mode"] == "Move"
            if st["target_status"] == "kTargetReached":
                break
        assert session.get_state()["target_status"] == "kTargetReached"
        assert peak_acceleration == pytest.approx(0.5)
        assert robot.read_once_calls == reads_after_start
        assert len(robot.controls) == 1
        assert len(robots) == 1

        session.stop()
        assert not session.realtime_active
        assert robot.controls[0].finished
        assert robot.stop_calls == 0
        assert not session.get_state()["active"]
    finally:
        session.disconnect()
