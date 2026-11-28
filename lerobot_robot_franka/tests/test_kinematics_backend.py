"""Offline kinematics RPC checks; no test connects to physical hardware."""

import json
from types import SimpleNamespace

import numpy as np
import pytest
from lerobot.utils.errors import DeviceNotConnectedError
from test_backend import _fake_sdk, _values

from lerobot_robot_franka.backend import _MOCK_Q, ArmBackend, _ArmSession
from lerobot_robot_franka.config_franka import FrankaRobotConfig
from lerobot_robot_franka.franka import FrankaRobot


def _kinematics_sdk():
    sdk, robot, handler, handler_type = _fake_sdk()
    robot.state.O_T_EE = np.eye(4).flatten(order="F").tolist()
    robot.state.F_T_EE = np.eye(4).flatten(order="F").tolist()
    model = SimpleNamespace(states=[], jacobian=np.arange(42, dtype=float).tolist(), error=None)

    def zero_jacobian(state):
        model.states.append(state)
        if model.error is not None:
            raise model.error
        return model.jacobian

    model.zero_jacobian = zero_jacobian

    def load_model():
        robot.calls.append("load_model")
        return model

    robot.load_model = load_model
    return sdk, robot, handler, handler_type, model


def test_kinematics_uses_one_state_and_caches_model_without_configuring():
    sdk, robot, _, handler_type, model = _kinematics_sdk()
    session = _ArmSession(_values(read_only=True, joint_impedance=[100.0] * 7), sdk=sdk)
    session.connect()
    assert "load_model" not in robot.calls
    before = robot.calls.count("read")
    first = session.get_kinematics()
    assert robot.calls.count("read") == before + 1
    assert model.states == [robot.state]
    assert first["q"] == robot.state.q
    assert first["O_T_EE"] == robot.state.O_T_EE
    assert first["F_T_EE"] == robot.state.F_T_EE
    assert first["jacobian"] == model.jacobian
    assert first["timestamp"] == 1.0
    # A new measurement and its changed EE configuration reach the cached model.
    next_state = SimpleNamespace(**vars(robot.state))
    next_state.q = [q + 0.001 for q in _MOCK_Q]
    next_state.F_T_EE = np.eye(4).flatten(order="F").tolist()
    next_state.F_T_EE[14] = 0.123
    robot.state = next_state
    second = session.get_kinematics()
    assert robot.calls.count("read") == before + 2
    assert model.states[-1] is next_state
    assert second["q"] == next_state.q
    assert second["F_T_EE"][14] == 0.123
    assert robot.calls.count("load_model") == 1
    assert not first["active"] and not second["active"]
    assert handler_type.configurations == []
    assert json.loads(json.dumps(first)) == first
    session.disconnect()
    assert session._model is None
    assert set(robot.calls) == {"read", "load_model"}


def test_kinematics_failure_stops_active_motion_and_latches_fault():
    sdk, robot, handler, _, model = _kinematics_sdk()
    session = _ArmSession(_values(), sdk=sdk)
    session.connect()
    session.send_target(_MOCK_Q)
    model.error = RuntimeError("model unavailable")
    with pytest.raises(RuntimeError, match="model unavailable"):
        session.get_kinematics()
    assert handler.stopped == 1
    assert "stop" in robot.calls
    assert not session._active
    assert session._fault == "model unavailable"
    session.disconnect()


def test_kinematics_feedback_and_joint_diagnostics_share_one_measurement():
    sdk, robot, handler, _, model = _kinematics_sdk()
    session = _ArmSession(_values(), sdk=sdk)
    session.connect()
    target = [q + 0.002 for q in _MOCK_Q]
    session.send_target(target)
    robot.state.q_d = [q + 0.001 for q in _MOCK_Q]
    robot.state.dq_d = [0.02] * 7
    before_reads = robot.calls.count("read")
    before_feedback = len(handler.feedback_states)
    state = session.get_kinematics()
    assert robot.calls.count("read") == before_reads + 1
    assert len(handler.feedback_states) == before_feedback + 1
    assert handler.feedback_states[-1] is model.states[-1] is robot.state
    assert state["q_d"] == robot.state.q_d
    assert state["dq_d"] == robot.state.dq_d
    assert state["last_joint_target"] == target
    assert state["target_status"] == "kExecuting"
    session.disconnect()


def test_kinematics_queries_do_not_renew_command_watchdog():
    sdk, _, handler, _, _ = _kinematics_sdk()
    now = [0.0]
    session = _ArmSession(_values(command_timeout=0.5), sdk=sdk, clock=lambda: now[0])
    session.connect()
    session.send_target(_MOCK_Q)
    now[0] = 0.4
    assert session.get_kinematics()["active"]
    now[0] = 0.6
    session.check_watchdog()
    assert handler.stopped == 1
    assert "watchdog" in session.get_kinematics()["fault"]
    session.disconnect()


def test_loading_model_failure_latches_without_starting_controller():
    sdk, robot, _, handler_type, _ = _kinematics_sdk()

    def unavailable():
        raise RuntimeError("model download failed")

    robot.load_model = unavailable
    session = _ArmSession(_values(read_only=True), sdk=sdk)
    session.connect()
    with pytest.raises(RuntimeError, match="model download failed"):
        session.get_kinematics()
    assert session._fault == "model download failed"
    assert handler_type.configurations == []
    assert "stop" not in robot.calls
    session.disconnect()


@pytest.mark.parametrize(
    ("field", "bad_value"),
    [
        ("jacobian", [0.0] * 41),
        ("jacobian", [float("nan")] * 42),
        ("O_T_EE", [float("inf")] * 16),
        ("F_T_EE", [0.0] * 15),
    ],
)
def test_invalid_kinematics_is_rejected_and_stops_motion(field, bad_value):
    sdk, robot, handler, _, model = _kinematics_sdk()
    session = _ArmSession(_values(), sdk=sdk)
    session.connect()
    session.send_target(_MOCK_Q)
    setattr(model if field == "jacobian" else robot.state, field, bad_value)
    with pytest.raises(RuntimeError, match=f"invalid {field}"):
        session.get_kinematics()
    assert handler.stopped == 1
    assert not session._active
    session.disconnect()


def test_inactive_error_state_remains_readable_as_with_get_state():
    sdk, robot, _, handler_type, _ = _kinematics_sdk()
    robot.state.current_errors = "joint_reflex"
    robot.state.robot_mode = "Reflex"
    session = _ArmSession(_values(read_only=True), sdk=sdk)
    session.connect()
    state = session.get_kinematics()
    assert state["current_errors"] == "joint_reflex"
    assert state["robot_mode"] == "Reflex"
    assert handler_type.configurations == []
    session.disconnect()


def test_mock_rpc_returns_column_major_kinematics_and_state_pose_tracks_joints():
    from lerobot_robot_franka.cartesian import mock_kinematics

    backend = ArmBackend(FrankaRobotConfig(mock=True, use_gripper=False))
    backend.connect()
    try:
        state = backend.get_kinematics()
        pose, jacobian = mock_kinematics(state["q"])
        np.testing.assert_allclose(np.asarray(state["O_T_EE"]).reshape(4, 4, order="F"), pose)
        np.testing.assert_allclose(np.asarray(state["jacobian"]).reshape(6, 7, order="F"), jacobian)
        np.testing.assert_array_equal(np.asarray(state["F_T_EE"]).reshape(4, 4, order="F"), np.eye(4))
        assert json.loads(json.dumps(state)) == state
        target = list(state["q"])
        target[0] += 0.01
        backend.send_target(target)
        moved = backend.get_state()
        expected, _ = mock_kinematics(target)
        np.testing.assert_allclose(np.asarray(moved["O_T_EE"]).reshape(4, 4, order="F"), expected)
        assert moved["O_T_EE"] != state["O_T_EE"]
    finally:
        backend.disconnect()


def test_public_kinematics_requires_connection():
    robot = FrankaRobot(FrankaRobotConfig(mock=True, use_gripper=False))
    with pytest.raises(DeviceNotConnectedError):
        robot.get_kinematics()


def test_public_kinematics_stops_on_backend_failure():
    robot = FrankaRobot(FrankaRobotConfig(mock=True, use_gripper=False))
    stops = []

    def failed():
        raise RuntimeError("broken kinematics")

    robot._connected = True
    robot._backend = SimpleNamespace(is_connected=True, get_kinematics=failed, stop=lambda: stops.append(1))
    with pytest.raises(RuntimeError, match="broken kinematics"):
        robot.get_kinematics()
    assert stops == [1]


def test_public_read_only_kinematics_query_succeeds():
    robot = FrankaRobot(FrankaRobotConfig(mock=True, use_gripper=False, read_only=True))
    robot.connect()
    try:
        state = robot.get_kinematics()
        assert len(state["jacobian"]) == 42
        assert not state["active"]
        assert robot.get_robot_state()["O_T_EE"] == state["O_T_EE"]
    finally:
        robot.disconnect()
