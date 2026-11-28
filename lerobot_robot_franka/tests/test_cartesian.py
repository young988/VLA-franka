import numpy as np
import pytest

from lerobot_robot_franka.cartesian import cartesian_delta_to_joint_action, mock_kinematics
from lerobot_robot_franka.config_franka import JOINT_NAMES, MOCK_INITIAL_Q


def state_at(q):
    pose, jacobian = mock_kinematics(q)
    return {
        "q": list(q),
        "O_T_EE": pose.flatten(order="F").tolist(),
        "jacobian": jacobian.flatten(order="F").tolist(),
        "fault": None,
        "current_errors": "",
    }


def test_mock_jacobian_matches_fk_finite_difference():
    q = np.array(MOCK_INITIAL_Q)
    pose, jacobian = mock_kinematics(q)
    eps = 1e-6
    for index in range(7):
        offset = np.zeros(7)
        offset[index] = eps
        plus, _ = mock_kinematics(q + offset)
        minus, _ = mock_kinematics(q - offset)
        velocity = (plus[:3, 3] - minus[:3, 3]) / (2 * eps)
        skew = ((plus[:3, :3] - minus[:3, :3]) / (2 * eps)) @ pose[:3, :3].T
        angular = np.array([skew[2, 1], skew[0, 2], skew[1, 0]])
        np.testing.assert_allclose(jacobian[:, index], np.r_[velocity, angular], atol=1e-8)


@pytest.mark.parametrize("axis", range(6))
def test_each_cartesian_axis_changes_fk_in_requested_direction(axis):
    state = state_at(MOCK_INITIAL_Q)
    delta = np.zeros(6)
    delta[axis] = 1e-4
    target = cartesian_delta_to_joint_action(state, delta)
    pose0, jacobian = mock_kinematics(state["q"])
    q1 = np.array([target[key] for key in JOINT_NAMES])
    pose1, _ = mock_kinematics(q1)
    np.testing.assert_allclose(jacobian @ (q1 - state["q"]), delta, atol=2e-6)
    if axis < 3:
        np.testing.assert_allclose(pose1[:3, 3] - pose0[:3, 3], delta[:3], atol=2e-6)


def test_zero_input_holds_current_measured_joints():
    state = state_at(MOCK_INITIAL_Q)
    assert cartesian_delta_to_joint_action(state, [0.0] * 6) == dict(zip(JOINT_NAMES, MOCK_INITIAL_Q))


def test_column_major_layout_and_joint_target_are_preserved_without_old_clamp():
    state = state_at(MOCK_INITIAL_Q)
    matrix = np.c_[np.eye(6), np.zeros(6)]
    state["jacobian"] = matrix.flatten(order="F").tolist()
    target = cartesian_delta_to_joint_action(state, [0.2, 0, 0, 0, 0, 0], damping=0.01)
    assert target[JOINT_NAMES[0]] - state["q"][0] == pytest.approx(0.2 / 1.0001)
    np.testing.assert_allclose([target[key] for key in JOINT_NAMES[1:]], state["q"][1:])


@pytest.mark.parametrize("delta", [[float("nan")] * 6, [0] * 5, [True] * 6])
def test_invalid_deltas_are_rejected(delta):
    with pytest.raises(ValueError):
        cartesian_delta_to_joint_action(state_at(MOCK_INITIAL_Q), delta)


def test_unachievable_direction_is_rejected():
    state = state_at(MOCK_INITIAL_Q)
    state["jacobian"] = [0.0] * 42
    with pytest.raises(RuntimeError, match="ill-conditioned"):
        cartesian_delta_to_joint_action(state, [0.001, 0, 0, 0, 0, 0])


def test_faulted_state_cannot_generate_a_new_target():
    state = state_at(MOCK_INITIAL_Q)
    state["fault"] = "watchdog"
    with pytest.raises(RuntimeError, match="faulted"):
        cartesian_delta_to_joint_action(state, [0.001, 0, 0, 0, 0, 0])
