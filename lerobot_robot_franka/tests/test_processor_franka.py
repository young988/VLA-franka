from types import SimpleNamespace

import numpy as np
import pytest
from lerobot.configs import PipelineFeatureType
from lerobot.processor import RobotProcessorPipeline
from lerobot.processor.converters import robot_action_observation_to_transition, transition_to_robot_action

from lerobot_robot_franka.cartesian import mock_kinematics
from lerobot_robot_franka.config_franka import JOINT_NAMES, MOCK_INITIAL_Q
from lerobot_robot_franka.processor_franka import FrankaKeyboardEEToJoints


def make_pipeline(*, use_gripper=False, keyboard_gripper=False, **kwargs):
    q = np.array(MOCK_INITIAL_Q)
    _, jacobian = mock_kinematics(q)
    state = {
        "q": q.tolist(),
        "q_d": q.tolist(),
        "jacobian": jacobian.flatten(order="F").tolist(),
        "active": False,
        "last_joint_target": None,
        "target_status": None,
    }
    robot = SimpleNamespace(get_kinematics=lambda: state, config=SimpleNamespace(gripper_max_width=0.08))
    step = FrankaKeyboardEEToJoints(
        robot=robot, use_gripper=use_gripper, keyboard_gripper=keyboard_gripper, **kwargs
    )
    pipeline = RobotProcessorPipeline(
        steps=[step],
        to_transition=robot_action_observation_to_transition,
        to_output=transition_to_robot_action,
    )
    return pipeline, state


def raw(**overrides):
    return {"delta_x": 0.0, "delta_y": 0.0, "delta_z": 0.0, **overrides}


def joints(action):
    return np.array([action[name] for name in JOINT_NAMES])


def test_streamed_targets_do_not_reinject_measured_tracking_error():
    pipeline, state = make_pipeline()
    # Simulate a tracking offset much larger than a single keyboard increment.
    state["q_d"] = (np.array(state["q"]) + [0.003, -0.002, 0, 0.004, 0, -0.003, 0]).tolist()
    result = pipeline((raw(delta_z=1), {}))
    jacobian = np.array(state["jacobian"]).reshape(6, 7, order="F")
    np.testing.assert_allclose(
        jacobian @ (joints(result) - state["q_d"]), [0, 0, 0.02 / 30, 0, 0, 0], atol=1e-5
    )
    # Frozen desired trajectory must not accumulate unexecuted commands.
    assert pipeline((raw(delta_z=1), {})) == result


@pytest.mark.parametrize("axis", "xyz")
def test_rate_scaling_is_per_frame_in_base_axes(axis):
    pipeline, state = make_pipeline(fps=40, translation_speed=0.04)
    target = pipeline((raw(**{f"delta_{axis}": -1}), {}))
    jacobian = np.array(state["jacobian"]).reshape(6, 7, order="F")
    expected = np.zeros(6)
    expected["xyz".index(axis)] = -0.001
    np.testing.assert_allclose(jacobian @ (joints(target) - state["q_d"]), expected, atol=1e-5)


def test_neutral_retains_active_endpoint_and_does_not_replay_pending_idle_target():
    pipeline, state = make_pipeline()
    state["last_joint_target"] = (np.array(state["q_d"]) + 0.002).tolist()
    state["active"] = True
    assert joints(pipeline((raw(), {}))) == pytest.approx(state["last_joint_target"])
    state["active"] = False
    state["target_status"] = "kTargetReached"
    assert joints(pipeline((raw(), {}))) == pytest.approx(state["last_joint_target"])
    state["target_status"] = "kIdle"
    assert joints(pipeline((raw(), {}))) == pytest.approx(state["q_d"])


def test_gripper_commands_are_latched_through_stale_observation_and_neutral_input():
    pipeline, _ = make_pipeline(use_gripper=True, keyboard_gripper=True)
    obs = {"gripper.pos": 0.08033}
    assert pipeline((raw(gripper=1), obs))["gripper.pos"] == 0.08
    assert pipeline((raw(gripper=0), obs))["gripper.pos"] == 0.0
    assert pipeline((raw(gripper=1), obs))["gripper.pos"] == 0.0
    assert pipeline((raw(gripper=2), obs))["gripper.pos"] == 0.08
    pipeline.reset()
    assert pipeline((raw(gripper=1), {"gripper.pos": 0.03}))["gripper.pos"] == 0.03


def test_optional_keyboard_gripper_false_retains_connected_hand():
    pipeline, _ = make_pipeline(use_gripper=True)
    assert pipeline((raw(delta_z=1), {"gripper.pos": 0.03}))["gripper.pos"] == 0.03


@pytest.mark.parametrize("use_gripper", [False, True])
def test_feature_transform_replaces_delta_keys_with_recordable_joint_contract(use_gripper):
    pipeline, _ = make_pipeline(use_gripper=use_gripper)
    features = {PipelineFeatureType.ACTION: {"delta_x": None}, PipelineFeatureType.OBSERVATION: {}}
    result = pipeline.steps[0].transform_features(features)
    assert list(result[PipelineFeatureType.ACTION]) == [
        *JOINT_NAMES,
        *(["gripper.pos"] if use_gripper else []),
    ]
    assert all(feature.shape == (1,) for feature in result[PipelineFeatureType.ACTION].values())


@pytest.mark.parametrize("bad", [float("nan"), float("inf"), True, [1], "1"])
def test_invalid_input_cannot_query_or_move_hardware(bad):
    pipeline, _ = make_pipeline()
    pipeline.steps[0].robot.get_kinematics = lambda: pytest.fail("Invalid input queried hardware")
    with pytest.raises(ValueError):
        pipeline((raw(delta_z=bad), {}))


def test_faulted_state_is_not_converted_to_a_motion():
    pipeline, state = make_pipeline()
    state["fault"] = "motion aborted"
    with pytest.raises(RuntimeError, match="faulted"):
        pipeline((raw(delta_z=1), {}))


def test_keyboard_gripper_without_robot_gripper_is_rejected_at_construction():
    with pytest.raises(ValueError, match="teleop.use_gripper=false"):
        make_pipeline(keyboard_gripper=True)
