"""Official LeRobot keyboard_ee actions to the Franka joint dataset contract."""

import math
from dataclasses import dataclass, field
from numbers import Real
from typing import TYPE_CHECKING, Any

from lerobot.configs import FeatureType, PipelineFeatureType, PolicyFeature
from lerobot.lerobot_types import RobotAction, TransitionKey
from lerobot.processor import ProcessorStepRegistry, RobotActionProcessorStep

from .cartesian import cartesian_delta_to_joint_action
from .config_franka import JOINT_NAMES, positive_finite

if TYPE_CHECKING:
    from .franka import FrankaRobot


@ProcessorStepRegistry.register("franka_keyboard_ee_to_joints")
@dataclass
class FrankaKeyboardEEToJoints(RobotActionProcessorStep):
    """Convert base-frame XYZ directions to absolute joint radians.

    Runs inside the standard teleop action pipeline, before recording. The live
    robot supplies pylibfranka's measured Jacobian and desired q_d; the latter
    avoids repeatedly injecting measured tracking error into the target. The
    measured Jacobian is a local linear approximation for these small increments.
    The robot binding is runtime-only; loading a saved step requires a robot override.
    """

    fps: float = 30.0
    translation_speed: float = 0.02
    damping: float = 0.01
    use_gripper: bool = False
    keyboard_gripper: bool = False
    robot: "FrankaRobot | None" = field(default=None, repr=False)
    _gripper_target: float | None = field(default=None, init=False, repr=False)

    def __post_init__(self) -> None:
        for name in ("fps", "translation_speed", "damping"):
            positive_finite(name, getattr(self, name))
        if self.keyboard_gripper and not self.use_gripper:
            raise ValueError("Keyboard gripper requires robot.use_gripper=true; set teleop.use_gripper=false")

    def action(self, action: RobotAction) -> RobotAction:
        expected = {"delta_x", "delta_y", "delta_z"}
        if self.keyboard_gripper:
            expected.add("gripper")
        if set(action) != expected:
            raise ValueError(f"keyboard_ee action keys must be {sorted(expected)}")
        for key, value in action.items():
            if isinstance(value, bool) or not isinstance(value, Real) or not math.isfinite(value):
                raise ValueError(f"{key} must be a finite scalar")
        if self.keyboard_gripper and action["gripper"] not in (0, 1, 2):
            raise ValueError("keyboard_ee gripper must be 0 (close), 1 (hold), or 2 (open)")
        if self.robot is None:
            raise RuntimeError("Bind a connected FrankaRobot before using this processor")

        state = self.robot.get_kinematics()
        delta = [float(action[f"delta_{axis}"]) * self.translation_speed / self.fps for axis in "xyz"]
        reference = state["q_d"]
        # Neutral input retains the accepted endpoint, without adding tracking
        # error or new displacement. An unexecuted endpoint (inactive kIdle) is
        # deliberately not replayed after a native completion race.
        if not any(delta) and state.get("last_joint_target") is not None:
            if state.get("active") or state.get("target_status") == "kTargetReached":
                reference = state["last_joint_target"]
        result = cartesian_delta_to_joint_action(
            state, [*delta, 0.0, 0.0, 0.0], self.damping, joint_reference=reference
        )
        if self.use_gripper:
            observation = self.transition[TransitionKey.OBSERVATION]
            if self._gripper_target is None:
                self._gripper_target = min(
                    float(observation["gripper.pos"]), self.robot.config.gripper_max_width
                )
            if self.keyboard_gripper:
                if action["gripper"] == 0:
                    self._gripper_target = 0.0
                elif action["gripper"] == 2:
                    self._gripper_target = self.robot.config.gripper_max_width
            result["gripper.pos"] = self._gripper_target
        return result

    def transform_features(
        self, features: dict[PipelineFeatureType, dict[str, PolicyFeature]]
    ) -> dict[PipelineFeatureType, dict[str, PolicyFeature]]:
        names = [*JOINT_NAMES, *(["gripper.pos"] if self.use_gripper else [])]
        features[PipelineFeatureType.ACTION] = {
            name: PolicyFeature(type=FeatureType.ACTION, shape=(1,)) for name in names
        }
        return features

    def get_config(self) -> dict[str, Any]:
        return {
            "fps": self.fps,
            "translation_speed": self.translation_speed,
            "damping": self.damping,
            "use_gripper": self.use_gripper,
            "keyboard_gripper": self.keyboard_gripper,
        }

    def reset(self) -> None:
        self._gripper_target = None
