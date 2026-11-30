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


def _finite_scalar(name: str, value: Any) -> float:
    if not isinstance(value, Real) and getattr(value, "ndim", None) == 0:
        value = value.item()
    if isinstance(value, bool) or not isinstance(value, Real) or not math.isfinite(value):
        raise ValueError(f"{name} must be a finite scalar")
    return float(value)


@ProcessorStepRegistry.register("franka_joint_clutch")
@dataclass
class FrankaJointClutchStep(RobotActionProcessorStep):
    """Engage-relative joint re-anchoring for passive incremental leaders (e.g. U-Arm).

    When enabled, the first frame after construction or :meth:`reset` latches both the
    teleop joint pose and the robot's current joint pose (preferring an explicit
    ``robot_anchor`` such as DAgger's held ``prev_action``, falling back to the live
    observation). Subsequent frames apply ``robot_anchor + (teleop - teleop_anchor)``
    to arm joints while passing gripper and any non-arm keys through untouched.
    """

    joint_names: tuple[str, ...] = JOINT_NAMES
    enabled: bool = False
    auto_enable_in_dagger: bool = True
    lower_limits: tuple[float, ...] | None = None
    upper_limits: tuple[float, ...] | None = None
    _teleop_anchor: dict[str, float] | None = field(default=None, init=False, repr=False)
    _robot_anchor: dict[str, float] | None = field(default=None, init=False, repr=False)
    _pending_robot_anchor: dict[str, float] | None = field(default=None, init=False, repr=False)

    def __post_init__(self) -> None:
        self.joint_names = tuple(self.joint_names)
        if not self.joint_names:
            raise ValueError("joint_names must be non-empty")
        if (self.lower_limits is None) != (self.upper_limits is None):
            raise ValueError("Specify both lower_limits and upper_limits")
        if self.lower_limits is not None and self.upper_limits is not None:
            self.lower_limits = tuple(_finite_scalar("lower_limits", v) for v in self.lower_limits)
            self.upper_limits = tuple(_finite_scalar("upper_limits", v) for v in self.upper_limits)
            if len(self.lower_limits) != len(self.joint_names) or len(self.upper_limits) != len(
                self.joint_names
            ):
                raise ValueError("lower_limits and upper_limits must match joint_names length")
            for lower, upper in zip(self.lower_limits, self.upper_limits, strict=True):
                if lower > upper:
                    raise ValueError("Each joint lower limit must be <= its upper limit")

    def enable_clutch(self, enabled: bool = True) -> None:
        """Enable or disable clutch re-anchoring, clearing any stale anchor on change."""
        flag = bool(enabled)
        if flag != self.enabled:
            self.enabled = flag
            self.reset()

    def action(self, action: RobotAction) -> RobotAction:
        if not self.enabled:
            return action
        missing = [name for name in self.joint_names if name not in action]
        if missing:
            raise ValueError(f"Action missing joint(s) for clutch re-anchoring: {missing}")
        teleop_joints = {name: _finite_scalar(name, action[name]) for name in self.joint_names}
        if self._teleop_anchor is None or self._robot_anchor is None:
            observation = self.transition.get(TransitionKey.OBSERVATION) or {}
            pending = self._pending_robot_anchor or {}
            robot_anchor: dict[str, float] = {}
            for name in self.joint_names:
                if name in pending:
                    robot_anchor[name] = pending[name]
                elif name in observation:
                    robot_anchor[name] = _finite_scalar(name, observation[name])
                else:
                    raise ValueError(f"Observation missing joint '{name}' for clutch re-anchoring")
            self._teleop_anchor = teleop_joints
            self._robot_anchor = robot_anchor
            self._pending_robot_anchor = None

        result = dict(action)
        for index, name in enumerate(self.joint_names):
            target = self._robot_anchor[name] + (teleop_joints[name] - self._teleop_anchor[name])
            if self.lower_limits is not None and self.upper_limits is not None:
                target = min(max(target, self.lower_limits[index]), self.upper_limits[index])
            result[name] = float(target)
        return result

    def transform_features(
        self, features: dict[PipelineFeatureType, dict[str, PolicyFeature]]
    ) -> dict[PipelineFeatureType, dict[str, PolicyFeature]]:
        return features

    def get_config(self) -> dict[str, Any]:
        return {
            "joint_names": list(self.joint_names),
            "enabled": self.enabled,
            "auto_enable_in_dagger": self.auto_enable_in_dagger,
            "lower_limits": list(self.lower_limits) if self.lower_limits is not None else None,
            "upper_limits": list(self.upper_limits) if self.upper_limits is not None else None,
        }

    def reset(self, robot_anchor: RobotAction | None = None) -> None:
        self._teleop_anchor = None
        self._robot_anchor = None
        if robot_anchor is None:
            self._pending_robot_anchor = None
        else:
            self._pending_robot_anchor = {
                name: _finite_scalar(name, robot_anchor[name])
                for name in self.joint_names
                if name in robot_anchor
            }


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
