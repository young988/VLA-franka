"""LeRobot configuration and SI-unit contracts for the Franka Research 3."""

import math
from dataclasses import dataclass, field
from typing import Literal

from lerobot.cameras import CameraConfig
from lerobot.cameras.realsense import RealSenseCameraConfig
from lerobot.robots import RobotConfig

JOINT_NAMES = tuple(f"joint_{i}.pos" for i in range(1, 8))
# Published FR3 nominal joint speeds [rad/s], not application-level derating.
# Native variable-rate control requires explicit values despite its optional API.
# https://frankarobotics.github.io/docs/robot_specifications.html
FR3_MAX_JOINT_VELOCITIES = (2.62, 2.62, 2.62, 2.62, 5.26, 4.18, 5.26)
# Safe default joint velocity cap [rad/s] for tabletop manipulation / rollout.
FR3_DEFAULT_JOINT_VELOCITIES = (0.6, 0.6, 0.6, 0.6, 1.2, 0.6, 1.2)
FR3_DEFAULT_JOINT_ACCELERATION = 1.5  # rad/s²
# Nominal FR3 limits used ONLY by the software mock. On hardware the native
# controller enforces the actual robot's limits, not a table embedded here.
# https://frankarobotics.github.io/docs/robot_specifications.html
MOCK_JOINT_LOWER = (-2.9007, -1.8361, -2.9007, -3.0770, -2.8763, 0.4398, -3.0508)
MOCK_JOINT_UPPER = (2.9007, 1.8361, 2.9007, -0.1169, 2.8763, 4.6216, 3.0508)
# Used ONLY by the software mock; connecting to hardware never homes the arm.
MOCK_INITIAL_Q = (-0.0059, -1.4723, 0.0059, -2.95, -0.0028, 1.6555, 0.8048)
# Default workbench home joint configuration [rad] matching the FR3/U-Arm neutral pose.
FR3_DEFAULT_HOME_Q = (
    -0.027048571035265923,
    -1.2089327573776245,
    -0.008645793423056602,
    -2.87705659866333,
    -0.06144280359148979,
    2.4985125064849854,
    0.8869326710700989,
)


def positive_finite(name: str, value: float) -> None:
    if isinstance(value, bool) or not math.isfinite(value) or value <= 0:
        raise ValueError(f"{name} must be finite and positive")


@RobotConfig.register_subclass("franka")
@dataclass
class FrankaRobotConfig(RobotConfig):
    id: str | None = field(default="fr3", kw_only=True)
    robot_ip: str = "172.16.0.2"
    use_gripper: bool = True
    # Omitted cameras select the workbench pair. Pass {} for arm-only operation.
    cameras: dict[str, CameraConfig] | None = None
    # Mock emulates only the arm and gripper. Configured cameras remain real devices.
    mock: bool = False
    read_only: bool = False
    realtime: bool = True
    # "realtime" runs a 1 kHz joint-position servo loop via start_joint_position_control;
    # "async" selects pylibfranka's low-rate AsyncPositionControlHandler fallback.
    control_mode: Literal["realtime", "async"] = "realtime"
    # Optional cap on each target's distance from the measured joint position.
    max_relative_target: float | None = None
    # Defaults to FR3_DEFAULT_JOINT_VELOCITIES; explicit None selects the published
    # FR3 nominal speeds above without forwarding None to pylibfranka.
    maximum_joint_velocities: list[float] | None = field(
        default_factory=lambda: list(FR3_DEFAULT_JOINT_VELOCITIES)
    )
    # Per-joint acceleration cap for the realtime command trajectory [rad/s²].
    maximum_joint_acceleration: float = FR3_DEFAULT_JOINT_ACCELERATION
    joint_lower_limits: list[float] | None = None
    joint_upper_limits: list[float] | None = None
    goal_tolerance: float = 0.001
    # Watchdog starts on the first action, not at connect or during camera warmup.
    command_timeout: float = 30.0
    connection_timeout: float = 15.0
    # Official keyboard_ee input: meters per second along each pressed base axis.
    teleop_translation_speed: float = 0.02
    teleop_ik_damping: float = 0.01
    # Joint stiffness [N·m/rad] matching the ROS 2 policy_joint_controller k_gains.
    # Set to None to keep the robot's current stiffness.
    joint_impedance: list[float] | None = field(
        default_factory=lambda: [600.0, 600.0, 600.0, 600.0, 250.0, 150.0, 50.0]
    )
    # Contact and collision thresholds matching the U-Arm hardware configuration.
    # Torque is in N·m. Cartesian wrench is in N for XYZ and N·m for Rx/Ry/Rz.
    collision_torque_thresholds: list[float] | None = field(default_factory=lambda: [100.0] * 7)
    collision_force_thresholds: list[float] | None = field(default_factory=lambda: [100.0] * 6)
    gripper_speed: float = 0.08
    gripper_max_width: float = 0.08
    gripper_command_tolerance: float = 0.001
    gripper_timeout: float = 10.0
    # Closing uses force-limited grasp; opening uses move. Use "move" for pure width positioning.
    gripper_mode: str = "grasp"
    gripper_grasp_force: float = 40.0
    gripper_epsilon_inner: float = 0.005
    gripper_epsilon_outer: float = 0.08
    # When True, non-transport failures on streaming move/grasp (e.g. finger blocked)
    # log a warning and refresh measured state instead of terminating the worker and arm FCI.
    gripper_ignore_stream_failures: bool = True
    # Clamp finite policy gripper.pos predictions to [0.0, gripper_max_width] instead of raising ValueError.
    clamp_gripper_width: bool = True
    # Hysteresis binarization for streaming gripper commands (maps noisy continuous predictions to 0.0 / open).
    gripper_binarize: bool = True
    gripper_close_threshold: float = 0.035
    gripper_open_threshold: float = 0.055
    gripper_binarize_debounce_steps: int = 1

    def __post_init__(self) -> None:
        if self.cameras is None:
            self.cameras = {}
            if not (self.mock or self.read_only):
                self.cameras = {
                    "front": RealSenseCameraConfig(
                        serial_number_or_name="420122071571", width=640, height=480, fps=30
                    ),
                    "wrist": RealSenseCameraConfig(
                        serial_number_or_name="044322073013", width=640, height=480, fps=30
                    ),
                }
        super().__post_init__()
        if not self.robot_ip.strip():
            raise ValueError("robot_ip must not be empty")
        if self.control_mode not in ("realtime", "async"):
            raise ValueError("control_mode must be 'realtime' or 'async'")
        for name in (
            "goal_tolerance",
            "maximum_joint_acceleration",
            "command_timeout",
            "connection_timeout",
            "teleop_translation_speed",
            "teleop_ik_damping",
            "gripper_speed",
            "gripper_max_width",
            "gripper_command_tolerance",
            "gripper_timeout",
            "gripper_grasp_force",
        ):
            positive_finite(name, getattr(self, name))
        if self.gripper_max_width > 0.08 or self.gripper_speed > 0.1:
            raise ValueError("Franka Hand limits: max width <= 0.08 m and speed <= 0.1 m/s")
        if self.gripper_mode not in {"move", "grasp"}:
            raise ValueError("gripper_mode must be 'move' or 'grasp'")
        if self.gripper_grasp_force > 70:
            raise ValueError("gripper_grasp_force exceeds the 70 N continuous force limit")
        for name in ("gripper_epsilon_inner", "gripper_epsilon_outer"):
            value = getattr(self, name)
            if isinstance(value, bool) or not math.isfinite(value) or value < 0:
                raise ValueError(f"{name} must be finite and nonnegative")
        if not isinstance(self.gripper_ignore_stream_failures, bool):
            raise ValueError("gripper_ignore_stream_failures must be a boolean")
        if not isinstance(self.gripper_binarize, bool):
            raise ValueError("gripper_binarize must be a boolean")
        for name in ("gripper_close_threshold", "gripper_open_threshold"):
            value = getattr(self, name)
            if isinstance(value, bool) or not math.isfinite(value) or value < 0:
                raise ValueError(f"{name} must be finite and nonnegative")
        if self.gripper_close_threshold > self.gripper_open_threshold:
            raise ValueError("gripper_close_threshold must be <= gripper_open_threshold")
        if self.gripper_open_threshold > self.gripper_max_width:
            raise ValueError("gripper_open_threshold must be <= gripper_max_width")
        if (
            isinstance(self.gripper_binarize_debounce_steps, bool)
            or not isinstance(self.gripper_binarize_debounce_steps, int)
            or self.gripper_binarize_debounce_steps < 1
        ):
            raise ValueError("gripper_binarize_debounce_steps must be an integer >= 1")
        if self.max_relative_target is not None:
            positive_finite("max_relative_target", self.max_relative_target)
        for name in ("joint_lower_limits", "joint_upper_limits", "maximum_joint_velocities"):
            values = getattr(self, name)
            if values is None:
                continue
            if len(values) != 7 or not all(not isinstance(v, bool) and math.isfinite(v) for v in values):
                raise ValueError(f"{name} must contain seven finite values")
        if (self.joint_lower_limits is None) != (self.joint_upper_limits is None):
            raise ValueError("Specify both joint_lower_limits and joint_upper_limits")
        if self.joint_lower_limits is not None:
            for lower, upper in zip(self.joint_lower_limits, self.joint_upper_limits, strict=True):
                if lower >= upper:
                    raise ValueError("Each joint lower limit must be less than its upper limit")
        if self.maximum_joint_velocities is not None:
            for velocity in self.maximum_joint_velocities:
                positive_finite("maximum_joint_velocities", velocity)
        for name, length in (
            ("joint_impedance", 7),
            ("collision_torque_thresholds", 7),
            ("collision_force_thresholds", 6),
        ):
            values = getattr(self, name)
            if values is not None:
                if len(values) != length:
                    raise ValueError(f"{name} must contain {length} values")
                for value in values:
                    positive_finite(name, value)
        if (self.collision_torque_thresholds is None) != (self.collision_force_thresholds is None):
            raise ValueError("Specify both collision_torque_thresholds and collision_force_thresholds")
        feature_names = set(JOINT_NAMES) | {"gripper.pos"}
        for name, camera in self.cameras.items():
            keys = []
            if getattr(camera, "use_rgb", True):
                keys.append(name)
            if getattr(camera, "use_depth", False):
                keys.append(f"{name}_depth")
            for key in keys:
                if key in feature_names:
                    raise ValueError(f"Duplicate observation feature: {key}")
                feature_names.add(key)
