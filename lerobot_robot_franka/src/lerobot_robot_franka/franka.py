"""Complete LeRobot Robot adapter for FR3's native asynchronous joint control."""

import logging
import math
import time
from numbers import Real
from typing import TYPE_CHECKING, Any

from lerobot.cameras import DepthCamera, make_cameras_from_configs
from lerobot.lerobot_types import RobotAction, RobotObservation
from lerobot.robots import Robot
from lerobot.utils.errors import DeviceAlreadyConnectedError, DeviceNotConnectedError

from .backend import ArmBackend
from .config_franka import JOINT_NAMES, FrankaRobotConfig
from .gripper import GripperWorker

if TYPE_CHECKING:
    from lerobot.processor import RobotProcessorPipeline
    from lerobot.teleoperators import Teleoperator

logger = logging.getLogger(__name__)


class _MockGripper:
    """Deterministic test double; it never imports or connects to the Franka SDK."""

    def __init__(self, max_width: float, command_mode: str = "move"):
        self.max_width = max_width
        self.command_mode = command_mode
        self.width = max_width
        self.is_grasped = False
        self.is_connected = False
        self.moving = False

    def connect(self) -> None:
        self.is_connected = True

    def get_state(self) -> dict[str, Any]:
        return {
            "width": self.width,
            "max_width": self.max_width,
            "is_grasped": self.is_grasped,
            "timestamp": time.monotonic(),
            "moving": self.moving,
            "stale": self.moving,
        }

    def send_target(self, width: float, *, force: bool = False) -> float:
        if width != self.width:
            self.is_grasped = self.command_mode == "grasp" and width < self.width
        self.width = width
        return width

    def homing(self) -> None:
        self.width = self.max_width
        self.is_grasped = False

    def grasp(self, width: float, force: float, epsilon_inner: float, epsilon_outer: float) -> bool:
        self.width = width
        self.is_grasped = True
        return True

    def disconnect(self) -> None:
        self.is_connected = False

    def stop(self) -> None:
        pass


class FrankaRobot(Robot):
    """Seven absolute joint angles [rad] and optional Franka Hand opening [m].

    ``send_action`` forwards joint targets unchanged by default and returns the
    accepted action; observations contain measured values. Optional application
    limits and gripper width handling are documented in the configuration.
    No joint homing, gripper homing, or error recovery happens on connection.
    """

    config_class = FrankaRobotConfig
    name = "franka"
    supports_position_hold = True
    supports_command_hold = True

    def make_teleop_action_processor(
        self, teleop: "Teleoperator", fps: float
    ) -> "RobotProcessorPipeline[tuple[RobotAction, RobotObservation], RobotAction] | None":
        if teleop.config.type == "keyboard_ee":
            from lerobot.processor import RobotProcessorPipeline
            from lerobot.processor.converters import (
                robot_action_observation_to_transition,
                transition_to_robot_action,
            )

            from .processor_franka import FrankaKeyboardEEToJoints

            return RobotProcessorPipeline(
                steps=[
                    FrankaKeyboardEEToJoints(
                        robot=self,
                        fps=fps,
                        translation_speed=self.config.teleop_translation_speed,
                        damping=self.config.teleop_ik_damping,
                        use_gripper=self.config.use_gripper,
                        keyboard_gripper=teleop.config.use_gripper,
                    )
                ],
                to_transition=robot_action_observation_to_transition,
                to_output=transition_to_robot_action,
            )
        if teleop.config.type == "uarm":
            clutch_mode = getattr(teleop.config, "clutch_mode", "auto")
            if clutch_mode == "never":
                return None
            from lerobot.processor import RobotProcessorPipeline
            from lerobot.processor.converters import (
                robot_action_observation_to_transition,
                transition_to_robot_action,
            )

            from .config_franka import MOCK_JOINT_LOWER, MOCK_JOINT_UPPER
            from .processor_franka import FrankaJointClutchStep

            teleop_joint_names = tuple(getattr(teleop.config, "joint_names", None) or JOINT_NAMES)
            matches_franka_joints = teleop_joint_names == JOINT_NAMES
            lower = (
                tuple(self.config.joint_lower_limits)
                if matches_franka_joints and self.config.joint_lower_limits is not None
                else (MOCK_JOINT_LOWER if matches_franka_joints and self.config.mock else None)
            )
            upper = (
                tuple(self.config.joint_upper_limits)
                if matches_franka_joints and self.config.joint_upper_limits is not None
                else (MOCK_JOINT_UPPER if matches_franka_joints and self.config.mock else None)
            )
            return RobotProcessorPipeline(
                steps=[
                    FrankaJointClutchStep(
                        joint_names=teleop_joint_names,
                        enabled=(clutch_mode == "always"),
                        auto_enable_in_dagger=(clutch_mode in ("auto", "always")),
                        lower_limits=lower,
                        upper_limits=upper,
                    )
                ],
                to_transition=robot_action_observation_to_transition,
                to_output=transition_to_robot_action,
            )
        return None

    def __init__(self, config: FrankaRobotConfig):
        super().__init__(config)
        self.config = config
        self._connected = False
        self._gripper_closed: bool | None = None
        self._gripper_pending_steps = 0
        self._backend = ArmBackend(config)
        self.cameras = make_cameras_from_configs(config.cameras or {})
        self._gripper = None
        if config.use_gripper:
            self._gripper = (
                _MockGripper(config.gripper_max_width, config.gripper_mode)
                if config.mock
                else GripperWorker(
                    config.robot_ip,
                    speed=config.gripper_speed,
                    max_width=config.gripper_max_width,
                    command_tolerance=config.gripper_command_tolerance,
                    timeout=config.gripper_timeout,
                    connect_timeout=max(config.connection_timeout, config.gripper_timeout),
                    command_mode=config.gripper_mode,
                    grasp_force=config.gripper_grasp_force,
                    epsilon_inner=config.gripper_epsilon_inner,
                    epsilon_outer=config.gripper_epsilon_outer,
                    ignore_stream_failures=config.gripper_ignore_stream_failures,
                )
            )

    @property
    def action_features(self) -> dict[str, type]:
        features = dict.fromkeys(JOINT_NAMES, float)
        if self.config.use_gripper:
            features["gripper.pos"] = float
        return features

    @property
    def observation_features(self) -> dict[str, type | tuple]:
        features: dict[str, type | tuple] = dict(self.action_features)
        for key, camera in self.cameras.items():
            if getattr(camera, "use_rgb", True):
                features[key] = (camera.height, camera.width, 3)
            if isinstance(camera, DepthCamera) and camera.use_depth:
                features[f"{key}_depth"] = (camera.height, camera.width, 1)
        return features

    @property
    def is_connected(self) -> bool:
        return (
            self._connected
            and self._backend.is_connected
            and (self._gripper is None or self._gripper.is_connected)
            and all(camera.is_connected for camera in self.cameras.values())
        )

    def _require_connected(self) -> None:
        if not self.is_connected:
            if self._connected:
                self._stop_on_failure()
            raise DeviceNotConnectedError()

    def _require_writable(self) -> None:
        self._require_connected()
        if self.config.read_only:
            raise RuntimeError("Franka is connected in read_only mode")

    def connect(self, calibrate: bool = True) -> None:
        if self._connected:
            raise DeviceAlreadyConnectedError()
        self._gripper_closed = None
        self._gripper_pending_steps = 0
        try:
            self._backend.connect()
            if self._gripper is not None:
                self._gripper.connect()
            for camera in self.cameras.values():
                camera.connect()
            self._connected = True
            if calibrate and not self.is_calibrated:
                self.calibrate()
            self.configure()
        except BaseException:
            self.disconnect()
            raise
        logger.info("Connected FR3 at %s (mock=%s)", self.config.robot_ip, self.config.mock)

    @property
    def is_calibrated(self) -> bool:
        # FR3 absolute encoders are factory calibrated. Gripper homing is explicit.
        return True

    def calibrate(self) -> None:
        """FR3 uses factory encoder calibration; no LeRobot motor offsets are needed."""
        logger.info("FR3 encoders are factory calibrated. Use home_gripper() explicitly if needed.")

    def configure(self) -> None:
        """Configuration is validated at construction and applied by the arm backend.

        The native async controller starts lazily at the first accepted action.
        """
        self._require_connected()

    def setup_motors(self) -> None:
        """Franka motor IDs/baud rates are managed by the robot, not a serial bus."""
        logger.info("FR3 has no LeRobot serial motors to configure.")

    def get_robot_state(self) -> dict[str, Any]:
        """Read diagnostics separately from the stable dataset observation schema.

        Includes q, dq, torques, and column-major O_T_EE (base to configured EE).
        Optional gripper diagnostics include the measurement age and moving status.
        """
        self._require_connected()
        state = self._backend.get_state()
        if self._gripper is not None:
            state["gripper"] = self._gripper.get_state()
        return state

    def get_observation(self) -> RobotObservation:
        self._require_connected()
        try:
            state = self.get_robot_state()
            if state.get("fault"):
                raise RuntimeError(f"FR3 control fault: {state['fault']}")
            observation = {key: float(q) for key, q in zip(JOINT_NAMES, state["q"], strict=True)}
            if self._gripper is not None:
                gripper = state["gripper"]
                # Never record a command as an observation. A moving gripper exposes
                # the last measured width, bounded by the configured freshness limit.
                age = time.monotonic() - gripper["timestamp"]
                if age > self.config.gripper_timeout:
                    raise TimeoutError(f"Gripper measurement is {age:.3f}s old")
                observation["gripper.pos"] = float(gripper["width"])
            for key, camera in self.cameras.items():
                if getattr(camera, "use_rgb", True):
                    observation[key] = camera.read_latest()
                if isinstance(camera, DepthCamera) and camera.use_depth:
                    observation[f"{key}_depth"] = camera.read_latest_depth()
            return observation
        except BaseException:
            self._stop_on_failure()
            raise

    def get_kinematics(self) -> dict[str, Any]:
        """Read q, configured EE pose, and its base-frame Jacobian from one state.

        O_T_EE and F_T_EE contain 16 column-major values; jacobian contains 42
        column-major values (6 rows, 7 columns; linear then angular velocity).
        This query does not start a controller or renew the command watchdog.
        """
        self._require_connected()
        try:
            return self._backend.get_kinematics()
        except BaseException:
            self._stop_on_failure()
            raise

    def _validate_action(self, action: RobotAction) -> dict[str, float]:
        expected = set(self.action_features)
        if set(action) != expected:
            raise ValueError(
                f"Action keys must match action_features; missing={sorted(expected - set(action))}, "
                f"unknown={sorted(set(action) - expected)}"
            )
        values = {}
        for key, value in action.items():
            # Replay produces 0-D torch tensors; policy processors may produce numpy scalars.
            if not isinstance(value, Real) and getattr(value, "ndim", None) == 0:
                value = value.item()
            if isinstance(value, bool) or not isinstance(value, Real) or not math.isfinite(value):
                raise ValueError(f"{key} must be a finite numeric scalar")
            values[key] = float(value)
        if self.config.joint_lower_limits is not None:
            for key, lower, upper in zip(
                JOINT_NAMES, self.config.joint_lower_limits, self.config.joint_upper_limits, strict=True
            ):
                if not lower <= values[key] <= upper:
                    raise ValueError(f"{key}={values[key]} outside configured limits [{lower}, {upper}] rad")
        if self._gripper is not None:
            state = self._gripper.get_state()
            # The physical hand can read slightly above its nominal 0.08 m (e.g.
            # 0.08033 m after homing). Permit that measured tolerance when replaying
            # the current pose, while still capping commands at the configured width.
            measured_max = state["max_width"]
            if not math.isfinite(measured_max) or measured_max <= 0:
                raise RuntimeError("Gripper maximum width is unknown; perform explicit home_gripper() first")
            if self.config.clamp_gripper_width:
                values["gripper.pos"] = min(
                    max(values["gripper.pos"], 0.0), self.config.gripper_max_width, measured_max
                )
            else:
                upper = min(measured_max, self.config.gripper_max_width + self.config.gripper_command_tolerance)
                if not 0 <= values["gripper.pos"] <= upper:
                    raise ValueError("gripper.pos must lie within the configured/measured width limits (meters)")
                values["gripper.pos"] = min(values["gripper.pos"], self.config.gripper_max_width, measured_max)
            if self.config.gripper_binarize:
                values["gripper.pos"] = self._binarize_gripper_width(
                    values["gripper.pos"], state, min(self.config.gripper_max_width, measured_max)
                )
        return values

    def _binarize_gripper_width(self, width: float, state: dict[str, Any], open_width: float) -> float:
        """Apply hysteresis binarization with moving-lock and consecutive-step debounce."""
        if self._gripper_closed is None:
            self._gripper_closed = bool(
                state.get("is_grasped") or float(state["width"]) < self.config.gripper_close_threshold
            )
            self._gripper_pending_steps = 0
        if state.get("moving"):
            # Hold the committed binary state while a blocking move/grasp is running so
            # stale-observation chunk jitter cannot queue an immediate reversal.
            self._gripper_pending_steps = 0
            return 0.0 if self._gripper_closed else open_width
        wants_flip = (
            width > self.config.gripper_open_threshold
            if self._gripper_closed
            else width < self.config.gripper_close_threshold
        )
        if wants_flip:
            self._gripper_pending_steps += 1
            if self._gripper_pending_steps >= self.config.gripper_binarize_debounce_steps:
                self._gripper_closed = not self._gripper_closed
                self._gripper_pending_steps = 0
        else:
            self._gripper_pending_steps = 0
        return 0.0 if self._gripper_closed else open_width

    def send_action(self, action: RobotAction) -> RobotAction:
        self._require_writable()
        # Validate the whole frame before either arm or gripper receives a target.
        try:
            values = self._validate_action(action)
        except ValueError:
            raise  # Invalid input must not replace the previous valid target.
        except BaseException:
            self._stop_on_failure()
            raise
        try:
            accepted_q = self._backend.send_target([values[key] for key in JOINT_NAMES])
            accepted = dict(zip(JOINT_NAMES, accepted_q, strict=True))
            if self._gripper is not None:
                accepted["gripper.pos"] = self._gripper.send_target(values["gripper.pos"])
            return accepted
        except BaseException:
            self._stop_on_failure()
            raise

    def reset_gripper(self, width: float) -> float | None:
        """Commit a reset gripper width, queuing it even if a prior move/grasp is still running."""
        self._require_writable()
        if self._gripper is None:
            return None
        if isinstance(width, bool) or not isinstance(width, Real) or not math.isfinite(width):
            raise ValueError("gripper.pos must be a finite numeric scalar")
        try:
            state = self._gripper.get_state()
            measured_max = float(state["max_width"])
            if not math.isfinite(measured_max) or measured_max <= 0:
                raise RuntimeError("Gripper maximum width is unknown; perform explicit home_gripper() first")
            open_width = min(self.config.gripper_max_width, measured_max)
            clipped = min(max(float(width), 0.0), open_width)
            if self.config.gripper_binarize:
                self._gripper_closed = clipped < self.config.gripper_close_threshold
                self._gripper_pending_steps = 0
                clipped = 0.0 if self._gripper_closed else open_width
            return self._gripper.send_target(clipped, force=True)
        except ValueError:
            raise
        except BaseException:
            self._stop_on_failure()
            raise

    def hold(self) -> None:
        """Retain the last arm target and renew its watchdog without moving the gripper."""
        self._require_writable()
        self._backend.hold()

    def stop(self) -> None:
        """Stop arm and gripper; observations remain available."""
        self._require_writable()
        try:
            self._backend.stop()
        finally:
            if self._gripper is not None:
                self._gripper.stop()

    def recover(self) -> None:
        """Explicit error recovery after resolving the physical cause of a fault."""
        self._require_writable()
        self._backend.recover()

    def _stop_on_failure(self) -> None:
        if not self.config.read_only:
            try:
                self._backend.stop()
            except Exception:
                logger.exception("Could not confirm arm stop after an observation/control failure")
            if self._gripper is not None:
                try:
                    self._gripper.stop()
                except Exception:
                    logger.exception("Could not confirm gripper stop after a failure")

    def home_gripper(self) -> None:
        """Explicitly move the fingers through their homing procedure."""
        self._require_writable()
        if self._gripper is None:
            raise RuntimeError("use_gripper=False")
        # A blocking management operation must not leave arm motion running.
        self._backend.stop()
        self._gripper.homing()

    def grasp(
        self, width: float, force: float = 40.0, epsilon_inner: float = 0.005, epsilon_outer: float = 0.005
    ) -> bool:
        """Explicit grasp with per-call force and tolerances, after stopping arm control."""
        self._require_writable()
        if self._gripper is None:
            raise RuntimeError("use_gripper=False")
        for name, value in (
            ("width", width),
            ("force", force),
            ("epsilon_inner", epsilon_inner),
            ("epsilon_outer", epsilon_outer),
        ):
            if (
                isinstance(value, bool)
                or not isinstance(value, Real)
                or not math.isfinite(value)
                or value < 0
            ):
                raise ValueError(f"{name} must be a finite nonnegative scalar")
        if not 0 < force <= 70:
            raise ValueError("grasp force must lie in (0, 70] N (Franka Hand continuous force limit)")
        if width > min(self.config.gripper_max_width, self._gripper.get_state()["max_width"]):
            raise ValueError("grasp width exceeds gripper max_width")
        self._backend.stop()
        return self._gripper.grasp(width, force, epsilon_inner, epsilon_outer)

    def disconnect(self) -> None:
        """Always attempt all cleanup, including after a partially failed connect."""
        self._connected = False
        errors = []
        for device in (self._backend, self._gripper):
            if device is None:
                continue
            try:
                device.disconnect()
            except Exception as exc:
                errors.append(exc)
                logger.exception("Error disconnecting %s", type(device).__name__)
        for camera in self.cameras.values():
            if not camera.is_connected:
                continue
            try:
                camera.disconnect()
            except Exception as exc:
                errors.append(exc)
                logger.exception("Error disconnecting %s", type(camera).__name__)
        if errors:
            logger.error("FR3 cleanup had %d failure(s); see preceding errors", len(errors))
