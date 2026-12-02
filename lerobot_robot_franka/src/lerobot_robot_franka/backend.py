"""Process-isolated, low-rate pylibfranka joint-position control.

Only the child process owns the SDK connection. Its watchdog keeps running when
the LeRobot process is busy with cameras or inference. This is a best-effort
software stop: a network failure or a blocked SDK call can prevent confirmation.
"""

from __future__ import annotations

import math
import multiprocessing as mp
import threading
import time
from collections import deque
from types import SimpleNamespace
from typing import TYPE_CHECKING, Any

from .config_franka import (
    FR3_DEFAULT_JOINT_ACCELERATION,
    FR3_MAX_JOINT_VELOCITIES,
    MOCK_JOINT_LOWER,
    MOCK_JOINT_UPPER,
)

if TYPE_CHECKING:
    from .config_franka import FrankaRobotConfig


_CONFIG_FIELDS = (
    "robot_ip",
    "mock",
    "read_only",
    "realtime",
    "control_mode",
    "max_relative_target",
    "maximum_joint_velocities",
    "maximum_joint_acceleration",
    "joint_lower_limits",
    "joint_upper_limits",
    "goal_tolerance",
    "command_timeout",
    "joint_impedance",
    "collision_torque_thresholds",
    "collision_force_thresholds",
)
_MOCK_Q = [-0.0059, -1.4723, 0.0059, -2.95, -0.0028, 1.6555, 0.8048]
_RT_DT = 0.001
_RT_BRAKE_ACCEL = 2.0
_RT_MAX_JERK = 200.0
_RT_KP = 10.0
_RT_KD = 25.0
# FR3 position-dependent velocity limit constants from libfranka/include/franka/rate_limiting.h.
_FR3_UPPER_VEL_PARAMS = (
    (2.62, 0.30, 12.0, 2.75010),
    (2.62, 0.20, 5.17, 1.79180),
    (2.62, 0.20, 7.00, 2.90650),
    (2.62, 0.30, 8.00, -0.1458),
    (5.26, 0.35, 34.0, 2.81010),
    (4.18, 0.35, 11.0, 4.52050),
    (5.26, 0.35, 34.0, 3.01960),
)
_FR3_LOWER_VEL_PARAMS = (
    (2.62, 0.30, 12.0, 2.750100),
    (2.62, 0.20, 5.17, 1.791800),
    (2.62, 0.20, 7.00, 2.906500),
    (2.62, 0.30, 8.00, 3.048100),
    (5.26, 0.35, 34.0, 2.810100),
    (4.18, 0.35, 11.0, -0.54092),
    (5.26, 0.35, 34.0, 3.019600),
)


def _fr3_velocity_bounds(q: list[float], v_max: list[float]) -> tuple[list[float], list[float]]:
    """Compute safe per-joint [lower, upper] velocity bounds at joint position ``q``."""
    lower = []
    upper = []
    eps = 0.005
    for qi, vm, (cap_u, bias_u, gain_u, pos_u), (cap_l, bias_l, gain_l, pos_l) in zip(
        q, v_max, _FR3_UPPER_VEL_PARAMS, _FR3_LOWER_VEL_PARAMS, strict=True
    ):
        u_lim = min(cap_u, max(0.0, -bias_u + math.sqrt(max(0.0, gain_u * (pos_u - qi))))) - eps
        l_lim = max(-cap_l, min(0.0, bias_l - math.sqrt(max(0.0, gain_l * (pos_l + qi))))) + eps
        upper.append(max(0.0, min(vm, u_lim)))
        lower.append(min(0.0, max(-vm, l_lim)))
    return lower, upper


def _step_realtime_servo(
    q_cmd: list[float],
    dq_cmd: list[float],
    ddq_cmd: list[float],
    target: list[float],
    v_max: list[float],
    *,
    stopping: bool = False,
    dt: float = _RT_DT,
    a_max: float = FR3_DEFAULT_JOINT_ACCELERATION,
    a_brake: float = _RT_BRAKE_ACCEL,
    j_max: float = _RT_MAX_JERK,
    kp: float = _RT_KP,
    kd: float = _RT_KD,
) -> tuple[list[float], list[float], list[float]]:
    """Advance one 1 kHz jerk-, acceleration-, and velocity-limited joint-position step."""
    v_lower, v_upper = _fr3_velocity_bounds(q_cmd, v_max)
    q_next = [0.0] * 7
    dq_next = [0.0] * 7
    ddq_next = [0.0] * 7
    max_da = j_max * dt
    brake_acceleration = min(a_brake, a_max)
    for i in range(7):
        if stopping:
            v_des = 0.0
        else:
            err = target[i] - q_cmd[i]
            v_lin = kp * err
            v_brk = math.sqrt(2.0 * brake_acceleration * abs(err))
            v_des = math.copysign(min(abs(v_lin), v_brk), err)
            v_des = max(v_lower[i], min(v_upper[i], v_des))
        a_des = max(-a_max, min(a_max, kd * (v_des - dq_cmd[i])))
        safe_max = min((j_max / a_max) * (v_upper[i] - dq_cmd[i]), a_max)
        safe_min = max((j_max / a_max) * (v_lower[i] - dq_cmd[i]), -a_max)
        if safe_min > safe_max:
            a_clamped = max(-a_max, min(a_max, a_des))
        else:
            a_clamped = max(safe_min, min(safe_max, a_des))
        da = a_clamped - ddq_cmd[i]
        acc = ddq_cmd[i] + max(-max_da, min(max_da, da))
        if safe_min <= safe_max:
            acc = max(safe_min, min(safe_max, acc))
        else:
            acc = max(-a_max, min(a_max, acc))
        vel = dq_cmd[i] + acc * dt
        ddq_next[i] = acc
        dq_next[i] = vel
        q_next[i] = q_cmd[i] + vel * dt
    return q_next, dq_next, ddq_next


def _mode_name(mode: Any) -> str:
    return getattr(mode, "name", str(mode))


def _make_async_configuration(sdk: Any, maximum_joint_velocities: list[float] | None, goal_tolerance: float):
    # Although the C++ Configuration comment promises a native default for
    # nullopt, Move::Request rejects it for variable-rate control in 0.21.3.
    # Resolve the plugin's None to published FR3 speeds, without derating.
    return sdk.AsyncPositionControlHandler.Configuration(
        maximum_joint_velocities=(
            list(maximum_joint_velocities)
            if maximum_joint_velocities is not None
            else list(FR3_MAX_JOINT_VELOCITIES)
        ),
        goal_tolerance=goal_tolerance,
    )


class _ArmSession:
    """SDK owner used only inside the worker; SDK injection is for offline tests."""

    def __init__(
        self,
        config: dict[str, Any],
        sdk: Any = None,
        clock: Any = time.monotonic,
        *,
        inline_realtime: bool = False,
    ):
        self.config = SimpleNamespace(**config)
        self._sdk = sdk
        self._clock = clock
        self._inline_realtime = inline_realtime
        self._robot = None
        self._model = None
        self._handler = None
        self._connected = False
        self._active = False
        self._needs_robot_reconnect = False
        self._fault: str | None = None
        self._last_command_at: float | None = None
        self._last_target: list[float] | None = None
        self._previous_target: list[float] | None = None
        self._completed_target: list[float] | None = None
        self._session_targets: deque[list[float]] = deque(maxlen=1024)
        self._mock_q = list(_MOCK_Q)
        self._rt_lock = threading.Lock()
        self._rt_thread: threading.Thread | None = None
        self._rt_started = threading.Event()
        self._rt_control: Any = None
        self._rt_v_max: list[float] = []
        self._rt_q_cmd: list[float] | None = None
        self._rt_dq_cmd: list[float] = [0.0] * 7
        self._rt_ddq_cmd: list[float] = [0.0] * 7
        self._rt_stopped_ticks = 0
        self._rt_stop_started_at: float | None = None
        self._rt_target: list[float] | None = None
        self._rt_latest_state: Any = None
        self._rt_stop_requested = False
        self._rt_error: str | None = None

    @property
    def _is_realtime(self) -> bool:
        return getattr(self.config, "control_mode", "realtime") == "realtime"

    @property
    def realtime_active(self) -> bool:
        return bool(
            self._active
            and not self.config.mock
            and self._is_realtime
            and self._rt_control is not None
        )

    def connect(self) -> None:
        if not self.config.mock:
            if self._sdk is None:
                import pylibfranka

                self._sdk = pylibfranka
            if self._is_realtime:
                if not hasattr(self._sdk, "JointPositions") or not hasattr(self._sdk, "ControllerMode"):
                    raise RuntimeError(
                        "Installed pylibfranka does not expose realtime JointPositions control"
                    )
            elif not hasattr(self._sdk, "AsyncPositionControlHandler"):
                raise RuntimeError("Install pylibfranka >= 0.21.3 for native async position control")
            realtime = self._sdk.RealtimeConfig
            self._robot = self._sdk.Robot(
                self.config.robot_ip,
                realtime.kEnforce if self.config.realtime else realtime.kIgnore,
            )
        self._read_raw()  # Verify transport only; never start a motion or recover here.
        self._needs_robot_reconnect = False
        self._connected = True

    def _reconnect_robot(self) -> None:
        if self.config.mock:
            return
        # pylibfranka 0.21.3 cannot reliably re-enter Move with a second
        # AsyncPositionControlHandler on the same Robot connection after a
        # completed/stopped async motion. Drop the old handle before opening
        # a fresh Robot transport (~7-8 ms on LAN).
        self._handler = None
        self._model = None
        self._robot = None
        realtime = self._sdk.RealtimeConfig
        self._robot = self._sdk.Robot(
            self.config.robot_ip,
            realtime.kEnforce if self.config.realtime else realtime.kIgnore,
        )
        self._needs_robot_reconnect = False

    def _read_raw(self) -> Any:
        if self.config.mock:
            from .cartesian import mock_kinematics

            pose, _ = mock_kinematics(self._mock_q)
            return SimpleNamespace(
                q=list(self._mock_q),
                q_d=list(self._mock_q),
                dq=[0.0] * 7,
                dq_d=[0.0] * 7,
                tau_J=[0.0] * 7,
                O_T_EE=pose.flatten(order="F").tolist(),
                F_T_EE=[1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0],
                robot_mode="Move" if self._active else "Idle",
                current_errors=False,
                last_motion_errors=False,
                control_command_success_rate=1.0 if self._active else 0.0,
                time=SimpleNamespace(to_sec=self._clock),
            )
        if self._active and not self.config.mock and self._is_realtime:
            with self._rt_lock:
                if self._rt_error is not None:
                    raise RuntimeError(self._rt_error)
                state = self._rt_latest_state
            if state is None:
                raise RuntimeError("Realtime 1 kHz servo has no robot state")
            return state
        return self._robot.read_once()

    @staticmethod
    def _state_error(state: Any) -> str | None:
        if bool(state.current_errors):
            return f"Robot reports errors: {state.current_errors}"
        mode = _mode_name(state.robot_mode)
        if mode not in ("Idle", "Move"):
            return f"Robot is not ready for position control (mode={mode})"
        return None

    def _check_state(self, state: Any) -> str | None:
        if len(state.q) != 7 or not all(math.isfinite(value) for value in state.q):
            raise RuntimeError("Robot returned invalid measured joint positions")
        reason = self._state_error(state)
        if reason:
            raise RuntimeError(reason)
        if self._active and not self.config.mock and self._is_realtime:
            with self._rt_lock:
                rt_error = self._rt_error
            if rt_error is not None:
                raise RuntimeError(rt_error)
            if self._inline_realtime:
                if self._rt_control is None:
                    raise RuntimeError("Realtime 1 kHz servo is no longer active")
            elif self._rt_thread is None or not self._rt_thread.is_alive():
                raise RuntimeError("Realtime 1 kHz servo thread exited unexpectedly")
            self._validate_desired_state(state)
            return "kTargetReached" if self._target_reached(state, self._last_target) else "kExecuting"
        if self._active and not self.config.mock:
            self._validate_desired_state(state)
            feedback = self._handler.get_target_feedback(state)
            if feedback.error_message is not None:
                raise RuntimeError(str(feedback.error_message))
            # 0.21.3 does not re-export TargetStatus from pylibfranka.__init__.
            if _mode_name(feedback.status) == "kAborted":
                raise RuntimeError("Native async position control was aborted")
            status = _mode_name(feedback.status)
            if _mode_name(state.robot_mode) == "Idle":
                priors = list(self._session_targets)[:-1]
                completed_prior = next(
                    (
                        prior
                        for prior in reversed(priors)
                        if prior != self._last_target
                        and self._at_exact_endpoint(state, prior)
                        and not self._at_exact_endpoint(state, self._last_target)
                    ),
                    None,
                )
                if completed_prior is not None:
                    # The preceding PTP can finish between read_once() and a
                    # subsequent UDP write (even if the same new target was sent
                    # more than once). That write succeeds locally but its new
                    # target may never be consumed by the completed controller.
                    # Only identify this race at a prior exact endpoint of the
                    # current session; loose tolerances would conflate small goals.
                    pending = list(self._last_target)
                    completed = list(completed_prior)
                    self.stop()
                    self._last_target = pending
                    self._completed_target = completed
                    # Reading state must not rearm motion. A subsequent explicit
                    # action can start a new session; stop() discards this target.
                    return "kIdle"
                # A completed PTP can end its Move session. Reusing its handler
                # can still report successful UDP writes without executing them.
                # Retire ownership on completion; a NEW action starts a new session.
                if status != "kTargetReached" or not self._target_reached(state, self._last_target):
                    q_d_err = (
                        math.dist(state.q_d, self._last_target)
                        if self._last_target is not None
                        else math.nan
                    )
                    dq_d_norm = math.hypot(*state.dq_d)
                    prior_err = (
                        min(math.dist(state.q_d, prior) for prior in priors) if priors else math.nan
                    )
                    raise RuntimeError(
                        "Native async motion became Idle before reaching its target "
                        f"(status={status}, q_d_err={q_d_err:.6g}, dq_d_norm={dq_d_norm:.6g}, "
                        f"min_prior_err={prior_err:.6g})"
                    )
                completed = list(self._last_target)
                self.stop()
                self._last_target = completed
                self._completed_target = list(completed)
            return status
        # The offline mock applies accepted targets immediately; it has no
        # trajectory generator whose progress could be reported separately.
        return "kTargetReached" if self._active else None

    @staticmethod
    def _validate_desired_state(state: Any) -> None:
        for name in ("q_d", "dq_d"):
            values = getattr(state, name)
            if len(values) != 7 or not all(math.isfinite(value) for value in values):
                raise RuntimeError(f"Robot returned invalid desired joint state {name}")

    def _target_reached(self, state: Any, target: list[float] | None) -> bool:
        if target is None or self._state_error(state) is not None:
            return False
        self._validate_desired_state(state)
        # Match the native feedback definition. This only classifies a previously
        # sent target, never clips or filters a distinct incoming action.
        return math.dist(state.q_d, target) < self.config.goal_tolerance and math.hypot(*state.dq_d) < 0.01

    @staticmethod
    def _at_exact_endpoint(state: Any, target: list[float] | None) -> bool:
        # This precision identifies a completed previous command, not a motion
        # limit or an action deadband. Desired state is validated by _check_state.
        return (
            target is not None
            and math.dist(state.q_d, target) < 1e-5
            and math.hypot(*state.dq_d) < 1e-5
        )

    def _read_checked_state(self) -> tuple[Any, str | None]:
        state = self._read_raw()
        if len(state.q) != 7 or not all(math.isfinite(value) for value in state.q):
            raise RuntimeError("Robot returned invalid measured joint positions")
        if self._active:
            target_status = self._check_state(state)
        elif self._last_target is not None and self._last_target != self._completed_target:
            target_status = "kIdle"
        else:
            target_status = "kTargetReached" if self._target_reached(state, self._completed_target) else None
        return state, target_status

    def _serialize_state(self, state: Any, target_status: str | None) -> dict[str, Any]:
        return {
            "q": list(state.q),
            "q_d": list(state.q_d),
            "dq": list(state.dq),
            "dq_d": list(state.dq_d),
            "tau_J": list(state.tau_J),
            "O_T_EE": list(state.O_T_EE),
            "robot_mode": _mode_name(state.robot_mode),
            "timestamp": float(state.time.to_sec()),
            "host_timestamp": time.time(),
            "current_errors": str(state.current_errors) if bool(state.current_errors) else "",
            # Historical errors are diagnostic, not a reason to reject a new
            # motion. The rate comes from RobotState, not UDP send success.
            "last_motion_errors": str(state.last_motion_errors) if bool(state.last_motion_errors) else "",
            "control_command_success_rate": float(state.control_command_success_rate),
            "active": self._active,
            "fault": self._fault,
            "last_joint_target": list(self._last_target) if self._last_target is not None else None,
            "target_status": target_status,
        }

    def get_state(self) -> dict[str, Any]:
        try:
            return self._serialize_state(*self._read_checked_state())
        except Exception as exc:
            self._latch_fault(str(exc))
            raise

    def get_kinematics(self) -> dict[str, Any]:
        """Return pose and base-frame EE Jacobian computed from one measured state.

        Both transforms and the 6x7 Jacobian are flat, column-major lists. The
        Jacobian uses the robot's configured F_T_EE; it requires no EE mutation.
        """
        try:
            if not self.config.mock and self._model is None:
                self._model = self._robot.load_model()
            state, target_status = self._read_checked_state()
            if self.config.mock:
                from .cartesian import mock_kinematics

                _, jacobian = mock_kinematics(state.q)
                jacobian = jacobian.flatten(order="F").tolist()
            else:
                # 0.21.3's one-argument overload selects kEndEffector. Despite
                # its docstring, it returns 42 column-major scalars, not a matrix.
                jacobian = list(self._model.zero_jacobian(state))
            result = self._serialize_state(state, target_status)
            result["F_T_EE"] = list(state.F_T_EE)
            result["jacobian"] = jacobian
            for field, size in (("O_T_EE", 16), ("F_T_EE", 16), ("jacobian", 42)):
                values = result[field]
                if len(values) != size or not all(math.isfinite(value) for value in values):
                    raise RuntimeError(f"Robot returned invalid {field} kinematics")
            return result
        except Exception as exc:
            self._latch_fault(str(exc))
            raise

    def step_realtime(self) -> bool:
        """Execute one 1 kHz readOnce -> rate-limited step -> writeOnce cycle.

        Returns True while the realtime session remains active, False once finished.
        """
        if self._rt_control is None:
            return False
        try:
            robot_state, _duration = self._rt_control.readOnce()
            starting = self._rt_q_cmd is None
            with self._rt_lock:
                self._rt_latest_state = robot_state
                target = self._rt_target
                stopping = self._rt_stop_requested
                last_cmd_at = self._last_command_at
            if starting:
                self._rt_started.set()
            if not stopping and last_cmd_at is not None:
                if self._clock() - last_cmd_at > self.config.command_timeout:
                    stopping = True
                    with self._rt_lock:
                        self._rt_error = (
                            f"Command watchdog expired after {self.config.command_timeout:g} seconds"
                        )
                        self._rt_stop_requested = True
            # FCI may extrapolate during a missed cycle. It checks the next
            # setpoint against these reported derivatives on its 1 ms grid.
            goal = robot_state.q_d if target is None else target
            self._rt_q_cmd, self._rt_dq_cmd, self._rt_ddq_cmd = _step_realtime_servo(
                robot_state.q_d,
                robot_state.dq_d,
                robot_state.ddq_d,
                goal,
                self._rt_v_max,
                stopping=stopping,
                a_max=self.config.maximum_joint_acceleration,
            )
            cmd = self._sdk.JointPositions(self._rt_q_cmd)
            if stopping:
                if self._rt_stop_started_at is None:
                    self._rt_stop_started_at = self._clock()
                if (
                    max(abs(v) for v in self._rt_dq_cmd) < 1e-5
                    and max(abs(a) for a in self._rt_ddq_cmd) < 1e-3
                    and max(abs(v) for v in robot_state.dq_d) < 1e-4
                ):
                    self._rt_stopped_ticks += 1
                else:
                    self._rt_stopped_ticks = 0
                if self._rt_stopped_ticks >= 10 or (self._clock() - self._rt_stop_started_at) >= 1.5:
                    cmd.motion_finished = True
                    self._rt_control.writeOnce(cmd)
                    self._rt_control = None
                    return False
            self._rt_control.writeOnce(cmd)
            return True
        except Exception as exc:
            with self._rt_lock:
                if self._rt_error is None:
                    self._rt_error = str(exc)
            self._rt_started.set()
            self._rt_control = None
            return False

    def _realtime_servo_loop(self) -> None:
        try:
            self._rt_control = self._robot.start_joint_position_control(
                self._sdk.ControllerMode.JointImpedance
            )
            while self.step_realtime():
                pass
        except Exception as exc:
            with self._rt_lock:
                if self._rt_error is None:
                    self._rt_error = str(exc)
            self._rt_started.set()
        finally:
            self._rt_control = None

    def _start_realtime_servo(self, initial_target: list[float]) -> None:
        base_v = self.config.maximum_joint_velocities or FR3_MAX_JOINT_VELOCITIES
        self._rt_v_max = [
            min(float(v), 0.85 * limit)
            for v, limit in zip(base_v, FR3_MAX_JOINT_VELOCITIES, strict=True)
        ]
        self._rt_q_cmd = None
        self._rt_dq_cmd = [0.0] * 7
        self._rt_ddq_cmd = [0.0] * 7
        self._rt_stopped_ticks = 0
        self._rt_stop_started_at = None
        with self._rt_lock:
            self._rt_target = list(initial_target)
            self._rt_latest_state = None
            self._rt_stop_requested = False
            self._rt_error = None
        self._rt_started.clear()
        if self._inline_realtime:
            self._rt_control = self._robot.start_joint_position_control(
                self._sdk.ControllerMode.JointImpedance
            )
            self.step_realtime()
            with self._rt_lock:
                rt_error = self._rt_error
            if rt_error is not None:
                raise RuntimeError(rt_error)
            return
        self._rt_thread = threading.Thread(
            target=self._realtime_servo_loop,
            daemon=True,
            name="franka-rt-1khz",
        )
        self._rt_thread.start()
        if not self._rt_started.wait(timeout=5.0):
            raise TimeoutError("Realtime 1 kHz servo thread did not start within 5s")
        with self._rt_lock:
            rt_error = self._rt_error
        if rt_error is not None:
            raise RuntimeError(rt_error)

    def _configure(self, initial_target: list[float] | None = None) -> None:
        self._previous_target = None
        self._completed_target = None
        self._session_targets.clear()
        if self.config.mock:
            self._active = True
            return
        if not self._is_realtime and self._needs_robot_reconnect:
            self._reconnect_robot()
        if self.config.joint_impedance is not None:
            self._robot.set_joint_impedance(self.config.joint_impedance)
        if self.config.collision_torque_thresholds is not None:
            torques = self.config.collision_torque_thresholds
            forces = self.config.collision_force_thresholds
            self._robot.set_collision_behavior(torques, torques, forces, forces)
        # Mark ownership before configure so failed startup also attempts StopMove.
        self._active = True
        if self._is_realtime:
            self._start_realtime_servo(initial_target or list(self._robot.read_once().q_d))
            return
        handler_type = self._sdk.AsyncPositionControlHandler
        configuration = _make_async_configuration(
            self._sdk,
            self.config.maximum_joint_velocities,
            self.config.goal_tolerance,
        )
        result = handler_type.configure(self._robot, configuration)
        self._handler = result.handler
        if result.error_message is not None or self._handler is None:
            raise RuntimeError(result.error_message or "Async position control returned no handler")
        # Refresh Robot::Impl::message_id_ from the newly started Move session
        # before the first UDP writeOnce() in set_joint_position_target().
        self._robot.read_once()

    def _check_writable(self) -> None:
        if self.config.read_only:
            raise PermissionError("Franka is connected in read_only mode")
        if self._fault is not None:
            raise RuntimeError(f"Franka control fault is latched: {self._fault}; recover or reconnect")

    def send_target(self, target: list[float]) -> list[float]:
        self._check_writable()
        if len(target) != 7 or any(isinstance(v, bool) or not math.isfinite(v) for v in target):
            raise ValueError("Joint target must contain seven finite numbers in radians")
        lower, upper = self.config.joint_lower_limits, self.config.joint_upper_limits
        if lower is not None and any(
            not lo <= value <= hi for value, lo, hi in zip(target, lower, upper, strict=True)
        ):
            raise ValueError("Joint target is outside the configured FR3 position limits")
        # The real SDK rejects targets outside the connected robot's limits. The
        # offline mock needs a nominal range to emulate that rejection itself.
        if self.config.mock and any(
            not lo <= value <= hi
            for value, lo, hi in zip(target, MOCK_JOINT_LOWER, MOCK_JOINT_UPPER, strict=True)
        ):
            raise ValueError("Joint target is outside the mock FR3 position limits")
        try:
            state = self._read_raw()
            self._check_state(state)
            relative = self.config.max_relative_target
            accepted = [float(value) for value in target]
            if relative is not None:
                intervals = [(q - relative, q + relative) for q in state.q]
                if lower is not None:
                    intervals = [
                        (max(lo, left), min(hi, right))
                        for (left, right), lo, hi in zip(intervals, lower, upper, strict=True)
                    ]
                if any(lo > hi for lo, hi in intervals):
                    raise RuntimeError("Measured joints are too far outside the configured limits")
                accepted = [
                    float(max(lo, min(hi, value))) for value, (lo, hi) in zip(target, intervals, strict=True)
                ]
            if (
                not self._active
                and accepted == self._completed_target
                and _mode_name(state.robot_mode) == "Idle"
                and self._target_reached(state, accepted)
            ):
                # Holding the exact completed target does not open another PTP
                # session. Even a tiny distinct target still goes to the SDK.
                self._last_target = list(accepted)
                self._last_command_at = self._clock()
                return accepted
            if (
                self._active
                and self._last_target is not None
                and accepted != self._last_target
            ):
                previous_target = list(self._last_target)
            elif self._active:
                previous_target = self._previous_target
            else:
                previous_target = None
            if not self._active:
                self._last_command_at = self._clock()
                self._configure(initial_target=accepted)
            if self.config.mock:
                self._mock_q = list(accepted)
            elif self._is_realtime:
                with self._rt_lock:
                    if self._rt_error is not None:
                        raise RuntimeError(self._rt_error)
                    self._rt_target = list(accepted)
                    self._last_command_at = self._clock()
            else:
                command = self._sdk.AsyncPositionControlHandler.JointPositionTarget(joint_positions=accepted)
                result = self._handler.set_joint_position_target(command)
                if not result.was_successful or result.error_message is not None:
                    raise RuntimeError(result.error_message or "Native joint target was rejected")
            self._previous_target = previous_target
            self._last_target = list(accepted)
            if not self._session_targets or self._session_targets[-1] != accepted:
                self._session_targets.append(list(accepted))
            self._last_command_at = self._clock()
            return accepted
        except Exception as exc:
            self._latch_fault(str(exc))
            raise

    def hold(self) -> list[float]:
        self._check_writable()
        target = self._last_target if self._last_target is not None else list(self._read_raw().q)
        return self.send_target(target)

    def stop(self) -> None:
        if not self._active:
            self._last_command_at = None
            self._last_target = None
            self._previous_target = None
            self._completed_target = None
            self._session_targets.clear()
            return
        failures = []
        try:
            if not self.config.mock:
                if self._is_realtime:
                    with self._rt_lock:
                        self._rt_stop_requested = True
                    if self._inline_realtime:
                        while self._rt_control is not None:
                            self.step_realtime()
                        need_hard_stop = False
                    else:
                        thread = self._rt_thread
                        if thread is not None:
                            thread.join(timeout=2.0)
                        need_hard_stop = thread is not None and thread.is_alive()
                    with self._rt_lock:
                        rt_error = self._rt_error
                    if need_hard_stop or rt_error is not None:
                        try:
                            self._robot.stop()
                        except Exception as exc:
                            failures.append(f"robot.stop: {exc}")
                        if not self._inline_realtime:
                            thread = self._rt_thread
                            if thread is not None and thread.is_alive():
                                thread.join(timeout=1.0)
                                if thread.is_alive():
                                    failures.append("realtime servo thread did not terminate")
                else:
                    if self._handler is not None:
                        try:
                            self._handler.stop_control()
                        except Exception as exc:
                            failures.append(f"stop_control: {exc}")
                    # stop_control() swallows C++ exceptions in 0.21.3. Always issue
                    # the separate StopMove service; absence of an exception is its ACK.
                    try:
                        self._robot.stop()
                    except Exception as exc:
                        failures.append(f"robot.stop: {exc}")
        finally:
            self._handler = None
            self._rt_control = None
            self._rt_thread = None
            self._rt_q_cmd = None
            self._rt_dq_cmd = [0.0] * 7
            self._rt_ddq_cmd = [0.0] * 7
            self._rt_stopped_ticks = 0
            self._rt_stop_started_at = None
            with self._rt_lock:
                self._rt_latest_state = None
                self._rt_target = None
                self._rt_stop_requested = False
                self._rt_error = None
            self._active = False
            if not self.config.mock and not self._is_realtime:
                self._needs_robot_reconnect = True
            self._last_command_at = None
            self._last_target = None
            self._previous_target = None
            self._completed_target = None
            self._session_targets.clear()
        if failures:
            self._fault = "Physical stop could not be confirmed: " + "; ".join(failures)
            raise RuntimeError(self._fault)

    def _latch_fault(self, reason: str) -> None:
        self._fault = reason
        try:
            self.stop()
        except Exception as exc:
            self._fault = f"{reason}; {exc}"

    def check_watchdog(self) -> None:
        if self._active and not self.config.mock and self._is_realtime:
            with self._rt_lock:
                rt_error = self._rt_error
            if rt_error is not None:
                self._latch_fault(rt_error)
                return
        if self._active and self._last_command_at is not None:
            if self._clock() - self._last_command_at > self.config.command_timeout:
                self._latch_fault(f"Command watchdog expired after {self.config.command_timeout:g} seconds")

    def recover(self) -> None:
        if self.config.read_only:
            raise PermissionError("Error recovery is disabled in read_only mode")
        self.stop()
        try:
            if not self.config.mock:
                self._robot.automatic_error_recovery()
            state = self._read_raw()
            reason = self._state_error(state)
            if reason:
                raise RuntimeError(reason)
        except Exception as exc:
            self._latch_fault(str(exc))
            raise
        self._fault = None
        self._last_target = None

    def disconnect(self) -> None:
        try:
            self.stop()
        finally:
            self._model = None
            self._robot = None
            self._connected = False


def _arm_worker(connection: Any, config: dict[str, Any]) -> None:
    session = _ArmSession(config, inline_realtime=True)
    try:
        try:
            session.connect()
            connection.send((0, True, None))
        except Exception as exc:
            connection.send((0, False, (type(exc).__name__, str(exc))))
            return
        operations = {
            name: getattr(session, name)
            for name in (
                "get_state",
                "get_kinematics",
                "send_target",
                "hold",
                "stop",
                "recover",
                "disconnect",
            )
        }
        interval = min(0.02, config["command_timeout"] / 4)

        def handle_one() -> bool:
            sequence, operation, payload = connection.recv()
            session.check_watchdog()
            try:
                if operation == "send_target":
                    result = operations[operation](payload)
                else:
                    result = operations[operation]()
                connection.send((sequence, True, result))
            except Exception as exc:
                connection.send((sequence, False, (type(exc).__name__, str(exc))))
            return operation == "disconnect"

        while True:
            if session.realtime_active:
                session.step_realtime()
                session.check_watchdog()
                disconnected = False
                while connection.poll(0):
                    if handle_one():
                        disconnected = True
                        break
                if disconnected:
                    break
                continue
            session.check_watchdog()
            if not connection.poll(interval):
                continue
            if handle_one():
                break
    except (EOFError, BrokenPipeError, OSError):
        pass
    finally:
        try:
            session.disconnect()
        except Exception:
            pass  # Parent already receives explicit stop failures through RPC.
        connection.close()


class ArmBackend:
    """Serial RPC client; real and mock arms both exercise the spawn worker."""

    def __init__(self, config: FrankaRobotConfig):
        self.config = config
        self._connection = None
        self._process = None
        self._connected = False
        self._sequence = 0
        self._lock = threading.RLock()

    @property
    def is_connected(self) -> bool:
        return bool(self._connected and self._process is not None and self._process.is_alive())

    def connect(self) -> None:
        with self._lock:
            if self.is_connected:
                raise RuntimeError("Franka arm is already connected")
            self._cleanup()
            context = mp.get_context("spawn")
            parent, child = context.Pipe()
            self._connection = parent
            values = {name: getattr(self.config, name) for name in _CONFIG_FIELDS}
            self._process = context.Process(target=_arm_worker, args=(child, values), daemon=True)
            try:
                self._process.start()
                child.close()
                self._decode(self._receive(0))
                self._connected = True
            except BaseException:
                child.close()
                self._cleanup()
                raise

    def _receive(self, sequence: int) -> Any:
        if not self._connection.poll(self.config.connection_timeout):
            raise TimeoutError(
                "Franka worker did not respond; physical stop is unconfirmed. "
                "Check the robot and its user stop before reconnecting."
            )
        response_sequence, success, payload = self._connection.recv()
        if response_sequence != sequence:
            raise RuntimeError("Franka worker RPC sequence mismatch")
        return success, payload

    @staticmethod
    def _decode(response: tuple[bool, Any]) -> Any:
        success, payload = response
        if not success:
            kind, message = payload
            error_type = {
                "ValueError": ValueError,
                "PermissionError": PermissionError,
                "TimeoutError": TimeoutError,
            }.get(kind, RuntimeError)
            raise error_type(message)
        return payload

    def _rpc(self, operation: str, payload: Any = None) -> Any:
        with self._lock:
            if not self.is_connected:
                raise RuntimeError("Franka arm is not connected")
            self._sequence += 1
            try:
                self._connection.send((self._sequence, operation, payload))
                response = self._receive(self._sequence)
            except (TimeoutError, EOFError, BrokenPipeError, OSError):
                self._cleanup()
                raise
            return self._decode(response)

    def _cleanup(self) -> None:
        self._connected = False
        if self._connection is not None:
            self._connection.close()
            self._connection = None
        process, self._process = self._process, None
        if process is not None and process.pid is not None:
            process.join(timeout=0.3)
            if process.is_alive():
                process.terminate()
                process.join(timeout=1.0)
            if process.is_alive():
                process.kill()
                process.join(timeout=1.0)
            if not process.is_alive():
                process.close()

    def get_state(self) -> dict[str, Any]:
        return self._rpc("get_state")

    def get_kinematics(self) -> dict[str, Any]:
        return self._rpc("get_kinematics")

    def send_target(self, target: list[float]) -> list[float]:
        return self._rpc("send_target", list(target))

    def hold(self) -> list[float]:
        return self._rpc("hold")

    def stop(self) -> None:
        self._rpc("stop")

    def recover(self) -> None:
        self._rpc("recover")

    def disconnect(self) -> None:
        with self._lock:
            try:
                if self.is_connected:
                    self._rpc("disconnect")
            finally:
                self._cleanup()
