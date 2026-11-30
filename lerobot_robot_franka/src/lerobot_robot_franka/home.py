"""Move Franka FR3 smoothly to a safe home joint pose."""

from __future__ import annotations

import argparse
import json
import math
import signal
import sys
import time
from collections.abc import Sequence
from dataclasses import fields, replace
from pathlib import Path
from typing import Any

from .config_franka import FR3_DEFAULT_HOME_Q, FR3_MAX_JOINT_VELOCITIES, JOINT_NAMES, FrankaRobotConfig
from .franka import FrankaRobot


def _positive_float(value: str) -> float:
    number = float(value)
    if not math.isfinite(number) or number <= 0:
        raise argparse.ArgumentTypeError("must be finite and positive")
    return number


def _nonnegative_float(value: str) -> float:
    number = float(value)
    if not math.isfinite(number) or number < 0:
        raise argparse.ArgumentTypeError("must be finite and nonnegative")
    return number


def _parse_joints(raw: str | Sequence[float]) -> list[float]:
    if isinstance(raw, str):
        text = raw.strip()
        if text.startswith("["):
            parsed = json.loads(text)
        else:
            parsed = [float(part.strip()) for part in text.split(",") if part.strip()]
    else:
        parsed = list(raw)
    if not isinstance(parsed, list) or len(parsed) != 7:
        raise ValueError("home joints must contain exactly 7 values in radians")
    joints: list[float] = []
    for value in parsed:
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            raise ValueError("all home joint values must be finite numbers")
        joints.append(float(value))
    return joints


def _coerce_cli_value(raw: str) -> Any:
    lowered = raw.lower()
    if lowered == "true":
        return True
    if lowered == "false":
        return False
    if lowered in {"none", "null"}:
        return None
    try:
        return json.loads(raw)
    except json.JSONDecodeError:
        return raw


def _apply_robot_overrides(robot_dict: dict[str, Any], extra_args: Sequence[str]) -> None:
    """Apply ``--robot.<field>=<val>`` CLI overrides."""
    index = 0
    while index < len(extra_args):
        token = extra_args[index]
        if not token.startswith("--robot."):
            raise ValueError(f"Unrecognized argument: {token}")
        if "=" in token:
            flag, raw_value = token.split("=", 1)
            index += 1
        else:
            if index + 1 >= len(extra_args):
                raise ValueError(f"Missing value for argument: {token}")
            flag, raw_value = token, extra_args[index + 1]
            index += 2
        key = flag[len("--robot.") :]
        value = _coerce_cli_value(raw_value)
        if key == "calibration_dir" and isinstance(value, str):
            value = Path(value)
        robot_dict[key] = value


def _filter_dataclass_kwargs(raw: dict[str, Any]) -> dict[str, Any]:
    valid = {f.name for f in fields(FrankaRobotConfig)}
    unknown = sorted(set(raw) - valid)
    if unknown:
        raise ValueError(f"Unknown franka config field(s): {unknown}")
    cleaned = dict(raw)
    if "calibration_dir" in cleaned and isinstance(cleaned["calibration_dir"], str):
        cleaned["calibration_dir"] = Path(cleaned["calibration_dir"])
    return cleaned


def _load_robot_config(
    *,
    config_path: Path | None,
    robot_ip: str | None,
    mock: bool,
    no_gripper: bool,
    extra_args: Sequence[str],
) -> FrankaRobotConfig:
    robot_dict: dict[str, Any] = {}
    if config_path is not None:
        raw_cfg = json.loads(config_path.read_text(encoding="utf-8"))
        if not isinstance(raw_cfg, dict):
            raise ValueError("Config file must contain a JSON object")
        robot_dict = dict(raw_cfg.get("robot") or {})
        robot_type = robot_dict.pop("type", "franka")
        if robot_type != "franka":
            raise ValueError(f"Expected robot.type='franka', got {robot_type!r}")

    _apply_robot_overrides(robot_dict, extra_args)
    robot_dict.pop("type", None)
    # Homing never opens cameras; ignore raw camera dicts from record/rollout configs.
    robot_dict.pop("cameras", None)

    if robot_ip is not None:
        robot_dict["robot_ip"] = robot_ip
    if mock:
        robot_dict["mock"] = True
    if no_gripper:
        robot_dict["use_gripper"] = False
    if "connection_timeout" not in robot_dict:
        robot_dict["connection_timeout"] = 15.0
    if "command_timeout" not in robot_dict:
        robot_dict["command_timeout"] = 2.0

    return FrankaRobotConfig(**_filter_dataclass_kwargs(robot_dict))


def home_franka(
    robot_cfg: FrankaRobotConfig,
    *,
    target_q: Sequence[float] = FR3_DEFAULT_HOME_Q,
    gripper_width: float = 0.08,
    keep_gripper: bool = False,
    max_velocity: float = 0.2,
    timeout_s: float = 30.0,
    fps: float = 30.0,
    tolerance_rad: float = 0.02,
    max_gap_rad: float | None = None,
) -> dict[str, Any]:
    """Move Franka FR3 smoothly via cosine joint interpolation to ``target_q``."""
    target_vec = _parse_joints(list(target_q))
    for name, value in (
        ("max_velocity", max_velocity),
        ("timeout_s", timeout_s),
        ("fps", fps),
        ("tolerance_rad", tolerance_rad),
    ):
        if isinstance(value, bool) or not math.isfinite(value) or value <= 0:
            raise ValueError(f"{name} must be finite and positive")
    if isinstance(gripper_width, bool) or not math.isfinite(gripper_width) or gripper_width < 0:
        raise ValueError("gripper_width must be finite and nonnegative")
    if max_gap_rad is not None and (
        isinstance(max_gap_rad, bool) or not math.isfinite(max_gap_rad) or max_gap_rad <= 0
    ):
        raise ValueError("max_gap_rad must be finite and positive")
    if robot_cfg.read_only:
        raise RuntimeError("Franka robot cannot move to home in read_only mode")

    base_velocities = robot_cfg.maximum_joint_velocities or list(FR3_MAX_JOINT_VELOCITIES)
    home_velocities = [min(float(max_velocity), float(v)) for v in base_velocities]
    home_cfg = replace(
        robot_cfg,
        cameras={},
        max_relative_target=None,
        maximum_joint_velocities=home_velocities,
        connection_timeout=max(float(robot_cfg.connection_timeout), 15.0),
        command_timeout=max(float(robot_cfg.command_timeout), 2.0),
        gripper_mode="move",
        gripper_binarize=False,
        clamp_gripper_width=True,
    )
    if gripper_width > home_cfg.gripper_max_width:
        raise ValueError(
            f"gripper_width={gripper_width} exceeds gripper_max_width={home_cfg.gripper_max_width}"
        )

    robot = FrankaRobot(home_cfg)
    interrupted = False
    prev_sigterm = signal.getsignal(signal.SIGTERM)

    def _on_sigterm(_signum: int, _frame: Any) -> None:
        nonlocal interrupted
        interrupted = True
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, _on_sigterm)

    started = time.monotonic()
    period = min(1.0 / fps, home_cfg.command_timeout / 3.0)
    try:
        robot.connect(calibrate=False)
        state = robot.get_robot_state()
        if state.get("fault") or state.get("current_errors"):
            raise RuntimeError(f"FR3 is not error-free: {state.get('fault') or state['current_errors']}")
        if state["robot_mode"] != "Idle":
            raise RuntimeError(f"FR3 must be Idle before homing, got mode={state['robot_mode']}")

        q_start = list(state["q"])
        initial_gap = max(abs(q - goal) for q, goal in zip(q_start, target_vec, strict=True))
        if max_gap_rad is not None and initial_gap > max_gap_rad:
            raise RuntimeError(
                f"Initial joint gap {initial_gap:.4f} rad exceeds max_gap={max_gap_rad:.4f} rad"
            )

        gripper_target: float | None = None
        if home_cfg.use_gripper:
            gripper_state = state["gripper"]
            max_width = float(gripper_state["max_width"])
            if keep_gripper:
                current_width = float(gripper_state["width"])
                gripper_target = min(max(0.0, current_width), home_cfg.gripper_max_width, max_width)
            else:
                gripper_target = min(float(gripper_width), home_cfg.gripper_max_width, max_width)

        def _build_action(q_vec: Sequence[float]) -> dict[str, float]:
            action = dict(zip(JOINT_NAMES, (float(v) for v in q_vec), strict=True))
            if gripper_target is not None:
                action["gripper.pos"] = gripper_target
            return action

        if initial_gap > 1e-4:
            # Cosine ramp keeps start and end velocity at zero and peak <= max_velocity.
            duration_s = max(0.5, (math.pi * 0.5) * initial_gap / max_velocity)
            steps = max(2, int(math.ceil(duration_s / period)))
            for step in range(1, steps + 1):
                tick = time.monotonic()
                if interrupted or tick - started >= timeout_s:
                    raise TimeoutError(
                        f"FR3 home move timed out after {timeout_s:g}s during interpolation"
                    )
                alpha = 0.5 * (1.0 - math.cos(math.pi * step / steps))
                q_cmd = [q0 + alpha * (q1 - q0) for q0, q1 in zip(q_start, target_vec, strict=True)]
                robot.send_action(_build_action(q_cmd))
                elapsed_step = time.monotonic() - tick
                remaining = timeout_s - (time.monotonic() - started)
                time.sleep(max(0.0, min(period - elapsed_step, remaining)))
        else:
            robot.send_action(_build_action(target_vec))

        idle_since: float | None = None
        joint_error = initial_gap
        while True:
            tick = time.monotonic()
            if interrupted or tick - started >= timeout_s:
                raise TimeoutError(
                    f"FR3 home move timed out after {timeout_s:g}s (max joint error={joint_error:.4f} rad)"
                )

            state = robot.get_robot_state()
            if state.get("fault") or state.get("current_errors"):
                err = state.get("fault") or state["current_errors"]
                raise RuntimeError(f"FR3 fault during homing: {err}")
            if state["robot_mode"] not in ("Idle", "Move"):
                raise RuntimeError(f"Unexpected FR3 mode during homing: {state['robot_mode']}")

            joint_error = max(abs(q - goal) for q, goal in zip(state["q"], target_vec, strict=True))
            desired_error = math.dist(state["q_d"], target_vec)
            desired_speed = math.hypot(*state["dq_d"])
            measured_speed = max(abs(v) for v in state["dq"])
            desired_reached = (
                state["target_status"] == "kTargetReached"
                and desired_error < home_cfg.goal_tolerance
                and desired_speed < 0.01
            )
            gripper_done = True
            if gripper_target is not None and not keep_gripper:
                gripper_done = not bool(state["gripper"].get("moving", False))

            if desired_reached and joint_error <= tolerance_rad and measured_speed <= 0.02 and gripper_done:
                break

            now = time.monotonic()
            if not state["active"]:
                if state["target_status"] == "kTargetReached":
                    idle_since = now if idle_since is None else idle_since
                    if measured_speed <= 0.02 and now - idle_since >= 0.3:
                        raise RuntimeError(
                            f"FR3 reached desired target and returned to Idle, but measured error "
                            f"{joint_error:.4f} rad exceeds tolerance {tolerance_rad:.4f} rad"
                        )
                else:
                    raise RuntimeError("FR3 stopped before reaching the home target")
            else:
                idle_since = None
                robot.hold()

            time.sleep(max(0.0, min(period - (time.monotonic() - tick), timeout_s - (now - started))))

        final_state = robot.get_robot_state()
        return {
            "status": "homed",
            "initial_gap_rad": initial_gap,
            "final_joint_error_rad": joint_error,
            "elapsed_s": time.monotonic() - started,
            "target": target_vec,
            "final_q": list(final_state["q"]),
            "gripper_target": gripper_target,
        }
    finally:
        signal.signal(signal.SIGTERM, prev_sigterm)
        if robot.is_connected:
            try:
                if not home_cfg.read_only:
                    robot.stop()
            finally:
                robot.disconnect()


def _parser() -> argparse.ArgumentParser:
    default_joints_str = ", ".join(f"{v:.4f}" for v in FR3_DEFAULT_HOME_Q)
    parser = argparse.ArgumentParser(
        description=(
            "Move Franka FR3 slowly and smoothly to its home joint pose "
            f"(default: [{default_joints_str}] rad)."
        )
    )
    parser.add_argument(
        "--config_path",
        "--config",
        dest="config_path",
        type=Path,
        default=None,
        help="Optional LeRobot JSON config file containing a 'robot' block",
    )
    parser.add_argument(
        "--robot-ip",
        type=str,
        default=None,
        help="FR3 controller IP address (default: 172.16.0.2)",
    )
    parser.add_argument(
        "--joints",
        type=_parse_joints,
        default=list(FR3_DEFAULT_HOME_Q),
        help="7 target joint angles in rad as JSON list or comma-separated floats",
    )
    parser.add_argument(
        "--gripper-width",
        type=_nonnegative_float,
        default=0.08,
        help="Target gripper opening width in meters (default: 0.08)",
    )
    parser.add_argument(
        "--no-gripper",
        action="store_true",
        help="Do not connect to or command the Franka Hand gripper",
    )
    parser.add_argument(
        "--keep-gripper",
        action="store_true",
        help="Keep the current gripper opening instead of moving to --gripper-width",
    )
    parser.add_argument(
        "--max-velocity",
        type=_positive_float,
        default=0.2,
        help="Maximum FR3 joint speed during homing in rad/s (default: 0.2)",
    )
    parser.add_argument(
        "--timeout",
        type=_positive_float,
        default=30.0,
        help="Homing timeout in seconds (default: 30.0)",
    )
    parser.add_argument(
        "--fps",
        type=_positive_float,
        default=30.0,
        help="Trajectory streaming and state polling rate in Hz (default: 30.0)",
    )
    parser.add_argument(
        "--tolerance",
        type=_positive_float,
        default=0.02,
        help="Measured joint arrival tolerance in rad (default: 0.02)",
    )
    parser.add_argument(
        "--max-gap",
        type=_positive_float,
        default=None,
        help="Optional maximum allowed initial joint gap in rad before moving",
    )
    parser.add_argument(
        "--mock",
        action="store_true",
        help="Use software mock arm/gripper without connecting to physical hardware",
    )
    return parser


def _normalize_argv(argv: Sequence[str] | None) -> list[str] | None:
    if argv is None:
        raw = list(sys.argv[1:])
    else:
        raw = list(argv)
    normalized: list[str] = []
    index = 0
    while index < len(raw):
        token = raw[index]
        if token == "--joints" and index + 1 < len(raw):
            # Join with '=' so negative-leading joint values are not misread as option flags by argparse.
            normalized.append(f"--joints={raw[index + 1]}")
            index += 2
            continue
        normalized.append(token)
        index += 1
    return normalized


def main(argv: list[str] | None = None) -> int:
    parser = _parser()
    args, extra = parser.parse_known_args(_normalize_argv(argv))
    try:
        robot_cfg = _load_robot_config(
            config_path=args.config_path,
            robot_ip=args.robot_ip,
            mock=args.mock,
            no_gripper=args.no_gripper,
            extra_args=extra,
        )
        summary = home_franka(
            robot_cfg,
            target_q=args.joints,
            gripper_width=args.gripper_width,
            keep_gripper=args.keep_gripper,
            max_velocity=args.max_velocity,
            timeout_s=args.timeout,
            fps=args.fps,
            tolerance_rad=args.tolerance,
            max_gap_rad=args.max_gap,
        )
    except KeyboardInterrupt:
        print("Franka home move interrupted.", file=sys.stderr)
        return 130
    except Exception as error:
        print(f"Franka home move failed: {error}", file=sys.stderr)
        return 1
    print(json.dumps(summary, sort_keys=True), flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
