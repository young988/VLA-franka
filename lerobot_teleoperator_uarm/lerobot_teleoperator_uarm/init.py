"""Move Franka FR3 slowly to the calibrated U-Arm pose before teleoperation or recording."""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from collections.abc import Sequence
from dataclasses import fields, replace
from pathlib import Path
from typing import Any

from .config_uarm import UArmConfig
from .uarm import UArm


def _positive_float(value: str) -> float:
    number = float(value)
    if not math.isfinite(number) or number <= 0:
        raise argparse.ArgumentTypeError("must be finite and positive")
    return number


def _positive_int(value: str) -> int:
    number = int(value)
    if number <= 0:
        raise argparse.ArgumentTypeError("must be a positive integer")
    return number


def _coerce_cli_value(raw: str) -> Any:
    lowered = raw.lower()
    if lowered == "true":
        return True
    if lowered == "false":
        return False
    if lowered == "none" or lowered == "null":
        return None
    try:
        return json.loads(raw)
    except json.JSONDecodeError:
        return raw


def _apply_overrides(
    teleop_dict: dict[str, Any],
    robot_dict: dict[str, Any],
    extra_args: Sequence[str],
) -> None:
    """Apply ``--teleop.<field>=<val>`` or ``--robot.<field>=<val>`` CLI overrides."""
    index = 0
    while index < len(extra_args):
        token = extra_args[index]
        if not token.startswith(("--teleop.", "--robot.")):
            raise ValueError(f"Unrecognized argument: {token}")
        if "=" in token:
            flag, raw_value = token.split("=", 1)
            index += 1
        else:
            if index + 1 >= len(extra_args):
                raise ValueError(f"Missing value for argument: {token}")
            flag, raw_value = token, extra_args[index + 1]
            index += 2
        section, key = flag[2:].split(".", 1)
        target = teleop_dict if section == "teleop" else robot_dict
        value = _coerce_cli_value(raw_value)
        if key == "calibration_dir" and isinstance(value, str):
            value = Path(value)
        target[key] = value


def _filter_dataclass_kwargs(cls: type, raw: dict[str, Any], label: str) -> dict[str, Any]:
    valid = {f.name for f in fields(cls)}
    unknown = sorted(set(raw) - valid)
    if unknown:
        raise ValueError(f"Unknown {label} config field(s): {unknown}")
    cleaned = dict(raw)
    if "calibration_dir" in cleaned and isinstance(cleaned["calibration_dir"], str):
        cleaned["calibration_dir"] = Path(cleaned["calibration_dir"])
    return cleaned


def _load_configs(
    config_path: Path | None,
    extra_args: Sequence[str],
) -> tuple[UArmConfig, Any]:
    try:
        from lerobot_robot_franka import FrankaRobotConfig
    except ImportError as exc:
        raise RuntimeError(
            "lerobot_robot_franka is required for lerobot-uarm-init; install it in the same environment"
        ) from exc

    teleop_dict: dict[str, Any] = {}
    robot_dict: dict[str, Any] = {}
    if config_path is not None:
        raw_cfg = json.loads(config_path.read_text(encoding="utf-8"))
        if not isinstance(raw_cfg, dict):
            raise ValueError("Config file must contain a JSON object")
        teleop_dict = dict(raw_cfg.get("teleop") or {})
        robot_dict = dict(raw_cfg.get("robot") or {})
        teleop_type = teleop_dict.pop("type", "uarm")
        robot_type = robot_dict.pop("type", "franka")
        if teleop_type != "uarm":
            raise ValueError(f"Expected teleop.type='uarm', got {teleop_type!r}")
        if robot_type != "franka":
            raise ValueError(f"Expected robot.type='franka', got {robot_type!r}")

    _apply_overrides(teleop_dict, robot_dict, extra_args)
    teleop_dict.pop("type", None)
    robot_dict.pop("type", None)
    # Init alignment never opens cameras; ignore raw camera dicts from record configs.
    robot_dict.pop("cameras", None)

    teleop_cfg = UArmConfig(**_filter_dataclass_kwargs(UArmConfig, teleop_dict, "uarm"))
    robot_cfg = FrankaRobotConfig(**_filter_dataclass_kwargs(FrankaRobotConfig, robot_dict, "franka"))
    return teleop_cfg, robot_cfg


def _sample_stationary_target(
    leader: UArm,
    joint_keys: Sequence[str],
    *,
    sample_count: int,
    stability_rad: float,
) -> dict[str, float]:
    interval = max(0.01, 1.0 / leader.config.poll_hz)
    samples: list[dict[str, float]] = []
    for index in range(sample_count):
        if index > 0:
            time.sleep(interval)
        samples.append(leader.get_action())
    joint_columns = [[sample[key] for sample in samples] for key in joint_keys]
    spread = max(max(col) - min(col) for col in joint_columns)
    if spread > stability_rad:
        raise RuntimeError(
            f"U-Arm moved during initial sampling (spread={spread:.4f} rad > {stability_rad:.4f} rad); "
            "keep the leader stationary and retry"
        )
    target = {
        key: float(sum(col) / len(col)) for key, col in zip(joint_keys, joint_columns, strict=True)
    }
    if leader.config.gripper_servo_id is not None:
        target[leader.config.gripper_key] = float(samples[-1][leader.config.gripper_key])
    return target


def align_franka_to_uarm(
    teleop_cfg: UArmConfig,
    robot_cfg: Any,
    *,
    max_velocity: float = 0.2,
    timeout_s: float = 30.0,
    fps: float = 30.0,
    tolerance_rad: float = 0.02,
    sample_count: int = 5,
    leader_stability_rad: float = 0.08,
    max_leader_drift_rad: float = 0.1,
    max_gap_rad: float | None = None,
    align_gripper: bool = True,
    allow_uncalibrated: bool = False,
) -> dict[str, Any]:
    """Align Franka FR3 slowly to the calibrated U-Arm pose and then disconnect cleanly."""
    from lerobot_robot_franka import FrankaRobot
    from lerobot_robot_franka.config_franka import FR3_MAX_JOINT_VELOCITIES, JOINT_NAMES

    for name, value in (
        ("max_velocity", max_velocity),
        ("timeout_s", timeout_s),
        ("fps", fps),
        ("tolerance_rad", tolerance_rad),
        ("leader_stability_rad", leader_stability_rad),
        ("max_leader_drift_rad", max_leader_drift_rad),
    ):
        if isinstance(value, bool) or not math.isfinite(value) or value <= 0:
            raise ValueError(f"{name} must be finite and positive")
    if isinstance(sample_count, bool) or not isinstance(sample_count, int) or sample_count < 1:
        raise ValueError("sample_count must be a positive integer")
    if max_gap_rad is not None and (
        isinstance(max_gap_rad, bool) or not math.isfinite(max_gap_rad) or max_gap_rad <= 0
    ):
        raise ValueError("max_gap_rad must be finite and positive")
    if robot_cfg.read_only:
        raise RuntimeError("Franka robot cannot align in read_only mode")

    leader = UArm(teleop_cfg)
    if not teleop_cfg.mock and not allow_uncalibrated and not leader.is_calibrated:
        raise RuntimeError(
            "U-Arm is not calibrated for this id/calibration_dir; run lerobot-calibrate first"
        )
    if list(leader.action_features)[: len(JOINT_NAMES)] != list(JOINT_NAMES):
        raise ValueError(
            f"U-Arm arm joint features must match {list(JOINT_NAMES)}, got {list(leader.action_features)}"
        )

    base_velocities = robot_cfg.maximum_joint_velocities or list(FR3_MAX_JOINT_VELOCITIES)
    init_velocities = [min(float(max_velocity), float(v)) for v in base_velocities]
    init_robot_cfg = replace(
        robot_cfg,
        cameras={},
        max_relative_target=None,
        maximum_joint_velocities=init_velocities,
    )
    robot = FrankaRobot(init_robot_cfg)

    started = time.monotonic()
    period = min(1.0 / fps, init_robot_cfg.command_timeout / 3)
    try:
        leader.connect(calibrate=teleop_cfg.mock or allow_uncalibrated)
        robot.connect(calibrate=False)
        state = robot.get_robot_state()
        if state.get("fault") or state.get("current_errors"):
            raise RuntimeError(f"FR3 is not error-free: {state.get('fault') or state['current_errors']}")
        if state["robot_mode"] != "Idle":
            raise RuntimeError(f"FR3 must be Idle before init alignment, got mode={state['robot_mode']}")

        leader_target = _sample_stationary_target(
            leader,
            JOINT_NAMES,
            sample_count=sample_count,
            stability_rad=leader_stability_rad,
        )
        target_vec = [leader_target[key] for key in JOINT_NAMES]
        initial_gap = max(abs(q - goal) for q, goal in zip(state["q"], target_vec, strict=True))
        if max_gap_rad is not None and initial_gap > max_gap_rad:
            raise RuntimeError(
                f"Initial joint gap {initial_gap:.4f} rad exceeds max_gap={max_gap_rad:.4f} rad"
            )

        robot_action: dict[str, float] = {key: leader_target[key] for key in JOINT_NAMES}
        if init_robot_cfg.use_gripper:
            if align_gripper and teleop_cfg.gripper_servo_id is not None:
                robot_action["gripper.pos"] = leader_target[teleop_cfg.gripper_key]
            else:
                gripper_state = state["gripper"]
                max_width = float(gripper_state["max_width"])
                current_width = float(gripper_state["width"])
                robot_action["gripper.pos"] = min(max(0.0, current_width), init_robot_cfg.gripper_max_width, max_width)

        robot.send_action(robot_action)
        idle_since: float | None = None
        joint_error = initial_gap
        while True:
            tick = time.monotonic()
            if tick - started >= timeout_s:
                raise TimeoutError(
                    f"FR3 init alignment timed out after {timeout_s:g}s (max joint error={joint_error:.4f} rad)"
                )
            live_leader = leader.get_action()
            drift = max(abs(live_leader[key] - leader_target[key]) for key in JOINT_NAMES)
            if drift > max_leader_drift_rad:
                raise RuntimeError(
                    f"U-Arm moved during alignment (drift={drift:.4f} rad > {max_leader_drift_rad:.4f} rad)"
                )

            state = robot.get_robot_state()
            if state.get("fault") or state.get("current_errors"):
                raise RuntimeError(
                    f"FR3 fault during alignment: {state.get('fault') or state['current_errors']}"
                )
            if state["robot_mode"] not in ("Idle", "Move"):
                raise RuntimeError(f"Unexpected FR3 mode during alignment: {state['robot_mode']}")

            joint_error = max(abs(q - goal) for q, goal in zip(state["q"], target_vec, strict=True))
            desired_error = math.dist(state["q_d"], target_vec)
            desired_speed = math.hypot(*state["dq_d"])
            measured_speed = max(abs(v) for v in state["dq"])
            desired_reached = (
                state["target_status"] == "kTargetReached"
                and desired_error < init_robot_cfg.goal_tolerance
                and desired_speed < 0.01
            )
            if desired_reached and joint_error <= tolerance_rad and measured_speed <= 0.02:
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
                    raise RuntimeError("FR3 stopped before reaching the initial U-Arm target")
            else:
                idle_since = None
                robot.hold()

            time.sleep(max(0.0, min(period - (time.monotonic() - tick), timeout_s - (now - started))))

        final_state = robot.get_robot_state()
        return {
            "status": "aligned",
            "initial_gap_rad": initial_gap,
            "final_joint_error_rad": joint_error,
            "elapsed_s": time.monotonic() - started,
            "target": target_vec,
            "final_q": list(final_state["q"]),
            "gripper_target": robot_action.get("gripper.pos"),
        }
    finally:
        try:
            if robot.is_connected:
                try:
                    robot.stop()
                finally:
                    robot.disconnect()
        finally:
            if leader.is_connected:
                leader.disconnect()


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description=(
            "Align Franka FR3 slowly to the calibrated U-Arm pose before running "
            "lerobot-teleoperate or lerobot-record."
        )
    )
    parser.add_argument(
        "--config_path",
        "--config",
        dest="config_path",
        type=Path,
        default=None,
        help="Optional LeRobot JSON config file containing 'teleop' and 'robot' blocks",
    )
    parser.add_argument(
        "--max-velocity",
        type=_positive_float,
        default=0.2,
        help="Maximum FR3 joint speed during alignment in rad/s (0.2)",
    )
    parser.add_argument(
        "--timeout",
        type=_positive_float,
        default=30.0,
        help="Alignment timeout in seconds (30.0)",
    )
    parser.add_argument(
        "--fps",
        type=_positive_float,
        default=30.0,
        help="Watchdog and state polling rate in Hz (30.0)",
    )
    parser.add_argument(
        "--tolerance",
        type=_positive_float,
        default=0.02,
        help="Measured joint arrival tolerance in rad (0.02)",
    )
    parser.add_argument(
        "--samples",
        type=_positive_int,
        default=5,
        help="Number of stationary U-Arm samples averaged for target (5)",
    )
    parser.add_argument(
        "--leader-stability-rad",
        type=_positive_float,
        default=0.08,
        help="Allowed U-Arm joint spread during initial sampling in rad (0.08)",
    )
    parser.add_argument(
        "--max-leader-drift",
        type=_positive_float,
        default=0.1,
        help="Allowed U-Arm drift while FR3 moves to target in rad (0.1)",
    )
    parser.add_argument(
        "--max-gap",
        type=_positive_float,
        default=None,
        help="Optional maximum allowed initial joint gap in rad before moving",
    )
    parser.add_argument(
        "--no-align-gripper",
        action="store_true",
        help="Keep FR3's current gripper opening instead of sending U-Arm's startup gripper value",
    )
    parser.add_argument(
        "--allow-uncalibrated",
        action="store_true",
        help="Allow auto-calibrating U-Arm on connect when no calibration file exists",
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    parser = _parser()
    args, extra = parser.parse_known_args(argv)
    try:
        teleop_cfg, robot_cfg = _load_configs(args.config_path, extra)
        summary = align_franka_to_uarm(
            teleop_cfg,
            robot_cfg,
            max_velocity=args.max_velocity,
            timeout_s=args.timeout,
            fps=args.fps,
            tolerance_rad=args.tolerance,
            sample_count=args.samples,
            leader_stability_rad=args.leader_stability_rad,
            max_leader_drift_rad=args.max_leader_drift,
            max_gap_rad=args.max_gap,
            align_gripper=not args.no_align_gripper,
            allow_uncalibrated=args.allow_uncalibrated,
        )
    except KeyboardInterrupt:
        print("U-Arm init alignment interrupted.", file=sys.stderr)
        return 130
    except Exception as error:
        print(f"U-Arm init alignment failed: {error}", file=sys.stderr)
        return 1
    print(json.dumps(summary, sort_keys=True), flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
