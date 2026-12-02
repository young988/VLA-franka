"""Interactive Cartesian keyboard test using the FR3's measured native Jacobian."""

import argparse
import json
import time
from contextlib import nullcontext
from pathlib import Path
from typing import Any, TextIO

import numpy as np

from .cartesian import cartesian_delta_to_joint_action
from .config_franka import FrankaRobotConfig, positive_finite
from .franka import FrankaRobot
from .keyboard_input import KeyboardInput

KEY_HELP = """
按住 Space 使能，松开 Space 停止。
平移（机器人基坐标系）：W/S = +X/-X，A/D = +Y/-Y，R/F = +Z/-Z
旋转（机器人基坐标系）：I/K = +Rx/-Rx，J/L = +Ry/-Ry，U/O = +Rz/-Rz
P 停止并退出；Esc 或 Ctrl+C 退出。此测试不连接夹爪。
键盘监听覆盖当前 X11 桌面；控制期间请勿切换到其他应用输入文字。
"""


def describe_input(command: Any) -> str:
    if not command.enabled:
        return "OFF"
    axes = ("X", "Y", "Z", "Rx", "Ry", "Rz")
    values = (*command.translation, *command.rotation)
    return (
        ",".join(("+" if value > 0 else "-") + axis for axis, value in zip(axes, values) if value) or "HOLD"
    )


def run_keyboard_loop(
    robot: Any,
    keyboard: Any,
    *,
    fps: float = 30,
    linear_speed: float = 0.02,
    angular_speed: float = 0.2,
    damping: float = 0.01,
    duration: float = 0,
    show_status: bool = True,
    diagnostics: TextIO | None = None,
) -> int:
    """Run an already-connected robot and keyboard, stopping on release/error.

    Speeds specify the user's requested Cartesian motion, not hidden robot
    joint-speed overrides. All Jacobians and q samples come from one state.
    """
    for name, value in (
        ("fps", fps),
        ("linear_speed", linear_speed),
        ("angular_speed", angular_speed),
        ("damping", damping),
    ):
        positive_finite(name, value)
    if not np.isfinite(duration) or duration < 0:
        raise ValueError("duration must be finite and nonnegative")
    active = False
    samples = 0
    start = time.monotonic()
    last_display = 0.0
    sent_targets = 0
    try:
        while duration == 0 or time.monotonic() - start < duration:
            tick = time.monotonic()
            command = keyboard.snapshot()
            if command.stop or command.quit:
                break
            if active and not command.enabled:
                # A known release takes priority over a potentially slow state read.
                robot.stop()
                active = False
            state = robot.get_kinematics()
            # The SDK query can block. Never send a target from the key snapshot
            # taken before it: Space may have been released or P/Esc pressed.
            command = keyboard.snapshot()
            if command.stop or command.quit:
                break
            if active and not command.enabled:
                robot.stop()
                active = False
            if state.get("fault") or state.get("current_errors"):
                raise RuntimeError(
                    f"FR3 reports a fault: {state.get('fault') or state.get('current_errors')}"
                )
            action = None
            operation = "idle"
            if command.enabled:
                # Fixed requested increment avoids large jumps after a slow tick.
                # A missed deadline reduces achieved motion speed, never enlarges a step.
                delta = np.r_[
                    np.asarray(command.translation) * linear_speed / fps,
                    np.asarray(command.rotation) * angular_speed / fps,
                ]
                if np.any(delta):
                    action = cartesian_delta_to_joint_action(state, delta, damping)
                    robot.send_action(action)
                    operation = "target"
                    sent_targets += 1
                else:
                    robot.hold()
                    operation = "hold"
                active = True
            if diagnostics is not None:
                diagnostics.write(
                    json.dumps(
                        {
                            "host_timestamp": time.time(),
                            "elapsed_s": time.monotonic() - start,
                            "input": describe_input(command),
                            "operation": operation,
                            "sent_targets": sent_targets,
                            "action": action,
                            # This state precedes this row's action, and its feedback
                            # refers to the previously accepted target.
                            "state_before_action": state,
                        }
                    )
                    + "\n"
                )
                diagnostics.flush()
            if show_status and tick - last_display >= 0.2:
                pose = np.asarray(state["O_T_EE"]).reshape(4, 4, order="F")
                print(
                    f"\r{'ENABLED' if active else 'READY  '}  "
                    f"XYZ [m]: {pose[0, 3]:+.4f} {pose[1, 3]:+.4f} {pose[2, 3]:+.4f}  "
                    f"mode={state['robot_mode']} input={describe_input(command)} "
                    f"sent={sent_targets} feedback={state.get('target_status')}     ",
                    end="",
                    flush=True,
                )
                last_display = tick
            samples += 1
            time.sleep(max(0.0, 1 / fps - (time.monotonic() - tick)))
    finally:
        # Also runs on listener loss, IK failure, an SDK fault, and Ctrl+C.
        robot.stop()
        if show_status:
            print()
    return samples


def main() -> None:
    parser = argparse.ArgumentParser(
        description=__doc__, epilog=KEY_HELP, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("--robot-ip", default="172.16.0.2")
    parser.add_argument("--mock", action="store_true", help="Software kinematics only; no hardware")
    parser.add_argument(
        "--check-only", action="store_true", help="Read pose/Jacobian without keyboard or motion"
    )
    parser.add_argument("--fps", type=float, default=30)
    parser.add_argument("--linear-speed", type=float, default=0.02, help="Requested translation speed [m/s]")
    parser.add_argument("--angular-speed", type=float, default=0.2, help="Requested rotation speed [rad/s]")
    parser.add_argument("--damping", type=float, default=0.01, help="Damped least-squares IK regularization")
    parser.add_argument("--duration", type=float, default=0, help="Exit after N seconds; 0 waits for Esc/P")
    parser.add_argument(
        "--diagnostics", type=Path, help="Append input, targets and measured/desired state as JSONL"
    )
    args = parser.parse_args()
    try:
        for name in ("fps", "linear_speed", "angular_speed", "damping"):
            positive_finite(name, getattr(args, name))
        if not np.isfinite(args.duration) or args.duration < 0:
            raise ValueError("duration must be finite and nonnegative")
    except ValueError as exc:
        parser.error(str(exc))
    config = FrankaRobotConfig(
        robot_ip=args.robot_ip, mock=args.mock, use_gripper=False, read_only=args.check_only, cameras={}
    )
    try:
        with FrankaRobot(config) as robot:
            state = robot.get_kinematics()
            if args.check_only:
                print(json.dumps(state, indent=2))
                return
            print("MOCK: 无实机连接" if args.mock else f"FR3: {args.robot_ip}")
            print(KEY_HELP)
            print(f"平移速度 {args.linear_speed:g} m/s；旋转速度 {args.angular_speed:g} rad/s。等待按键。")
            diagnostic_file = (
                args.diagnostics.open("a", encoding="utf-8") if args.diagnostics else nullcontext(None)
            )
            with diagnostic_file as diagnostics, KeyboardInput() as keyboard:
                run_keyboard_loop(
                    robot,
                    keyboard,
                    fps=args.fps,
                    linear_speed=args.linear_speed,
                    angular_speed=args.angular_speed,
                    damping=args.damping,
                    duration=args.duration,
                    diagnostics=diagnostics,
                )
            state = robot.get_robot_state()
            print(f"已停止：mode={state['robot_mode']}, active={state['active']}, fault={state['fault']}")
    except KeyboardInterrupt:
        print("\n键盘测试已退出。")


if __name__ == "__main__":
    main()
