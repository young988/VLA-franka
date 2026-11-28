"""Run physical U-Arm to FR3 joint teleoperation using a saved reference configuration."""

import argparse
import json
import math
import os
import signal
import time
from datetime import UTC, datetime
from pathlib import Path

from lerobot_robot_franka import FrankaRobot, FrankaRobotConfig

from lerobot_teleoperator_uarm import UArm, UArmConfig


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--log", type=Path, required=True)
    args = parser.parse_args()
    config = json.loads(args.config.read_text())
    teleop_args = dict(config["teleop"])
    robot_args = dict(config["robot"])
    if teleop_args.pop("type") != "uarm" or robot_args.pop("type") != "franka":
        raise ValueError("Expected a U-Arm/Franka configuration")
    teleop_args["calibration_dir"] = Path(teleop_args["calibration_dir"])
    if teleop_args.get("mock", False) or robot_args.get("mock", False) or robot_args.get("read_only", False):
        raise ValueError("This launcher requires physical devices and writable Franka control")
    if robot_args.get("use_gripper", True) or teleop_args.get("gripper_servo_id") is not None:
        raise ValueError("This reference profile controls only the seven arm joints")
    leader = UArm(UArmConfig(**teleop_args))
    if not leader.is_calibrated:
        raise ValueError("Saved encoder reference is missing or incompatible; refusing automatic recapture")
    robot = FrankaRobot(FrankaRobotConfig(**robot_args))
    period = 1 / config["fps"]
    duration = float(config.get("teleop_time_s") or 600)
    if not math.isfinite(duration) or duration <= 0:
        raise ValueError("Duration must be finite and positive")
    stopping = False

    def request_stop(signum, frame):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    args.log.parent.mkdir(parents=True, exist_ok=True)
    with args.log.open("x", buffering=1) as log:

        def report(event, **values):
            line = json.dumps(
                {"utc": datetime.now(UTC).isoformat(), "event": event, **values}, allow_nan=False
            )
            log.write(line + "\n")
            print(line, flush=True)

        report("starting", pid=os.getpid(), config=str(args.config), duration_s=duration)
        try:
            leader.connect(calibrate=False)
            robot.connect(calibrate=False)
            state = robot.get_robot_state()
            target = leader.get_action()
            keys = list(leader.action_features)
            q = state["q"]
            gap = max(abs(target[key] - value) for key, value in zip(keys, q, strict=True))
            report(
                "preflight",
                robot_mode=state["robot_mode"],
                q=q,
                target=target,
                max_initial_gap_rad=gap,
                uarm_raw=leader.get_raw_sample()["positions"],
            )
            if state["robot_mode"] != "Idle" or state["current_errors"]:
                raise RuntimeError("FR3 must be Idle without current errors before starting")
            if gap > 0.2:
                raise RuntimeError(
                    f"Current pose differs from saved mapping by {gap:.3f} rad; reference needs review"
                )
            if stopping:
                return
            # First command is exactly the measured pose. No preset home or recovery.
            command = dict(zip(keys, q, strict=True))
            robot.send_action(command)
            for _ in range(6):
                if stopping:
                    return
                time.sleep(period)
                robot.get_robot_state()
                robot.send_action(command)
            # First movement is at most 3 mrad per joint; blend only at startup.
            blend_deadline = time.monotonic() + 4
            while not stopping:
                tick = time.monotonic()
                robot.get_robot_state()
                target = leader.get_action()
                remaining = max(abs(target[key] - command[key]) for key in keys)
                command = {
                    key: command[key] + max(-0.003, min(0.003, target[key] - command[key])) for key in keys
                }
                robot.send_action(command)
                if remaining <= 0.003:
                    break
                if time.monotonic() > blend_deadline:
                    raise RuntimeError(
                        "Leader kept moving during startup alignment; restart with leader stationary"
                    )
                time.sleep(max(0, period - (time.monotonic() - tick)))
            report("following", fps=config["fps"], gripper=False)
            started = time.monotonic()
            next_report = started
            count = 0
            while not stopping and time.monotonic() - started < duration:
                tick = time.monotonic()
                state = robot.get_robot_state()
                target = leader.get_action()
                robot.send_action(target)
                count += 1
                if tick >= next_report:
                    report(
                        "state",
                        frames=count,
                        q=state["q"],
                        target=target,
                        robot_mode=state["robot_mode"],
                        active=state["active"],
                        control_command_success_rate=state["control_command_success_rate"],
                        target_status=state["target_status"],
                        sample_age_s=leader.get_raw_sample()["age_s"],
                    )
                    next_report = tick + 1
                time.sleep(max(0, period - (time.monotonic() - tick)))
        except BaseException as error:
            report("error", message=f"{type(error).__name__}: {error}")
            raise
        finally:
            try:
                if robot.is_connected:
                    robot.stop()
                    report("stop_acknowledged")
            finally:
                try:
                    robot.disconnect()
                finally:
                    leader.disconnect()
            report("closed")


if __name__ == "__main__":
    main()
