"""Short physical J1 probe: measured pose, +3 mrad, then bounded U-Arm input."""

import json
import signal
import time
from datetime import UTC, datetime
from pathlib import Path

from lerobot_robot_franka import FrankaRobot, FrankaRobotConfig

from lerobot_teleoperator_uarm import UArm, UArmConfig


def main():
    root = Path(__file__).resolve().parents[1]
    config = json.loads((root.parent / "configs/teleop/franka_real.json").read_text())
    preflight = json.loads((root / "calibration/preflight_pose_2026-11-27_02.json").read_text())
    previous_q = preflight["reference"]["franka_q_rad"]
    leader_args = {key: value for key, value in config["teleop"].items() if key != "type"}
    leader_args["calibration_dir"] = Path(leader_args["calibration_dir"])
    leader = UArm(UArmConfig(**leader_args))
    robot = FrankaRobot(
        FrankaRobotConfig(
            robot_ip="172.16.0.2",
            mock=False,
            read_only=False,
            use_gripper=False,
            cameras={},
            maximum_joint_velocities=[0.05] * 7,
            max_relative_target=0.003,
            joint_lower_limits=[q - 0.008 for q in previous_q],
            joint_upper_limits=[q + 0.008 for q in previous_q],
        )
    )
    stopped = False

    def stop_request(signum, frame):
        nonlocal stopped
        stopped = True

    signal.signal(signal.SIGINT, stop_request)
    signal.signal(signal.SIGTERM, stop_request)
    path = root / "validation/uarm_fr3_joint1_probe_2026-11-27_01.jsonl"
    path.parent.mkdir(exist_ok=True)
    with path.open("x", buffering=1) as log:

        def report(event, **data):
            line = json.dumps({"utc": datetime.now(UTC).isoformat(), "event": event, **data})
            print(line, flush=True)
            log.write(line + "\n")

        try:
            leader.connect(calibrate=False)
            robot.connect(calibrate=False)
            initial = robot.get_robot_state()
            q = initial["q"]
            if initial["robot_mode"] != "Idle" or initial["current_errors"]:
                raise RuntimeError("FR3 is not Idle and error-free")
            if max(abs(a - b) for a, b in zip(q, previous_q, strict=True)) > 0.002:
                raise RuntimeError("Robot moved since read-only preflight; recapture before this probe")
            keys = [f"joint_{i}.pos" for i in range(1, 8)]
            baseline = leader.get_action()[keys[0]]
            report(
                "start",
                q=q,
                controlled_joint="J1",
                max_j1_excursion_rad=0.005,
                max_speed_rad_s=0.05,
                duration_s=10,
            )
            started = time.monotonic()
            next_report = started
            while not stopped and time.monotonic() - started < 10:
                tick = time.monotonic()
                elapsed = tick - started
                current = robot.get_robot_state()
                action = leader.get_action()
                target = list(q)
                phase = "hold"
                requested_delta = 0.0
                if 0.5 <= elapsed < 2:
                    phase = "measured_pose_plus_3mrad"
                    requested_delta = 0.003
                elif elapsed >= 2:
                    phase = "uarm_j1_follow"
                    requested_delta = action[keys[0]] - baseline
                target[0] += max(-0.005, min(0.005, requested_delta))
                accepted = robot.send_action(dict(zip(keys, target, strict=True)))
                if tick >= next_report:
                    report(
                        "state",
                        phase=phase,
                        elapsed_s=elapsed,
                        q=current["q"],
                        target=accepted,
                        requested_j1_delta=requested_delta,
                        robot_mode=current["robot_mode"],
                        active=current["active"],
                        rate=current["control_command_success_rate"],
                    )
                    next_report = tick + 0.25
                time.sleep(max(0, 1 / 30 - (time.monotonic() - tick)))
        except BaseException as error:
            report("error", message=f"{type(error).__name__}: {error}")
            raise
        finally:
            try:
                if robot.is_connected:
                    robot.stop()
                    report("stop_acknowledged", state=robot.get_robot_state())
            finally:
                try:
                    robot.disconnect()
                finally:
                    leader.disconnect()
            report("closed")


if __name__ == "__main__":
    main()
