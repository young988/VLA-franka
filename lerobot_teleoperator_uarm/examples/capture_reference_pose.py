"""Capture a stationary physical U-Arm/FR3 reference pair without commanding motion."""

import argparse
import json
import math
import time
from datetime import UTC, datetime
from pathlib import Path

from lerobot_teleoperator_uarm.config_uarm import UArmConfig
from lerobot_teleoperator_uarm.readers import ZhonglinReader


def now() -> str:
    return datetime.now(UTC).isoformat()


def read_franka(robot) -> dict:
    started = now()
    state = robot.read_once()
    q = [float(value) for value in state.q]
    if len(q) != 7 or not all(math.isfinite(value) for value in q):
        raise ValueError("Invalid measured Franka joints")
    return {
        "host_started_utc": started,
        "host_finished_utc": now(),
        "robot_time_s": state.time.to_sec(),
        "robot_mode": str(state.robot_mode),
        "q_rad": q,
        "dq_rad_s": [float(value) for value in state.dq],
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0")
    parser.add_argument("--robot-ip", default="172.16.0.2")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    # Never overwrite an earlier physical reference capture.
    with args.output.open("x", encoding="utf-8") as output:
        output.write("{}\n")
    record = {
        "schema_version": 1,
        "started_utc": now(),
        "complete": False,
        "read_only": True,
        "mock": False,
        "purpose": "User manually placed both arms in approximately corresponding joint postures",
        "uarm": {
            "backend": "zhonglin",
            "port": args.port,
            "arm_servo_ids": list(range(7)),
            "gripper_servo_id": 7,
            "unit": "raw_encoder_value",
        },
        "franka": {
            "robot_ip": args.robot_ip,
            "joint_names": [f"fr3_joint{i}" for i in range(1, 8)],
            "unit": "rad",
            "source": "pylibfranka.Robot.read_once().q",
        },
        "notes": [
            "Serial channels are read sequentially; this is not hardware-synchronized acquisition.",
            "Reference pose only: encoder directions, joint correspondence and scale are not calibrated.",
            "No servo torque changes, calibration writes, robot control, homing or recovery.",
        ],
        "samples": [],
    }

    def save() -> None:
        temporary = args.output.with_suffix(".json.tmp")
        temporary.write_text(json.dumps(record, indent=2, allow_nan=False) + "\n", encoding="utf-8")
        temporary.replace(args.output)

    reader = ZhonglinReader(UArmConfig(port=args.port, servo_ids=list(range(8)), release_torque=False))
    robot = None
    save()
    try:
        import pylibfranka

        reader.connect()
        robot = pylibfranka.Robot(args.robot_ip, pylibfranka.RealtimeConfig.kIgnore)
        for index in range(5):
            before = read_franka(robot)
            started = now()
            raw = reader.read_positions()
            finished = now()
            after = read_franka(robot)
            record["samples"].append(
                {
                    "index": index,
                    "uarm_started_utc": started,
                    "uarm_finished_utc": finished,
                    "uarm_raw": raw,
                    "franka_before": before,
                    "franka_after": after,
                }
            )
            save()
            time.sleep(0.1)
        reference = record["samples"][2]
        record["reference"] = {
            "sample_index": 2,
            "uarm_arm_raw": [reference["uarm_raw"][i] for i in range(7)],
            "uarm_gripper_raw": reference["uarm_raw"][7],
            "franka_q_rad": reference["franka_after"]["q_rad"],
            "franka_q_deg": [math.degrees(q) for q in reference["franka_after"]["q_rad"]],
        }
        all_q = [
            sample[side]["q_rad"]
            for sample in record["samples"]
            for side in ("franka_before", "franka_after")
        ]
        record["stability"] = {
            "uarm_peak_to_peak_raw": [
                max(s["uarm_raw"][i] for s in record["samples"])
                - min(s["uarm_raw"][i] for s in record["samples"])
                for i in range(8)
            ],
            "franka_peak_to_peak_rad": [
                max(q[i] for q in all_q) - min(q[i] for q in all_q) for i in range(7)
            ],
        }
        record["complete"] = True
    except BaseException as error:
        record["error"] = f"{type(error).__name__}: {error}"
        raise
    finally:
        reader.close()
        robot = None
        record["finished_utc"] = now()
        save()
    print(
        json.dumps(
            {"file": str(args.output), "reference": record["reference"], "stability": record["stability"]},
            indent=2,
        )
    )


if __name__ == "__main__":
    main()
