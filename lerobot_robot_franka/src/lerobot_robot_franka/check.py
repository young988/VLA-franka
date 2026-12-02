"""Hardware inspection and a deliberate current-pose hold test (no fixed home pose)."""

import argparse
import importlib.metadata
import json
import time

from .config_franka import FrankaRobotConfig
from .franka import FrankaRobot


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--robot-ip", default="172.16.0.2")
    parser.add_argument("--mock", action="store_true", help="Use a software arm/gripper; no robot connection")
    parser.add_argument("--no-gripper", action="store_true")
    parser.add_argument(
        "--features-only", action="store_true", help="Show registration/schema without connecting"
    )
    parser.add_argument(
        "--hold-current", action="store_true", help="Start control and hold the measured pose"
    )
    parser.add_argument("--seconds", type=float, default=2.0)
    args = parser.parse_args()
    if not 0 < args.seconds <= 60:
        parser.error("--seconds must be in (0, 60]")
    config = FrankaRobotConfig(
        robot_ip=args.robot_ip,
        mock=args.mock,
        use_gripper=not args.no_gripper,
        read_only=not args.hold_current,
        cameras={},
    )
    robot = FrankaRobot(config)
    print(
        json.dumps(
            {
                "lerobot": importlib.metadata.version("lerobot"),
                "pylibfranka": importlib.metadata.version("pylibfranka"),
                "robot_type": config.type,
                "action_features": list(robot.action_features),
                "observation_features": list(robot.observation_features),
                "units": {"joint_*.pos": "rad", "gripper.pos": "m"},
                "mock": config.mock,
                "read_only": config.read_only,
            },
            indent=2,
        )
    )
    if args.features_only:
        return
    with robot:
        print(json.dumps(robot.get_robot_state(), indent=2))
        if args.hold_current:
            # No gripper action: hold() affects only the seven arm joints.
            deadline = time.monotonic() + args.seconds
            while time.monotonic() < deadline:
                robot.hold()
                time.sleep(1 / 30)
            robot.stop()
            print("Current-pose hold completed.")


if __name__ == "__main__":
    main()
