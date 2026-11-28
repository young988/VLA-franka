"""Create a local LeRobot v3 dataset with the software FR3, without hardware or Hub upload."""

import argparse
import math
import time
from pathlib import Path

from lerobot.datasets.lerobot_dataset import LeRobotDataset
from lerobot.utils.feature_utils import build_dataset_frame, hw_to_dataset_features

from lerobot_robot_franka import FrankaRobot, FrankaRobotConfig


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, required=True, help="New, nonexistent output directory")
    parser.add_argument("--frames", type=int, default=30)
    args = parser.parse_args()
    if args.frames < 1:
        parser.error("--frames must be positive")
    robot = FrankaRobot(FrankaRobotConfig(mock=True))
    features = {
        **hw_to_dataset_features(robot.action_features, "action"),
        **hw_to_dataset_features(robot.observation_features, "observation"),
    }
    dataset = LeRobotDataset.create(
        repo_id="local/franka_mock",
        root=args.root,
        fps=30,
        features=features,
        robot_type=robot.name,
        use_videos=False,
    )
    try:
        with robot:
            initial = robot.get_observation()
            for index in range(args.frames):
                start = time.monotonic()
                observation = robot.get_observation()
                action = dict(initial)
                action["joint_1.pos"] += 0.01 * math.sin(index / 10)
                accepted = robot.send_action(action)
                dataset.add_frame(
                    {
                        **build_dataset_frame(features, observation, "observation"),
                        **build_dataset_frame(features, accepted, "action"),
                        "task": "software FR3 integration test",
                    }
                )
                time.sleep(max(0, 1 / 30 - (time.monotonic() - start)))
            dataset.save_episode()
    finally:
        dataset.finalize()
    loaded = LeRobotDataset("local/franka_mock", root=args.root, video_backend="pyav")
    assert loaded.num_frames == args.frames
    print(f"Saved and reloaded {loaded.num_frames} frames at {args.root}")
    print(f"Action names: {loaded.features['action']['names']}")


if __name__ == "__main__":
    main()
