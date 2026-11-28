"""An editable plugin must be discovered even from its namesake project parent."""

import subprocess
import sys
from pathlib import Path


def test_installed_plugin_discovery_from_workspace():
    project = Path(__file__).resolve().parents[1]
    result = subprocess.run(
        [
            sys.executable,
            "-c",
            "\n".join(
                [
                    "from lerobot.utils.import_utils import register_third_party_plugins",
                    "from lerobot.robots import RobotConfig, make_robot_from_config",
                    "register_third_party_plugins()",
                    "config = RobotConfig.get_choice_class('franka')(mock=True)",
                    "robot = make_robot_from_config(config)",
                    "assert len(robot.action_features) == 8",
                    "assert not robot.is_connected",
                    "print(type(robot).__name__)",
                ]
            ),
        ],
        cwd=project.parent,
        capture_output=True,
        text=True,
        timeout=30,
        check=True,
    )
    assert result.stdout.strip() == "FrankaRobot"
