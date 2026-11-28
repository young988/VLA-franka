"""Automatically discovered by LeRobot's third-party hardware plugin loader."""

from .config_franka import FrankaRobotConfig
from .franka import FrankaRobot
from .processor_franka import FrankaKeyboardEEToJoints

__all__ = ["FrankaKeyboardEEToJoints", "FrankaRobot", "FrankaRobotConfig"]
