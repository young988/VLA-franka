"""Automatically discovered by LeRobot's third-party hardware plugin loader."""

from .config_franka import FrankaRobotConfig
from .franka import FrankaRobot
from .processor_franka import FrankaJointClutchStep, FrankaKeyboardEEToJoints

__all__ = ["FrankaJointClutchStep", "FrankaKeyboardEEToJoints", "FrankaRobot", "FrankaRobotConfig"]
