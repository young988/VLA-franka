"""Third-party U-Arm hardware registration for the standard LeRobot CLI."""

from .config_uarm import UArmConfig
from .uarm import UArm

__all__ = ["UArm", "UArmConfig"]
