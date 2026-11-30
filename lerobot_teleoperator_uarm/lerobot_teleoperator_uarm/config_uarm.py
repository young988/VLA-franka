"""Follower-independent joint and optional gripper mapping for U-Arm hardware."""

import math
from dataclasses import dataclass, field
from typing import Literal

from lerobot.teleoperators import TeleoperatorConfig


@TeleoperatorConfig.register_subclass("uarm")
@dataclass
class UArmConfig(TeleoperatorConfig):
    """Seven arm joints by default (Zhonglin IDs 0..6, Feetech IDs 1..7)."""

    port: str = "/dev/ttyUSB0"
    backend: Literal["zhonglin", "feetech"] = "zhonglin"
    # Mock uses software encoders and a separate calibration subdirectory.
    mock: bool = False
    # Passive diagnostics can leave the leader's torque state untouched.
    release_torque: bool = True
    baudrate: int | None = None
    servo_ids: list[int] | None = None
    joint_names: list[str] | None = None
    joint_signs: list[int] = field(default_factory=list)
    joint_scales: list[float] = field(default_factory=list)
    joint_offsets: list[float] = field(default_factory=list)
    position_unit: Literal["rad", "deg"] = "rad"
    gripper_servo_id: int | None = None
    gripper_key: str = "gripper.pos"
    gripper_closed_raw: int | None = None
    gripper_open_raw: int | None = None
    gripper_output_closed: float = 0.0
    gripper_output_open: float = 1.0
    # "linear" maps raw stroke proportionally; "threshold" snaps to closed/open with hysteresis.
    gripper_mode: Literal["linear", "threshold"] = "linear"
    # Normalized stroke ratios [0.0, 1.0] (0=closed, 1=open) for "threshold" mode.
    gripper_close_threshold: float = 0.45
    gripper_open_threshold: float = 0.65
    # Normalized stroke deadband [0.0, 1.0) around startup position before following gripper.
    gripper_startup_threshold: float = 0.1
    poll_hz: float = 50.0
    read_timeout_s: float = 0.05
    command_delay_s: float = 0.008
    read_retries: int = 1
    max_sample_age_s: float = 0.25
    max_joint_jump_rad: float = math.pi / 2
    # Median-3 + EMA low-pass smoothing (1.0 disables filtering) and output deadband [rad].
    smoothing_alpha: float = 0.35
    joint_deadband_rad: float = 0.005
    # Arm joint clutch re-anchoring on engage: "auto" enables engage-relative deltas in
    # DAgger rollout while keeping standard absolute mapping in teleoperate/record;
    # "always" enables it everywhere; "never" keeps fixed-zero absolute mapping everywhere.
    clutch_mode: Literal["auto", "always", "never"] = "auto"

    def __post_init__(self) -> None:
        if self.backend not in ("zhonglin", "feetech"):
            raise ValueError(f"Unknown U-Arm backend: {self.backend}")
        if not self.port.strip():
            raise ValueError("port must not be empty")
        if self.baudrate is None:
            self.baudrate = 115_200 if self.backend == "zhonglin" else 1_000_000
        if isinstance(self.baudrate, bool) or not isinstance(self.baudrate, int) or self.baudrate <= 0:
            raise ValueError("baudrate must be a positive integer")
        if not isinstance(self.mock, bool) or not isinstance(self.release_torque, bool):
            raise ValueError("mock and release_torque must be booleans")
        if self.servo_ids is None:
            first_id = 0 if self.backend == "zhonglin" else 1
            self.servo_ids = list(range(first_id, first_id + 7))
        if not self.servo_ids or len(set(self.servo_ids)) != len(self.servo_ids):
            raise ValueError("servo_ids must be a nonempty list of unique arm joint IDs")
        max_id = 999 if self.backend == "zhonglin" else 253
        ids = self.all_servo_ids
        if any(
            isinstance(value, bool) or not isinstance(value, int) or not 0 <= value <= max_id for value in ids
        ):
            raise ValueError(f"Servo IDs must be integers in [0, {max_id}]")
        if len(set(ids)) != len(ids):
            raise ValueError("gripper_servo_id must be separate from the arm joint IDs")
        if self.joint_names is None:
            self.joint_names = [f"joint_{i}.pos" for i in range(1, len(self.servo_ids) + 1)]
        if len(self.joint_names) != len(self.servo_ids) or len(set(self.joint_names)) != len(
            self.joint_names
        ):
            raise ValueError("joint_names must contain one unique name per arm joint")
        if any(not name or "/" in name for name in self.joint_names):
            raise ValueError("Joint names must be nonempty and cannot contain '/'")
        count = len(self.servo_ids)
        self.joint_signs = self.joint_signs or [1] * count
        self.joint_scales = self.joint_scales or [1.0] * count
        self.joint_offsets = self.joint_offsets or [0.0] * count
        for name in ("joint_signs", "joint_scales", "joint_offsets"):
            values = getattr(self, name)
            if len(values) != count or any(
                isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value)
                for value in values
            ):
                raise ValueError(f"{name} must contain {count} finite values")
        if any(value not in (-1, 1) for value in self.joint_signs):
            raise ValueError("joint_signs entries must be -1 or +1")
        if any(value <= 0 for value in self.joint_scales):
            raise ValueError("joint_scales must be positive")
        if self.position_unit not in ("rad", "deg"):
            raise ValueError("position_unit must be rad or deg")
        for name in ("poll_hz", "read_timeout_s", "max_sample_age_s", "max_joint_jump_rad"):
            value = getattr(self, name)
            if isinstance(value, bool) or not math.isfinite(value) or value <= 0:
                raise ValueError(f"{name} must be finite and positive")
        if (
            isinstance(self.command_delay_s, bool)
            or not math.isfinite(self.command_delay_s)
            or self.command_delay_s < 0
        ):
            raise ValueError("command_delay_s must be finite and nonnegative")
        if (
            isinstance(self.read_retries, bool)
            or not isinstance(self.read_retries, int)
            or self.read_retries < 0
        ):
            raise ValueError("read_retries must be a nonnegative integer")
        if self.gripper_servo_id is not None:
            if not self.gripper_key or "/" in self.gripper_key or self.gripper_key in self.joint_names:
                raise ValueError("gripper_key must be a separate valid action key")
            for value in (self.gripper_closed_raw, self.gripper_open_raw):
                if (
                    isinstance(value, bool)
                    or not isinstance(value, int)
                    or not self.raw_min <= value <= self.raw_max
                ):
                    raise ValueError("Configure gripper_closed_raw and gripper_open_raw in the encoder range")
            if self.gripper_closed_raw == self.gripper_open_raw:
                raise ValueError("Gripper input endpoints must differ")
        if not all(math.isfinite(value) for value in (self.gripper_output_closed, self.gripper_output_open)):
            raise ValueError("Gripper output endpoints must be finite")
        if self.gripper_mode not in ("linear", "threshold"):
            raise ValueError("gripper_mode must be 'linear' or 'threshold'")
        for name in ("gripper_close_threshold", "gripper_open_threshold"):
            value = getattr(self, name)
            if isinstance(value, bool) or not math.isfinite(value) or not 0.0 <= value <= 1.0:
                raise ValueError(f"{name} must be finite and in [0.0, 1.0]")
        if self.gripper_close_threshold > self.gripper_open_threshold:
            raise ValueError("gripper_close_threshold must be <= gripper_open_threshold")
        if (
            isinstance(self.gripper_startup_threshold, bool)
            or not math.isfinite(self.gripper_startup_threshold)
            or not 0.0 <= self.gripper_startup_threshold < 1.0
        ):
            raise ValueError("gripper_startup_threshold must be finite and in [0.0, 1.0)")
        if (
            isinstance(self.smoothing_alpha, bool)
            or not math.isfinite(self.smoothing_alpha)
            or not 0.0 < self.smoothing_alpha <= 1.0
        ):
            raise ValueError("smoothing_alpha must be finite and in (0.0, 1.0]")
        if (
            isinstance(self.joint_deadband_rad, bool)
            or not math.isfinite(self.joint_deadband_rad)
            or self.joint_deadband_rad < 0.0
        ):
            raise ValueError("joint_deadband_rad must be finite and nonnegative")
        if self.clutch_mode not in ("auto", "always", "never"):
            raise ValueError("clutch_mode must be 'auto', 'always', or 'never'")

    @property
    def all_servo_ids(self) -> list[int]:
        ids = list(self.servo_ids or [])
        if self.gripper_servo_id is not None:
            ids.append(self.gripper_servo_id)
        return ids

    @property
    def raw_min(self) -> int:
        return 500 if self.backend == "zhonglin" else 0

    @property
    def raw_max(self) -> int:
        return 2500 if self.backend == "zhonglin" else 4095

    @property
    def radians_per_tick(self) -> float:
        return math.radians(270) / 2000 if self.backend == "zhonglin" else 2 * math.pi / 4096
