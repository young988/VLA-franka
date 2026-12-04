"""U-Arm teleoperator with DAgger 3-phase state machine and native 8-dim joint output."""

from __future__ import annotations

import logging
from dataclasses import dataclass
from queue import Empty, Queue
from threading import Lock
from typing import Any, Literal

import numpy as np

from lerobot.teleoperators.config import TeleoperatorConfig
from lerobot.teleoperators.utils import TeleopEvents
from lerobot.utils.decorators import check_if_not_connected
from lerobot_robot_franka.cartesian import FrankaKinematics
from lerobot_robot_franka.config_franka import JOINT_NAMES, MOCK_JOINT_LOWER, MOCK_JOINT_UPPER

from .config_uarm import UArmConfig
from .uarm import UArm

logger = logging.getLogger(__name__)

TeleopPhase = Literal["autonomous", "paused", "correcting"]


@TeleoperatorConfig.register_subclass("uarm_ee")
@dataclass
class UArmEETeleopConfig(UArmConfig):
    """U-Arm leader for HIL-SERL (default ``action_mode="joint"`` outputs 8-dim joint targets like ACT)."""

    action_mode: Literal["joint", "ee_delta"] = "joint"
    ee_step_size: float = 0.02
    ee_gripper_close_threshold: float = 0.035
    ee_gripper_open_threshold: float = 0.055


class UArmEETeleop(UArm):
    """DAgger-identical 3-phase U-Arm teleoperator for HIL-SERL.

    In ``action_mode="joint"`` (default):
      - Outputs an 8-dim ``np.ndarray`` ``[joint_1.pos .. joint_7.pos, gripper.pos]`` directly,
        using the exact ``FrankaJointClutchStep`` formula ``q_fr3_anchor + (q_uarm - q_uarm_anchor)``.
      - Zero Cartesian FK/IK conversion anywhere in the loop.
    """

    config_class = UArmEETeleopConfig
    name = "uarm_ee"

    def __init__(self, config: UArmEETeleopConfig) -> None:
        super().__init__(config)
        self.config: UArmEETeleopConfig = config
        self._kinematics = FrankaKinematics()
        self._phase_lock = Lock()
        self._phase: TeleopPhase = "autonomous"
        self._sync_kinematics = False
        self._engaged_initialized = False
        self._measured_q: np.ndarray | None = None
        self._measured_ee_xyz: np.ndarray | None = None
        self._measured_gripper_pos: float | None = None
        self._uarm_joint_anchor: np.ndarray | None = None
        self._robot_joint_anchor: np.ndarray | None = None
        self._prev_uarm_xyz: np.ndarray | None = None
        self._last_joint_action: dict[str, float] | None = None
        self._listener: Any = None
        self._misc_keys: Queue[str] = Queue()

    @property
    def phase(self) -> TeleopPhase:
        with self._phase_lock:
            return self._phase

    @property
    def is_paused(self) -> bool:
        with self._phase_lock:
            return self._phase == "paused"

    def get_last_joint_action(self) -> dict[str, float] | None:
        with self._phase_lock:
            if self._phase != "correcting" or self._last_joint_action is None:
                return None
            return dict(self._last_joint_action)

    def consume_sync_kinematics(self) -> bool:
        with self._phase_lock:
            flag = self._sync_kinematics
            self._sync_kinematics = False
            return flag

    def _clear_state_unlocked(self) -> None:
        self._engaged_initialized = False
        self._uarm_joint_anchor = None
        self._robot_joint_anchor = None
        self._prev_uarm_xyz = None
        self._last_joint_action = None

    def reset(self) -> None:
        """Reset teleop state back to autonomous on episode boundary."""
        with self._phase_lock:
            self._phase = "autonomous"
            self._sync_kinematics = True
            self._clear_state_unlocked()
        while True:
            try:
                self._misc_keys.get_nowait()
            except Empty:
                break

    @property
    def action_features(self) -> dict:
        if self.config.action_mode == "joint":
            names = list(JOINT_NAMES)
            if self.config.gripper_servo_id is not None:
                names.append("gripper.pos")
            return {
                "dtype": "float32",
                "shape": (len(names),),
                "names": {n: i for i, n in enumerate(names)},
            }
        if self.config.gripper_servo_id is not None:
            return {
                "dtype": "float32",
                "shape": (4,),
                "names": {"delta_x": 0, "delta_y": 1, "delta_z": 2, "gripper": 3},
            }
        return {
            "dtype": "float32",
            "shape": (3,),
            "names": {"delta_x": 0, "delta_y": 1, "delta_z": 2},
        }

    def connect(self, calibrate: bool = True) -> None:
        super().connect(calibrate=calibrate)
        from pynput import keyboard

        def on_press(key):
            if key == keyboard.Key.space:
                with self._phase_lock:
                    if self._phase == "autonomous":
                        self._phase = "paused"
                        self._clear_state_unlocked()
                        logger.info(
                            "[HIL-SERL] PAUSED (FR3 holding) — align U-Arm & press Tab to correct, or Space to resume policy"
                        )
                    elif self._phase == "paused":
                        self._phase = "autonomous"
                        self._sync_kinematics = True
                        self._clear_state_unlocked()
                        logger.info("[HIL-SERL] AUTONOMOUS (Policy active)")
                    elif self._phase == "correcting":
                        self._phase = "paused"
                        self._clear_state_unlocked()
                        logger.info(
                            "[HIL-SERL] PAUSED (FR3 holding) — press Space again to resume policy, or Tab to re-engage U-Arm"
                        )
            elif key == keyboard.Key.tab:
                with self._phase_lock:
                    if self._phase == "paused":
                        self._phase = "correcting"
                        self._sync_kinematics = True
                        self._clear_state_unlocked()
                        self._reset_gripper_startup()
                        logger.info("[HIL-SERL] CORRECTING (DAgger 7-joint clutch active) — press Tab to pause")
                    elif self._phase == "correcting":
                        self._phase = "paused"
                        self._clear_state_unlocked()
                        logger.info(
                            "[HIL-SERL] PAUSED (FR3 holding) — press Tab to continue teleop, or Space to resume policy"
                        )
            elif hasattr(key, "char") and key.char is not None:
                ch = key.char.lower()
                if ch in ("s", "q", "r"):
                    with self._phase_lock:
                        self._phase = "autonomous"
                        self._sync_kinematics = True
                        self._clear_state_unlocked()
                    self._misc_keys.put(ch)

        self._listener = keyboard.Listener(on_press=on_press)
        self._listener.start()

    def disconnect(self) -> None:
        if self._listener is not None:
            self._listener.stop()
            self._listener = None
        super().disconnect()

    def update_robot_state(
        self, observation: dict[str, Any], ik_solution: np.ndarray | list[float] | None = None
    ) -> None:
        del ik_solution
        if all(k in observation for k in JOINT_NAMES):
            q_obs = np.array([float(observation[k]) for k in JOINT_NAMES], dtype=float)
            self._measured_q = q_obs
            if self.config.action_mode != "joint":
                self._measured_ee_xyz = self._kinematics.forward_kinematics(q_obs)[:3, 3]
        if "gripper.pos" in observation:
            self._measured_gripper_pos = float(observation["gripper.pos"])

    def update_robot_observation(self, observation: dict[str, Any]) -> None:
        self.update_robot_state(observation, ik_solution=None)

    @check_if_not_connected
    def get_action(self) -> np.ndarray | dict[str, float]:
        with self._phase_lock:
            phase = self._phase

        if phase != "correcting":
            with self._phase_lock:
                self._clear_state_unlocked()
            if self.config.action_mode == "joint":
                dim = 8 if self.config.gripper_servo_id is not None else 7
                return np.zeros(dim, dtype=np.float32)
            out = {"delta_x": 0.0, "delta_y": 0.0, "delta_z": 0.0}
            if self.config.gripper_servo_id is not None:
                out["gripper"] = 1.0
            return out

        raw = super().get_action()
        q_uarm = np.array([float(raw[k]) for k in JOINT_NAMES], dtype=float)

        with self._phase_lock:
            first_frame = not self._engaged_initialized
            self._engaged_initialized = True

        if first_frame:
            if self._measured_q is not None and self.config.clutch_mode != "never":
                self._uarm_joint_anchor = q_uarm.copy()
                self._robot_joint_anchor = self._measured_q.copy()
            if self._measured_gripper_pos is not None:
                with self._state_lock:
                    self._gripper_closed_state = (
                        self._measured_gripper_pos < self.config.ee_gripper_close_threshold
                    )

        if (
            self.config.clutch_mode != "never"
            and self._uarm_joint_anchor is not None
            and self._robot_joint_anchor is not None
        ):
            q_cmd = np.clip(
                self._robot_joint_anchor + (q_uarm - self._uarm_joint_anchor),
                np.asarray(MOCK_JOINT_LOWER, dtype=float) + 0.02,
                np.asarray(MOCK_JOINT_UPPER, dtype=float) - 0.02,
            )
        else:
            q_cmd = q_uarm

        joint_cmd = {k: float(q_cmd[i]) for i, k in enumerate(JOINT_NAMES)}
        discrete_gripper = 1.0
        gripper_width = float(self.config.gripper_output_open)
        if self.config.gripper_servo_id is not None:
            with self._state_lock:
                gripper_active = self._gripper_active
                closed_state = self._gripper_closed_state
            if not gripper_active:
                gripper_width = (
                    float(self.config.gripper_output_closed)
                    if closed_state
                    else float(self.config.gripper_output_open)
                )
                discrete_gripper = 1.0
            else:
                gripper_width = float(raw.get("gripper.pos", self.config.gripper_output_open))
                if gripper_width < self.config.ee_gripper_close_threshold:
                    discrete_gripper = 0.0
                elif gripper_width > self.config.ee_gripper_open_threshold:
                    discrete_gripper = 2.0
                else:
                    discrete_gripper = 1.0
            joint_cmd["gripper.pos"] = gripper_width

        with self._phase_lock:
            self._last_joint_action = joint_cmd

        if self.config.action_mode == "joint":
            if self.config.gripper_servo_id is not None:
                return np.array([*q_cmd, gripper_width], dtype=np.float32)
            return np.asarray(q_cmd, dtype=np.float32)

        cmd_ee_xyz = self._kinematics.forward_kinematics(q_cmd)[:3, 3]
        if self._measured_ee_xyz is not None:
            dxyz = np.clip((cmd_ee_xyz - self._measured_ee_xyz) / self.config.ee_step_size, -1.0, 1.0)
        else:
            if self._prev_uarm_xyz is None:
                dxyz = np.zeros(3, dtype=float)
            else:
                dxyz = np.clip((cmd_ee_xyz - self._prev_uarm_xyz) / self.config.ee_step_size, -1.0, 1.0)
            self._prev_uarm_xyz = cmd_ee_xyz

        out = {
            "delta_x": float(dxyz[0]),
            "delta_y": float(dxyz[1]),
            "delta_z": float(dxyz[2]),
        }
        if self.config.gripper_servo_id is not None:
            out["gripper"] = discrete_gripper
        return out

    def get_teleop_events(self) -> dict[TeleopEvents, bool]:
        terminate = False
        success = False
        rerecord = False
        while True:
            try:
                ch = self._misc_keys.get_nowait()
            except Empty:
                break
            if ch == "s":
                success = True
                terminate = True
            elif ch == "q":
                terminate = True
            elif ch == "r":
                terminate = True
                rerecord = True
        if terminate:
            with self._phase_lock:
                self._phase = "autonomous"
                self._sync_kinematics = True
                self._clear_state_unlocked()
        with self._phase_lock:
            is_correcting = self._phase == "correcting"
        return {
            TeleopEvents.IS_INTERVENTION: is_correcting,
            TeleopEvents.TERMINATE_EPISODE: terminate,
            TeleopEvents.SUCCESS: success,
            TeleopEvents.RERECORD_EPISODE: rerecord,
        }
