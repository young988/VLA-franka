"""Base-frame differential IK for small Cartesian keyboard increments.

Real hardware supplies its own measured pose and Jacobian through pylibfranka.
The nominal model below is used only by the software mock.
"""

import math
from collections.abc import Sequence
from typing import Any

import numpy as np

from .config_franka import FR3_DEFAULT_HOME_Q, JOINT_NAMES, MOCK_JOINT_LOWER, MOCK_JOINT_UPPER, positive_finite


def _vector(values: Sequence[float], size: int, name: str) -> np.ndarray:
    array = np.asarray(values)
    if array.shape != (size,) or array.dtype.kind not in "fiu" or not np.isfinite(array).all():
        raise ValueError(f"{name} must contain {size} finite numeric values")
    return array.astype(float)


def cartesian_delta_to_joint_action(
    state: dict[str, Any],
    delta: Sequence[float],
    damping: float = 0.01,
    *,
    joint_reference: Sequence[float] | None = None,
) -> dict[str, float]:
    """Convert [dx, dy, dz, drx, dry, drz] in base axes to absolute joint rad.

    Rotation is a small spatial rotation vector, not Euler-angle increments.
    The Jacobian is evaluated at measured q. A caller streaming position targets
    should supply this sample's q_d as joint_reference so measured tracking error
    is not added back to every command. No previous requested delta is accumulated.
    Damped least squares regularizes singular directions.
    No application joint clipping, speed cap, or workspace box is applied.
    """
    positive_finite("damping", damping)
    q = _vector(state["q"] if joint_reference is None else joint_reference, 7, "joint reference")
    increment = _vector(delta, 6, "Cartesian delta")
    jacobian = _vector(state["jacobian"], 42, "Jacobian").reshape(6, 7, order="F")
    if state.get("fault") or state.get("current_errors"):
        raise RuntimeError("Cannot compute a motion target from a faulted robot state")
    if not np.any(increment):
        return dict(zip(JOINT_NAMES, q.tolist(), strict=True))
    dq = jacobian.T @ np.linalg.solve(jacobian @ jacobian.T + damping**2 * np.eye(6), increment)
    if not np.isfinite(dq).all():
        raise RuntimeError("Differential IK produced a non-finite target")
    # Reject a numerically unachievable direction rather than silently sending
    # an unrelated movement. This is solver validity, not a workspace limit.
    if np.linalg.norm(jacobian @ dq - increment) > 0.5 * np.linalg.norm(increment):
        raise RuntimeError("Requested Cartesian direction is ill-conditioned at this pose")
    return dict(zip(JOINT_NAMES, (q + dq).tolist(), strict=True))


def mock_kinematics(joints: Sequence[float]) -> tuple[np.ndarray, np.ndarray]:
    """Nominal FR3 flange FK/Jacobian for mock tests, without a physical tool.

    Craig modified-DH parameters from Franka's robot specifications. This does
    not model the actual robot calibration, configured tool, or dynamics.
    """
    q = _vector(joints, 7, "q")
    a = (0.0, 0.0, 0.0, 0.0825, -0.0825, 0.0, 0.088)
    d = (0.333, 0.0, 0.316, 0.0, 0.384, 0.0, 0.0)
    alpha = (0.0, -math.pi / 2, math.pi / 2, math.pi / 2, -math.pi / 2, math.pi / 2, math.pi / 2)
    transform = np.eye(4)
    axes, origins = [], []
    for angle, length, offset, twist in zip(q, a, d, alpha, strict=True):
        ca, sa = math.cos(twist), math.sin(twist)
        fixed = np.array([[1, 0, 0, length], [0, ca, -sa, 0], [0, sa, ca, 0], [0, 0, 0, 1]])
        transform = transform @ fixed
        axes.append(transform[:3, 2].copy())
        origins.append(transform[:3, 3].copy())
        cq, sq = math.cos(angle), math.sin(angle)
        joint = np.array([[cq, -sq, 0, 0], [sq, cq, 0, 0], [0, 0, 1, offset], [0, 0, 0, 1]])
        transform = transform @ joint
    flange = np.eye(4)
    flange[2, 3] = 0.107
    transform = transform @ flange
    jacobian = np.stack(
        [np.r_[np.cross(axis, transform[:3, 3] - origin), axis] for axis, origin in zip(axes, origins)],
        axis=1,
    )
    return transform, jacobian


class FrankaKinematics:
    """Radians-native FR3 FK/IK adapter compatible with LeRobot's RL kinematic pipeline."""

    def __init__(
        self,
        joint_names: Sequence[str] | None = None,
        damping: float = 0.02,
        natural_tabletop_posture: bool = False,
        nullspace_posture: bool = True,
    ) -> None:
        from scipy.spatial.transform import Rotation, Slerp

        self.joint_names = list(JOINT_NAMES) if joint_names is None else list(joint_names)[:7]
        self.damping = float(damping)
        self.natural_tabletop_posture = bool(natural_tabletop_posture)
        self.nullspace_posture = bool(nullspace_posture)
        self._q_home = np.asarray(FR3_DEFAULT_HOME_Q, dtype=float)
        self._q_lower = np.asarray(MOCK_JOINT_LOWER, dtype=float) + 0.05
        self._q_upper = np.asarray(MOCK_JOINT_UPPER, dtype=float) - 0.05
        self._null_weights = np.array([0.05, 0.05, 4.0, 0.1, 4.0, 0.05, 2.0], dtype=float)
        t_home, _ = mock_kinematics(self._q_home)
        self._r_home = t_home[:3, :3].copy()
        t_down, _ = mock_kinematics([0.0, 0.4, 0.0, -2.35, 0.0, 2.75, math.pi / 4])
        self._posture_slerp = Slerp(
            [0.0, 1.0],
            Rotation.concatenate(
                [Rotation.from_matrix(t_down[:3, :3]), Rotation.from_matrix(t_home[:3, :3])]
            ),
        )

    @property
    def home_rotation(self) -> np.ndarray:
        """3x3 EE rotation matrix at FR3_DEFAULT_HOME_Q (singularity-free reference frame)."""
        return self._r_home.copy()

    def joints_to_ee_state_7d(self, joint_pos: Sequence[float], gripper_pos: float) -> np.ndarray:
        """Convert 7 arm joints + gripper width to singularity-free 7D state [x, y, z, rx, ry, rz, gripper]."""
        from scipy.spatial.transform import Rotation

        transform = self.forward_kinematics(np.asarray(joint_pos[:7], dtype=float))
        pos = transform[:3, 3]
        rel_rotvec = Rotation.from_matrix(transform[:3, :3] @ self._r_home.T).as_rotvec()
        return np.array([*pos, *rel_rotvec, float(gripper_pos)], dtype=np.float32)

    def forward_kinematics(self, joint_pos: np.ndarray) -> np.ndarray:
        """Compute 4x4 EE pose from joint positions in radians."""
        q = np.asarray(joint_pos[:7], dtype=float)
        transform, _ = mock_kinematics(q)
        return transform

    def inverse_kinematics(
        self,
        current_joint_pos: np.ndarray,
        desired_ee_pose: np.ndarray,
        position_weight: float = 1.0,
        orientation_weight: float = 1.0,
        max_iters: int = 8,
    ) -> np.ndarray:
        """Solve damped least-squares IK in radians starting from ``current_joint_pos``."""
        from scipy.spatial.transform import Rotation

        q = np.asarray(current_joint_pos[:7], dtype=float).copy()
        desired_pos = desired_ee_pose[:3, 3]
        if self.natural_tabletop_posture:
            alpha = float(np.clip((desired_pos[2] - 0.25) / (0.56 - 0.25), 0.0, 1.0))
            desired_rot = self._posture_slerp([alpha])[0].as_matrix()
            weights = np.array([position_weight] * 3 + [0.6] * 3, dtype=float)
        else:
            desired_rot = desired_ee_pose[:3, :3]
            weights = np.array([position_weight] * 3 + [orientation_weight] * 3, dtype=float)

        for _ in range(max_iters):
            curr_pose, jac = mock_kinematics(q)
            pos_err = desired_pos - curr_pose[:3, 3]
            rot_err = Rotation.from_matrix(desired_rot @ curr_pose[:3, :3].T).as_rotvec()
            err = weights * np.concatenate([pos_err, rot_err])
            if not self.natural_tabletop_posture and np.linalg.norm(err) < 1e-4:
                break
            w_jac = weights[:, None] * jac
            j_pinv = w_jac.T @ np.linalg.inv(w_jac @ w_jac.T + (self.damping**2) * np.eye(6))
            dq = j_pinv @ err
            if self.natural_tabletop_posture or self.nullspace_posture:
                dq_null = (np.eye(7) - j_pinv @ w_jac) @ (0.5 * self._null_weights * (self._q_home - q))
                q = np.clip(q + np.clip(dq + dq_null, -0.20, 0.20), self._q_lower, self._q_upper)
            else:
                q = q + np.clip(dq, -0.25, 0.25)

        if len(current_joint_pos) > 7:
            result = np.array(current_joint_pos, dtype=float, copy=True)
            result[:7] = q
            return result
        return q
