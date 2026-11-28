"""Base-frame differential IK for small Cartesian keyboard increments.

Real hardware supplies its own measured pose and Jacobian through pylibfranka.
The nominal model below is used only by the software mock.
"""

import math
from collections.abc import Sequence
from typing import Any

import numpy as np

from .config_franka import JOINT_NAMES, positive_finite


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
