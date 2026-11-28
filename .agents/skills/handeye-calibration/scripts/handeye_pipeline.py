"""Standalone camera intrinsic and hand-eye calibration pipeline.

Ported from `/home/young/ros2_ws/src/handeye_calibration` with zero ROS 2
or robot-control dependencies, compatible with OpenCV 4.5 through 4.14+.

Core capabilities:
1. Target corner detection & PnP (`chessboard`, `charuco`, `aruco_grid`, `single_aruco`)
2. Camera intrinsic calibration with iterative outlier rejection
3. Hand-eye calibration (`eye_in_hand` and `eye_to_hand`) with two-stage RANSAC
   (PnP RANSAC + target-translation-consistency RANSAC) and CSV/JSON export.
"""

from __future__ import annotations

import argparse
import csv
import json
import logging
from dataclasses import dataclass
from math import cos, pi, sin
from pathlib import Path
from typing import Any

import cv2
import numpy as np

_LOG = logging.getLogger(__name__)

BOARD_PRESETS: dict[str, dict[str, Any]] = {
    "chessboard": {
        "dictionary": "DICT_ARUCO_ORIGINAL",
        "marker_id": 582,
        "marker_size": 0.1,
        "squares_x": 11,
        "squares_y": 8,
        "square_size": 0.015,
    },
    "single_aruco": {
        "dictionary": "DICT_ARUCO_ORIGINAL",
        "marker_id": 582,
        "marker_size": 0.1,
        "squares_x": 1,
        "squares_y": 1,
        "square_size": 0.1,
    },
    "charuco": {
        "dictionary": "DICT_ARUCO_ORIGINAL",
        "marker_id": 582,
        "marker_size": 0.02,
        "squares_x": 5,
        "squares_y": 7,
        "square_size": 0.04,
    },
    "aruco_grid": {
        "dictionary": "DICT_ARUCO_ORIGINAL",
        "marker_id": 582,
        "marker_size": 0.03,
        "squares_x": 5,
        "squares_y": 7,
        "square_size": 0.04,
    },
}

VALID_CALIBRATION_SETUPS = ("eye_in_hand", "eye_to_hand")
IMAGE_EXTS = (".png", ".jpg", ".jpeg", ".bmp", ".tiff", ".tif")


def normalize_board_type(board_type: str) -> str:
    norm = str(board_type or "single_aruco").strip().lower().replace("-", "_")
    if norm in ("aruco", "single"):
        return "single_aruco"
    return norm


def normalize_setup(setup: str) -> str:
    norm = str(setup or "eye_in_hand").strip().lower().replace("-", "_")
    if norm not in VALID_CALIBRATION_SETUPS:
        raise ValueError(f"Unsupported calibration setup '{setup}'. Use eye_in_hand or eye_to_hand.")
    return norm


@dataclass(frozen=True)
class BoardConfig:
    """Calibration target geometry and ArUco dictionary parameters."""

    board_type: str
    dictionary: str
    marker_id: int
    marker_size: float
    squares_x: int
    squares_y: int
    square_size: float

    @classmethod
    def from_values(
        cls,
        board_type: str = "chessboard",
        dictionary: str = "auto",
        marker_id: int = 0,
        marker_size: float = 0.0,
        squares_x: int = 0,
        squares_y: int = 0,
        square_size: float = 0.0,
    ) -> BoardConfig:
        norm_type = normalize_board_type(board_type)
        preset = BOARD_PRESETS.get(norm_type, BOARD_PRESETS["single_aruco"])

        norm_dict = str(dictionary or "auto").strip()
        if norm_dict.lower() in ("", "auto"):
            norm_dict = str(preset["dictionary"])
        if not norm_dict.startswith("DICT_"):
            norm_dict = "DICT_" + norm_dict

        res_sq = float(preset["square_size"]) if square_size <= 0.0 else float(square_size)
        res_mk = float(preset["marker_size"]) if marker_size <= 0.0 else float(marker_size)
        if norm_type in ("charuco", "aruco_grid") and res_mk >= res_sq:
            res_mk = float(preset["marker_size"])

        return cls(
            board_type=norm_type,
            dictionary=norm_dict,
            marker_id=int(preset["marker_id"]) if marker_id <= 0 else int(marker_id),
            marker_size=res_mk,
            squares_x=int(preset["squares_x"]) if squares_x <= 0 else int(squares_x),
            squares_y=int(preset["squares_y"]) if squares_y <= 0 else int(squares_y),
            square_size=res_sq,
        )


def _aruco_dictionary(name: str) -> Any:
    dict_name = name if name.startswith("DICT_") else f"DICT_{name}"
    return cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dict_name, cv2.aruco.DICT_ARUCO_ORIGINAL))


def _detector_params() -> Any:
    if hasattr(cv2.aruco, "DetectorParameters"):
        return cv2.aruco.DetectorParameters()
    return cv2.aruco.DetectorParameters_create()


def _detect_aruco_markers(gray: np.ndarray, dictionary: Any) -> tuple[Any, Any]:
    params = _detector_params()
    if hasattr(cv2.aruco, "ArucoDetector"):
        detector = cv2.aruco.ArucoDetector(dictionary, params)
        corners, ids, _ = detector.detectMarkers(gray)
    else:
        corners, ids, _ = cv2.aruco.detectMarkers(gray, dictionary, parameters=params)
    return corners, ids


def _make_charuco_board(cfg: BoardConfig) -> Any:
    d = _aruco_dictionary(cfg.dictionary)
    if hasattr(cv2.aruco, "CharucoBoard_create"):
        return cv2.aruco.CharucoBoard_create(cfg.squares_x, cfg.squares_y, cfg.square_size, cfg.marker_size, d)
    return cv2.aruco.CharucoBoard((cfg.squares_x, cfg.squares_y), cfg.square_size, cfg.marker_size, d)


def _make_grid_board(cfg: BoardConfig) -> Any:
    d = _aruco_dictionary(cfg.dictionary)
    sep = cfg.square_size - cfg.marker_size
    if hasattr(cv2.aruco, "GridBoard_create"):
        return cv2.aruco.GridBoard_create(cfg.squares_x, cfg.squares_y, cfg.marker_size, sep, d)
    return cv2.aruco.GridBoard((cfg.squares_x, cfg.squares_y), cfg.marker_size, sep, d)


def detect_calibration_points(
    image: np.ndarray,
    config: BoardConfig,
) -> tuple[np.ndarray | None, np.ndarray | None]:
    """Detect 3D object points and 2D image points for supported board types."""
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY) if image.ndim == 3 else image

    if config.board_type == "chessboard":
        pattern = (config.squares_x, config.squares_y)
        ok, corners = cv2.findChessboardCorners(gray, pattern)
        if not ok:
            return None, None
        criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
        refined = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)
        obj = np.zeros((config.squares_x * config.squares_y, 3), dtype=np.float32)
        grid = np.mgrid[0:config.squares_x, 0:config.squares_y].T.reshape(-1, 2)
        obj[:, :2] = grid * float(config.square_size)
        return obj, refined.reshape(-1, 2).astype(np.float32)

    if config.board_type == "charuco":
        board = _make_charuco_board(config)
        if hasattr(cv2.aruco, "CharucoDetector"):
            detector = cv2.aruco.CharucoDetector(board)
            charuco_corners, charuco_ids, _, _ = detector.detectBoard(gray)
            count = 0 if charuco_corners is None else len(charuco_corners)
        else:
            aruco_dict = _aruco_dictionary(config.dictionary)
            corners, ids, _ = _detect_aruco_markers(gray, aruco_dict)
            if ids is None:
                return None, None
            count, charuco_corners, charuco_ids = cv2.aruco.interpolateCornersCharuco(corners, ids, gray, board)
        if not count or count < 4 or charuco_ids is None:
            return None, None
        board_corners = board.getChessboardCorners() if hasattr(board, "getChessboardCorners") else board.chessboardCorners
        obj = np.asarray([board_corners[int(i)] for i in charuco_ids.flatten()], dtype=np.float32)
        return obj, charuco_corners.reshape(-1, 2).astype(np.float32)

    aruco_dict = _aruco_dictionary(config.dictionary)
    corners, ids = _detect_aruco_markers(gray, aruco_dict)
    if ids is None:
        return None, None

    if config.board_type == "aruco_grid":
        board = _make_grid_board(config)
        ids_flat = np.asarray(board.getIds() if hasattr(board, "getIds") else board.ids).flatten()
        obj_by_marker = board.getObjPoints() if hasattr(board, "getObjPoints") else board.objPoints
        id_to_idx = {int(mid): i for i, mid in enumerate(ids_flat)}
        obj_pts: list[np.ndarray] = []
        img_pts: list[np.ndarray] = []
        for mc, mid in zip(corners, ids.flatten()):
            idx = id_to_idx.get(int(mid))
            if idx is None:
                continue
            obj_pts.append(np.asarray(obj_by_marker[idx], dtype=np.float32).reshape(4, 3))
            img_pts.append(mc.reshape(4, 2).astype(np.float32))
        if not obj_pts:
            return None, None
        return np.vstack(obj_pts), np.vstack(img_pts)

    if config.board_type == "single_aruco":
        target = int(config.marker_id)
        for mc, mid in zip(corners, ids.flatten()):
            if int(mid) != target:
                continue
            half = config.marker_size / 2.0
            obj = np.array(
                [[-half, half, 0.0], [half, half, 0.0], [half, -half, 0.0], [-half, -half, 0.0]],
                dtype=np.float32,
            )
            return obj, mc.reshape(4, 2).astype(np.float32)
        return None, None

    raise ValueError(f"Unsupported board_type: {config.board_type}")


def estimate_board_pose(
    image: np.ndarray,
    config: BoardConfig,
    K: np.ndarray,
    distortion: np.ndarray | None = None,
    *,
    use_ransac: bool = True,
    ransac_iterations: int = 100,
    ransac_reprojection_error: float = 3.0,
    ransac_confidence: float = 0.99,
) -> tuple[np.ndarray, np.ndarray]:
    """Estimate target-to-camera pose `(R, T)` via PnP or PnP-RANSAC."""
    if distortion is None:
        distortion = np.zeros((1, 5), dtype=np.float64)
    obj_pts, img_pts = detect_calibration_points(image, config)
    if obj_pts is None or img_pts is None:
        raise RuntimeError(f"Calibration target ({config.board_type}) not found in image")
    obj64 = np.asarray(obj_pts, dtype=np.float64)
    img64 = np.asarray(img_pts, dtype=np.float64)
    if use_ransac and len(obj64) >= 6:
        ok, rvec, tvec, _ = cv2.solvePnPRansac(
            obj64,
            img64,
            K,
            distortion,
            iterationsCount=int(ransac_iterations),
            reprojectionError=float(ransac_reprojection_error),
            confidence=float(ransac_confidence),
        )
    else:
        ok, rvec, tvec = cv2.solvePnP(obj64, img64, K, distortion)
    if not ok:
        raise RuntimeError("solvePnP failed")
    R, _ = cv2.Rodrigues(rvec)
    return R, tvec.reshape(3, 1)


def _list_images(image_dir: Path) -> list[Path]:
    return sorted(p for p in image_dir.rglob("*") if p.is_file() and p.suffix.lower() in IMAGE_EXTS)


def write_intrinsics(path: Path, K: np.ndarray, header: str = "fx 0 cx / 0 fy cy / 0 0 1") -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    np.savetxt(path, np.asarray(K, dtype=np.float64).reshape(3, 3), fmt="%.6f", header=header)


def resolve_intrinsics(
    sample_dir: Path,
    source: str = "auto",
    explicit_file: str = "",
    manual_params: tuple[float, float, float, float] | None = None,
) -> tuple[np.ndarray, str]:
    """Resolve 3x3 intrinsics matrix `K` from explicit file, saved txt files, or manual fx/fy/cx/cy."""
    src = str(source or "auto").strip().lower()
    if src == "manual":
        if manual_params is None:
            raise ValueError("manual_params=(fx, fy, cx, cy) required for intrinsics_source='manual'")
        fx, fy, cx, cy = manual_params
        return np.array([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]], dtype=np.float64), "manual"

    candidates: list[Path] = []
    if explicit_file:
        candidates.append(Path(explicit_file))
    if src == "calibrated":
        candidates.append(sample_dir / "camera_intrinsics_calibrated.txt")
    elif src == "camera_info":
        candidates.extend([sample_dir / "camera_intrinsics_camera_info.txt", sample_dir / "camera_intrinsics.txt"])
    elif src == "auto":
        candidates.extend([
            sample_dir / "camera_intrinsics_calibrated.txt",
            sample_dir / "camera_intrinsics_camera_info.txt",
            sample_dir / "camera_intrinsics.txt",
        ])
    elif src != "file":
        raise ValueError(f"Unsupported intrinsics_source '{source}'")

    for cand in candidates:
        if cand.is_file():
            K = np.loadtxt(cand).reshape(3, 3).astype(np.float64)
            return K, str(cand)

    if src == "auto" and manual_params is not None:
        fx, fy, cx, cy = manual_params
        return np.array([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]], dtype=np.float64), "manual"

    raise FileNotFoundError(f"No intrinsics found for source='{source}'. Checked: {[str(c) for c in candidates]}")


def _per_image_reprojection_errors(
    obj_list: list[np.ndarray],
    img_list: list[np.ndarray],
    rvecs: Any,
    tvecs: Any,
    K: np.ndarray,
    dist: np.ndarray,
) -> list[tuple[float, float]]:
    errs: list[tuple[float, float]] = []
    for obj, img, rv, tv in zip(obj_list, img_list, rvecs, tvecs):
        proj, _ = cv2.projectPoints(obj, rv, tv, K, dist)
        e = np.linalg.norm(proj.reshape(-1, 2) - img.reshape(-1, 2), axis=1)
        errs.append((float(np.mean(e)), float(np.max(e))))
    return errs


def calibrate_camera_intrinsics(
    image_dir: Path,
    board_config: BoardConfig,
    output_dir: Path | None = None,
    *,
    outlier_threshold_px: float = 0.0,
    outlier_iterations: int = 0,
    min_frames: int = 5,
) -> dict[str, Any]:
    """Calibrate camera intrinsics and distortion with optional worst-frame rejection."""
    out_dir = output_dir or image_dir.parent
    out_dir.mkdir(parents=True, exist_ok=True)
    images = _list_images(image_dir)

    obj_list: list[np.ndarray] = []
    img_list: list[np.ndarray] = []
    names: list[str] = []
    img_size: tuple[int, int] | None = None

    for p in images:
        bgr = cv2.imread(str(p))
        if bgr is None:
            continue
        obj_pts, img_pts = detect_calibration_points(bgr, board_config)
        if obj_pts is None or img_pts is None:
            continue
        obj_list.append(obj_pts)
        img_list.append(img_pts)
        names.append(p.name)
        img_size = (bgr.shape[1], bgr.shape[0])

    if len(obj_list) < min_frames or img_size is None:
        raise RuntimeError(f"Need at least {min_frames} valid board detections, got {len(obj_list)}")

    active = list(range(len(obj_list)))
    rejected: list[dict[str, Any]] = []
    for it in range(int(outlier_iterations) + 1):
        act_obj = [obj_list[i] for i in active]
        act_img = [img_list[i] for i in active]
        rms, K, dist, rvecs, tvecs = cv2.calibrateCamera(act_obj, act_img, img_size, None, None)
        errs = _per_image_reprojection_errors(act_obj, act_img, rvecs, tvecs, K, dist)
        if outlier_threshold_px <= 0.0 or it >= outlier_iterations:
            break
        worst_idx, (w_mean, w_max) = max(enumerate(errs), key=lambda x: x[1][0])
        if w_mean <= outlier_threshold_px or len(active) <= min_frames:
            break
        dropped = active.pop(worst_idx)
        rejected.append({"image": names[dropped], "mean_px": round(w_mean, 4), "max_px": round(w_max, 4)})

    calib_path = out_dir / "camera_intrinsics_calibrated.txt"
    write_intrinsics(calib_path, K, header=f"{board_config.board_type} calibrated intrinsics")

    old_path = out_dir / "camera_intrinsics.txt"
    comp_path = None
    if old_path.is_file():
        K_old = np.loadtxt(old_path).reshape(3, 3)
        comp_path = out_dir / "camera_intrinsics_comparison.txt"
        comp_path.write_text(
            "Calibration comparison\n"
            f"RMS reprojection error: {rms:.4f} px\n"
            f"old: fx={K_old[0,0]:.4f} fy={K_old[1,1]:.4f} cx={K_old[0,2]:.4f} cy={K_old[1,2]:.4f}\n"
            f"new: fx={K[0,0]:.4f} fy={K[1,1]:.4f} cx={K[0,2]:.4f} cy={K[1,2]:.4f}\n",
            encoding="utf-8",
        )

    return {
        "rms_px": round(float(rms), 4),
        "K": K.tolist(),
        "dist": dist.ravel().tolist(),
        "used_frames": len(active),
        "rejected_frames": rejected,
        "per_image_errors": [
            {"image": names[active[i]], "mean_px": round(m, 4), "max_px": round(mx, 4)}
            for i, (m, mx) in enumerate(errs)
        ],
        "intrinsics_file": str(calib_path),
        "comparison_file": str(comp_path) if comp_path else None,
    }


def _rpy_deg_to_matrix(rx_deg: float, ry_deg: float, rz_deg: float) -> np.ndarray:
    rx, ry, rz = rx_deg * pi / 180.0, ry_deg * pi / 180.0, rz_deg * pi / 180.0
    Rx = np.array([[1.0, 0.0, 0.0], [0.0, cos(rx), -sin(rx)], [0.0, sin(rx), cos(rx)]])
    Ry = np.array([[cos(ry), 0.0, sin(ry)], [0.0, 1.0, 0.0], [-sin(ry), 0.0, cos(ry)]])
    Rz = np.array([[cos(rz), -sin(rz), 0.0], [sin(rz), cos(rz), 0.0], [0.0, 0.0, 1.0]])
    return Rz @ Ry @ Rx


def make_homogeneous(R: np.ndarray, T: np.ndarray) -> np.ndarray:
    mat = np.eye(4, dtype=np.float64)
    mat[:3, :3] = np.asarray(R, dtype=np.float64).reshape(3, 3)
    mat[:3, 3:4] = np.asarray(T, dtype=np.float64).reshape(3, 1)
    return mat


def read_robot_poses_csv(pose_path: Path) -> tuple[list[np.ndarray], list[np.ndarray]]:
    """Read `tx,ty,tz,rx,ry,rz` (meters + extrinsic XYZ deg) from CSV."""
    R_list: list[np.ndarray] = []
    T_list: list[np.ndarray] = []
    with pose_path.open("r", newline="", encoding="utf-8") as f:
        for row in csv.reader(f):
            if not row or row[0].strip().lower() in ("tx", "x"):
                continue
            if len(row) < 6:
                raise ValueError(f"Expected tx,ty,tz,rx,ry,rz row, got: {row}")
            tx, ty, tz, rx, ry, rz = [float(v) for v in row[:6]]
            R_list.append(_rpy_deg_to_matrix(rx, ry, rz))
            T_list.append(np.array([[tx], [ty], [tz]], dtype=np.float64))
    return R_list, T_list


def target_consistency_translations(
    setup: str,
    R_base_to_ee: list[np.ndarray],
    T_base_to_ee: list[np.ndarray],
    R_target_to_cam: list[np.ndarray],
    T_target_to_cam: list[np.ndarray],
    R_cam_to_ref: np.ndarray,
    T_cam_to_ref: np.ndarray,
) -> np.ndarray:
    """Compute invariant target translations (`target->base` for eye_in_hand, `target->ee` for eye_to_hand)."""
    norm_setup = normalize_setup(setup)
    T_cam_ref = make_homogeneous(R_cam_to_ref, T_cam_to_ref)
    pts: list[np.ndarray] = []
    for Rb, Tb, Rt, Tt in zip(R_base_to_ee, T_base_to_ee, R_target_to_cam, T_target_to_cam):
        T_base_ee = make_homogeneous(Rb, Tb)
        T_tgt_cam = make_homogeneous(Rt, Tt)
        if norm_setup == "eye_in_hand":
            T_inv = T_base_ee @ T_cam_ref @ T_tgt_cam
        else:
            T_inv = np.linalg.inv(T_base_ee) @ T_cam_ref @ T_tgt_cam
        pts.append(T_inv[:3, 3])
    return np.asarray(pts, dtype=np.float64)


def verification_stats(
    setup: str,
    R_base_to_ee: list[np.ndarray],
    T_base_to_ee: list[np.ndarray],
    R_target_to_cam: list[np.ndarray],
    T_target_to_cam: list[np.ndarray],
    R_cam_to_ref: np.ndarray,
    T_cam_to_ref: np.ndarray,
) -> tuple[float, float, np.ndarray, np.ndarray]:
    trans = target_consistency_translations(
        setup, R_base_to_ee, T_base_to_ee, R_target_to_cam, T_target_to_cam, R_cam_to_ref, T_cam_to_ref
    )
    mean_t = trans.mean(axis=0)
    devs = np.linalg.norm(trans - mean_t, axis=1)
    return float(np.sqrt(np.mean(devs ** 2))), float(np.max(devs)), mean_t, devs


def solve_handeye_calibration(
    setup: str,
    R_base_to_ee: list[np.ndarray],
    T_base_to_ee: list[np.ndarray],
    R_target_to_cam: list[np.ndarray],
    T_target_to_cam: list[np.ndarray],
) -> list[dict[str, Any]]:
    """Solve all OpenCV hand-eye methods for `eye_in_hand` or `eye_to_hand`, sorted by RMSE."""
    norm_setup = normalize_setup(setup)
    if len(R_base_to_ee) < 3:
        raise RuntimeError(f"Need at least 3 valid pose/image pairs, got {len(R_base_to_ee)}")

    results: list[dict[str, Any]] = []
    if norm_setup == "eye_to_hand":
        for name, method in (
            ("ROBOT_WORLD_HAND_EYE_SHAH", cv2.CALIB_ROBOT_WORLD_HAND_EYE_SHAH),
            ("ROBOT_WORLD_HAND_EYE_LI", cv2.CALIB_ROBOT_WORLD_HAND_EYE_LI),
        ):
            try:
                _Rt, _Tt, R_bc, T_bc = cv2.calibrateRobotWorldHandEye(
                    R_target_to_cam, T_target_to_cam, R_base_to_ee, T_base_to_ee, method=method
                )
            except cv2.error:
                continue
            cam_to_base = np.linalg.inv(make_homogeneous(R_bc, T_bc))
            R_cb, T_cb = cam_to_base[:3, :3], cam_to_base[:3, 3:4]
            rmse, max_dev, _, _ = verification_stats(
                norm_setup, R_base_to_ee, T_base_to_ee, R_target_to_cam, T_target_to_cam, R_cb, T_cb
            )
            results.append({"method": name, "rmse": rmse, "max_dev": max_dev, "R": R_cb, "T": T_cb})
    else:
        for name, method in (
            ("TSAI", cv2.CALIB_HAND_EYE_TSAI),
            ("PARK", cv2.CALIB_HAND_EYE_PARK),
            ("HORAUD", cv2.CALIB_HAND_EYE_HORAUD),
            ("ANDREFF", cv2.CALIB_HAND_EYE_ANDREFF),
            ("DANIILIDIS", cv2.CALIB_HAND_EYE_DANIILIDIS),
        ):
            try:
                R_cb, T_cb = cv2.calibrateHandEye(
                    R_base_to_ee, T_base_to_ee, R_target_to_cam, T_target_to_cam, method=method
                )
            except cv2.error:
                continue
            T_cb = np.asarray(T_cb, dtype=np.float64).reshape(3, 1)
            rmse, max_dev, _, _ = verification_stats(
                norm_setup, R_base_to_ee, T_base_to_ee, R_target_to_cam, T_target_to_cam, R_cb, T_cb
            )
            results.append({"method": name, "rmse": rmse, "max_dev": max_dev, "R": R_cb, "T": T_cb})

    if not results:
        raise RuntimeError(f"OpenCV hand-eye solver produced no valid result for setup='{norm_setup}'")
    return sorted(results, key=lambda r: r["rmse"])


def ransac_handeye_indices(
    setup: str,
    R_base_to_ee: list[np.ndarray],
    T_base_to_ee: list[np.ndarray],
    R_target_to_cam: list[np.ndarray],
    T_target_to_cam: list[np.ndarray],
    *,
    threshold: float = 0.005,
    iterations: int = 100,
    min_inliers: int = 6,
    sample_size: int = 3,
    random_seed: int = 7,
) -> list[int]:
    """Find consensus inlier sample indices via target translation consistency."""
    total = len(R_base_to_ee)
    if total < max(int(sample_size), 3):
        return list(range(total))
    eff_min = min(int(min_inliers), total)
    rng = np.random.default_rng(int(random_seed))
    best_indices: list[int] = []
    best_err = float("inf")
    all_idx = np.arange(total)

    for _ in range(int(iterations)):
        pick = sorted(rng.choice(all_idx, size=int(sample_size), replace=False).tolist())
        try:
            cands = solve_handeye_calibration(
                setup,
                [R_base_to_ee[i] for i in pick],
                [T_base_to_ee[i] for i in pick],
                [R_target_to_cam[i] for i in pick],
                [T_target_to_cam[i] for i in pick],
            )
        except (RuntimeError, ValueError, cv2.error, np.linalg.LinAlgError) as exc:
            _LOG.debug("RANSAC hypothesis skipped: %s", exc)
            continue
        best_cand = cands[0]
        trans = target_consistency_translations(
            setup, R_base_to_ee, T_base_to_ee, R_target_to_cam, T_target_to_cam, best_cand["R"], best_cand["T"]
        )
        devs = np.linalg.norm(trans - np.median(trans, axis=0), axis=1)
        inliers = np.where(devs <= float(threshold))[0].tolist()
        if len(inliers) < eff_min:
            continue
        mean_err = float(np.mean(devs[inliers]))
        if len(inliers) > len(best_indices) or (len(inliers) == len(best_indices) and mean_err < best_err):
            best_indices = inliers
            best_err = mean_err

    return best_indices if best_indices else list(range(total))


def write_handeye_results_csv(path: Path, results: list[dict[str, Any]]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    header = ["method", "rmse", "max_dev"] + [f"m{r}{c}" for r in range(4) for c in range(4)]
    with path.open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(header)
        for res in sorted(results, key=lambda x: x["rmse"]):
            rt = make_homogeneous(res["R"], res["T"])
            w.writerow(
                [res["method"], f"{res['rmse']:.9f}", f"{res['max_dev']:.9f}"]
                + [f"{float(v):.12g}" for v in rt.reshape(-1)]
            )


def _border_fingerprint(bgr: np.ndarray, grid: int = 8) -> list[float]:
    h, w = bgr.shape[:2]
    gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    band = max(16, int(min(h, w) * 0.08))
    top = np.mean(gray[:band, :].reshape(band, grid, -1), axis=(0, 2))
    bot = np.mean(gray[-band:, :].reshape(band, grid, -1), axis=(0, 2))
    return [float(v) for v in np.concatenate([top, bot])]


def export_robot_calibration(
    cal_path: Path,
    setup: str,
    K: np.ndarray,
    mat_4x4: np.ndarray,
    *,
    camera_key: str = "",
    serial: str = "",
    width: int = 1280,
    height: int = 720,
    border_img: np.ndarray | None = None,
) -> None:
    """Merge `K` and calibrated `T_base_cam` / `T_ee_cam` into `.robot_calibration.json`."""
    cal: dict[str, Any] = json.loads(cal_path.read_text(encoding="utf-8")) if cal_path.is_file() else {}
    norm_setup = normalize_setup(setup)
    key = camera_key or ("front_camera" if norm_setup == "eye_to_hand" else "wrist_camera")
    tf_key = "T_base_cam" if norm_setup == "eye_to_hand" else "T_ee_cam"
    entry = dict(cal.get(key, {}))
    if serial:
        entry["serial"] = serial
    entry.setdefault("width", width)
    entry.setdefault("height", height)
    entry["K"] = np.asarray(K, dtype=np.float64).reshape(3, 3).tolist()
    entry[tf_key] = np.asarray(mat_4x4, dtype=np.float64).reshape(4, 4).tolist()
    if border_img is not None and norm_setup == "eye_to_hand":
        entry["border_fingerprint"] = _border_fingerprint(border_img)
    cal[key] = entry
    cal.setdefault("robot", "franka_fr3")
    cal_path.parent.mkdir(parents=True, exist_ok=True)
    cal_path.write_text(json.dumps(cal, indent=2), encoding="utf-8")


def calibrate_handeye(
    setup: str,
    images: list[np.ndarray],
    T_base_ee_list: list[np.ndarray],
    board_config: BoardConfig,
    K: np.ndarray,
    distortion: np.ndarray | None = None,
    *,
    use_pnp_ransac: bool = True,
    pnp_reproj_err: float = 3.0,
    pnp_iterations: int = 100,
    pnp_confidence: float = 0.99,
    handeye_threshold: float = 0.005,
    handeye_iterations: int = 100,
    handeye_min_inliers: int = 6,
    handeye_sample_size: int = 3,
) -> dict[str, Any]:
    """Run full hand-eye pipeline (PnP -> non-RANSAC -> RANSAC) in memory."""
    norm_setup = normalize_setup(setup)
    if len(images) != len(T_base_ee_list):
        raise ValueError(f"Image/pose count mismatch: {len(images)} images vs {len(T_base_ee_list)} poses")

    R_tc_list: list[np.ndarray] = []
    T_tc_list: list[np.ndarray] = []
    R_be_list: list[np.ndarray] = []
    T_be_list: list[np.ndarray] = []
    valid_indices: list[int] = []

    for idx, (bgr, tf) in enumerate(zip(images, T_base_ee_list)):
        try:
            R_tc, T_tc = estimate_board_pose(
                bgr,
                board_config,
                K,
                distortion,
                use_ransac=use_pnp_ransac,
                ransac_iterations=pnp_iterations,
                ransac_reprojection_error=pnp_reproj_err,
                ransac_confidence=pnp_confidence,
            )
        except (RuntimeError, ValueError, cv2.error, np.linalg.LinAlgError) as exc:
            _LOG.debug("RANSAC hypothesis skipped: %s", exc)
            continue
        tf4 = np.asarray(tf, dtype=np.float64).reshape(4, 4)
        R_tc_list.append(R_tc)
        T_tc_list.append(T_tc)
        R_be_list.append(tf4[:3, :3])
        T_be_list.append(tf4[:3, 3:4])
        valid_indices.append(idx)

    if len(valid_indices) < 3:
        raise RuntimeError(f"Need at least 3 valid board detections, got {len(valid_indices)}")

    raw_results = solve_handeye_calibration(norm_setup, R_be_list, T_be_list, R_tc_list, T_tc_list)
    inliers = ransac_handeye_indices(
        norm_setup,
        R_be_list,
        T_be_list,
        R_tc_list,
        T_tc_list,
        threshold=handeye_threshold,
        iterations=handeye_iterations,
        min_inliers=handeye_min_inliers,
        sample_size=handeye_sample_size,
    )
    ransac_results = solve_handeye_calibration(
        norm_setup,
        [R_be_list[i] for i in inliers],
        [T_be_list[i] for i in inliers],
        [R_tc_list[i] for i in inliers],
        [T_tc_list[i] for i in inliers],
    )

    best_r = ransac_results[0]
    best_n = raw_results[0]
    trans_diff_mm = float(np.linalg.norm(best_r["T"] - best_n["T"]) * 1000.0)
    trace_val = np.clip(np.trace(best_r["R"].T @ best_n["R"]), -1.0, 3.0)
    rot_diff_deg = float(np.degrees(np.arccos((trace_val - 1.0) / 2.0)))

    def _serialize(res_list: list[dict[str, Any]]) -> list[dict[str, Any]]:
        return [
            {
                "method": r["method"],
                "rmse_m": round(float(r["rmse"]), 6),
                "max_dev_m": round(float(r["max_dev"]), 6),
                "matrix_4x4": make_homogeneous(r["R"], r["T"]).tolist(),
            }
            for r in res_list
        ]

    return {
        "setup": norm_setup,
        "detected_samples": len(valid_indices),
        "total_samples": len(images),
        "ransac_inliers": len(inliers),
        "inlier_indices": [valid_indices[i] for i in inliers],
        "ransac_results": _serialize(ransac_results),
        "no_ransac_results": _serialize(raw_results),
        "ransac_vs_raw_diff": {
            "translation_mm": round(trans_diff_mm, 4),
            "rotation_deg": round(rot_diff_deg, 4),
        },
        "_raw_obj": raw_results,
        "_ransac_obj": ransac_results,
    }


def detect_board_with_margin(
    image: np.ndarray,
    config: BoardConfig,
    *,
    margin_px: int = 20,
) -> tuple[np.ndarray | None, np.ndarray | None]:
    """Detect calibration points and reject frames where any corner lies near image borders."""
    obj_pts, img_pts = detect_calibration_points(image, config)
    if obj_pts is None or img_pts is None:
        return None, None
    h, w = image.shape[:2]
    uv = np.asarray(img_pts, dtype=np.float64).reshape(-1, 2)
    if (
        np.any(uv[:, 0] < margin_px)
        or np.any(uv[:, 0] > (w - 1 - margin_px))
        or np.any(uv[:, 1] < margin_px)
        or np.any(uv[:, 1] > (h - 1 - margin_px))
    ):
        return None, None
    return obj_pts, img_pts


def check_board_in_fov(
    t_base_cam: np.ndarray,
    board_center: tuple[float, float, float] | np.ndarray,
    board_size_xy: tuple[float, float] = (0.18, 0.13),
    K: np.ndarray | None = None,
    img_size: tuple[int, int] = (1280, 720),
    *,
    margin_ratio: float = 0.10,
    max_incidence_deg: float = 55.0,
) -> dict[str, Any]:
    """Verify all 4 corners of a horizontal board stay inside camera FOV with margin."""
    t_cam_base = np.linalg.inv(np.asarray(t_base_cam, dtype=np.float64).reshape(4, 4))
    cx, cy, cz = [float(v) for v in board_center]
    hx, hy = 0.5 * float(board_size_xy[0]), 0.5 * float(board_size_xy[1])
    corners_base = np.array(
        [
            [cx - hx, cy - hy, cz, 1.0],
            [cx + hx, cy - hy, cz, 1.0],
            [cx + hx, cy + hy, cz, 1.0],
            [cx - hx, cy + hy, cz, 1.0],
        ],
        dtype=np.float64,
    )
    cam_z_base = np.asarray(t_base_cam[:3, 2], dtype=np.float64)
    incidence_deg = float(np.degrees(np.arccos(np.clip(-cam_z_base[2], -1.0, 1.0))))
    corners_cam = (t_cam_base @ corners_base.T).T[:, :3]
    if np.any(corners_cam[:, 2] <= 0.10):
        return {"in_fov": False, "min_margin_px": -1.0, "incidence_deg": round(incidence_deg, 2)}

    if K is None:
        return {"in_fov": incidence_deg <= max_incidence_deg, "min_margin_px": 0.0, "incidence_deg": round(incidence_deg, 2)}

    w, h = int(img_size[0]), int(img_size[1])
    uv = (K @ (corners_cam / corners_cam[:, 2:3]).T).T[:, :2]
    margins = np.concatenate([uv[:, 0], w - 1 - uv[:, 0], uv[:, 1], h - 1 - uv[:, 1]])
    min_margin = float(np.min(margins))
    req_margin = float(margin_ratio) * min(w, h)
    ok = (min_margin >= req_margin) and (incidence_deg <= max_incidence_deg)
    return {
        "in_fov": bool(ok),
        "min_margin_px": round(min_margin, 1),
        "incidence_deg": round(incidence_deg, 2),
        "uv_corners": np.round(uv, 1).tolist(),
    }


def _lookat_camera_to_base(
    cam_pos: np.ndarray,
    target_pos: np.ndarray,
    spin_rad: float = 0.0,
) -> np.ndarray:
    """Build `T_base_cam` with camera +Z aimed at `target_pos` and optical-axis roll `spin_rad`."""
    z_axis = target_pos - cam_pos
    z_axis = z_axis / np.linalg.norm(z_axis)
    ref = np.array([1.0, 0.0, 0.0], dtype=np.float64)
    if abs(float(np.dot(z_axis, ref))) > 0.9:
        ref = np.array([0.0, 1.0, 0.0], dtype=np.float64)
    y_axis = np.cross(z_axis, ref)
    y_axis /= np.linalg.norm(y_axis)
    x_axis = np.cross(y_axis, z_axis)
    x_axis /= np.linalg.norm(x_axis)
    r_base = np.column_stack([x_axis, y_axis, z_axis])
    c, s = float(np.cos(spin_rad)), float(np.sin(spin_rad))
    r_spin = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    return make_homogeneous(r_base @ r_spin, cam_pos)


def generate_eye_in_hand_dome_poses(
    board_center: tuple[float, float, float] | np.ndarray,
    *,
    K: np.ndarray | None = None,
    img_size: tuple[int, int] = (1280, 720),
    board_size_xy: tuple[float, float] = (0.18, 0.13),
    t_ee_cam_approx: np.ndarray | None = None,
    heights: tuple[float, ...] = (0.32, 0.38, 0.44),
    radii: tuple[float, ...] = (0.08, 0.14),
    num_azimuths: int = 8,
    min_base_radius: float = 0.25,
    max_base_radius: float = 0.68,
    min_ee_z: float = 0.25,
    margin_ratio: float = 0.10,
) -> list[dict[str, Any]]:
    """Generate FOV-verified, 6-DoF-diverse dome viewpoints for eye-in-hand calibration."""
    bx, by, bz = [float(v) for v in board_center]
    target_pt = np.array([bx, by, bz], dtype=np.float64)
    t_ec = np.eye(4, dtype=np.float64) if t_ee_cam_approx is None else np.asarray(t_ee_cam_approx, dtype=np.float64).reshape(4, 4)
    t_ce = np.linalg.inv(t_ec)

    candidates: list[tuple[np.ndarray, float]] = []
    # 1. Center top-down views at varied heights + optical-axis spins
    for idx, zz in enumerate(heights):
        spin = (-0.6, 0.0, 0.6)[idx % 3]
        candidates.append((np.array([bx, by, bz + float(zz)], dtype=np.float64), spin))

    # 2. Tilted dome ring across azimuths, heights, and optical-axis spins
    spins = (-0.8, -0.35, 0.35, 0.8, -0.6, 0.6, -0.2, 0.9)
    for r_idx, rad in enumerate(radii):
        zz = float(heights[(r_idx + 1) % len(heights)])
        for a_idx in range(num_azimuths):
            az = 2.0 * np.pi * a_idx / float(num_azimuths) + (0.25 * r_idx)
            cam_pos = np.array([bx + rad * np.cos(az), by + rad * np.sin(az), bz + zz], dtype=np.float64)
            spin = spins[(a_idx + r_idx) % len(spins)]
            candidates.append((cam_pos, spin))

    poses: list[dict[str, Any]] = []
    for cam_pos, spin in candidates:
        t_base_cam = _lookat_camera_to_base(cam_pos, target_pt, spin_rad=spin)
        fov = check_board_in_fov(
            t_base_cam, target_pt, board_size_xy=board_size_xy, K=K,
            img_size=img_size, margin_ratio=margin_ratio,
        )
        if not fov["in_fov"]:
            continue
        t_base_ee = t_base_cam @ t_ce
        ee_pos = t_base_ee[:3, 3]
        base_r = float(np.hypot(ee_pos[0], ee_pos[1]))
        if not (min_base_radius <= base_r <= max_base_radius and ee_pos[2] >= min_ee_z):
            continue
        poses.append({
            "T_base_ee": t_base_ee,
            "T_base_cam": t_base_cam,
            "ee_pos": np.round(ee_pos, 4).tolist(),
            "spin_deg": round(float(np.degrees(spin)), 1),
            "fov": fov,
        })
    return poses


def _check_arbitrary_board_in_fov(
    t_base_cam: np.ndarray,
    t_base_board: np.ndarray,
    board_size_xy: tuple[float, float] = (0.18, 0.13),
    K: np.ndarray | None = None,
    img_size: tuple[int, int] = (1280, 720),
    *,
    margin_ratio: float = 0.10,
    max_incidence_deg: float = 55.0,
) -> dict[str, Any]:
    """Verify all 4 corners of an arbitrarily oriented board stay inside camera FOV with margin."""
    t_cam_base = np.linalg.inv(np.asarray(t_base_cam, dtype=np.float64).reshape(4, 4))
    t_bb = np.asarray(t_base_board, dtype=np.float64).reshape(4, 4)
    hx, hy = 0.5 * float(board_size_xy[0]), 0.5 * float(board_size_xy[1])
    corners_board = np.array(
        [
            [-hx, -hy, 0.0, 1.0],
            [hx, -hy, 0.0, 1.0],
            [hx, hy, 0.0, 1.0],
            [-hx, hy, 0.0, 1.0],
        ],
        dtype=np.float64,
    )
    corners_base = (t_bb @ corners_board.T).T
    corners_cam = (t_cam_base @ corners_base.T).T[:, :3]
    if np.any(corners_cam[:, 2] <= 0.15):
        return {"in_fov": False, "min_margin_px": -1.0, "incidence_deg": 90.0}

    board_normal_base = t_bb[:3, 2]
    ray_to_cam = np.asarray(t_base_cam[:3, 3], dtype=np.float64) - t_bb[:3, 3]
    ray_to_cam = ray_to_cam / max(float(np.linalg.norm(ray_to_cam)), 1e-9)
    incidence_deg = float(np.degrees(np.arccos(np.clip(abs(float(np.dot(board_normal_base, ray_to_cam))), -1.0, 1.0))))

    if K is None:
        return {"in_fov": incidence_deg <= max_incidence_deg, "min_margin_px": 0.0, "incidence_deg": round(incidence_deg, 2)}

    w, h = int(img_size[0]), int(img_size[1])
    uv = (K @ (corners_cam / corners_cam[:, 2:3]).T).T[:, :2]
    margins = np.concatenate([uv[:, 0], w - 1 - uv[:, 0], uv[:, 1], h - 1 - uv[:, 1]])
    min_margin = float(np.min(margins))
    req_margin = float(margin_ratio) * min(w, h)
    ok = (min_margin >= req_margin) and (incidence_deg <= max_incidence_deg)
    return {
        "in_fov": bool(ok),
        "min_margin_px": round(min_margin, 1),
        "incidence_deg": round(incidence_deg, 2),
        "uv_corners": np.round(uv, 1).tolist(),
    }


def generate_eye_to_hand_dome_poses(
    t_base_cam_approx: np.ndarray,
    *,
    workspace_center: tuple[float, float, float] | np.ndarray | None = None,
    t_ee_board_approx: np.ndarray | None = None,
    K: np.ndarray | None = None,
    img_size: tuple[int, int] = (1280, 720),
    board_size_xy: tuple[float, float] = (0.18, 0.13),
    distances: tuple[float, ...] = (0.50, 0.65, 0.80),
    radii: tuple[float, ...] = (0.06, 0.12),
    num_azimuths: int = 8,
    tilt_deg: float = 22.0,
    min_base_radius: float = 0.25,
    max_base_radius: float = 0.68,
    min_ee_z: float = 0.20,
    margin_ratio: float = 0.10,
) -> list[dict[str, Any]]:
    """Generate FOV-verified, 6-DoF-diverse EE poses for eye-to-hand calibration (board mounted on EE)."""
    t_bc = np.asarray(t_base_cam_approx, dtype=np.float64).reshape(4, 4)
    cam_pos = t_bc[:3, 3]
    cam_x, cam_y, cam_z = t_bc[:3, 0], t_bc[:3, 1], t_bc[:3, 2]
    t_eb = np.eye(4, dtype=np.float64) if t_ee_board_approx is None else np.asarray(t_ee_board_approx, dtype=np.float64).reshape(4, 4)
    t_be = np.linalg.inv(t_eb)

    if workspace_center is not None:
        wc = np.asarray(workspace_center, dtype=np.float64).reshape(3)
        center_dist = float(np.linalg.norm(wc - cam_pos))
        dist_list = tuple(max(0.25, center_dist + d) for d in (-0.10, 0.0, 0.10))
        view_dir = (wc - cam_pos) / max(center_dist, 1e-9)
    else:
        dist_list = distances
        view_dir = cam_z / max(float(np.linalg.norm(cam_z)), 1e-9)

    # Orthonormal basis perpendicular to view_dir
    u_axis = cam_x - np.dot(cam_x, view_dir) * view_dir
    u_axis /= max(float(np.linalg.norm(u_axis)), 1e-9)
    v_axis = np.cross(view_dir, u_axis)
    v_axis /= max(float(np.linalg.norm(v_axis)), 1e-9)

    # (board_pos, tilt_az_rad, tilt_mag_rad, spin_rad)
    candidates: list[tuple[np.ndarray, float, float, float]] = []
    for idx, dist in enumerate(dist_list):
        spin = (-0.55, 0.0, 0.55)[idx % 3]
        candidates.append((cam_pos + float(dist) * view_dir, 0.0, 0.0, spin))

    tilt_rad = float(np.radians(tilt_deg))
    spins = (-0.75, -0.35, 0.35, 0.75, -0.55, 0.55, -0.20, 0.85)
    for r_idx, rad in enumerate(radii):
        dist = float(dist_list[(r_idx + 1) % len(dist_list)])
        center_pt = cam_pos + dist * view_dir
        for a_idx in range(num_azimuths):
            az = 2.0 * np.pi * a_idx / float(num_azimuths) + (0.25 * r_idx)
            board_pos = center_pt + float(rad) * (np.cos(az) * u_axis + np.sin(az) * v_axis)
            spin = spins[(a_idx + r_idx) % len(spins)]
            candidates.append((board_pos, az + np.pi, tilt_rad, spin))

    poses: list[dict[str, Any]] = []
    for board_pos, tilt_az, t_mag, spin in candidates:
        # Base board orientation: +Z_board pointing back toward camera
        z_board = (cam_pos - board_pos)
        z_board /= max(float(np.linalg.norm(z_board)), 1e-9)
        x_board = np.cross(np.array([0.0, 0.0, 1.0]), z_board)
        if np.linalg.norm(x_board) < 1e-6:
            x_board = np.cross(np.array([1.0, 0.0, 0.0]), z_board)
        x_board /= np.linalg.norm(x_board)
        y_board = np.cross(z_board, x_board)
        r_face = np.column_stack([x_board, y_board, z_board])

        # Apply out-of-plane tilt around an in-plane axis + in-plane spin around +Z_board
        tilt_axis = np.array([np.cos(tilt_az), np.sin(tilt_az), 0.0], dtype=np.float64)
        k_mat = np.array(
            [
                [0.0, -tilt_axis[2], tilt_axis[1]],
                [tilt_axis[2], 0.0, -tilt_axis[0]],
                [-tilt_axis[1], tilt_axis[0], 0.0],
            ],
            dtype=np.float64,
        )
        r_tilt = np.eye(3) + np.sin(t_mag) * k_mat + (1.0 - np.cos(t_mag)) * (k_mat @ k_mat)
        c, s = float(np.cos(spin)), float(np.sin(spin))
        r_spin = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)

        t_base_board = make_homogeneous(r_face @ r_tilt @ r_spin, board_pos)
        fov = _check_arbitrary_board_in_fov(
            t_bc, t_base_board, board_size_xy=board_size_xy, K=K,
            img_size=img_size, margin_ratio=margin_ratio,
        )
        if not fov["in_fov"]:
            continue
        t_base_ee = t_base_board @ t_be
        ee_pos = t_base_ee[:3, 3]
        base_r = float(np.hypot(ee_pos[0], ee_pos[1]))
        if not (min_base_radius <= base_r <= max_base_radius and ee_pos[2] >= min_ee_z):
            continue
        poses.append({
            "T_base_ee": t_base_ee,
            "T_base_board": t_base_board,
            "ee_pos": np.round(ee_pos, 4).tolist(),
            "tilt_deg": round(float(np.degrees(t_mag)), 1),
            "spin_deg": round(float(np.degrees(spin)), 1),
            "fov": fov,
        })
    return poses


def _build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="Standalone camera intrinsic & hand-eye calibration pipeline")
    sub = p.add_subparsers(dest="cmd", required=True)

    def add_board_args(sp: argparse.ArgumentParser) -> None:
        sp.add_argument("--board-type", default="chessboard", choices=("chessboard", "charuco", "aruco_grid", "single_aruco"))
        sp.add_argument("--dictionary", default="auto")
        sp.add_argument("--marker-id", type=int, default=0)
        sp.add_argument("--marker-size", type=float, default=0.0)
        sp.add_argument("--squares-x", type=int, default=0)
        sp.add_argument("--squares-y", type=int, default=0)
        sp.add_argument("--square-size", type=float, default=0.0)

    sp_int = sub.add_parser("intrinsics", help="Calibrate camera intrinsics from board images")
    sp_int.add_argument("--image-dir", required=True)
    sp_int.add_argument("--output-dir", default="")
    sp_int.add_argument("--outlier-threshold-px", type=float, default=0.0)
    sp_int.add_argument("--outlier-iterations", type=int, default=0)
    add_board_args(sp_int)

    sp_he = sub.add_parser("handeye", help="Solve eye_in_hand or eye_to_hand calibration from images + poses")
    sp_he.add_argument("--setup", required=True, choices=("eye_in_hand", "eye_to_hand"))
    sp_he.add_argument("--sample-dir", required=True, help="Directory containing img/ and poses.csv")
    sp_he.add_argument("--image-dir", default="")
    sp_he.add_argument("--pose-file", default="")
    sp_he.add_argument("--output-dir", default="")
    sp_he.add_argument("--intrinsics-source", default="auto", choices=("auto", "camera_info", "calibrated", "file", "manual"))
    sp_he.add_argument("--intrinsics-file", default="")
    sp_he.add_argument("--fx", type=float, default=0.0)
    sp_he.add_argument("--fy", type=float, default=0.0)
    sp_he.add_argument("--cx", type=float, default=0.0)
    sp_he.add_argument("--cy", type=float, default=0.0)
    sp_he.add_argument("--no-pnp-ransac", action="store_true")
    sp_he.add_argument("--pnp-reproj-err", type=float, default=3.0)
    sp_he.add_argument("--handeye-threshold", type=float, default=0.005)
    sp_he.add_argument("--handeye-min-inliers", type=int, default=6)
    sp_he.add_argument("--export-cal", default="", help="Optional .robot_calibration.json path to update")
    sp_he.add_argument("--camera-key", default="")
    sp_he.add_argument("--serial", default="")
    add_board_args(sp_he)
    return p


def main() -> None:
    args = _build_parser().parse_args()
    board_cfg = BoardConfig.from_values(
        args.board_type, args.dictionary, args.marker_id, args.marker_size,
        args.squares_x, args.squares_y, args.square_size,
    )

    if args.cmd == "intrinsics":
        img_dir = Path(args.image_dir).resolve()
        out_dir = Path(args.output_dir).resolve() if args.output_dir else img_dir.parent
        res = calibrate_camera_intrinsics(
            img_dir, board_cfg, out_dir,
            outlier_threshold_px=args.outlier_threshold_px,
            outlier_iterations=args.outlier_iterations,
        )
        print(json.dumps(res, indent=2), flush=True)
        return

    sample_dir = Path(args.sample_dir).resolve()
    img_dir = Path(args.image_dir).resolve() if args.image_dir else (sample_dir / "img")
    pose_file = Path(args.pose_file).resolve() if args.pose_file else (sample_dir / "poses.csv")
    out_dir = Path(args.output_dir).resolve() if args.output_dir else sample_dir

    manual = (args.fx, args.fy, args.cx, args.cy) if args.fx > 0 and args.fy > 0 else None
    K, k_origin = resolve_intrinsics(sample_dir, args.intrinsics_source, args.intrinsics_file, manual)

    img_paths = _list_images(img_dir)
    images = [cv2.imread(str(p)) for p in img_paths]
    if any(im is None for im in images):
        raise RuntimeError(f"Failed to read one or more images in {img_dir}")
    R_be, T_be = read_robot_poses_csv(pose_file)
    tf_list = [make_homogeneous(R, T) for R, T in zip(R_be, T_be)]

    out = calibrate_handeye(
        args.setup, images, tf_list, board_cfg, K,
        use_pnp_ransac=not args.no_pnp_ransac,
        pnp_reproj_err=args.pnp_reproj_err,
        handeye_threshold=args.handeye_threshold,
        handeye_min_inliers=args.handeye_min_inliers,
    )
    write_handeye_results_csv(out_dir / "handeye_results.csv", out.pop("_ransac_obj"))
    write_handeye_results_csv(out_dir / "handeye_results_no_ransac.csv", out.pop("_raw_obj"))
    out["intrinsics_origin"] = k_origin
    out["K"] = K.tolist()

    if args.export_cal:
        best_mat = np.asarray(out["ransac_results"][0]["matrix_4x4"], dtype=np.float64)
        export_robot_calibration(
            Path(args.export_cal).resolve(),
            args.setup,
            K,
            best_mat,
            camera_key=args.camera_key,
            serial=args.serial,
            width=images[0].shape[1],
            height=images[0].shape[0],
            border_img=images[0],
        )
        out["exported_cal"] = str(Path(args.export_cal).resolve())

    print(json.dumps(out, indent=2), flush=True)


if __name__ == "__main__":
    main()
