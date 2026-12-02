"""Calibrate both front (eye_to_hand PnP) and wrist (eye_in_hand chessboard) cameras.

Phase 1: 9-point live gripper-tip PnP for `front_camera` (420122071571) -> T_base_cam.
Phase 2: Detect stationary chessboard on table using `front_camera` T_base_cam.
Phase 3: Auto-sample 14 diverse 6-DoF `eye_in_hand` wrist poses (044322073013),
         run `handeye_pipeline.calibrate_handeye`, and export `wrist_camera`
         (`T_ee_cam`, `K`) + `front_camera` (`T_base_cam`, `K`) to `.robot_calibration.json`.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path
import sys
import time
from typing import Any

import cv2
import numpy as np
import pyrealsense2 as rs
from scipy.spatial.transform import Rotation

from lerobot_robot_franka import FrankaRobot, FrankaRobotConfig
from lerobot_robot_franka.config_franka import JOINT_NAMES

SIM_DIR = Path(__file__).resolve().parent
CAL_PATH = SIM_DIR / ".robot_calibration.json"
PLUGIN_SKILLS = Path("/home/young/.gemini/config/plugins/robotics/skills")
HANDEYE_SCRIPTS = PLUGIN_SKILLS / "handeye-calibration/scripts"
sys.path.insert(0, str(PLUGIN_SKILLS / "motion-planning/scripts"))
sys.path.insert(0, str(PLUGIN_SKILLS / "workspace-calibration/scripts"))
sys.path.insert(0, str(HANDEYE_SCRIPTS))

import calibration as ws_cal  # noqa: E402
import handeye_pipeline as hp  # noqa: E402
import motion_planner as mp  # noqa: E402

TRUE_PARK_Q = np.array([0.1695, -0.7636, -0.0019, -2.4925, -0.1930, 2.5774, 0.9510], dtype=np.float64)


def action_dict(q: np.ndarray, gripper_m: float) -> dict[str, float]:
    d = {name: float(val) for name, val in zip(JOINT_NAMES, q, strict=True)}
    d["gripper.pos"] = float(gripper_m)
    return d


def move_smooth_q(robot: FrankaRobot, q_goal: np.ndarray, gripper_m: float, max_vel: float = 0.28) -> None:
    st = robot.get_robot_state()
    if st.get("fault"):
        raise RuntimeError(f"FR3 fault before move: {st['fault']}")
    q_start = np.asarray(st["q"], dtype=np.float64)
    max_delta = float(np.max(np.abs(q_goal - q_start)))
    if max_delta >= 1e-3:
        dur = max(0.7, (math.pi * 0.5) * max_delta / max_vel)
        dt = 0.04
        steps = max(2, int(math.ceil(dur / dt)))
        for k in range(1, steps + 1):
            alpha = 0.5 * (1.0 - math.cos(math.pi * k / steps))
            robot.send_action(action_dict(q_start + alpha * (q_goal - q_start), gripper_m))
            time.sleep(dt)
        for _ in range(4):
            robot.send_action(action_dict(q_goal, gripper_m))
            time.sleep(dt)
    robot._backend.stop()


def make_lookat_rot(ee_pos: np.ndarray, target_pos: np.ndarray, yaw_about_cam_rad: float = 0.0) -> np.ndarray:
    """Build EE rotation matrix with +Z pointing from ee_pos toward target_pos."""
    z_axis = target_pos - ee_pos
    z_axis = z_axis / np.linalg.norm(z_axis)
    ref = np.array([1.0, 0.0, 0.0], dtype=np.float64)
    if abs(float(np.dot(z_axis, ref))) > 0.9:
        ref = np.array([0.0, 1.0, 0.0], dtype=np.float64)
    y_axis = np.cross(z_axis, ref)
    y_axis /= np.linalg.norm(y_axis)
    x_axis = np.cross(y_axis, z_axis)
    x_axis /= np.linalg.norm(x_axis)
    r_base = np.column_stack([x_axis, y_axis, z_axis])
    c, s = math.cos(yaw_about_cam_rad), math.sin(yaw_about_cam_rad)
    r_spin = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    return r_base @ r_spin


def detect_fingertip_uv(img_open: np.ndarray, img_closed: np.ndarray) -> tuple[float, float] | None:
    diff = cv2.absdiff(cv2.cvtColor(img_open, cv2.COLOR_BGR2GRAY), cv2.cvtColor(img_closed, cv2.COLOR_BGR2GRAY))
    _, mask = cv2.threshold(diff, 28, 255, cv2.THRESH_BINARY)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    mask = cv2.dilate(mask, np.ones((5, 5), np.uint8), iterations=1)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    valid = []
    for c in contours:
        area = cv2.contourArea(c)
        if not (35 <= area <= 4500):
            continue
        m = cv2.moments(c)
        if m["m00"] <= 0:
            continue
        cx, cy = m["m10"] / m["m00"], m["m01"] / m["m00"]
        if 500 <= cx <= 1180 and 120 <= cy <= 560:
            valid.append((area, c))
    if not valid:
        return None
    valid.sort(key=lambda item: item[0], reverse=True)
    pts = np.vstack([v[1] for v in valid[:2]]).reshape(-1, 2).astype(np.float64)
    return float(np.mean(pts[:, 0])), float(np.mean(pts[:, 1]))


def start_realsense(serial: str) -> tuple[rs.pipeline, Any, np.ndarray]:
    pipe = rs.pipeline()
    cfg = rs.config()
    cfg.enable_device(serial)
    cfg.enable_stream(rs.stream.color, 1280, 720, rs.format.bgr8, 15)
    prof = pipe.start(cfg)
    for _ in range(25):
        fr = pipe.wait_for_frames(5000)
    cf = fr.get_color_frame()
    intr = cf.profile.as_video_stream_profile().intrinsics
    k_mat = np.array([[intr.fx, 0.0, intr.ppx], [0.0, intr.fy, intr.ppy], [0.0, 0.0, 1.0]], dtype=np.float64)
    sensor = prof.get_device().first_color_sensor()
    return pipe, sensor, k_mat


def grab_frame(pipe: rs.pipeline) -> np.ndarray:
    for _ in range(3):
        fr = pipe.wait_for_frames(5000)
    return np.asanyarray(fr.get_color_frame().get_data()).copy()


def locate_board_in_front(bgr: np.ndarray, k_front: np.ndarray, t_base_cam: np.ndarray) -> tuple[float, float, float] | None:
    gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    ok, corners = cv2.findChessboardCornersSB(gray, (11, 8))
    if not ok:
        h, w = gray.shape
        for x0, x1, y0, y1 in [(w // 2, w, h // 2, h), (0, w, h // 2, h)]:
            crop = cv2.resize(gray[y0:y1, x0:x1], None, fx=2.0, fy=2.0, interpolation=cv2.INTER_CUBIC)
            ok, c2 = cv2.findChessboardCornersSB(crop, (11, 8))
            if ok:
                corners = c2.reshape(-1, 2) / 2.0 + np.array([x0, y0])
                break
    k_inv = np.linalg.inv(k_front)
    if ok:
        uv = corners.reshape(-1, 2)
        pts = []
        for u, v in uv:
            d = t_base_cam[:3, :3] @ (k_inv @ np.array([u, v, 1.0]))
            o = t_base_cam[:3, 3]
            s = (0.003 - o[2]) / d[2]
            pts.append(o + s * d)
        pts_arr = np.asarray(pts, dtype=np.float64).reshape(8, 11, 3)
        sq_x = float(np.linalg.norm(np.diff(pts_arr, axis=1), axis=2).mean())
        sq_y = float(np.linalg.norm(np.diff(pts_arr, axis=0), axis=2).mean())
        ctr = pts_arr.reshape(-1, 3).mean(axis=0)
        return float(ctr[0]), float(ctr[1]), round(0.5 * (sq_x + sq_y), 4)

    # Fallback when board is partially clipped at bottom-right edge of front_camera
    roi = gray[620:720, 980:1280]
    if roi.size > 0 and float(np.mean(roi > 170)) > 0.12:
        ys, xs = np.where(roi > 170)
        u_c = float(np.mean(xs) + 980.0)
        v_c = float(np.mean(ys) + 620.0)
        d = t_base_cam[:3, :3] @ (k_inv @ np.array([u_c, v_c, 1.0]))
        o = t_base_cam[:3, 3]
        s = (0.003 - o[2]) / d[2]
        p = o + s * d
        return float(p[0]), float(p[1]), 0.015
    return None


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--skip-front", action="store_true", help="Reuse existing front_camera calibration")
    parser.add_argument("--board-xy", type=float, nargs=2, default=None, help="Optional known chessboard center (x, y) in base frame")
    args = parser.parse_args()

    planner = mp.RobotArmPlanner(mjcf_path=str(SIM_DIR / "fr3_workbench.xml"), gripper_cmd=0.0)
    scene = mp.Scene3D()
    scene.add_aligned_box("table", center=[0.55, 0.0, -0.02], half_extents=[0.40, 0.75, 0.02], group="table")

    cfg = FrankaRobotConfig(
        robot_ip="172.16.0.2",
        use_gripper=True,
        realtime=True,
        control_mode="realtime",
        maximum_joint_velocities=[0.32] * 7,
        command_timeout=3.0,
        gripper_mode="move",
        gripper_speed=0.09,
        cameras={},
    )
    robot = FrankaRobot(cfg)
    armed = False
    rot_down = make_lookat_rot(np.array([0.0, 0.0, 0.3]), np.array([0.0, 0.0, 0.0]), 0.0)

    sample_dir = SIM_DIR / "calib_eye_in_hand"
    img_dir = sample_dir / "img"
    img_dir.mkdir(parents=True, exist_ok=True)
    pose_csv = sample_dir / "poses.csv"
    if pose_csv.exists():
        pose_csv.unlink()
    for old_png in img_dir.glob("*.png"):
        old_png.unlink()

    pipe_wrist: rs.pipeline | None = None
    try:
        robot.connect()
        armed = True
        st0 = robot.get_robot_state()
        if st0.get("fault") or st0.get("current_errors"):
            robot.recover()
        robot._gripper.send_target(0.08)
        time.sleep(0.4)

        if args.skip_front:
            cal = ws_cal.load_calibration(CAL_PATH)
            k_front = np.asarray(cal["front_camera"]["K"], dtype=np.float64)
            t_base_cam = np.asarray(cal["front_camera"]["T_base_cam"], dtype=np.float64)
            if args.board_xy is not None:
                bx, by = float(args.board_xy[0]), float(args.board_xy[1])
            else:
                pipe_front, _, _ = start_realsense("420122071571")
                bg_front = grab_frame(pipe_front)
                pipe_front.stop()
                board_loc = locate_board_in_front(bg_front, k_front, t_base_cam)
                if board_loc is None:
                    raise RuntimeError("Could not detect 11x8 chessboard in front_camera!")
                bx, by, _ = board_loc
        else:
            # Phase 1: 9-point live front_camera calibration
            pipe_front, sensor_front, k_front = start_realsense("420122071571")
            if sensor_front.supports(rs.option.enable_auto_exposure):
                sensor_front.set_option(rs.option.enable_auto_exposure, 0)
            if sensor_front.supports(rs.option.enable_auto_white_balance):
                sensor_front.set_option(rs.option.enable_auto_white_balance, 0)

            front_targets = [
                np.array([0.34, 0.00, 0.21]),
                np.array([0.48, 0.00, 0.21]),
                np.array([0.48, 0.16, 0.21]),
                np.array([0.34, 0.16, 0.21]),
                np.array([0.36, 0.05, 0.34]),
                np.array([0.36, -0.18, 0.17]),
                np.array([0.48, -0.18, 0.17]),
                np.array([0.32, -0.26, 0.21]),
                np.array([0.44, -0.06, 0.30]),
            ]
            pts_base: list[list[float]] = []
            pts_uv: list[list[float]] = []
            for idx, pt in enumerate(front_targets):
                q_cur = np.asarray(robot.get_robot_state()["q"], dtype=np.float64)
                ik = planner.solve_ik(pt, rot_down, q_seed=q_cur, scene=scene, num_restarts=16, clearance_tol_m=0.006)
                if not ik["success"]:
                    print(f"[Front P{idx}] IK skipped: {ik.get('reason')}", flush=True)
                    continue
                move_smooth_q(robot, ik["q"], 0.08, max_vel=0.30)
                time.sleep(0.15)
                p_base = np.asarray(robot.get_robot_state()["O_T_EE"], dtype=np.float64).reshape(4, 4, order="F")[:3, 3]
                img_open = grab_frame(pipe_front)
                robot._gripper.send_target(0.005)
                time.sleep(0.85)
                img_closed = grab_frame(pipe_front)
                robot._gripper.send_target(0.08)
                time.sleep(0.75)
                uv = detect_fingertip_uv(img_open, img_closed)
                if uv is not None:
                    pts_base.append(p_base.tolist())
                    pts_uv.append([uv[0], uv[1]])
                    print(f"[Front P{idx}] base={np.round(p_base, 4).tolist()} uv=({uv[0]:.1f},{uv[1]:.1f})", flush=True)
                else:
                    print(f"[Front P{idx}] fingertip diff not found", flush=True)

            move_smooth_q(robot, TRUE_PARK_Q, 0.08, max_vel=0.30)
            time.sleep(0.3)
            bg_front = grab_frame(pipe_front)

            pts_b = np.asarray(pts_base, dtype=np.float64)
            pts_u = np.asarray(pts_uv, dtype=np.float64)
            ok, rvec, tvec, inliers = cv2.solvePnPRansac(pts_b, pts_u, k_front, None, reprojectionError=10.0, iterationsCount=500)
            idx_in = inliers.ravel() if inliers is not None else np.arange(len(pts_b))
            _, rvec, tvec = cv2.solvePnP(pts_b[idx_in], pts_u[idx_in], k_front, None, rvec, tvec, useExtrinsicGuess=True)
            r_cb, _ = cv2.Rodrigues(rvec)
            t_cb = np.eye(4, dtype=np.float64)
            t_cb[:3, :3] = r_cb
            t_cb[:3, 3] = tvec.ravel()
            t_base_cam = np.linalg.inv(t_cb)
            proj, _ = cv2.projectPoints(pts_b, rvec, tvec, k_front, None)
            err = np.linalg.norm(proj.reshape(-1, 2) - pts_u, axis=1)
            print(f"[Front] inliers={len(idx_in)}/{len(pts_b)} mean_err={err[idx_in].mean():.2f}px", flush=True)

            hp.export_robot_calibration(
                CAL_PATH, "eye_to_hand", k_front, t_base_cam,
                camera_key="front_camera", serial="420122071571", border_img=bg_front,
            )

            try:
                if sensor_front.supports(rs.option.enable_auto_exposure):
                    sensor_front.set_option(rs.option.enable_auto_exposure, 1)
                if sensor_front.supports(rs.option.enable_auto_white_balance):
                    sensor_front.set_option(rs.option.enable_auto_white_balance, 1)
            except Exception:
                pass
            pipe_front.stop()

            board_loc = locate_board_in_front(bg_front, k_front, t_base_cam)
            if board_loc is None:
                raise RuntimeError("Could not detect 11x8 chessboard in front_camera!")
            bx, by, est_sq = board_loc
            print(f"[Board] detected in front_camera at ({bx:.4f}, {by:.4f}), est square={est_sq:.4f}m", flush=True)

        # Phase 3: Auto-sample diverse 6-DoF eye_in_hand poses for wrist_camera
        pipe_wrist, _sensor_wrist, k_wrist = start_realsense("044322073013")
        hp.write_intrinsics(sample_dir / "camera_intrinsics_camera_info.txt", k_wrist)
        board_cfg = hp.BoardConfig.from_values("chessboard", squares_x=11, squares_y=8, square_size=0.015)

        target_pt = np.array([bx, by, 0.005], dtype=np.float64)
        view_specs = [
            (-0.08, -0.08, 0.36, 0.0),
            (-0.02, -0.04, 0.34, 0.4),
            (-0.14, -0.04, 0.36, -0.4),
            (-0.04, -0.14, 0.34, 0.6),
            (-0.12, -0.12, 0.42, -0.6),
            (0.02, -0.10, 0.38, 0.8),
            (-0.10, 0.02, 0.38, -0.8),
            (-0.16, -0.14, 0.40, 0.3),
            (0.00, 0.00, 0.38, -0.3),
            (-0.06, -0.16, 0.44, 0.9),
            (-0.16, -0.06, 0.44, -0.9),
            (-0.05, -0.05, 0.46, 0.5),
            (-0.12, 0.00, 0.32, 0.2),
            (0.00, -0.12, 0.32, -0.2),
        ]

        captured_imgs: list[np.ndarray] = []
        captured_tfs: list[np.ndarray] = []
        pose_rows: list[list[float]] = []

        for idx, (dx, dy, zz, spin) in enumerate(view_specs):
            ee_pos = np.array([bx + dx, by + dy, zz], dtype=np.float64)
            # Slightly offset look-at forward to account for wrist camera mounted ahead of EE
            rot_ee = make_lookat_rot(ee_pos, target_pt, yaw_about_cam_rad=spin)
            q_cur = np.asarray(robot.get_robot_state()["q"], dtype=np.float64)
            ik = planner.solve_ik(ee_pos, rot_ee, q_seed=q_cur, scene=scene, num_restarts=16, clearance_tol_m=0.015)
            if not ik["success"]:
                print(f"[Wrist V{idx}] IK skipped: {ik.get('reason')}", flush=True)
                continue
            plan = planner.plan_arm(scene, q_cur, ik["q"], max_joint_vel_rad_s=0.25, control_dt_s=0.04)
            if not plan["solved"]:
                print(f"[Wrist V{idx}] plan skipped: {plan.get('reason')}", flush=True)
                continue
            for q_wp in plan["q_trajectory"][1:]:
                robot.send_action(action_dict(np.asarray(q_wp, dtype=np.float64), 0.08))
                time.sleep(0.04)
            robot._backend.stop()
            time.sleep(0.25)

            bgr = grab_frame(pipe_wrist)
            obj_pts, img_pts = hp.detect_calibration_points(bgr, board_cfg)
            if obj_pts is None:
                print(f"[Wrist V{idx}] board not in view", flush=True)
                continue

            st = robot.get_robot_state()
            o_t_ee = np.asarray(st["O_T_EE"], dtype=np.float64).reshape(4, 4, order="F")
            rpy_deg = Rotation.from_matrix(o_t_ee[:3, :3]).as_euler("xyz", degrees=True)
            sample_i = len(captured_imgs)
            cv2.imwrite(str(img_dir / f"{sample_i:04d}.png"), bgr)
            pose_rows.append([
                float(o_t_ee[0, 3]), float(o_t_ee[1, 3]), float(o_t_ee[2, 3]),
                float(rpy_deg[0]), float(rpy_deg[1]), float(rpy_deg[2]),
            ])
            captured_imgs.append(bgr)
            captured_tfs.append(o_t_ee)
            print(f"[Wrist S{sample_i:02d}] pos=({o_t_ee[0,3]:.3f},{o_t_ee[1,3]:.3f},{o_t_ee[2,3]:.3f}) rpy=({rpy_deg[0]:.1f},{rpy_deg[1]:.1f},{rpy_deg[2]:.1f})", flush=True)

        with pose_csv.open("w", newline="", encoding="utf-8") as f:
            csv.writer(f).writerows(pose_rows)

        if len(captured_imgs) < 4:
            raise RuntimeError(f"Only {len(captured_imgs)} wrist board views captured; need >= 4")

        out = hp.calibrate_handeye(
            "eye_in_hand",
            captured_imgs,
            captured_tfs,
            board_cfg,
            k_wrist,
            handeye_threshold=0.006,
            handeye_min_inliers=min(6, len(captured_imgs)),
        )
        hp.write_handeye_results_csv(sample_dir / "handeye_results.csv", out.pop("_ransac_obj"))
        hp.write_handeye_results_csv(sample_dir / "handeye_results_no_ransac.csv", out.pop("_raw_obj"))
        best_wrist = out["ransac_results"][0]
        t_ee_cam = np.asarray(best_wrist["matrix_4x4"], dtype=np.float64)
        hp.export_robot_calibration(
            CAL_PATH, "eye_in_hand", k_wrist, t_ee_cam,
            camera_key="wrist_camera", serial="044322073013",
        )
        print("[Wrist] hand-eye calibration result:", json.dumps(out, indent=2), flush=True)
    finally:
        if pipe_wrist is not None:
            try:
                pipe_wrist.stop()
            except Exception:
                pass
        if armed and robot.is_connected:
            try:
                st = robot.get_robot_state()
                if st.get("fault") or st.get("current_errors"):
                    robot.recover()
                move_smooth_q(robot, TRUE_PARK_Q, 0.08, max_vel=0.28)
                robot._backend.stop()
            except Exception as exc:
                print(f"Park warning: {exc}", file=sys.stderr)
            robot.disconnect()


if __name__ == "__main__":
    main()
