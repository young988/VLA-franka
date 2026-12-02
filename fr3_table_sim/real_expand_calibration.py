"""Expand front_camera PnP calibration across [-0.32, +0.18]m Y and [0.14, 0.33]m Z."""

from __future__ import annotations

import json
import math
from pathlib import Path
import sys
import time

import cv2
import numpy as np
import pyrealsense2 as rs

from lerobot_robot_franka import FrankaRobot, FrankaRobotConfig
from lerobot_robot_franka.config_franka import JOINT_NAMES

SIM_DIR = Path(__file__).resolve().parent
CAL_PATH = SIM_DIR / ".robot_calibration.json"
PLUGIN_SKILLS = Path("/home/young/.gemini/config/plugins/robotics/skills")
sys.path.insert(0, str(PLUGIN_SKILLS / "motion-planning/scripts"))
sys.path.insert(0, str(PLUGIN_SKILLS / "workspace-calibration/scripts"))

import calibration as ws_cal  # noqa: E402
import motion_planner as mp  # noqa: E402

TRUE_PARK_Q = np.array([0.1695, -0.7636, -0.0019, -2.4925, -0.1930, 2.5774, 0.9510], dtype=np.float64)

# Existing verified points P0..P4
BASE_P0_P4 = [
    [0.3599, 0.0000, 0.2099],
    [0.4797, 0.0000, 0.2095],
    [0.4799, 0.1401, 0.2100],
    [0.3400, 0.1600, 0.2099],
    [0.3600, 0.0600, 0.3299],
]
UV_P0_P4 = [
    [414.5, 386.1],
    [356.2, 407.7],
    [454.2, 422.8],
    [532.7, 393.4],
    [429.1, 303.2],
]


def make_topdown_rot(jaw_yaw_rad: float = 0.0) -> np.ndarray:
    c, s = math.cos(jaw_yaw_rad), math.sin(jaw_yaw_rad)
    r_z = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    r_base = np.array([[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]], dtype=np.float64)
    return r_z @ r_base


def action_dict(q: np.ndarray, gripper_m: float) -> dict[str, float]:
    d = {name: float(val) for name, val in zip(JOINT_NAMES, q, strict=True)}
    d["gripper.pos"] = float(gripper_m)
    return d


def move_smooth_q(robot: FrankaRobot, q_goal: np.ndarray, gripper_m: float, max_vel: float = 0.32) -> None:
    st = robot.get_robot_state()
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


def detect_fingertip_uv(img_open: np.ndarray, img_closed: np.ndarray) -> tuple[float, float] | None:
    diff = cv2.absdiff(cv2.cvtColor(img_open, cv2.COLOR_BGR2GRAY), cv2.cvtColor(img_closed, cv2.COLOR_BGR2GRAY))
    _, mask = cv2.threshold(diff, 22, 255, cv2.THRESH_BINARY)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    mask = cv2.dilate(mask, np.ones((5, 5), np.uint8), iterations=1)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    valid = []
    for c in contours:
        area = cv2.contourArea(c)
        if not (45 <= area <= 4500):
            continue
        m = cv2.moments(c)
        if m["m00"] <= 0:
            continue
        cx, cy = m["m10"] / m["m00"], m["m01"] / m["m00"]
        if 80 <= cx <= 720 and 180 <= cy <= 650:
            valid.append((area, c))
    if not valid:
        return None
    valid.sort(key=lambda item: item[0], reverse=True)
    pts = np.vstack([v[1] for v in valid[:2]]).reshape(-1, 2).astype(np.float64)
    return float(np.mean(pts[:, 0])), float(np.mean(pts[:, 1]))


def main() -> None:
    pipe = rs.pipeline()
    rs_cfg = rs.config()
    rs_cfg.enable_device("420122071571")
    rs_cfg.enable_stream(rs.stream.color, 1280, 720, rs.format.bgr8, 30)
    profile = pipe.start(rs_cfg)
    for _ in range(25):
        f = pipe.wait_for_frames(5000)
    rgb_sensor = profile.get_device().first_color_sensor()
    if rgb_sensor.supports(rs.option.enable_auto_exposure):
        rgb_sensor.set_option(rs.option.enable_auto_exposure, 0)
    if rgb_sensor.supports(rs.option.enable_auto_white_balance):
        rgb_sensor.set_option(rs.option.enable_auto_white_balance, 0)

    def grab() -> tuple[np.ndarray, np.ndarray]:
        for _ in range(4):
            fr = pipe.wait_for_frames(5000)
        cf = fr.get_color_frame()
        intr = cf.profile.as_video_stream_profile().intrinsics
        k = np.array([[intr.fx, 0.0, intr.ppx], [0.0, intr.fy, intr.ppy], [0.0, 0.0, 1.0]], dtype=np.float64)
        return np.asanyarray(cf.get_data()).copy(), k

    planner = mp.RobotArmPlanner(mjcf_path=str(SIM_DIR / "fr3_workbench.xml"), gripper_cmd=0.0)
    scene = mp.Scene3D()
    scene.add_aligned_box("table", center=[0.55, 0.0, -0.02], half_extents=[0.40, 0.75, 0.02], group="table")

    extra_targets = [
        np.array([0.36, -0.18, 0.14]),
        np.array([0.46, -0.18, 0.14]),
        np.array([0.32, -0.30, 0.18]),
        np.array([0.46, 0.18, 0.14]),
    ]

    cfg = FrankaRobotConfig(
        robot_ip="172.16.0.2",
        use_gripper=True,
        realtime=True,
        control_mode="realtime",
        maximum_joint_velocities=[0.35] * 7,
        command_timeout=2.5,
        gripper_mode="move",
        gripper_speed=0.09,
        cameras={},
    )
    pts_base = list(BASE_P0_P4)
    pts_uv = list(UV_P0_P4)
    rot_cal = make_topdown_rot(0.0)

    robot = FrankaRobot(cfg)
    armed = False
    try:
        robot.connect()
        armed = True
        robot._gripper.send_target(0.08)
        time.sleep(0.4)

        for idx, pt in enumerate(extra_targets):
            q_cur = np.asarray(robot.get_robot_state()["q"], dtype=np.float64)
            ik = planner.solve_ik(pt, rot_cal, q_seed=q_cur, scene=scene, num_restarts=16, clearance_tol_m=0.006)
            if not ik["success"]:
                raise RuntimeError(f"IK failed at {pt}: {ik}")
            move_smooth_q(robot, ik["q"], 0.08, max_vel=0.32)
            time.sleep(0.15)
            st = robot.get_robot_state()
            p_base = np.asarray(st["O_T_EE"], dtype=np.float64).reshape(4, 4, order="F")[:3, 3]
            img_open, k_front = grab()
            robot._gripper.send_target(0.005)
            time.sleep(0.9)
            img_closed, _ = grab()
            robot._gripper.send_target(0.08)
            time.sleep(0.8)
            uv = detect_fingertip_uv(img_open, img_closed)
            if uv is not None:
                pts_base.append(p_base.tolist())
                pts_uv.append([uv[0], uv[1]])
                print(f"[Cal P{5+idx}] base={np.round(p_base, 4).tolist()} uv=({uv[0]:.1f},{uv[1]:.1f})", flush=True)

        move_smooth_q(robot, TRUE_PARK_Q, 0.08, max_vel=0.32)
    finally:
        if armed and robot.is_connected:
            try:
                move_smooth_q(robot, TRUE_PARK_Q, 0.08, max_vel=0.32)
            except Exception:
                pass
            robot.disconnect()
        try:
            if rgb_sensor.supports(rs.option.enable_auto_exposure):
                rgb_sensor.set_option(rs.option.enable_auto_exposure, 1)
            if rgb_sensor.supports(rs.option.enable_auto_white_balance):
                rgb_sensor.set_option(rs.option.enable_auto_white_balance, 1)
        except Exception:
            pass

    time.sleep(0.3)
    bg_bgr, k_front = grab()
    pipe.stop()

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
    print(f"9-pt PnP inliers={idx_in.tolist()} reproj_err_px={np.round(err, 2).tolist()} mean={err[idx_in].mean():.2f}px", flush=True)

    cal = ws_cal.load_calibration(CAL_PATH)
    cal["front_camera"]["K"] = k_front
    cal["front_camera"]["T_base_cam"] = t_base_cam
    cal["front_camera"]["border_fingerprint"] = ws_cal.border_fingerprint(bg_bgr)
    cal["front_camera"]["reproj_err_px"] = err
    ws_cal.save_calibration(CAL_PATH, cal)
    print("Updated .robot_calibration.json with wide-span 9-point T_base_cam!", flush=True)


if __name__ == "__main__":
    main()
