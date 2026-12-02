"""Pick up yellow chili and/or red chili using calibrated front + wrist cameras."""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import signal
import sys
import time
from typing import Any

import cv2
import numpy as np
import pyrealsense2 as rs

from lerobot_robot_franka import FrankaRobot, FrankaRobotConfig
from lerobot_robot_franka.config_franka import JOINT_NAMES

SIM_DIR = Path(__file__).resolve().parent
CAL_PATH = SIM_DIR / ".robot_calibration.json"
PLUGIN_SKILLS = Path("/home/young/.gemini/config/plugins/robotics/skills")
sys.path.insert(0, str(PLUGIN_SKILLS / "motion-planning/scripts"))
sys.path.insert(0, str(PLUGIN_SKILLS / "rgb-object-localization/scripts"))
sys.path.insert(0, str(PLUGIN_SKILLS / "workspace-calibration/scripts"))

import calibration as ws_cal  # noqa: E402
import motion_planner as mp  # noqa: E402
import rgb_localization  # noqa: E402

TRUE_PARK_Q = np.array([0.1695, -0.7636, -0.0019, -2.4925, -0.1930, 2.5774, 0.9510], dtype=np.float64)


def action_dict(q: np.ndarray, gripper_m: float) -> dict[str, float]:
    d = {name: float(val) for name, val in zip(JOINT_NAMES, q, strict=True)}
    d["gripper.pos"] = float(gripper_m)
    return d


def make_topdown_rot(jaw_yaw_rad: float = 0.0) -> np.ndarray:
    c, s = math.cos(jaw_yaw_rad), math.sin(jaw_yaw_rad)
    r_z = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    r_base = np.array([[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]], dtype=np.float64)
    return r_z @ r_base


def solve_topdown_ik_symmetric(
    planner: mp.RobotArmPlanner,
    pos: np.ndarray,
    jaw_yaw_rad: float,
    q_seed: np.ndarray,
    scene: mp.Scene3D,
) -> tuple[dict[str, Any], float, np.ndarray]:
    best: tuple[float, dict[str, Any], float, np.ndarray] | None = None
    last_ik: dict[str, Any] = {}
    for off in (0.0, math.pi, -math.pi):
        yaw = jaw_yaw_rad + off
        rot = make_topdown_rot(yaw)
        ik = planner.solve_ik(pos, rot, q_seed=q_seed, scene=scene, num_restarts=16, clearance_tol_m=0.006)
        last_ik = ik
        if ik["success"]:
            q = np.asarray(ik["q"], dtype=np.float64)
            margin = float(np.min(np.minimum(q - planner.q_min, planner.q_max - q)))
            score = margin - 0.15 * abs(float(q[6]))
            if best is None or score > best[0]:
                best = (score, ik, yaw, rot)
    if best is not None:
        return best[1], best[2], best[3]
    return last_ik, jaw_yaw_rad, make_topdown_rot(jaw_yaw_rad)


def execute_traj(robot: FrankaRobot, q_traj: np.ndarray, gripper_m: float, dt: float = 0.04) -> None:
    for q_wp in q_traj[1:]:
        robot.send_action(action_dict(np.asarray(q_wp, dtype=np.float64), gripper_m))
        time.sleep(dt)
    q_end = np.asarray(q_traj[-1], dtype=np.float64)
    for _ in range(4):
        robot.send_action(action_dict(q_end, gripper_m))
        time.sleep(dt)


def move_smooth_q(robot: FrankaRobot, q_goal: np.ndarray, gripper_m: float, max_vel: float = 0.28) -> None:
    st = robot.get_robot_state()
    if st.get("fault"):
        raise RuntimeError(f"FR3 fault before move: {st['fault']}")
    q_start = np.asarray(st["q"], dtype=np.float64)
    max_delta = float(np.max(np.abs(q_goal - q_start)))
    if max_delta < 1e-3:
        return
    dur = max(0.8, (math.pi * 0.5) * max_delta / max_vel)
    dt = 0.04
    steps = max(2, int(math.ceil(dur / dt)))
    for k in range(1, steps + 1):
        alpha = 0.5 * (1.0 - math.cos(math.pi * k / steps))
        robot.send_action(action_dict(q_start + alpha * (q_goal - q_start), gripper_m))
        time.sleep(dt)
    for _ in range(4):
        robot.send_action(action_dict(q_goal, gripper_m))
        time.sleep(dt)


def plan_cartesian_or_arm(
    planner: mp.RobotArmPlanner,
    scene: mp.Scene3D,
    q_start: np.ndarray,
    target_pos: np.ndarray,
    target_rot: np.ndarray,
    *,
    ignore_obstacles: tuple[str, ...] = (),
    clearance_tol_m: float = 0.008,
    max_vel: float = 0.20,
) -> dict[str, Any]:
    res = planner.plan_cartesian_stroke(
        q_start, target_pos, target_rot,
        num_waypoints=40, scene=scene, ignore_obstacles=ignore_obstacles,
        clearance_tol_m=clearance_tol_m, max_joint_vel_rad_s=max_vel, control_dt_s=0.04,
    )
    if res["solved"]:
        return res
    ik = planner.solve_ik(
        target_pos, target_rot, q_seed=q_start, scene=scene,
        num_restarts=16, ignore_obstacles=ignore_obstacles, clearance_tol_m=clearance_tol_m,
    )
    if ik["success"]:
        return planner.plan_arm(
            scene, q_start, ik["q"], max_joint_vel_rad_s=max_vel, control_dt_s=0.04,
            safety_margin_m=0.005 if ignore_obstacles else 0.012,
        )
    return res


def snap_camera(serial: str) -> np.ndarray:
    pipe = rs.pipeline()
    cfg = rs.config()
    cfg.enable_device(serial)
    cfg.enable_stream(rs.stream.color, 1280, 720, rs.format.bgr8, 15)
    pipe.start(cfg)
    for _ in range(25):
        fr = pipe.wait_for_frames(5000)
    bgr = np.asanyarray(fr.get_color_frame().get_data()).copy()
    pipe.stop()
    return bgr


def detect_chili_by_color(
    bgr: np.ndarray, color: str, k_mat: np.ndarray, t_base_cam: np.ndarray, use_roi: bool
) -> dict[str, float] | None:
    hsv = cv2.cvtColor(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB), cv2.COLOR_RGB2HSV)
    if color == "yellow":
        mask = cv2.inRange(hsv, np.array([18, 90, 80]), np.array([38, 255, 255]))
        z_plane = 0.014
    elif color == "red":
        m1 = cv2.inRange(hsv, np.array([0, 85, 60]), np.array([14, 255, 255]))
        m2 = cv2.inRange(hsv, np.array([165, 85, 60]), np.array([180, 255, 255]))
        mask = cv2.bitwise_or(m1, m2)
        z_plane = 0.016
    else:
        raise ValueError(f"Unsupported color: {color}")
    if use_roi:
        roi = np.zeros_like(mask)
        roi[350:660, 400:950] = 255
        mask = cv2.bitwise_and(mask, roi)
    return rgb_localization.ray_plane_contour_pose(mask, k_mat, t_base_cam, z_plane_m=z_plane, min_area_px=120.0)


def pick_one_chili(
    robot: FrankaRobot,
    planner: mp.RobotArmPlanner,
    scene: mp.Scene3D,
    color: str,
    det: dict[str, float],
    k_wrist: np.ndarray,
    t_ee_wrist: np.ndarray,
) -> dict[str, Any]:
    tx, ty, yaw_rad = float(det["x_m"]), float(det["y_m"]), float(det["yaw_rad"])
    print(f"[{color}] Front det=({tx:.4f}, {ty:.4f}), yaw={math.degrees(yaw_rad):.1f} deg", flush=True)

    q_cur = np.asarray(robot.get_robot_state()["q"], dtype=np.float64)
    ik_hov, yaw_rad, rot_grasp = solve_topdown_ik_symmetric(planner, np.array([tx, ty, 0.18]), yaw_rad, q_cur, scene)
    if not ik_hov["success"]:
        raise RuntimeError(f"[{color}] Hover IK failed: {ik_hov.get('reason')}")
    plan_hov = planner.plan_arm(scene, q_cur, ik_hov["q"], max_joint_vel_rad_s=0.28, control_dt_s=0.04)
    if not plan_hov["solved"]:
        raise RuntimeError(f"[{color}] Hover plan failed: {plan_hov.get('reason')}")
    execute_traj(robot, plan_hov["q_trajectory"], 0.08)
    robot._backend.stop()
    time.sleep(0.2)

    o_t_ee = np.asarray(robot.get_robot_state()["O_T_EE"], dtype=np.float64).reshape(4, 4, order="F")
    t_base_wrist = o_t_ee @ t_ee_wrist
    wrist_bgr = snap_camera("044322073013")
    cv2.imwrite(f"/tmp/{color}_hover_wrist.png", wrist_bgr)
    w_det = detect_chili_by_color(wrist_bgr, color, k_wrist, t_base_wrist, use_roi=False)
    if w_det is not None:
        wx, wy, wyaw = float(w_det["x_m"]), float(w_det["y_m"]), float(w_det["yaw_rad"])
        print(f"[{color}] Wrist refine: ({tx:.4f},{ty:.4f}) -> ({wx:.4f},{wy:.4f}), yaw={math.degrees(wyaw):.1f} deg", flush=True)
        tx, ty, yaw_rad = wx, wy, wyaw
        q_now = np.asarray(robot.get_robot_state()["q"], dtype=np.float64)
        ik_ref, yaw_rad, rot_grasp = solve_topdown_ik_symmetric(planner, np.array([tx, ty, 0.14]), yaw_rad, q_now, scene)
        if ik_ref["success"]:
            move_smooth_q(robot, ik_ref["q"], 0.08, max_vel=0.22)
            robot._backend.stop()
            time.sleep(0.15)

    q_hov = np.asarray(robot.get_robot_state()["q"], dtype=np.float64)
    descend = plan_cartesian_or_arm(
        planner, scene, q_hov, np.array([tx, ty, 0.022]), rot_grasp,
        ignore_obstacles=("table",), clearance_tol_m=0.008, max_vel=0.18,
    )
    if not descend["solved"]:
        raise RuntimeError(f"[{color}] Descent failed: {descend.get('reason')}")
    execute_traj(robot, descend["q_trajectory"], 0.08)
    robot._backend.stop()
    time.sleep(0.15)

    robot.grasp(width=0.025, force=18.0, epsilon_inner=0.018, epsilon_outer=0.025)
    st_g = robot.get_robot_state()
    w_grasp = float(st_g["gripper"]["width"])

    lift = plan_cartesian_or_arm(
        planner, scene, np.asarray(st_g["q"], dtype=np.float64),
        np.array([tx, ty, 0.22]), rot_grasp,
        ignore_obstacles=("table",), clearance_tol_m=0.008, max_vel=0.20,
    )
    if not lift["solved"]:
        raise RuntimeError(f"[{color}] Lift failed: {lift.get('reason')}")
    execute_traj(robot, lift["q_trajectory"], w_grasp)
    robot._backend.stop()
    time.sleep(0.25)

    w_lifted = float(robot.get_robot_state()["gripper"]["width"])
    lifted_bgr = snap_camera("420122071571")
    cv2.imwrite(f"/tmp/{color}_picked_front.png", lifted_bgr)

    # Gently set back down before moving to next target or park
    q_up = np.asarray(robot.get_robot_state()["q"], dtype=np.float64)
    down = plan_cartesian_or_arm(
        planner, scene, q_up, np.array([tx, ty, 0.032]), rot_grasp,
        ignore_obstacles=("table",), clearance_tol_m=0.008, max_vel=0.18,
    )
    if down["solved"]:
        execute_traj(robot, down["q_trajectory"], w_lifted)
        robot._backend.stop()
    robot._gripper.send_target(0.08)
    time.sleep(0.7)
    q_rel = np.asarray(robot.get_robot_state()["q"], dtype=np.float64)
    up2 = plan_cartesian_or_arm(
        planner, scene, q_rel, np.array([tx, ty, 0.22]), rot_grasp,
        ignore_obstacles=("table",), clearance_tol_m=0.008, max_vel=0.22,
    )
    if up2["solved"]:
        execute_traj(robot, up2["q_trajectory"], 0.08)
        robot._backend.stop()

    return {
        "color": color,
        "picked": w_lifted >= 0.010,
        "pick_xy": [round(tx, 4), round(ty, 4)],
        "grasp_width_mm": round(w_grasp * 1000.0, 1),
        "lifted_width_mm": round(w_lifted * 1000.0, 1),
    }


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--target", choices=("yellow", "red", "both"), default="both")
    args = parser.parse_args()

    cal = ws_cal.load_calibration(CAL_PATH)
    k_front = np.asarray(cal["front_camera"]["K"], dtype=np.float64)
    t_base_front = np.asarray(cal["front_camera"]["T_base_cam"], dtype=np.float64)
    k_wrist = np.asarray(cal["wrist_camera"]["K"], dtype=np.float64)
    t_ee_wrist = np.asarray(cal["wrist_camera"]["T_ee_cam"], dtype=np.float64)

    front_bgr = snap_camera("420122071571")
    colors = ("yellow", "red") if args.target == "both" else (args.target,)
    dets = {c: detect_chili_by_color(front_bgr, c, k_front, t_base_front, use_roi=True) for c in colors}
    for c, d in dets.items():
        if d is None:
            raise RuntimeError(f"Could not detect {c} chili in front_camera!")

    planner = mp.RobotArmPlanner(mjcf_path=str(SIM_DIR / "fr3_workbench.xml"), gripper_cmd=0.0)
    scene = mp.Scene3D()
    scene.add_aligned_box("table", center=[0.55, 0.0, -0.02], half_extents=[0.40, 0.75, 0.02], group="table")

    robot = FrankaRobot(FrankaRobotConfig(
        robot_ip="172.16.0.2",
        use_gripper=True,
        realtime=True,
        control_mode="realtime",
        maximum_joint_velocities=[0.32] * 7,
        command_timeout=3.0,
        gripper_mode="move",
        gripper_speed=0.06,
        cameras={},
    ))
    armed = False

    def _on_sig(signum, _frame):
        raise KeyboardInterrupt(f"Signal {signum}")

    signal.signal(signal.SIGINT, _on_sig)
    signal.signal(signal.SIGTERM, _on_sig)

    results = []
    try:
        robot.connect()
        armed = True
        st0 = robot.get_robot_state()
        if st0.get("fault") or st0.get("current_errors"):
            robot.recover()
        robot._gripper.send_target(0.08)
        time.sleep(0.4)

        for c in colors:
            results.append(pick_one_chili(robot, planner, scene, c, dets[c], k_wrist, t_ee_wrist))

        print(json.dumps(results, indent=2), flush=True)
    finally:
        if armed and robot.is_connected:
            try:
                st = robot.get_robot_state()
                if st.get("fault") or st.get("current_errors"):
                    robot.recover()
                robot._gripper.send_target(0.08)
                move_smooth_q(robot, TRUE_PARK_Q, 0.08, max_vel=0.28)
                robot._backend.stop()
            except Exception as exc:
                print(f"Park warning: {exc}", file=sys.stderr)
            robot.disconnect()


if __name__ == "__main__":
    main()
