"""Safe real-robot pick-and-place on single Franka FR3 + RealSense D435i.

Reuses `.robot_calibration.json` (`T_base_cam`, `K`, `border_fingerprint`),
plans collision-free trajectories with `motion_planner`, enforces <= 0.30 rad/s
joint speed caps, uses force-limited Franka Hand `grasp()`, verifies grasp
closure width, and always retreats vertically and parks smoothly to `TRUE_PARK_Q`.
"""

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


def make_topdown_rot(jaw_yaw_rad: float = 0.0) -> np.ndarray:
    c, s = math.cos(jaw_yaw_rad), math.sin(jaw_yaw_rad)
    r_z = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    r_base = np.array([[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]], dtype=np.float64)
    return r_z @ r_base


def action_dict(q: np.ndarray, gripper_m: float) -> dict[str, float]:
    d = {name: float(val) for name, val in zip(JOINT_NAMES, q, strict=True)}
    d["gripper.pos"] = float(gripper_m)
    return d


def solve_topdown_ik_symmetric(
    planner: mp.RobotArmPlanner,
    pos: np.ndarray,
    jaw_yaw_rad: float,
    q_seed: np.ndarray,
    scene: mp.Scene3D,
    *,
    symmetric_90: bool = False,
) -> tuple[dict[str, Any], float, np.ndarray]:
    offsets = [0.0, math.pi, -math.pi] + ([math.pi * 0.5, -math.pi * 0.5] if symmetric_90 else [])
    best: tuple[float, dict[str, Any], float, np.ndarray] | None = None
    last_ik: dict[str, Any] = {}
    for off in offsets:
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


def execute_joint_traj(robot: FrankaRobot, q_traj: np.ndarray, gripper_m: float, dt: float = 0.04) -> None:
    for q_wp in q_traj[1:]:
        robot.send_action(action_dict(np.asarray(q_wp, dtype=np.float64), gripper_m))
        time.sleep(dt)
    q_end = np.asarray(q_traj[-1], dtype=np.float64)
    for _ in range(4):
        robot.send_action(action_dict(q_end, gripper_m))
        time.sleep(dt)


def move_smooth_q(robot: FrankaRobot, q_goal: np.ndarray, gripper_m: float, max_vel_rad_s: float = 0.28) -> None:
    st = robot.get_robot_state()
    if st.get("fault"):
        raise RuntimeError(f"FR3 fault before move: {st['fault']}")
    q_start = np.asarray(st["q"], dtype=np.float64)
    max_delta = float(np.max(np.abs(q_goal - q_start)))
    if max_delta < 1e-3:
        return
    duration_s = max(0.8, (math.pi * 0.5) * max_delta / max_vel_rad_s)
    dt = 0.04
    steps = max(2, int(math.ceil(duration_s / dt)))
    for k in range(1, steps + 1):
        alpha = 0.5 * (1.0 - math.cos(math.pi * k / steps))
        robot.send_action(action_dict(q_start + alpha * (q_goal - q_start), gripper_m))
        time.sleep(dt)
    for _ in range(4):
        robot.send_action(action_dict(q_goal, gripper_m))
        time.sleep(dt)


def snap_front_rgb(serial: str = "420122071571") -> np.ndarray:
    pipe = rs.pipeline()
    cfg = rs.config()
    cfg.enable_device(serial)
    cfg.enable_stream(rs.stream.color, 1280, 720, rs.format.bgr8, 30)
    pipe.start(cfg)
    try:
        for _ in range(15):
            f = pipe.wait_for_frames(5000)
        return np.asanyarray(f.get_color_frame().get_data()).copy()
    finally:
        pipe.stop()
        time.sleep(0.35)


def snap_wrist_rgb(serial: str = "044322073013") -> np.ndarray:
    return snap_front_rgb(serial)


def estimate_red_cube_yaw_from_wrist(wrist_bgr: np.ndarray, current_jaw_yaw: float = 0.0) -> float | None:
    """Measure top-down cube face angle from wrist D435i via minAreaRect edge vector."""
    hsv = cv2.cvtColor(cv2.cvtColor(wrist_bgr, cv2.COLOR_BGR2RGB), cv2.COLOR_RGB2HSV)
    m1 = cv2.inRange(hsv, np.array([0, 85, 60]), np.array([14, 255, 255]))
    m2 = cv2.inRange(hsv, np.array([165, 85, 60]), np.array([180, 255, 255]))
    mask = cv2.bitwise_or(m1, m2)
    k5 = np.ones((5, 5), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k5)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k5)
    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not cnts:
        return None
    cnt = max(cnts, key=cv2.contourArea)
    if cv2.contourArea(cnt) < 2000:
        return None
    bx, by, bw, bh = cv2.boundingRect(cnt)
    h_img, w_img = wrist_bgr.shape[:2]
    if bx <= 4 or by <= 4 or bx + bw >= w_img - 4 or by + bh >= h_img - 4:
        return None
    box = cv2.boxPoints(cv2.minAreaRect(cnt))
    # Edge vector p1 - p0; wrap to [-pi/4, +pi/4] due to 90-deg square symmetry
    du, dv = float(box[1][0] - box[0][0]), float(box[1][1] - box[0][1])
    theta_img = math.atan2(dv, du)
    # Wrap modulo pi/2 into [-pi/4, +pi/4]
    half_pi = math.pi * 0.5
    theta_mod = ((theta_img + math.pi * 0.25) % half_pi) - math.pi * 0.25
    return current_jaw_yaw - theta_mod


def build_real_scene(box_cx: float, box_cy: float) -> mp.Scene3D:
    scene = mp.Scene3D()
    scene.add_aligned_box("table", center=[0.55, 0.0, -0.02], half_extents=[0.40, 0.75, 0.02], group="table")
    # Foam-lined box (hollow 4 walls + floor around (box_cx, box_cy))
    bw_x, bw_y, bw_z = 0.24, 0.18, 0.075
    wt = 0.015
    scene.add_aligned_box("box_floor", center=[box_cx, box_cy, 0.02], half_extents=[bw_x * 0.5, bw_y * 0.5, 0.02], group="box")
    scene.add_aligned_box("box_w_px", center=[box_cx + bw_x * 0.5, box_cy, bw_z * 0.5], half_extents=[wt, bw_y * 0.5, bw_z * 0.5], group="box")
    scene.add_aligned_box("box_w_nx", center=[box_cx - bw_x * 0.5, box_cy, bw_z * 0.5], half_extents=[wt, bw_y * 0.5, bw_z * 0.5], group="box")
    scene.add_aligned_box("box_w_py", center=[box_cx, box_cy + bw_y * 0.5, bw_z * 0.5], half_extents=[bw_x * 0.5, wt, bw_z * 0.5], group="box")
    scene.add_aligned_box("box_w_ny", center=[box_cx, box_cy - bw_y * 0.5, bw_z * 0.5], half_extents=[bw_x * 0.5, wt, bw_z * 0.5], group="box")
    # Foreground laptop clearance wall (front-left)
    scene.add_aligned_box("laptop", center=[0.66, -0.22, 0.10], half_extents=[0.12, 0.20, 0.11], group="clutter")
    return scene


def detect_live_targets(
    front_bgr: np.ndarray, k_front: np.ndarray, t_base_cam: np.ndarray
) -> dict[str, dict[str, float] | None]:
    hsv = cv2.cvtColor(cv2.cvtColor(front_bgr, cv2.COLOR_BGR2RGB), cv2.COLOR_RGB2HSV)

    m1 = cv2.inRange(hsv, np.array([0, 85, 60]), np.array([14, 255, 255]))
    m2 = cv2.inRange(hsv, np.array([165, 85, 60]), np.array([180, 255, 255]))
    roi_table = np.zeros_like(m1)
    roi_table[420:680, 260:680] = 255
    det_red = rgb_localization.ray_plane_contour_pose(
        cv2.bitwise_and(cv2.bitwise_or(m1, m2), roi_table), k_front, t_base_cam, z_plane_m=0.028, min_area_px=200.0
    )

    mask_yel = cv2.inRange(hsv, np.array([18, 90, 80]), np.array([38, 255, 255]))
    det_yel = rgb_localization.ray_plane_contour_pose(
        cv2.bitwise_and(mask_yel, roi_table), k_front, t_base_cam, z_plane_m=0.014, min_area_px=120.0
    )

    mask_foam = cv2.inRange(hsv, np.array([0, 0, 125]), np.array([180, 65, 255]))
    roi_box = np.zeros_like(mask_foam)
    roi_box[380:520, 110:370] = 255
    det_box = rgb_localization.ray_plane_contour_pose(
        cv2.bitwise_and(mask_foam, roi_box), k_front, t_base_cam, z_plane_m=0.040, min_area_px=300.0
    )
    return {"red_block": det_red, "yellow_chili": det_yel, "foam_box": det_box}


def real_pick_and_place_one(
    robot: FrankaRobot,
    planner: mp.RobotArmPlanner,
    scene: mp.Scene3D,
    *,
    name: str,
    det: dict[str, float],
    z_grasp_m: float,
    grasp_width_m: float,
    grasp_force_n: float,
    drop_xy: tuple[float, float],
    force_isotropic: bool = False,
    yaw_override_rad: float | None = None,
    align_cube_from_wrist: bool = False,
) -> dict[str, Any]:
    """Execute one collision-free pick-and-place on real FR3 with grasp verification."""
    is_iso = force_isotropic or (det["anisotropy"] < 2.0)
    if yaw_override_rad is not None:
        jaw_yaw = float(yaw_override_rad)
        is_iso = False
    else:
        jaw_yaw = 0.0 if is_iso else float(det["yaw_rad"])
    tx, ty = float(det["x_m"]), float(det["y_m"])

    # 1. Pre-grasp hover at z=0.14m
    robot._backend.stop()
    time.sleep(0.1)
    q_cur = np.asarray(robot.get_robot_state()["q"], dtype=np.float64)
    hover_pos = np.array([tx, ty, 0.14], dtype=np.float64)
    ik_hov, jaw_yaw, rot_grasp = solve_topdown_ik_symmetric(
        planner, hover_pos, jaw_yaw, q_cur, scene, symmetric_90=is_iso
    )
    if not ik_hov["success"]:
        raise RuntimeError(f"Hover IK failed for {name}: {ik_hov}")
    plan_hov = planner.plan_arm(scene, q_cur, ik_hov["q"], max_joint_vel_rad_s=0.28, control_dt_s=0.04)
    if not plan_hov["solved"]:
        raise RuntimeError(f"Hover plan failed for {name}: {plan_hov}")
    print(f"[{name}] moving to hover ({tx:.3f}, {ty:.3f})...", flush=True)
    execute_joint_traj(robot, plan_hov["q_trajectory"], 0.08)

    # Optional live wrist-camera square-edge yaw alignment at hover
    if align_cube_from_wrist:
        robot._backend.stop()
        time.sleep(0.15)
        wrist_bgr = snap_wrist_rgb()
        cv2.imwrite(str(SIM_DIR / f"real_e2e_wrist_{name}.png"), wrist_bgr)
        est_yaw = estimate_red_cube_yaw_from_wrist(wrist_bgr, current_jaw_yaw=jaw_yaw)
        if est_yaw is not None:
            print(f"[{name}] wrist measured cube yaw={est_yaw:.3f} rad (was {jaw_yaw:.3f})", flush=True)
            q_hov_now = np.asarray(robot.get_robot_state()["q"], dtype=np.float64)
            ik_align, jaw_yaw, rot_grasp = solve_topdown_ik_symmetric(
                planner, hover_pos, est_yaw, q_hov_now, scene, symmetric_90=False
            )
            if ik_align["success"]:
                move_smooth_q(robot, ik_align["q"], 0.08, max_vel_rad_s=0.26)
        else:
            print(f"[{name}] wrist contour clipped/unclear, keeping yaw={jaw_yaw:.3f}", flush=True)

    # 2. Linear Cartesian descent to grasp height (capped at 0.18 rad/s)
    robot._backend.stop()
    time.sleep(0.15)
    q_hov = np.asarray(robot.get_robot_state()["q"], dtype=np.float64)
    grasp_pos = np.array([tx, ty, z_grasp_m], dtype=np.float64)
    descend_plan = planner.plan_cartesian_stroke(
        q_hov,
        grasp_pos,
        rot_grasp,
        num_waypoints=16,
        scene=scene,
        ignore_obstacles=("table",),
        clearance_tol_m=0.008,
        max_joint_vel_rad_s=0.18,
        control_dt_s=0.04,
    )
    if not descend_plan["solved"]:
        raise RuntimeError(f"Descent plan failed for {name}: {descend_plan}")
    print(f"[{name}] descending to z={z_grasp_m:.3f}m...", flush=True)
    execute_joint_traj(robot, descend_plan["q_trajectory"], 0.08)

    # 3. Stop arm cleanly, run force-limited grasp, verify measured jaw width
    robot._backend.stop()
    time.sleep(0.15)
    ok_grasp = robot.grasp(
        width=grasp_width_m,
        force=grasp_force_n,
        epsilon_inner=0.018,
        epsilon_outer=0.025,
    )
    st_after = robot.get_robot_state()
    w_measured = float(st_after["gripper"]["width"])
    is_grasped = bool(st_after["gripper"]["is_grasped"])
    print(f"[{name}] grasp() ok={ok_grasp}, is_grasped={is_grasped}, width={w_measured*1000:.1f} mm", flush=True)

    # Always lift vertically clear before deciding or transiting
    q_at_grasp = np.asarray(st_after["q"], dtype=np.float64)
    lift_pos = np.array([tx, ty, 0.24], dtype=np.float64)
    lift_plan = planner.plan_cartesian_stroke(
        q_at_grasp,
        lift_pos,
        rot_grasp,
        num_waypoints=16,
        scene=scene,
        ignore_obstacles=("table",),
        clearance_tol_m=0.008,
        max_joint_vel_rad_s=0.22,
        control_dt_s=0.04,
    )
    if not lift_plan["solved"]:
        raise RuntimeError(f"Lift plan failed for {name}: {lift_plan}")
    execute_joint_traj(robot, lift_plan["q_trajectory"], w_measured)

    # Re-verify post-lift width (not empty-pinched < 6 mm)
    st_lifted = robot.get_robot_state()
    w_lifted = float(st_lifted["gripper"]["width"])
    if w_lifted < 0.006:
        raise RuntimeError(f"[{name}] post-lift jaw width too small ({w_lifted*1000:.1f} mm); object missed/dropped")

    # 4. Transit over foam-lined cardboard box
    robot._backend.stop()
    time.sleep(0.1)
    q_lifted = np.asarray(st_lifted["q"], dtype=np.float64)
    pre_place_pos = np.array([drop_xy[0], drop_xy[1], 0.24], dtype=np.float64)
    ik_place, _, rot_place = solve_topdown_ik_symmetric(
        planner, pre_place_pos, 0.0, q_lifted, scene, symmetric_90=True
    )
    if not ik_place["success"]:
        raise RuntimeError(f"Pre-place IK failed for {name}: {ik_place}")
    transit_plan = planner.plan_arm(scene, q_lifted, ik_place["q"], max_joint_vel_rad_s=0.26, control_dt_s=0.04)
    if not transit_plan["solved"]:
        raise RuntimeError(f"Transit plan failed for {name}: {transit_plan}")
    execute_joint_traj(robot, transit_plan["q_trajectory"], w_lifted)

    # 5. Descend inside box above foam floor (z=0.105 m), open gently, retract vertically
    robot._backend.stop()
    time.sleep(0.1)
    q_above = np.asarray(robot.get_robot_state()["q"], dtype=np.float64)
    place_pos = np.array([drop_xy[0], drop_xy[1], 0.105], dtype=np.float64)
    place_plan = planner.plan_cartesian_stroke(
        q_above,
        place_pos,
        rot_place,
        num_waypoints=16,
        scene=scene,
        clearance_tol_m=0.010,
        max_joint_vel_rad_s=0.18,
        control_dt_s=0.04,
    )
    if not place_plan["solved"]:
        raise RuntimeError(f"Place descent failed for {name}: {place_plan}")
    execute_joint_traj(robot, place_plan["q_trajectory"], w_lifted)

    # Release object smoothly via move
    robot._backend.stop()
    robot._gripper.send_target(0.08)
    time.sleep(0.9)

    q_rel = np.asarray(robot.get_robot_state()["q"], dtype=np.float64)
    retract_pos = np.array([drop_xy[0], drop_xy[1], 0.25], dtype=np.float64)
    retract_plan = planner.plan_cartesian_stroke(
        q_rel,
        retract_pos,
        rot_place,
        num_waypoints=16,
        scene=scene,
        clearance_tol_m=0.010,
        max_joint_vel_rad_s=0.24,
        control_dt_s=0.04,
    )
    if not retract_plan["solved"]:
        raise RuntimeError(f"Retract failed for {name}: {retract_plan}")
    execute_joint_traj(robot, retract_plan["q_trajectory"], 0.08)

    return {
        "target": name,
        "pick_xy": [round(tx, 4), round(ty, 4)],
        "z_grasp_m": z_grasp_m,
        "jaw_width_post_lift_mm": round(w_lifted * 1000.0, 1),
        "drop_xy": [round(drop_xy[0], 4), round(drop_xy[1], 4)],
    }


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--only", choices=("all", "red", "chili"), default="all")
    args = parser.parse_args()

    cal = ws_cal.load_calibration(CAL_PATH)
    if not cal:
        raise RuntimeError("Missing .robot_calibration.json; run calibration first.")
    k_front = np.asarray(cal["front_camera"]["K"], dtype=np.float64)
    t_base_cam = np.asarray(cal["front_camera"]["T_base_cam"], dtype=np.float64)
    fp_saved = cal["front_camera"]["border_fingerprint"]

    front_bgr = snap_front_rgb()
    if ws_cal.is_border_stale(fp_saved, ws_cal.border_fingerprint(front_bgr)):
        raise RuntimeError("Front camera appears to have moved significantly; re-run calibration.")

    dets = detect_live_targets(front_bgr, k_front, t_base_cam)
    if dets["foam_box"] is None and cal.get("last_detections_base", {}).get("foam_box"):
        dets["foam_box"] = cal["last_detections_base"]["foam_box"]
    print("Live detections:", json.dumps(dets, indent=2), flush=True)
    if args.only in ("all", "red") and not dets["red_block"]:
        raise RuntimeError(f"Missing red_block detection: {dets}")
    if args.only in ("all", "chili") and not dets["yellow_chili"]:
        raise RuntimeError(f"Missing yellow_chili detection: {dets}")
    if not dets["foam_box"]:
        raise RuntimeError(f"Missing foam_box detection: {dets}")

    box_cx = float(dets["foam_box"]["x_m"])
    box_cy = float(dets["foam_box"]["y_m"])
    scene = build_real_scene(box_cx, box_cy)
    planner = mp.RobotArmPlanner(mjcf_path=str(SIM_DIR / "fr3_workbench.xml"), gripper_cmd=0.0)

    cfg = FrankaRobotConfig(
        robot_ip="172.16.0.2",
        use_gripper=True,
        realtime=True,
        control_mode="realtime",
        maximum_joint_velocities=[0.32] * 7,
        command_timeout=3.0,
        gripper_mode="move",
        gripper_speed=0.06,
        cameras={},
    )
    robot = FrankaRobot(cfg)
    armed = False

    def _on_signal(signum, _frame):
        raise KeyboardInterrupt(f"Signal {signum}")

    signal.signal(signal.SIGINT, _on_signal)
    signal.signal(signal.SIGTERM, _on_signal)

    results = []
    try:
        robot.connect()
        armed = True
        # Ensure gripper starts open
        robot._gripper.send_target(0.08)
        time.sleep(0.5)

        if args.only in ("all", "red"):
            results.append(
                real_pick_and_place_one(
                    robot,
                    planner,
                    scene,
                    name="red_block",
                    det=dets["red_block"],
                    z_grasp_m=0.028,
                    grasp_width_m=0.050,
                    grasp_force_n=25.0,
                    drop_xy=(box_cx + 0.035, box_cy + 0.020),
                    force_isotropic=True,
                    align_cube_from_wrist=True,
                )
            )
        if args.only in ("all", "chili"):
            results.append(
                real_pick_and_place_one(
                    robot,
                    planner,
                    scene,
                    name="yellow_chili",
                    det=dets["yellow_chili"],
                    z_grasp_m=0.022,
                    grasp_width_m=0.025,
                    grasp_force_n=18.0,
                    drop_xy=(box_cx - 0.040, box_cy - 0.020),
                )
            )
    finally:
        if armed and robot.is_connected:
            try:
                # If arm ended low or faulted, recover reflex and retreat upward safely before returning to park
                st = robot.get_robot_state()
                if st.get("fault") or st.get("current_errors"):
                    robot.recover()
                    st = robot.get_robot_state()
                o_t_ee = np.asarray(st["O_T_EE"], dtype=np.float64).reshape(4, 4, order="F")
                if o_t_ee[2, 3] < 0.20:
                    q_low = np.asarray(st["q"], dtype=np.float64)
                    ret_pos = np.array([o_t_ee[0, 3], o_t_ee[1, 3], 0.25], dtype=np.float64)
                    ret_plan = planner.plan_cartesian_stroke(
                        q_low, ret_pos, o_t_ee[:3, :3], num_waypoints=6, max_joint_vel_rad_s=0.22, control_dt_s=0.04
                    )
                    if ret_plan["solved"]:
                        execute_joint_traj(robot, ret_plan["q_trajectory"], 0.08)
                move_smooth_q(robot, TRUE_PARK_Q, 0.08, max_vel_rad_s=0.28)
                robot._backend.stop()
            except Exception as exc:
                print(f"Safe park warning: {exc}", file=sys.stderr)
            try:
                robot.disconnect()
            except Exception:
                pass

    # Capture final unobstructed front view after parking to verify both objects inside box
    final_bgr = snap_front_rgb()
    cv2.imwrite(str(SIM_DIR / "real_final_front.png"), final_bgr)
    (SIM_DIR / "real_pick_results.json").write_text(json.dumps(results, indent=2), encoding="utf-8")
    print("REAL PICK AND PLACE COMPLETE:", json.dumps(results, indent=2), flush=True)


if __name__ == "__main__":
    main()
