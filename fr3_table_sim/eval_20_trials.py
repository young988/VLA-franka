"""20-trial real-robot evaluation harness for single-arm FR3 + dual RealSense D435i.

Features:
- Streams both D435i cameras (front 420122071571 + wrist 044322073013) simultaneously
  at 1280x720@15 into separate ffmpeg H.264 MP4 encoders (zero GIL stall in robot loop).
- Reuses `.robot_calibration.json` across all trials without recalibration.
- Returns smoothly to `TRUE_PARK_Q` after every trial, whether success or failure.
- Logs per-trial metrics and cumulative success rate to JSON and CSV.

Usage:
  # Interactive 20-trial mode (recommended in user terminal):
  /home/young/miniconda3/envs/lerobot/bin/python eval_20_trials.py --interactive

  # Single-trial mode (useful for agent-driven step-by-step runs):
  /home/young/miniconda3/envs/lerobot/bin/python eval_20_trials.py --trial 1
"""

from __future__ import annotations

import argparse
import csv
from datetime import datetime
import json
import math
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time
from typing import Any

import cv2
import numpy as np
import pyrealsense2 as rs

from lerobot_robot_franka import FrankaRobot, FrankaRobotConfig
from lerobot_robot_franka.config_franka import JOINT_NAMES

SIM_DIR = Path(__file__).resolve().parent
CAL_PATH = SIM_DIR / ".robot_calibration.json"
VIDEO_DIR = Path("/media/young/D4782ECD782EAE642/video")
SNAP_DIR = VIDEO_DIR / "snapshots"
RESULTS_JSON = VIDEO_DIR / "eval_results.json"
RESULTS_CSV = VIDEO_DIR / "eval_results.csv"

PLUGIN_SKILLS = Path("/home/young/.gemini/config/plugins/robotics/skills")
sys.path.insert(0, str(PLUGIN_SKILLS / "motion-planning/scripts"))
sys.path.insert(0, str(PLUGIN_SKILLS / "rgb-object-localization/scripts"))
sys.path.insert(0, str(PLUGIN_SKILLS / "workspace-calibration/scripts"))

import calibration as ws_cal  # noqa: E402
import motion_planner as mp  # noqa: E402
import rgb_localization  # noqa: E402

TRUE_PARK_Q = np.array([0.1695, -0.7636, -0.0019, -2.4925, -0.1930, 2.5774, 0.9510], dtype=np.float64)


class DualCameraRecorder:
    """Streams front & wrist D435i simultaneously at 1280x720@15 into H.264 MP4s via ffmpeg."""

    def __init__(self, front_mp4: Path, wrist_mp4: Path) -> None:
        self.paths = {"420122071571": front_mp4, "044322073013": wrist_mp4}
        self._locks = {"420122071571": threading.Lock(), "044322073013": threading.Lock()}
        self._latest: dict[str, np.ndarray | None] = {"420122071571": None, "044322073013": None}
        self._stop_ev = threading.Event()
        self._pipes: dict[str, rs.pipeline] = {}
        self._procs: dict[str, subprocess.Popen] = {}
        self._threads: list[threading.Thread] = []
        self._counts = {"420122071571": 0, "044322073013": 0}

    def start(self) -> None:
        for serial, out_path in self.paths.items():
            out_path.parent.mkdir(parents=True, exist_ok=True)
            pipe = rs.pipeline()
            cfg = rs.config()
            cfg.enable_device(serial)
            cfg.enable_stream(rs.stream.color, 1280, 720, rs.format.bgr8, 15)
            pipe.start(cfg)
            self._pipes[serial] = pipe
            proc = subprocess.Popen(
                [
                    "/usr/bin/ffmpeg", "-y", "-v", "error",
                    "-f", "rawvideo", "-pix_fmt", "bgr24", "-s", "1280x720", "-r", "15",
                    "-i", "pipe:0",
                    "-c:v", "libx264", "-preset", "ultrafast", "-crf", "23",
                    "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(out_path),
                ],
                stdin=subprocess.PIPE,
            )
            self._procs[serial] = proc

        for serial in self.paths:
            t = threading.Thread(target=self._loop, args=(serial,), daemon=True)
            t.start()
            self._threads.append(t)

        # Wait up to 6s until both cameras deliver >= 22 warmup frames for auto-exposure
        deadline = time.monotonic() + 6.0
        while time.monotonic() < deadline:
            if all(c >= 22 for c in self._counts.values()):
                break
            time.sleep(0.05)

    def _loop(self, serial: str) -> None:
        pipe = self._pipes[serial]
        proc = self._procs[serial]
        while not self._stop_ev.is_set():
            try:
                frames = pipe.wait_for_frames(2000)
                cf = frames.get_color_frame()
                if not cf:
                    continue
                bgr = np.asanyarray(cf.get_data()).copy()
                with self._locks[serial]:
                    self._latest[serial] = bgr
                self._counts[serial] += 1
                if proc.stdin and not proc.stdin.closed:
                    proc.stdin.write(bgr.tobytes())
            except Exception:
                if self._stop_ev.is_set():
                    break

    def latest(self, serial: str) -> np.ndarray:
        for _ in range(40):
            with self._locks[serial]:
                img = self._latest[serial]
                if img is not None:
                    return img.copy()
            time.sleep(0.05)
        raise RuntimeError(f"Timed out waiting for frame from camera {serial}")

    def stop(self) -> dict[str, int]:
        self._stop_ev.set()
        for t in self._threads:
            t.join(timeout=2.0)
        for pipe in self._pipes.values():
            try:
                pipe.stop()
            except Exception:
                pass
        for proc in self._procs.values():
            try:
                if proc.stdin and not proc.stdin.closed:
                    proc.stdin.close()
                proc.wait(timeout=15.0)
            except Exception:
                proc.kill()
        time.sleep(0.4)
        return dict(self._counts)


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


def estimate_red_cube_yaw_from_wrist(wrist_bgr: np.ndarray, current_jaw_yaw: float) -> float | None:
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
    du, dv = float(box[1][0] - box[0][0]), float(box[1][1] - box[0][1])
    theta_img = math.atan2(dv, du)
    half_pi = math.pi * 0.5
    theta_mod = ((theta_img + math.pi * 0.25) % half_pi) - math.pi * 0.25
    return current_jaw_yaw - theta_mod


def build_real_scene(box_cx: float, box_cy: float) -> mp.Scene3D:
    scene = mp.Scene3D()
    scene.add_aligned_box("table", center=[0.55, 0.0, -0.02], half_extents=[0.40, 0.75, 0.02], group="table")
    bw_x, bw_y, bw_z = 0.24, 0.18, 0.075
    wt = 0.015
    scene.add_aligned_box("box_floor", center=[box_cx, box_cy, 0.02], half_extents=[bw_x * 0.5, bw_y * 0.5, 0.02], group="box")
    scene.add_aligned_box("box_w_px", center=[box_cx + bw_x * 0.5, box_cy, bw_z * 0.5], half_extents=[wt, bw_y * 0.5, bw_z * 0.5], group="box")
    scene.add_aligned_box("box_w_nx", center=[box_cx - bw_x * 0.5, box_cy, bw_z * 0.5], half_extents=[wt, bw_y * 0.5, bw_z * 0.5], group="box")
    scene.add_aligned_box("box_w_py", center=[box_cx, box_cy + bw_y * 0.5, bw_z * 0.5], half_extents=[bw_x * 0.5, wt, bw_z * 0.5], group="box")
    scene.add_aligned_box("box_w_ny", center=[box_cx, box_cy - bw_y * 0.5, bw_z * 0.5], half_extents=[bw_x * 0.5, wt, bw_z * 0.5], group="box")
    scene.add_aligned_box("laptop", center=[0.66, -0.22, 0.10], half_extents=[0.12, 0.20, 0.11], group="clutter")
    return scene


def detect_live_targets(
    front_bgr: np.ndarray, k_front: np.ndarray, t_base_cam: np.ndarray
) -> dict[str, dict[str, float] | None]:
    hsv = cv2.cvtColor(cv2.cvtColor(front_bgr, cv2.COLOR_BGR2RGB), cv2.COLOR_RGB2HSV)

    m1 = cv2.inRange(hsv, np.array([0, 85, 60]), np.array([14, 255, 255]))
    m2 = cv2.inRange(hsv, np.array([165, 85, 60]), np.array([180, 255, 255]))
    roi_table = np.zeros_like(m1)
    roi_table[420:680, 335:760] = 255
    det_red = rgb_localization.ray_plane_contour_pose(
        cv2.bitwise_and(cv2.bitwise_or(m1, m2), roi_table), k_front, t_base_cam, z_plane_m=0.028, min_area_px=200.0
    )

    mask_yel = cv2.inRange(hsv, np.array([18, 90, 80]), np.array([38, 255, 255]))
    det_yel = rgb_localization.ray_plane_contour_pose(
        cv2.bitwise_and(mask_yel, roi_table), k_front, t_base_cam, z_plane_m=0.014, min_area_px=120.0
    )

    mask_foam = cv2.inRange(hsv, np.array([0, 0, 100]), np.array([180, 60, 255]))
    roi_box = np.zeros_like(mask_foam)
    roi_box[395:480, 120:315] = 255
    det_box = rgb_localization.ray_plane_contour_pose(
        cv2.bitwise_and(mask_foam, roi_box), k_front, t_base_cam, z_plane_m=0.040, min_area_px=300.0
    )
    return {"red_block": det_red, "yellow_chili": det_yel, "foam_box": det_box}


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
    num_waypoints: int = 40,
) -> dict[str, Any]:
    """Plan dense linear Cartesian stroke, falling back to seeded plan_arm near workspace singularity."""
    res = planner.plan_cartesian_stroke(
        q_start,
        target_pos,
        target_rot,
        num_waypoints=num_waypoints,
        scene=scene,
        ignore_obstacles=ignore_obstacles,
        clearance_tol_m=clearance_tol_m,
        max_joint_vel_rad_s=max_vel,
        control_dt_s=0.04,
    )
    if res["solved"]:
        return res
    ik = planner.solve_ik(
        target_pos,
        target_rot,
        q_seed=q_start,
        scene=scene,
        num_restarts=16,
        ignore_obstacles=ignore_obstacles,
        clearance_tol_m=clearance_tol_m,
    )
    if ik["success"]:
        return planner.plan_arm(
            scene,
            q_start,
            ik["q"],
            max_joint_vel_rad_s=max_vel,
            control_dt_s=0.04,
            safety_margin_m=0.005 if ignore_obstacles else 0.012,
        )
    return res


def pick_and_place_target(
    robot: FrankaRobot,
    planner: mp.RobotArmPlanner,
    scene: mp.Scene3D,
    recorder: DualCameraRecorder,
    *,
    name: str,
    det: dict[str, float],
    z_grasp_m: float,
    grasp_width_m: float,
    grasp_force_n: float,
    min_valid_width_m: float,
    drop_xy: tuple[float, float],
    force_isotropic: bool = False,
    align_cube_from_wrist: bool = False,
) -> dict[str, Any]:
    is_iso = force_isotropic or (det["anisotropy"] < 2.0)
    jaw_yaw = 0.0 if is_iso else float(det["yaw_rad"])
    tx, ty = float(det["x_m"]), float(det["y_m"])

    # 1. Hover
    robot._backend.stop()
    time.sleep(0.1)
    q_cur = np.asarray(robot.get_robot_state()["q"], dtype=np.float64)
    hover_pos = np.array([tx, ty, 0.14], dtype=np.float64)
    ik_hov, jaw_yaw, rot_grasp = solve_topdown_ik_symmetric(
        planner, hover_pos, jaw_yaw, q_cur, scene, symmetric_90=is_iso
    )
    if not ik_hov["success"]:
        raise RuntimeError(f"Hover IK failed for {name}: {ik_hov.get('reason')}")
    plan_hov = planner.plan_arm(scene, q_cur, ik_hov["q"], max_joint_vel_rad_s=0.28, control_dt_s=0.04)
    if not plan_hov["solved"]:
        raise RuntimeError(f"Hover plan failed for {name}: {plan_hov.get('reason')}")
    execute_joint_traj(robot, plan_hov["q_trajectory"], 0.08)

    if align_cube_from_wrist:
        robot._backend.stop()
        time.sleep(0.15)
        est_yaw = estimate_red_cube_yaw_from_wrist(recorder.latest("044322073013"), jaw_yaw)
        if est_yaw is not None:
            q_hov_now = np.asarray(robot.get_robot_state()["q"], dtype=np.float64)
            ik_align, jaw_yaw, rot_grasp = solve_topdown_ik_symmetric(
                planner, hover_pos, est_yaw, q_hov_now, scene, symmetric_90=False
            )
            if ik_align["success"]:
                move_smooth_q(robot, ik_align["q"], 0.08, max_vel=0.26)

    # 2. Descend
    robot._backend.stop()
    time.sleep(0.12)
    q_hov = np.asarray(robot.get_robot_state()["q"], dtype=np.float64)
    descend_plan = plan_cartesian_or_arm(
        planner,
        scene,
        q_hov,
        np.array([tx, ty, z_grasp_m], dtype=np.float64),
        rot_grasp,
        ignore_obstacles=("table",),
        clearance_tol_m=0.008,
        max_vel=0.18,
    )
    if not descend_plan["solved"]:
        raise RuntimeError(f"Descent plan failed for {name}: {descend_plan.get('reason')}")
    execute_joint_traj(robot, descend_plan["q_trajectory"], 0.08)

    # 3. Grasp + Lift clear of tabletop (z=0.15m via dense Cartesian stroke, then plan_arm handles transit height)
    robot._backend.stop()
    time.sleep(0.15)
    robot.grasp(width=grasp_width_m, force=grasp_force_n, epsilon_inner=0.018, epsilon_outer=0.025)
    st_after = robot.get_robot_state()
    w_measured = float(st_after["gripper"]["width"])

    q_at_grasp = np.asarray(st_after["q"], dtype=np.float64)
    lift_plan = plan_cartesian_or_arm(
        planner,
        scene,
        q_at_grasp,
        np.array([tx, ty, 0.15], dtype=np.float64),
        rot_grasp,
        ignore_obstacles=("table",),
        clearance_tol_m=0.008,
        max_vel=0.22,
    )
    if not lift_plan["solved"]:
        raise RuntimeError(f"Lift plan failed for {name}: {lift_plan.get('reason')}")
    execute_joint_traj(robot, lift_plan["q_trajectory"], w_measured)

    w_lifted = float(robot.get_robot_state()["gripper"]["width"])
    if w_lifted < min_valid_width_m:
        raise RuntimeError(f"{name} missed/dropped (post-lift width={w_lifted*1000:.1f}mm)")

    # 4. Transit over box
    robot._backend.stop()
    time.sleep(0.1)
    q_lifted = np.asarray(robot.get_robot_state()["q"], dtype=np.float64)
    ik_place, _, rot_place = solve_topdown_ik_symmetric(
        planner, np.array([drop_xy[0], drop_xy[1], 0.24], dtype=np.float64), 0.0, q_lifted, scene, symmetric_90=True
    )
    if not ik_place["success"]:
        raise RuntimeError(f"Pre-place IK failed for {name}: {ik_place.get('reason')}")
    transit_plan = planner.plan_arm(scene, q_lifted, ik_place["q"], max_joint_vel_rad_s=0.26, control_dt_s=0.04)
    if not transit_plan["solved"]:
        raise RuntimeError(f"Transit plan failed for {name}: {transit_plan.get('reason')}")
    execute_joint_traj(robot, transit_plan["q_trajectory"], w_lifted)

    # 5. Place & retract
    robot._backend.stop()
    time.sleep(0.1)
    q_above = np.asarray(robot.get_robot_state()["q"], dtype=np.float64)
    place_plan = plan_cartesian_or_arm(
        planner,
        scene,
        q_above,
        np.array([drop_xy[0], drop_xy[1], 0.105], dtype=np.float64),
        rot_place,
        clearance_tol_m=0.010,
        max_vel=0.18,
    )
    if not place_plan["solved"]:
        raise RuntimeError(f"Place descent failed for {name}: {place_plan.get('reason')}")
    execute_joint_traj(robot, place_plan["q_trajectory"], w_lifted)

    robot._backend.stop()
    robot._gripper.send_target(0.08)
    time.sleep(0.85)

    q_rel = np.asarray(robot.get_robot_state()["q"], dtype=np.float64)
    retract_plan = plan_cartesian_or_arm(
        planner,
        scene,
        q_rel,
        np.array([drop_xy[0], drop_xy[1], 0.25], dtype=np.float64),
        rot_place,
        clearance_tol_m=0.010,
        max_vel=0.24,
    )
    if not retract_plan["solved"]:
        raise RuntimeError(f"Retract failed for {name}: {retract_plan.get('reason')}")
    execute_joint_traj(robot, retract_plan["q_trajectory"], 0.08)

    return {
        "pick_xy": [round(tx, 4), round(ty, 4)],
        "jaw_width_post_lift_mm": round(w_lifted * 1000.0, 1),
        "drop_xy": [round(drop_xy[0], 4), round(drop_xy[1], 4)],
    }


def save_records(records: list[dict[str, Any]]) -> None:
    VIDEO_DIR.mkdir(parents=True, exist_ok=True)
    n_done = len(records)
    n_succ = sum(1 for r in records if r["trial_success"])
    succ_recs = [r for r in records if r["trial_success"]]
    task_times = [float(r["task_s"]) for r in succ_recs if r.get("task_s") not in ("", None)]
    cycle_times = [float(r["cycle_s"]) for r in succ_recs if r.get("cycle_s") not in ("", None)]
    elapsed_times = [float(r["elapsed_s"]) for r in succ_recs if r.get("elapsed_s") not in ("", None)]
    payload = {
        "total_completed": n_done,
        "success_count": n_succ,
        "success_rate": round(n_succ / n_done, 4) if n_done else 0.0,
        "avg_success_task_s": round(sum(task_times) / len(task_times), 2) if task_times else None,
        "avg_success_cycle_s": round(sum(cycle_times) / len(cycle_times), 2) if cycle_times else None,
        "avg_success_elapsed_s": round(sum(elapsed_times) / len(elapsed_times), 2) if elapsed_times else None,
        "trials": records,
    }
    RESULTS_JSON.write_text(json.dumps(payload, indent=2, ensure_ascii=False), encoding="utf-8")
    (SIM_DIR / "eval_results.json").write_text(json.dumps(payload, indent=2, ensure_ascii=False), encoding="utf-8")

    fieldnames = [
        "trial_id", "start_time", "timestamp", "trial_success", "red_ok", "chili_ok",
        "red_pick_xy", "red_width_mm", "red_s",
        "chili_pick_xy", "chili_width_mm", "chili_s",
        "task_s", "cycle_s", "elapsed_s", "failure_reason", "front_video", "wrist_video",
    ]
    with RESULTS_CSV.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=fieldnames)
        w.writeheader()
        for r in records:
            w.writerow({k: r.get(k, "") for k in fieldnames})


def load_records() -> list[dict[str, Any]]:
    if RESULTS_JSON.is_file():
        return list(json.loads(RESULTS_JSON.read_text(encoding="utf-8")).get("trials", []))
    return []


def run_one_trial(trial_id: int, planner: mp.RobotArmPlanner, cal: dict[str, Any]) -> dict[str, Any]:
    t0 = time.time()
    start_time_str = datetime.now().isoformat(timespec="seconds")
    SNAP_DIR.mkdir(parents=True, exist_ok=True)
    front_mp4 = VIDEO_DIR / f"trial_{trial_id:02d}_front.mp4"
    wrist_mp4 = VIDEO_DIR / f"trial_{trial_id:02d}_wrist.mp4"

    k_front = np.asarray(cal["front_camera"]["K"], dtype=np.float64)
    t_base_cam = np.asarray(cal["front_camera"]["T_base_cam"], dtype=np.float64)

    recorder = DualCameraRecorder(front_mp4, wrist_mp4)
    recorder.start()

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
    red_res: dict[str, Any] | None = None
    chili_res: dict[str, Any] | None = None
    failure_reason = ""
    red_ok = False
    chili_ok = False
    red_s: float | str = ""
    chili_s: float | str = ""
    task_s: float | str = ""
    cycle_s: float | str = ""
    t_op_start: float | None = None

    try:
        init_bgr = recorder.latest("420122071571")
        cv2.imwrite(str(SNAP_DIR / f"trial_{trial_id:02d}_start.png"), init_bgr)
        dets = detect_live_targets(init_bgr, k_front, t_base_cam)
        if dets["foam_box"] is None and cal.get("last_detections_base", {}).get("foam_box"):
            dets["foam_box"] = cal["last_detections_base"]["foam_box"]
        if not dets["red_block"] or not dets["yellow_chili"] or not dets["foam_box"]:
            raise RuntimeError(f"Missing live detection: red={bool(dets['red_block'])}, chili={bool(dets['yellow_chili'])}, box={bool(dets['foam_box'])}")

        box_cx = float(dets["foam_box"]["x_m"])
        box_cy = float(dets["foam_box"]["y_m"])
        pit_cx = box_cx + 0.030
        pit_cy = box_cy + 0.050
        scene = build_real_scene(pit_cx, pit_cy)

        robot.connect()
        armed = True
        st0 = robot.get_robot_state()
        if st0.get("fault") or st0.get("current_errors"):
            robot.recover()
        robot._gripper.send_target(0.08)
        time.sleep(0.4)

        t_op_start = time.time()
        t_red_start = t_op_start
        red_res = pick_and_place_target(
            robot,
            planner,
            scene,
            recorder,
            name="red_block",
            det=dets["red_block"],
            z_grasp_m=0.028,
            grasp_width_m=0.050,
            grasp_force_n=25.0,
            min_valid_width_m=0.032,
            drop_xy=(box_cx + 0.045, box_cy + 0.045),
            force_isotropic=True,
            align_cube_from_wrist=True,
        )
        red_s = round(time.time() - t_red_start, 2)
        red_ok = True

        t_chili_start = time.time()
        chili_res = pick_and_place_target(
            robot,
            planner,
            scene,
            recorder,
            name="yellow_chili",
            det=dets["yellow_chili"],
            z_grasp_m=0.022,
            grasp_width_m=0.025,
            grasp_force_n=18.0,
            min_valid_width_m=0.010,
            drop_xy=(box_cx + 0.025, box_cy - 0.015),
        )
        chili_s = round(time.time() - t_chili_start, 2)
        task_s = round(time.time() - t_op_start, 2)
        chili_ok = True
    except Exception as exc:
        if t_op_start is not None and task_s == "":
            task_s = round(time.time() - t_op_start, 2)
        failure_reason = str(exc)
        print(f"[Trial {trial_id:02d}] FAILED: {failure_reason}", flush=True)
    finally:
        if armed and robot.is_connected:
            try:
                st = robot.get_robot_state()
                if st.get("fault") or st.get("current_errors"):
                    robot.recover()
                    st = robot.get_robot_state()
                o_t_ee = np.asarray(st["O_T_EE"], dtype=np.float64).reshape(4, 4, order="F")
                if o_t_ee[2, 3] < 0.22:
                    q_low = np.asarray(st["q"], dtype=np.float64)
                    ret_plan = planner.plan_cartesian_stroke(
                        q_low,
                        np.array([o_t_ee[0, 3], o_t_ee[1, 3], 0.25], dtype=np.float64),
                        o_t_ee[:3, :3],
                        num_waypoints=12,
                        max_joint_vel_rad_s=0.22,
                        control_dt_s=0.04,
                    )
                    if ret_plan["solved"]:
                        execute_joint_traj(robot, ret_plan["q_trajectory"], 0.08)
                robot._gripper.send_target(0.08)
                move_smooth_q(robot, TRUE_PARK_Q, 0.08, max_vel=0.28)
                robot._backend.stop()
                if t_op_start is not None:
                    cycle_s = round(time.time() - t_op_start, 2)
            except Exception as park_exc:
                failure_reason = (failure_reason + " | " if failure_reason else "") + f"park_err={park_exc}"
            try:
                robot.disconnect()
            except Exception:
                pass

        # Capture post-park verification snapshot and close video encoders
        try:
            time.sleep(0.3)
            final_bgr = recorder.latest("420122071571")
            cv2.imwrite(str(SNAP_DIR / f"trial_{trial_id:02d}_final.png"), final_bgr)
            post_dets = detect_live_targets(final_bgr, k_front, t_base_cam)
            def _outside_box(d: dict[str, float] | None) -> bool:
                if d is None:
                    return False
                return math.hypot(float(d["x_m"]) - box_cx, float(d["y_m"]) - box_cy) > 0.18
            if red_ok and _outside_box(post_dets["red_block"]):
                red_ok = False
                failure_reason = (failure_reason + " | " if failure_reason else "") + "red_block still on table"
            if chili_ok and _outside_box(post_dets["yellow_chili"]):
                chili_ok = False
                failure_reason = (failure_reason + " | " if failure_reason else "") + "yellow_chili still on table"
        except Exception as snap_exc:
            print(f"[Trial {trial_id:02d}] snapshot check warning: {snap_exc}", flush=True)
        recorder.stop()

    trial_success = bool(red_ok and chili_ok and not failure_reason)
    rec = {
        "trial_id": trial_id,
        "start_time": start_time_str,
        "timestamp": datetime.now().isoformat(timespec="seconds"),
        "trial_success": trial_success,
        "red_ok": red_ok,
        "chili_ok": chili_ok,
        "red_pick_xy": red_res["pick_xy"] if red_res else "",
        "red_width_mm": red_res["jaw_width_post_lift_mm"] if red_res else "",
        "red_s": red_s,
        "chili_pick_xy": chili_res["pick_xy"] if chili_res else "",
        "chili_width_mm": chili_res["jaw_width_post_lift_mm"] if chili_res else "",
        "chili_s": chili_s,
        "task_s": task_s,
        "cycle_s": cycle_s,
        "elapsed_s": round(time.time() - t0, 2),
        "failure_reason": failure_reason,
        "front_video": str(front_mp4),
        "wrist_video": str(wrist_mp4),
    }
    print(json.dumps(rec, indent=2, ensure_ascii=False), flush=True)
    return rec


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--interactive", action="store_true", help="Loop across trials waiting for Enter after rearrange")
    parser.add_argument("--trial", type=int, default=0, help="Run a single trial ID (1..20)")
    parser.add_argument("--total", type=int, default=20)
    args = parser.parse_args()

    cal = ws_cal.load_calibration(CAL_PATH)
    if not cal:
        raise RuntimeError(f"Missing calibration at {CAL_PATH}")
    planner = mp.RobotArmPlanner(mjcf_path=str(SIM_DIR / "fr3_workbench.xml"), gripper_cmd=0.0)

    def _on_sig(signum, _frame):
        raise KeyboardInterrupt(f"Signal {signum}")

    signal.signal(signal.SIGINT, _on_sig)
    signal.signal(signal.SIGTERM, _on_sig)

    records = load_records()

    if args.trial > 0:
        rec = run_one_trial(args.trial, planner, cal)
        records = [r for r in records if r["trial_id"] != args.trial] + [rec]
        records.sort(key=lambda r: r["trial_id"])
        save_records(records)
        n_succ = sum(1 for r in records if r["trial_success"])
        print(f"Summary: {n_succ}/{len(records)} ({100.0*n_succ/len(records):.1f}%)", flush=True)
        return

    if not args.interactive:
        parser.error("Specify either --trial N or --interactive")

    tid = 1
    while tid <= args.total:
        done_ids = {r["trial_id"] for r in records}
        if tid in done_ids:
            tid += 1
            continue
        ans = input(f"\n=== 准备第 {tid}/{args.total} 次实验：请摆好红积木和黄辣椒，按 Enter 开始（q 退出）=== ").strip().lower()
        if ans == "q":
            break
        rec = run_one_trial(tid, planner, cal)
        records = [r for r in records if r["trial_id"] != tid] + [rec]
        records.sort(key=lambda r: r["trial_id"])
        save_records(records)
        n_succ = sum(1 for r in records if r["trial_success"])
        print(f"当前累计成功率: {n_succ}/{len(records)} ({100.0*n_succ/len(records):.1f}%)")
        post = input("按 Enter 继续下一次，输入 r 重测本轮，或输入 q 结束: ").strip().lower()
        if post == "q":
            break
        if post == "r":
            records = [r for r in records if r["trial_id"] != tid]
            save_records(records)
            continue
        tid += 1

    if records:
        n_succ = sum(1 for r in records if r["trial_success"])
        print(f"\n=== 测评结束：总成功率 {n_succ}/{len(records)} ({100.0*n_succ/len(records):.1f}%) ===")
        print(f"结果已保存至: {RESULTS_JSON} 和 {RESULTS_CSV}")


if __name__ == "__main__":
    main()
