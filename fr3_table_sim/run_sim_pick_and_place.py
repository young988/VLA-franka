"""Simulated single-arm Franka FR3 pick-and-place test using robotics plugin skills.

Uses:
- `rgb_localization.ray_plane_contour_pose` for metric 3D localization from RGB views
- `ibvs.Ibvs` for eye-in-hand hover clearance and closed-loop wrist alignment
- `motion_planner.RobotArmPlanner` & `Scene3D` for collision-free planning
- MuJoCo physics rollout + MP4 mosaic recording + post-settle measurement
"""

from __future__ import annotations

import json
import math
from pathlib import Path
import shutil
import subprocess
import sys
import time
from typing import Any

import cv2
import mujoco
import numpy as np
from PIL import Image

if not hasattr(Image, "Resampling"):
    Image.Resampling = Image  # Pillow 9.0 compat for motion_planner.render_scene_overlay

PLUGIN_SKILLS = Path("/home/young/.gemini/config/plugins/robotics/skills")
for rel in (
    "motion-planning/scripts",
    "rgb-object-localization/scripts",
    "visual-servoing/scripts",
):
    sys.path.insert(0, str(PLUGIN_SKILLS / rel))

import ibvs  # noqa: E402
import motion_planner as mp  # noqa: E402
import rgb_localization  # noqa: E402
from scene_builder import DEFAULT_LAYOUT, FR3_HOME_Q, compile_and_save_xml  # noqa: E402

SIM_DIR = Path(__file__).resolve().parent


class SimHarness:
    """Wraps MuJoCo physics stepping, camera rendering, and mosaic video recording."""

    def __init__(self, model: mujoco.MjModel, data: mujoco.MjData, mjcf_path: Path, video_path: Path) -> None:
        self.model = model
        self.data = data
        self.mjcf_path = str(mjcf_path)
        self.dt = float(model.opt.timestep)
        self.renderer = mujoco.Renderer(model, height=720, width=1280)
        self.video_renderer = mujoco.Renderer(model, height=360, width=640)
        self.arm_jnt_ids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f"fr3_joint{i}") for i in range(1, 8)]
        self.arm_qpos_idx = [int(model.jnt_qposadr[j]) for j in self.arm_jnt_ids]
        self.arm_act_ids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, f"fr3_joint{i}") for i in range(1, 8)]
        self.grip_act_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "hand/actuator8")
        self.grip_ctrl = 255.0  # 255 = open, 0 = closed
        self.step_count = 0
        self.record_every = max(1, int(round(0.10 / self.dt)))  # 10 fps fast mosaic
        fourcc = cv2.VideoWriter_fourcc(*"mp4v")
        self.video_path = Path(video_path)
        self.writer = cv2.VideoWriter(str(video_path), fourcc, 10.0, (1280, 360))
        self.last_wrist_bgr = np.zeros((360, 640, 3), dtype=np.uint8)

    def read_q(self) -> np.ndarray:
        return np.array([self.data.qpos[i] for i in self.arm_qpos_idx], dtype=np.float64)

    def render_rgb(self, camera: str) -> np.ndarray:
        self.renderer.update_scene(self.data, camera=camera)
        return self.renderer.render().copy()

    def _record_frame(self) -> None:
        self.video_renderer.update_scene(self.data, camera="overview_camera")
        ov_rgb = self.video_renderer.render()
        self.video_renderer.update_scene(self.data, camera="hand/wrist_camera")
        wr_rgb = self.video_renderer.render()
        ov_bgr = cv2.cvtColor(ov_rgb, cv2.COLOR_RGB2BGR)
        wr_bgr = cv2.cvtColor(wr_rgb, cv2.COLOR_RGB2BGR)
        cv2.putText(ov_bgr, "FR3 Workbench (Overview)", (12, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 255, 255), 2)
        cv2.putText(wr_bgr, "Wrist D435i (Eye-in-Hand)", (12, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 255, 255), 2)
        mosaic = np.hstack([ov_bgr, wr_bgr])
        self.writer.write(mosaic)

    def step_hold(self, q_target: np.ndarray, duration_s: float, gripper_open: bool | None = None) -> None:
        if gripper_open is not None:
            self.grip_ctrl = 255.0 if gripper_open else 0.0
        n_steps = max(1, int(round(duration_s / self.dt)))
        for idx, act_id in enumerate(self.arm_act_ids):
            self.data.ctrl[act_id] = float(q_target[idx])
        self.data.ctrl[self.grip_act_id] = self.grip_ctrl
        for _ in range(n_steps):
            mujoco.mj_step(self.model, self.data)
            if self.step_count % self.record_every == 0:
                self._record_frame()
            self.step_count += 1

    def execute_trajectory(self, q_traj: np.ndarray, dt_s: float = 0.04) -> None:
        for q_wp in q_traj:
            self.step_hold(np.asarray(q_wp, dtype=np.float64), dt_s)

    def body_pos(self, body_name: str) -> np.ndarray:
        bid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, body_name)
        return self.data.xpos[bid].copy()

    def close(self) -> None:
        self.writer.release()
        self.video_renderer.close()
        self.renderer.close()
        if shutil.which("ffmpeg") and self.video_path.exists():
            tmp_h264 = self.video_path.with_name(self.video_path.stem + "_h264.mp4")
            proc = subprocess.run(
                [
                    "ffmpeg", "-y", "-v", "error", "-i", str(self.video_path),
                    "-c:v", "libx264", "-preset", "fast", "-crf", "20",
                    "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(tmp_h264),
                ],
                check=False,
            )
            if proc.returncode == 0 and tmp_h264.exists():
                tmp_h264.replace(self.video_path)


def segment_target_mask(rgb_img: np.ndarray, color_name: str) -> np.ndarray:
    """Segment red block, yellow chili, or brown cardboard box in HSV space."""
    hsv = cv2.cvtColor(rgb_img, cv2.COLOR_RGB2HSV)
    if color_name == "red":
        m1 = cv2.inRange(hsv, np.array([0, 120, 70]), np.array([12, 255, 255]))
        m2 = cv2.inRange(hsv, np.array([168, 120, 70]), np.array([180, 255, 255]))
        mask = cv2.bitwise_or(m1, m2)
    elif color_name == "yellow":
        mask = cv2.inRange(hsv, np.array([18, 120, 90]), np.array([36, 255, 255]))
    elif color_name == "box":
        mask = cv2.inRange(hsv, np.array([10, 60, 70]), np.array([22, 190, 210]))
    else:
        raise ValueError(f"Unknown color_name: {color_name}")
    kernel = np.ones((5, 5), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    return mask


def build_collision_scene() -> mp.Scene3D:
    """Build Scene3D representing tabletop, hollow cardboard box, and clutter obstacles."""
    scene = mp.Scene3D()
    # Tabletop support surface across manipulation zone (x in [0.15, 0.95], z in [-0.04, 0.0], clear of bolted base)
    scene.add_aligned_box("table", center=[0.55, 0.0, -0.02], half_extents=[0.40, 0.75, 0.02], group="table")

    # Hollow cardboard box decomposed into 4 thin walls + bottom floor (never solid block!).
    bx, by, _ = DEFAULT_LAYOUT["box_pos"]
    bw_x, bw_y, bw_z = DEFAULT_LAYOUT["box_outer"]
    wt = DEFAULT_LAYOUT["box_wall"]
    pad = 0.004  # 4 mm fixed wall padding
    scene.add_aligned_box("box_floor", center=[bx, by, wt * 0.5], half_extents=[bw_x * 0.5, bw_y * 0.5, wt * 0.5], group="box")
    scene.add_aligned_box("box_w_px", center=[bx + bw_x * 0.5 - wt * 0.5, by, bw_z * 0.5], half_extents=[wt * 0.5 + pad, bw_y * 0.5 + pad, bw_z * 0.5 + pad], group="box")
    scene.add_aligned_box("box_w_nx", center=[bx - bw_x * 0.5 + wt * 0.5, by, bw_z * 0.5], half_extents=[wt * 0.5 + pad, bw_y * 0.5 + pad, bw_z * 0.5 + pad], group="box")
    scene.add_aligned_box("box_w_py", center=[bx, by + bw_y * 0.5 - wt * 0.5, bw_z * 0.5], half_extents=[bw_x * 0.5 + pad, wt * 0.5 + pad, bw_z * 0.5 + pad], group="box")
    scene.add_aligned_box("box_w_ny", center=[bx, by - bw_y * 0.5 + wt * 0.5, bw_z * 0.5], half_extents=[bw_x * 0.5 + pad, wt * 0.5 + pad, bw_z * 0.5 + pad], group="box")

    # Clutter obstacles matching scene_builder.py
    scene.add_aligned_box("laptop_base", center=[0.76, 0.25, 0.012], half_extents=[0.145, 0.195, 0.015], group="clutter")
    scene.add_aligned_box("laptop_screen", center=[0.65, 0.25, 0.11], half_extents=[0.012, 0.19, 0.115], group="clutter")
    scene.add_aligned_box("tool_case", center=[0.58, 0.30, 0.015], half_extents=[0.065, 0.045, 0.018], group="clutter")
    scene.add_aligned_box("uarm_base", center=[0.18, 0.46, 0.02], half_extents=[0.075, 0.075, 0.025], group="clutter")
    scene.add_vertical_cylinder("uarm_pillar", center=[0.18, 0.46, 0.14], radius=0.038, height=0.25, group="clutter")
    scene.add_aligned_box("adapter", center=[0.22, 0.28, 0.016], half_extents=[0.030, 0.030, 0.020], group="clutter")

    # Initial movable target geometries for avoidance before grasping.
    rx, ry, rz = DEFAULT_LAYOUT["red_block_pos"]
    scene.add_aligned_box("red_block", center=[rx, ry, rz], half_extents=[0.027, 0.027, 0.027], group="red_block")
    cx, cy, cz = DEFAULT_LAYOUT["yellow_chili_pos"]
    scene.add_vertical_cylinder("yellow_chili", center=[cx, cy, cz], radius=0.045, height=0.035, group="yellow_chili")
    return scene


def make_topdown_rot(jaw_yaw_rad: float) -> np.ndarray:
    """Return 3x3 top-down EE rotation (+Z_ee down, +Y_ee closing direction aligned to jaw_yaw_rad)."""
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
    symmetric_90: bool = False,
) -> tuple[dict[str, Any], float, np.ndarray]:
    """Solve top-down IK across symmetric jaw yaws, preferring largest wrist joint-limit margin."""
    offsets = [0.0, math.pi, -math.pi] + ([math.pi * 0.5, -math.pi * 0.5] if symmetric_90 else [])
    best: tuple[float, dict[str, Any], float, np.ndarray] | None = None
    last_ik: dict[str, Any] = {}
    for off in offsets:
        yaw = jaw_yaw_rad + off
        rot = make_topdown_rot(yaw)
        ik = planner.solve_ik(pos, rot, q_seed=q_seed, scene=scene, num_restarts=16, clearance_tol_m=0.005)
        last_ik = ik
        if ik["success"]:
            q = np.asarray(ik["q"], dtype=np.float64)
            margin = float(np.min(np.minimum(q - planner.q_min, planner.q_max - q)))
            # Strongly favor keeping wrist joint 7 away from ±3.05 rad limits during linear descent.
            score = margin - 0.15 * abs(float(q[6]))
            if best is None or score > best[0]:
                best = (score, ik, yaw, rot)
    if best is not None:
        return best[1], best[2], best[3]
    return last_ik, jaw_yaw_rad, make_topdown_rot(jaw_yaw_rad)


def make_target_mobj(name: str) -> mp.MultiSphereObject:
    obj = mp.MultiSphereObject(name=name)
    if name == "red_block":
        obj.add_sphere([0.0, 0.0, 0.0], 0.030)
    else:
        obj.add_capsule_spheres([-0.04, 0.0, 0.0], [0.04, 0.0, 0.0], 0.016, num_spheres=4)
    return obj


def pick_and_place_target(
    sim: SimHarness,
    planner: mp.RobotArmPlanner,
    scene: mp.Scene3D,
    *,
    target_name: str,
    color_key: str,
    z_top_m: float,
    z_grasp_m: float,
    drop_xy: tuple[float, float],
) -> dict[str, Any]:
    """Localize, visual-servo, grasp, and place one target inside the cardboard box."""
    # 1. Localize target using front_camera + rgb_localization.ray_plane_contour_pose
    q_now = sim.read_q()
    front_rgb = sim.render_rgb("front_camera")
    cam_poses = mp.get_camera_poses_opencv(sim.mjcf_path, q_now, image_size=(1280, 720))
    front_cam = cam_poses["front_camera"]
    mask_front = segment_target_mask(front_rgb, color_key)
    det = rgb_localization.ray_plane_contour_pose(
        mask_front, front_cam["K"], front_cam["T_world_cam"], z_plane_m=z_top_m, min_area_px=150.0
    )
    if det is None:
        raise RuntimeError(f"Failed to localize {target_name} from front_camera")
    print(f"[{target_name}] localized front xy=({det['x_m']:.3f}, {det['y_m']:.3f}) aniso={det['anisotropy']:.2f}", flush=True)

    # Align slim axis (+X_ee) with the elongated object's principal yaw so closing axis (+Y_ee) is perpendicular.
    is_isotropic = det["anisotropy"] < 2.0
    jaw_yaw = 0.0 if is_isotropic else det["yaw_rad"]

    # Compute unoccluded hover clearance from wrist_camera T_ee_cam.
    wrist_cam = cam_poses["wrist_camera"]
    hover_info = ibvs.Ibvs.principal_ray_hover_distance(wrist_cam["T_ee_cam"], (0.0, 0.0, 1.0))
    h_hover = float(np.clip(hover_info["hover_distance_m"], 0.18, 0.24))

    # 2. Transit to pre-grasp hover above localized target
    hover_pos = np.array([det["x_m"], det["y_m"], z_top_m + h_hover], dtype=np.float64)
    ik_hover, jaw_yaw, rot_grasp = solve_topdown_ik_symmetric(
        planner, hover_pos, jaw_yaw, q_now, scene, symmetric_90=is_isotropic
    )
    if not ik_hover["success"]:
        raise RuntimeError(f"Hover IK failed for {target_name}: {ik_hover}")

    plan_to_hover = planner.plan_arm(scene, q_now, ik_hover["q"], max_joint_vel_rad_s=0.9, control_dt_s=0.04)
    if not plan_to_hover["solved"]:
        raise RuntimeError(f"plan_arm to hover failed for {target_name}: {plan_to_hover}")
    sim.execute_trajectory(plan_to_hover["q_trajectory"], dt_s=0.04)

    # 3. Eye-in-hand hover-plane visual servoing (IBVS) refinement
    target_xy = np.array([det["x_m"], det["y_m"]], dtype=np.float64)
    for ibvs_iter in range(3):
        q_cur = sim.read_q()
        wrist_rgb = sim.render_rgb("hand/wrist_camera")
        cam_cur = mp.get_camera_poses_opencv(sim.mjcf_path, q_cur, image_size=(1280, 720))["wrist_camera"]
        mask_w = segment_target_mask(wrist_rgb, color_key)
        det_w = ibvs.Ibvs.ray_plane_contour_pose(
            mask_w,
            cam_cur["fx_px"],
            cam_cur["fy_px"],
            cam_cur["cx_px"],
            cam_cur["cy_px"],
            cam_cur["T_world_cam"],
            z_plane_m=z_top_m,
            min_area_px=200.0,
            prev_yaw_rad=det["yaw_rad"],
        )
        if det_w is None:
            break
        ee_pos, _ = planner.fk(q_cur)
        err_xy = float(np.linalg.norm(ee_pos[:2] - np.array([det_w["x_m"], det_w["y_m"]])))
        target_xy = np.array([det_w["x_m"], det_w["y_m"]], dtype=np.float64)
        if det_w["anisotropy"] >= 2.0:
            # Keep the same 180-deg symmetry branch chosen at hover IK while tracking refined yaw.
            delta = (det_w["yaw_rad"] - jaw_yaw + math.pi) % (2.0 * math.pi) - math.pi
            if abs(delta) > math.pi * 0.5:
                delta -= math.copysign(math.pi, delta)
            jaw_yaw = jaw_yaw + delta
            rot_grasp = make_topdown_rot(jaw_yaw)
        if err_xy < 0.002:
            break
        corr_pos = np.array([det_w["x_m"], det_w["y_m"], z_top_m + h_hover], dtype=np.float64)
        corr_plan = planner.plan_cartesian_stroke(
            q_cur, corr_pos, rot_grasp, num_waypoints=6, scene=scene, max_joint_vel_rad_s=0.45, control_dt_s=0.04
        )
        if corr_plan["solved"]:
            sim.execute_trajectory(corr_plan["q_trajectory"], dt_s=0.04)

    # 4. Linear Cartesian descent to grasp, close gripper, lift
    q_pre = sim.read_q()
    grasp_pos = np.array([target_xy[0], target_xy[1], z_grasp_m], dtype=np.float64)
    descend_plan = planner.plan_cartesian_stroke(
        q_pre,
        grasp_pos,
        rot_grasp,
        num_waypoints=8,
        scene=scene,
        ignore_obstacles=("table", target_name),
        clearance_tol_m=0.005,
        max_joint_vel_rad_s=0.40,
        control_dt_s=0.04,
    )
    if not descend_plan["solved"]:
        raise RuntimeError(f"Descent plan failed for {target_name}: {descend_plan}")
    sim.execute_trajectory(descend_plan["q_trajectory"], dt_s=0.04)

    sim.step_hold(sim.read_q(), 0.60, gripper_open=False)
    f1_id = mujoco.mj_name2id(sim.model, mujoco.mjtObj.mjOBJ_JOINT, "hand/finger_joint1")
    finger_gap_m = 2.0 * float(sim.data.qpos[sim.model.jnt_qposadr[f1_id]])
    print(f"[{target_name}] grasped at xy=({target_xy[0]:.3f}, {target_xy[1]:.3f}) z={z_grasp_m:.3f}, jaw_gap={finger_gap_m*1000:.1f}mm, lifting...", flush=True)

    q_grasped = sim.read_q()
    lift_pos = np.array([target_xy[0], target_xy[1], 0.24], dtype=np.float64)
    lift_plan = planner.plan_cartesian_stroke(
        q_grasped,
        lift_pos,
        rot_grasp,
        num_waypoints=8,
        scene=scene,
        ignore_obstacles=("table", target_name),
        clearance_tol_m=0.005,
        max_joint_vel_rad_s=0.45,
        control_dt_s=0.04,
    )
    if not lift_plan["solved"]:
        raise RuntimeError(f"Lift plan failed for {target_name}: {lift_plan}")
    sim.execute_trajectory(lift_plan["q_trajectory"], dt_s=0.04)

    # Remove target from static obstacles and attach to planner for transport.
    scene_transit = scene.without(target_name)
    mobj = make_target_mobj(target_name)
    obj_pose6d = [target_xy[0], target_xy[1], z_top_m * 0.5, jaw_yaw, 0.0, 0.0]
    planner.set_gripper_opening(0.75)
    planner.attach_object_at_world_pose(mobj, q_grasped, obj_pose6d)

    # 5. Plan free-space path to pre-place above cardboard box interior.
    # Align jaw closing axis (±Y_ee) along the box's wider X-dimension (20.8 cm) so slim ±X_ee (2.1 cm) faces Y walls.
    q_lifted = sim.read_q()
    pre_place_pos = np.array([drop_xy[0], drop_xy[1], 0.24], dtype=np.float64)
    ik_pre_place, _, rot_place = solve_topdown_ik_symmetric(
        planner, pre_place_pos, -math.pi * 0.5, q_lifted, scene_transit, symmetric_90=False
    )
    if not ik_pre_place["success"]:
        raise RuntimeError(f"Pre-place IK failed for {target_name}: {ik_pre_place}")

    transit_plan = planner.plan_arm(scene_transit, q_lifted, ik_pre_place["q"], max_joint_vel_rad_s=0.85, control_dt_s=0.04)
    if not transit_plan["solved"]:
        raise RuntimeError(f"Transit plan_arm failed for {target_name}: {transit_plan}")
    sim.execute_trajectory(transit_plan["q_trajectory"], dt_s=0.04)

    # 6. Descend into cardboard box interior, release, and retract vertically
    q_above_box = sim.read_q()
    place_pos = np.array([drop_xy[0], drop_xy[1], 0.095], dtype=np.float64)
    place_plan = planner.plan_cartesian_stroke(
        q_above_box,
        place_pos,
        rot_place,
        num_waypoints=8,
        scene=scene_transit,
        clearance_tol_m=0.006,
        max_joint_vel_rad_s=0.40,
        control_dt_s=0.04,
    )
    if not place_plan["solved"]:
        raise RuntimeError(f"Place descent failed for {target_name}: {place_plan}")
    sim.execute_trajectory(place_plan["q_trajectory"], dt_s=0.04)

    sim.step_hold(sim.read_q(), 0.40, gripper_open=True)
    planner.detach_object()
    planner.set_gripper_opening(0.0)

    q_released = sim.read_q()
    retract_pos = np.array([drop_xy[0], drop_xy[1], 0.25], dtype=np.float64)
    retract_plan = planner.plan_cartesian_stroke(
        q_released,
        retract_pos,
        rot_place,
        num_waypoints=8,
        scene=scene_transit,
        clearance_tol_m=0.006,
        max_joint_vel_rad_s=0.50,
        control_dt_s=0.04,
    )
    if not retract_plan["solved"]:
        raise RuntimeError(f"Retract failed for {target_name}: {retract_plan}")
    sim.execute_trajectory(retract_plan["q_trajectory"], dt_s=0.04)
    print(f"[{target_name}] placed inside box at ({drop_xy[0]:.3f}, {drop_xy[1]:.3f}) and retracted.", flush=True)

    return {
        "target": target_name,
        "localized_front_xy": [round(float(det["x_m"]), 4), round(float(det["y_m"]), 4)],
        "ibvs_refined_xy": [round(float(target_xy[0]), 4), round(float(target_xy[1]), 4)],
        "anisotropy": round(float(det["anisotropy"]), 2),
        "jaw_yaw_rad": round(float(jaw_yaw), 3),
        "drop_xy": [round(float(drop_xy[0]), 4), round(float(drop_xy[1]), 4)],
    }


def main() -> None:
    t0 = time.time()
    xml_out = SIM_DIR / "fr3_workbench.xml"
    model, data, xml_path = compile_and_save_xml(xml_out)
    sim = SimHarness(model, data, xml_path, SIM_DIR / "rollout_mosaic.mp4")
    try:
        # Let initial scene settle 0.2 s at home pose.
        sim.step_hold(FR3_HOME_Q, 0.2, gripper_open=True)

        scene = build_collision_scene()
        planner = mp.RobotArmPlanner(mjcf_path=str(xml_path), gripper_cmd=0.0)

        # Render t=0 collision overlay on front_camera + overview_camera.
        q_init = sim.read_q()
        front_t0 = SIM_DIR / "tmp_front_t0.png"
        ov_t0 = SIM_DIR / "tmp_ov_t0.png"
        cv2.imwrite(str(front_t0), cv2.cvtColor(sim.render_rgb("front_camera"), cv2.COLOR_RGB2BGR))
        cv2.imwrite(str(ov_t0), cv2.cvtColor(sim.render_rgb("overview_camera"), cv2.COLOR_RGB2BGR))
        mp.render_scene_overlay(
            str(xml_path),
            q_init,
            {"front_camera": str(front_t0), "overview_camera": str(ov_t0)},
            scene,
            str(SIM_DIR / "overlay_t0.png"),
        )
        front_t0.unlink(missing_ok=True)
        ov_t0.unlink(missing_ok=True)

        # Localize the cardboard box center via front_camera before picking.
        cam_poses = mp.get_camera_poses_opencv(str(xml_path), q_init, image_size=(1280, 720))
        front_rgb = sim.render_rgb("front_camera")
        box_mask = segment_target_mask(front_rgb, "box")
        box_det = rgb_localization.ray_plane_contour_pose(
            box_mask, cam_poses["front_camera"]["K"], cam_poses["front_camera"]["T_world_cam"], z_plane_m=0.04, min_area_px=500.0
        )
        if box_det is not None:
            box_cx, box_cy = float(box_det["x_m"]), float(box_det["y_m"])
        else:
            box_cx, box_cy = DEFAULT_LAYOUT["box_pos"][0], DEFAULT_LAYOUT["box_pos"][1]

        print(f"Localized cardboard box center: ({box_cx:.3f}, {box_cy:.3f})", flush=True)

        records = []
        # Pick 1: red wooden block -> place on left half inside box
        res_block = pick_and_place_target(
            sim,
            planner,
            scene,
            target_name="red_block",
            color_key="red",
            z_top_m=0.050,
            z_grasp_m=0.025,
            drop_xy=(box_cx - 0.038, box_cy),
        )
        records.append(res_block)
        scene = scene.without("red_block")
        scene.add_aligned_box("red_block_placed", center=[box_cx - 0.038, box_cy, 0.031], half_extents=[0.028, 0.028, 0.028], group="placed")

        # Pick 2: yellow chili pepper -> place on right half inside box
        res_chili = pick_and_place_target(
            sim,
            planner,
            scene,
            target_name="yellow_chili",
            color_key="yellow",
            z_top_m=0.028,
            z_grasp_m=0.012,
            drop_xy=(box_cx + 0.038, box_cy),
        )
        records.append(res_chili)

        # Park smoothly back to FR3_HOME_Q and wait 0.6 s for final physical settle.
        park_plan = planner.plan_arm(scene.without("yellow_chili"), sim.read_q(), FR3_HOME_Q, max_joint_vel_rad_s=0.9, control_dt_s=0.04)
        if park_plan["solved"]:
            sim.execute_trajectory(park_plan["q_trajectory"], dt_s=0.04)
        sim.step_hold(FR3_HOME_Q, 0.6, gripper_open=True)

        # Save final camera views
        cv2.imwrite(str(SIM_DIR / "final_overview.png"), cv2.cvtColor(sim.render_rgb("overview_camera"), cv2.COLOR_RGB2BGR))
        cv2.imwrite(str(SIM_DIR / "final_front_camera.png"), cv2.cvtColor(sim.render_rgb("front_camera"), cv2.COLOR_RGB2BGR))
    finally:
        sim.close()

    # Measure settled 3D positions against cardboard box interior bounds.
    bx, by, _ = DEFAULT_LAYOUT["box_pos"]
    bw_x, bw_y, bw_z = DEFAULT_LAYOUT["box_outer"]
    wt = DEFAULT_LAYOUT["box_wall"]
    inner_hx = bw_x * 0.5 - wt
    inner_hy = bw_y * 0.5 - wt

    rb_final = sim.body_pos("red_block")
    yc_final = sim.body_pos("yellow_chili")

    def in_box(p: np.ndarray) -> bool:
        return (
            abs(float(p[0]) - bx) <= inner_hx
            and abs(float(p[1]) - by) <= inner_hy
            and 0.0 <= float(p[2]) <= bw_z
        )

    summary = {
        "elapsed_s": round(time.time() - t0, 2),
        "box_localized_xy": [round(box_cx, 4), round(box_cy, 4)],
        "box_true_xy": [bx, by],
        "tasks": records,
        "measured_final": {
            "red_block_pos": [round(float(x), 4) for x in rb_final],
            "red_block_inside_box": in_box(rb_final),
            "yellow_chili_pos": [round(float(x), 4) for x in yc_final],
            "yellow_chili_inside_box": in_box(yc_final),
        },
        "all_succeeded": bool(in_box(rb_final) and in_box(yc_final)),
    }
    (SIM_DIR / "results.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
