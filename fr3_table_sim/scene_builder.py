"""Build a single-arm Franka FR3 + Franka Hand MuJoCo scene matching the user's workbench.

Scene elements observed from the user's RealSense D435i cameras and description:
- Twin Votion UR5 T-slot aluminum extrusion tables joined side by side (z = 0.0 tabletop).
- Single Franka FR3 7-DOF arm + Franka Hand parallel-jaw gripper mounted at (0, 0, 0).
- Two RealSense D435i cameras: `wrist_camera` (eye-in-hand) and `front_camera` (tripod/table view).
- Targets: red wooden cube (`red_block`), yellow chili pepper (`yellow_chili`), open-top
  cardboard box (`cardboard_box`).
- Tabletop clutter obstacles: laptop, black tool case, small white adapter, side stand.
"""

from __future__ import annotations

import math
from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

MENAGERIE_DIR = Path("/home/young/.cache/mujoco_menagerie")
FR3_XML = MENAGERIE_DIR / "franka_fr3" / "fr3.xml"
HAND_XML = MENAGERIE_DIR / "franka_emika_panda" / "hand.xml"

# Default initial joint pose: raised over the tabletop looking into the workspace.
FR3_HOME_Q = np.array([0.0, -0.45, 0.0, -2.15, 0.0, 1.72, 0.7854], dtype=np.float64)

# Scene layout constants in robot base frame (meters, tabletop z = 0.0).
DEFAULT_LAYOUT = {
    "red_block_pos": (0.44, 0.08, 0.025),
    "yellow_chili_pos": (0.37, -0.14, 0.015),
    "yellow_chili_yaw": 0.35,
    "box_pos": (0.44, -0.36, 0.0),
    "box_outer": (0.22, 0.16, 0.085),
    "box_wall": 0.006,
}


def _quat_from_lookat(cam_pos: np.ndarray, target: np.ndarray, up: np.ndarray = np.array([0.0, 0.0, 1.0])) -> tuple[float, float, float, float]:
    """Return MuJoCo camera wxyz quaternion (-Z forward, +Y up in camera frame)."""
    forward = target - cam_pos
    forward = forward / np.linalg.norm(forward)
    right = np.cross(forward, up)
    if np.linalg.norm(right) < 1e-6:
        right = np.cross(forward, np.array([1.0, 0.0, 0.0]))
    right = right / np.linalg.norm(right)
    cam_up = np.cross(right, forward)
    # MuJoCo camera frame: +X right, +Y up, -Z forward
    rot = np.column_stack([right, cam_up, -forward])
    quat = np.zeros(4, dtype=np.float64)
    mujoco.mju_mat2Quat(quat, rot.flatten())
    return tuple(float(x) for x in quat)


def build_fr3_workbench_spec(
    *,
    red_block_pos: tuple[float, float, float] = DEFAULT_LAYOUT["red_block_pos"],
    yellow_chili_pos: tuple[float, float, float] = DEFAULT_LAYOUT["yellow_chili_pos"],
    yellow_chili_yaw: float = DEFAULT_LAYOUT["yellow_chili_yaw"],
    box_pos: tuple[float, float, float] = DEFAULT_LAYOUT["box_pos"],
) -> mujoco.MjSpec:
    """Construct the MjSpec for the single-arm FR3 + twin Votion workbench scene."""
    if not FR3_XML.exists() or not HAND_XML.exists():
        raise FileNotFoundError(
            f"Missing Menagerie assets under {MENAGERIE_DIR}. Expected {FR3_XML} and {HAND_XML}."
        )

    spec = mujoco.MjSpec.from_file(str(FR3_XML))
    hand_spec = mujoco.MjSpec.from_file(str(HAND_XML))

    # Give the hand a pinch_site at the center between fingertip pads.
    hand_body = hand_spec.body("hand")
    pinch = hand_body.add_site()
    pinch.name = "pinch_site"
    pinch.pos = [0.0, 0.0, 0.1034]
    pinch.size = [0.004, 0.004, 0.004]
    pinch.rgba = [0.1, 0.9, 0.2, 0.7]
    pinch.group = 4

    # Mount wrist D435i camera housing and optical camera on hand.
    # Looking mostly along +Z (toward fingertips) with slight downward pitch to center grasp target.
    cam_mount = hand_body.add_body()
    cam_mount.name = "wrist_d435i"
    cam_mount.pos = [0.055, 0.0, 0.025]
    # Rotate so camera -Z points roughly along hand +Z tilted slightly inward (-X).
    # In hand frame: hand +Z is approach, hand +Y is finger closing axis.
    # Camera frame: +X right, +Y up, -Z forward.
    # Point -Z toward (-0.18, 0, 0.98) (forward along grasp + slightly toward jaw axis) and +Y along -X.
    cam_rot = np.array([
        [0.0, -1.0, 0.18],
        [1.0, 0.0, 0.0],
        [0.0, 0.18, -0.98],
    ], dtype=np.float64)
    u, _, vt = np.linalg.svd(cam_rot)
    cam_rot = u @ vt
    if np.linalg.det(cam_rot) < 0:
        cam_rot[:, -1] *= -1
    cam_quat = np.zeros(4, dtype=np.float64)
    mujoco.mju_mat2Quat(cam_quat, cam_rot.flatten())

    d435_box = cam_mount.add_geom()
    d435_box.name = "wrist_d435i_housing"
    d435_box.type = mujoco.mjtGeom.mjGEOM_BOX
    d435_box.size = [0.012, 0.045, 0.012]
    d435_box.rgba = [0.75, 0.77, 0.80, 1.0]
    d435_box.contype = 0
    d435_box.conaffinity = 0
    d435_box.group = 2

    wrist_cam = cam_mount.add_camera()
    wrist_cam.name = "wrist_camera"
    wrist_cam.pos = [0.0, 0.0, 0.014]
    wrist_cam.quat = cam_quat.tolist()
    wrist_cam.fovy = 42.5  # D435i vertical FOV (~42.5 deg at 1280x720)

    attach_site = spec.site("attachment_site")
    frame = attach_site.attach_body(hand_body, "", "")
    # Align Franka Hand 45 deg offset to match real FR3 flange mounting.
    frame.quat = [0.9238795, 0.0, 0.0, -0.3826834]

    # Copy hand assets, contacts, tendons, equalities, actuators via compiled XML merge?
    # MjSpec.attach_body attaches the body subtree; attach_spec? Actually spec.attach handles everything!
    # Wait: let's check if attach_body carried hand's tendons/actuators. No, spec.attach() carries them!
    # Let's rebuild using attach_site + hand_spec cleanly if attach() is available.
    spec2 = mujoco.MjSpec.from_file(str(FR3_XML))
    hand_spec2 = mujoco.MjSpec.from_file(str(HAND_XML))
    hb2 = hand_spec2.body("hand")
    p2 = hb2.add_site()
    p2.name = "pinch_site"
    p2.pos = [0.0, 0.0, 0.1034]
    p2.size = [0.004, 0.004, 0.004]
    p2.rgba = [0.1, 0.9, 0.2, 0.7]
    p2.group = 4

    cm2 = hb2.add_body()
    cm2.name = "wrist_d435i"
    cm2.pos = [0.055, 0.0, 0.025]
    db2 = cm2.add_geom()
    db2.name = "wrist_d435i_housing"
    db2.type = mujoco.mjtGeom.mjGEOM_BOX
    db2.size = [0.012, 0.045, 0.012]
    db2.rgba = [0.75, 0.77, 0.80, 1.0]
    db2.contype = 0
    db2.conaffinity = 0
    db2.group = 2
    wc2 = cm2.add_camera()
    wc2.name = "wrist_camera"
    wc2.pos = [0.0, 0.0, 0.014]
    wc2.quat = cam_quat.tolist()
    wc2.fovy = 42.5

    as2 = spec2.site("attachment_site")
    as2.quat = [0.9238795, 0.0, 0.0, -0.3826834]
    spec2.attach(hand_spec2, prefix="hand/", suffix="", site=as2)

    # Visual & lighting setup.
    spec2.visual.global_.offwidth = 1280
    spec2.visual.global_.offheight = 720

    wb = spec2.worldbody

    # Overhead studio lighting + floor.
    key_light = wb.add_light()
    key_light.pos = [0.4, 0.2, 1.8]
    key_light.dir = [0.0, -0.1, -1.0]
    key_light.diffuse = [0.8, 0.8, 0.8]
    key_light.specular = [0.25, 0.25, 0.25]

    fill_light = wb.add_light()
    fill_light.pos = [-0.4, -0.6, 1.5]
    fill_light.dir = [0.3, 0.3, -1.0]
    fill_light.diffuse = [0.45, 0.45, 0.45]

    floor = wb.add_geom()
    floor.name = "room_floor"
    floor.type = mujoco.mjtGeom.mjGEOM_PLANE
    floor.pos = [0.0, 0.0, -0.78]
    floor.size = [4.0, 4.0, 0.1]
    floor.rgba = [0.85, 0.83, 0.78, 1.0]

    # Twin Votion UR5 tables joined side by side: tabletop top surface at z = 0.0.
    # Total span: X in [-0.25, +0.95] (1.20 m deep), Y in [-0.75, +0.75] (1.50 m wide, two 0.75m tables).
    table_body = wb.add_body()
    table_body.name = "votion_twin_table"
    table_body.pos = [0.35, 0.0, 0.0]

    table_top = table_body.add_geom()
    table_top.name = "tabletop_collision"
    table_top.type = mujoco.mjtGeom.mjGEOM_BOX
    table_top.pos = [0.0, 0.0, -0.02]
    table_top.size = [0.60, 0.75, 0.02]
    table_top.rgba = [0.76, 0.78, 0.80, 1.0]
    table_top.friction = [0.8, 0.01, 0.001]

    # Visual T-slot aluminum extrusion grooves along X (matching Votion UR5 table).
    for i, y_slot in enumerate(np.linspace(-0.72, 0.72, 25)):
        slot = table_body.add_geom()
        slot.name = f"tslot_groove_{i}"
        slot.type = mujoco.mjtGeom.mjGEOM_BOX
        slot.pos = [0.0, float(y_slot), 0.0002]
        slot.size = [0.598, 0.004, 0.0002]
        slot.rgba = [0.22, 0.24, 0.26, 1.0]
        slot.contype = 0
        slot.conaffinity = 0
        slot.group = 2

    # Seam between the two joined Votion tables near y = 0.12 (visually offset).
    seam = table_body.add_geom()
    seam.name = "table_join_seam"
    seam.type = mujoco.mjtGeom.mjGEOM_BOX
    seam.pos = [0.0, 0.12, 0.0003]
    seam.size = [0.60, 0.003, 0.0003]
    seam.rgba = [0.10, 0.10, 0.12, 1.0]
    seam.contype = 0
    seam.conaffinity = 0
    seam.group = 2

    # --- Open-top cardboard box (hollow 4 walls + floor) ---
    bx, by, bz = box_pos
    bw_x, bw_y, bw_z = DEFAULT_LAYOUT["box_outer"]
    wt = DEFAULT_LAYOUT["box_wall"]
    box_body = wb.add_body()
    box_body.name = "cardboard_box"
    box_body.pos = [bx, by, bz]

    # Floor
    bf = box_body.add_geom()
    bf.name = "box_floor"
    bf.type = mujoco.mjtGeom.mjGEOM_BOX
    bf.pos = [0.0, 0.0, wt * 0.5]
    bf.size = [bw_x * 0.5, bw_y * 0.5, wt * 0.5]
    bf.rgba = [0.65, 0.50, 0.34, 1.0]

    walls = [
        ("box_wall_px", [bw_x * 0.5 - wt * 0.5, 0.0, bw_z * 0.5], [wt * 0.5, bw_y * 0.5, bw_z * 0.5]),
        ("box_wall_nx", [-bw_x * 0.5 + wt * 0.5, 0.0, bw_z * 0.5], [wt * 0.5, bw_y * 0.5, bw_z * 0.5]),
        ("box_wall_py", [0.0, bw_y * 0.5 - wt * 0.5, bw_z * 0.5], [bw_x * 0.5 - wt, wt * 0.5, bw_z * 0.5]),
        ("box_wall_ny", [0.0, -bw_y * 0.5 + wt * 0.5, bw_z * 0.5], [bw_x * 0.5 - wt, wt * 0.5, bw_z * 0.5]),
    ]
    for wname, wpos, wsize in walls:
        wg = box_body.add_geom()
        wg.name = wname
        wg.type = mujoco.mjtGeom.mjGEOM_BOX
        wg.pos = wpos
        wg.size = wsize
        wg.rgba = [0.68, 0.53, 0.36, 1.0]

    # --- Tabletop clutter obstacles (matching cam_0) ---
    # 1. Laptop + felt mat on front-left side
    laptop = wb.add_body()
    laptop.name = "clutter_laptop"
    laptop.pos = [0.76, 0.25, 0.0]
    lg = laptop.add_geom()
    lg.name = "laptop_base"
    lg.type = mujoco.mjtGeom.mjGEOM_BOX
    lg.pos = [0.0, 0.0, 0.012]
    lg.size = [0.14, 0.19, 0.012]
    lg.rgba = [0.18, 0.20, 0.23, 1.0]
    ls = laptop.add_geom()
    ls.name = "laptop_screen"
    ls.type = mujoco.mjtGeom.mjGEOM_BOX
    ls.pos = [-0.11, 0.0, 0.11]
    ls.size = [0.006, 0.185, 0.11]
    ls.rgba = [0.12, 0.13, 0.16, 1.0]

    # 2. Small black tool/bit case
    tool_case = wb.add_body()
    tool_case.name = "clutter_tool_case"
    tool_case.pos = [0.58, 0.30, 0.0]
    tcg = tool_case.add_geom()
    tcg.name = "tool_case_geom"
    tcg.type = mujoco.mjtGeom.mjGEOM_BOX
    tcg.pos = [0.0, 0.0, 0.015]
    tcg.size = [0.06, 0.04, 0.015]
    tcg.rgba = [0.14, 0.14, 0.16, 1.0]

    # 3. Dark vertical teleop stand (uarm) on the right/back side
    uarm_stand = wb.add_body()
    uarm_stand.name = "clutter_uarm_stand"
    uarm_stand.pos = [0.18, 0.46, 0.0]
    ug1 = uarm_stand.add_geom()
    ug1.name = "uarm_base"
    ug1.type = mujoco.mjtGeom.mjGEOM_BOX
    ug1.pos = [0.0, 0.0, 0.02]
    ug1.size = [0.07, 0.07, 0.02]
    ug1.rgba = [0.15, 0.15, 0.17, 1.0]
    ug2 = uarm_stand.add_geom()
    ug2.name = "uarm_pillar"
    ug2.type = mujoco.mjtGeom.mjGEOM_CYLINDER
    ug2.pos = [0.0, 0.0, 0.14]
    ug2.size = [0.032, 0.12, 0.0]
    ug2.rgba = [0.12, 0.12, 0.14, 1.0]

    # 4. Small white cube/adapter obstacle
    white_adapter = wb.add_body()
    white_adapter.name = "clutter_adapter"
    white_adapter.pos = [0.22, 0.28, 0.0]
    wag = white_adapter.add_geom()
    wag.name = "adapter_geom"
    wag.type = mujoco.mjtGeom.mjGEOM_BOX
    wag.pos = [0.0, 0.0, 0.016]
    wag.size = [0.025, 0.025, 0.016]
    wag.rgba = [0.92, 0.92, 0.93, 1.0]

    # --- Grasp Target 1: Red wooden block (5 cm cube) ---
    rb_body = wb.add_body()
    rb_body.name = "red_block"
    rb_body.pos = list(red_block_pos)
    rb_joint = rb_body.add_freejoint()
    rb_joint.name = "red_block_free"
    rb_geom = rb_body.add_geom()
    rb_geom.name = "red_block_geom"
    rb_geom.type = mujoco.mjtGeom.mjGEOM_BOX
    rb_geom.size = [0.025, 0.025, 0.025]
    rb_geom.mass = 0.08
    rb_geom.rgba = [0.85, 0.12, 0.10, 1.0]
    rb_geom.friction = [1.2, 0.02, 0.002]
    rb_geom.solref = [0.004, 1.0]

    # --- Grasp Target 2: Yellow chili pepper (~11 cm long, tapered capsule chain + green stem) ---
    yc_body = wb.add_body()
    yc_body.name = "yellow_chili"
    yc_body.pos = list(yellow_chili_pos)
    yc_body.quat = [math.cos(yellow_chili_yaw * 0.5), 0.0, 0.0, math.sin(yellow_chili_yaw * 0.5)]
    yc_joint = yc_body.add_freejoint()
    yc_joint.name = "yellow_chili_free"

    # Slightly curved tapered yellow pepper body along local X axis.
    pepper_segments = [
        ("chili_seg0", [-0.032, 0.003, 0.0], [-0.005, 0.000, 0.0], 0.015),
        ("chili_seg1", [-0.005, 0.000, 0.0], [0.024, 0.002, -0.001], 0.013),
        ("chili_seg2", [0.024, 0.002, -0.001], [0.048, 0.007, -0.003], 0.0085),
    ]
    for sname, p0, p1, rad in pepper_segments:
        sg = yc_body.add_geom()
        sg.name = sname
        sg.type = mujoco.mjtGeom.mjGEOM_CAPSULE
        sg.fromto = p0 + p1
        sg.size = [rad, 0.0, 0.0]
        sg.mass = 0.025
        sg.rgba = [0.95, 0.78, 0.08, 1.0]
        sg.friction = [1.2, 0.02, 0.002]

    stem = yc_body.add_geom()
    stem.name = "chili_stem"
    stem.type = mujoco.mjtGeom.mjGEOM_CAPSULE
    stem.fromto = [-0.044, 0.005, 0.002, -0.056, 0.007, 0.006]
    stem.size = [0.004, 0.0, 0.0]
    stem.mass = 0.005
    stem.rgba = [0.18, 0.55, 0.16, 1.0]

    # --- Fixed Camera 1: Front/Side D435i overlooking tabletop (matching cam_0) ---
    front_cam_pos = np.array([0.85, 0.36, 0.52], dtype=np.float64)
    front_cam_target = np.array([0.32, -0.10, 0.06], dtype=np.float64)
    front_cam = wb.add_camera()
    front_cam.name = "front_camera"
    front_cam.pos = front_cam_pos.tolist()
    front_cam.quat = list(_quat_from_lookat(front_cam_pos, front_cam_target))
    front_cam.fovy = 42.5

    # --- Fixed Camera 2: High overhead/3-quarter view for clean rollout recording ---
    ov_pos = np.array([0.92, -0.58, 0.72], dtype=np.float64)
    ov_target = np.array([0.34, -0.08, 0.10], dtype=np.float64)
    ov_cam = wb.add_camera()
    ov_cam.name = "overview_camera"
    ov_cam.pos = ov_pos.tolist()
    ov_cam.quat = list(_quat_from_lookat(ov_pos, ov_target))
    ov_cam.fovy = 45.0

    # Set a home keyframe matching FR3_HOME_Q + open fingers (0.04m / ctrl 255).
    for k in list(spec2.keys):
        spec2.delete(k)
    home_key = spec2.add_key()
    home_key.name = "home"
    # qpos: 7 arm + 2 fingers + 7 red_block + 7 yellow_chili = 23
    home_key.qpos = (
        list(FR3_HOME_Q)
        + [0.04, 0.04]
        + list(red_block_pos) + [1.0, 0.0, 0.0, 0.0]
        + list(yellow_chili_pos) + [math.cos(yellow_chili_yaw * 0.5), 0.0, 0.0, math.sin(yellow_chili_yaw * 0.5)]
    )
    home_key.ctrl = list(FR3_HOME_Q) + [255.0]

    return spec2


def compile_and_save_xml(out_xml_path: str | Path) -> tuple[mujoco.MjModel, mujoco.MjData, Path]:
    """Build, compile, and write a self-contained MJCF XML (referencing absolute mesh paths) for planners."""
    spec = build_fr3_workbench_spec()
    model = spec.compile()
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, 0)
    mujoco.mj_forward(model, data)

    xml_str = spec.to_xml()
    # Ensure asset mesh paths resolve cleanly when loaded by motion_planner from another directory.
    out_path = Path(out_xml_path)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    root = ET.fromstring(xml_str)
    for mesh_el in root.findall("./asset/mesh"):
        f = mesh_el.get("file")
        if not f or Path(f).is_absolute():
            continue
        fr3_cand = MENAGERIE_DIR / "franka_fr3" / "assets" / f
        hand_cand = MENAGERIE_DIR / "franka_emika_panda" / "assets" / f
        if fr3_cand.exists():
            mesh_el.set("file", str(fr3_cand))
        elif hand_cand.exists():
            mesh_el.set("file", str(hand_cand))
    out_path.write_text(ET.tostring(root, encoding="unicode"), encoding="utf-8")
    return model, data, out_path


if __name__ == "__main__":
    import cv2

    sim_dir = Path(__file__).resolve().parent
    xml_out = sim_dir / "fr3_workbench.xml"
    model, data, xml_path = compile_and_save_xml(xml_out)
    print(f"Compiled OK: nq={model.nq}, nu={model.nu}, ncam={model.ncam}, xml={xml_path}")

    renderer = mujoco.Renderer(model, height=720, width=1280)
    for cam_name in ("front_camera", "wrist_camera", "overview_camera"):
        renderer.update_scene(data, camera=cam_name)
        rgb = renderer.render()
        out_png = sim_dir / f"preview_{cam_name}.png"
        cv2.imwrite(str(out_png), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
        print(f"Rendered {out_png}")
    renderer.close()
