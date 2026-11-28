---
name: handeye-calibration
description: >-
  Pure-Python camera intrinsic and hand-eye extrinsic calibration algorithm pipeline
  ported from `/home/young/ros2_ws/src/handeye_calibration` (no ROS 2 or robot control
  dependencies). Covers the full calibration algorithm (intrinsic outlier rejection,
  PnP-RANSAC, `eye_in_hand`/`eye_to_hand` solvers, target-consistency RANSAC), sample
  count & 6-DoF pose diversity guidelines, FOV-preserving dome viewpoint generation
  (`generate_eye_in_hand_dome_poses`, `check_board_in_fov`, `detect_board_with_margin`),
  CSV output, and `.robot_calibration.json` export.
---

# Hand-Eye & Camera Calibration Pipeline

Standalone algorithm library and CLI ([handeye_pipeline.py](./scripts/handeye_pipeline.py)) ported from `/home/young/ros2_ws/src/handeye_calibration`, complementing [`workspace-calibration`](../workspace-calibration/SKILL.md) with full target-based camera intrinsic and `eye_in_hand` / `eye_to_hand` hand-eye calibration (`T_ee_cam`, `T_base_cam`). Contains **only** the calibration math, FOV geometry, and vision pipeline—no ROS 2 nodes, `franka_bringup`, or robot controllers—so any robotics agent or Python script in Conda `lerobot` (`/home/young/miniconda3/envs/lerobot/bin/python`, OpenCV 4.14+) can run it directly on captured `(image, T_base_ee)` pairs.

---

## 1. Complete Algorithm Pipeline

1. **Camera Intrinsic Calibration (Optional / Recommended)**:
   - Detect target corners with `cornerSubPix` -> `cv2.calibrateCamera` -> compute per-image mean/max reprojection errors (`px`).
   - Iteratively reject the worst frame above `outlier_threshold_px` (down to `min_frames`), then export `camera_intrinsics_calibrated.txt` and `camera_intrinsics_comparison.txt`.
2. **Per-Frame 2D-3D Target Pose (`estimate_board_pose`)**:
   - Extract board corners (`detect_calibration_points` / `detect_board_with_margin`) -> solve `T_cam_target` via `cv2.solvePnPRansac` (`reproj_err=3.0 px`).
3. **Multi-View Hand-Eye Solver (`solve_handeye_calibration`)**:
   - **`eye_in_hand`** (camera on EE, board stationary on table): solves `AX = XB` with `PARK`, `DANIILIDIS`, `HORAUD`, `TSAI`, and `ANDREFF`, returning `T_ee_cam` (`optical -> EE`).
   - **`eye_to_hand`** (camera stationary in workspace, board rigidly attached to EE): solves `AX = ZB` with `ROBOT_WORLD_HAND_EYE_SHAH` and `ROBOT_WORLD_HAND_EYE_LI`, inverting to return `T_base_cam` (`optical -> base`).
4. **Target-Translation-Consistency RANSAC (`ransac_handeye_indices`)**:
   - Projects each sample into its invariant frame:
     - `eye_in_hand`: `p_target_base = (T_base_ee @ T_ee_cam @ T_cam_target)[:3, 3]` (stationary board in base frame)
     - `eye_to_hand`: `p_target_ee = (inv(T_base_ee) @ T_base_cam @ T_cam_target)[:3, 3]` (board mounted on EE)
   - Samples `sample_size=3` hypotheses, keeps the largest consensus set within `handeye_threshold` (default `0.005 m`) of the median translation (`>= min_inliers`), refits all solvers on inliers, and saves both `handeye_results.csv` (RANSAC) and `handeye_results_no_ransac.csv` (all frames).

---

## 2. Sample Count Guidelines

| Calibration Goal | Minimum (Math / RANSAC) | Recommended Captured Views | Candidate Poses to Plan |
|---|---|---|---|
| **Hand-Eye Only** (`K` known) | `3` (OpenCV hard min) / `6` (RANSAC min) | **`12 ~ 18`** valid detections | `15 ~ 20` (buffers border/glare drops) |
| **Joint Intrinsics + Hand-Eye** | `5` frames | **`15 ~ 25`** valid detections | `20 ~ 28` (cover center + all 4 corners) |

---

## 3. Pose Diversity & Conditioning Rules (Avoid Degeneracy)

`AX = XB` becomes ill-conditioned or fails (`Not enough informative motions--include larger rotations`) if camera motions are pure translations or share parallel rotation axes. Follow **3D Dome Sampling**:

1. **Multi-Height Layering (`Z`)**: Span at least `2 ~ 3` distances from the board (e.g. `0.32 m`, `0.38 m`, `0.44 m` above board) to decouple depth/scale from focal length.
2. **Multi-Azimuth Pitch/Roll Tilt (`15° ~ 30°`)**: Place viewpoints around `6 ~ 8` azimuths (`0° ~ 360°`) on rings of radius `0.08 ~ 0.14 m` around the board center so the optical axis tilts inward from front/back/left/right/diagonals.
3. **Optical-Axis Spin (`Yaw` / Roll `±30° ~ ±60°`)**: Vary rotation around the camera optical axis across viewpoints (within joint limits and cable slack) to excite all 3 rotational DOFs.
4. **Workspace Placement & Reachability**:
   - Place the stationary board in the open mid-table zone (for FR3: `x ∈ [0.35, 0.52] m`, `y ∈ [-0.20, +0.20] m`), away from table corners so all azimuths remain IK-reachable.
   - Keep candidate EE positions within `0.25 m <= hypot(x, y) <= 0.68 m` (avoids pedestal self-collision `< 0.23 m` and boundary stretch `> 0.72 m`) and `z >= 0.25 m`.

---

## 4. Keeping the Calibration Board in Camera FOV

Use the built-in geometry helpers in [handeye_pipeline.py](./scripts/handeye_pipeline.py) so every planned pose keeps the full board cleanly inside the image:

1. **Look-At Orientation**: Point camera `+Z_cam` strictly from `cam_pos` toward `board_center`.
2. **Mounting-Offset Compensation (`T_ee_cam_approx`)**: On wrist cameras (e.g., D435i offset `~[+0.046, -0.031, -0.045] m` with `90°` Z rotation relative to `EE`), tilting `25°` shifts the camera sideways. Always plan desired `T_base_cam` first and convert via `T_base_ee = T_base_cam @ inv(T_ee_cam_approx)` using `generate_eye_in_hand_dome_poses(...)`.
3. **Eye-to-Hand Board-on-EE Viewpoint Generation (`generate_eye_to_hand_dome_poses`)**: For fixed workspace cameras (`t_base_cam_approx`), place the board on the EE (`t_ee_board_approx`) and generate 6-DoF tilted + spun viewpoints inside the camera's view frustum (`workspace_center` or `distances`), verified against `K`, `img_size`, and reachability bounds.
4. **4-Corner FOV Projection Gate (`check_board_in_fov`)**: Before executing any candidate pose, project all 4 board corners into the candidate camera frame and require `min_margin_px >= 10%` of image size and incidence angle `<= 55°`.
5. **High-Altitude Coarse Centering & Border Gate (`detect_board_with_margin`)**:
   - First locate the board dynamically (via calibrated overview camera or a high top-down view `z ~ 0.44 m` where FOV is widest) rather than hardcoding board coordinates.
   - During capture, reject frames with `detect_board_with_margin(..., margin_px=20)` if any corner touches the image border.

---

## 5. Supported Modes, Target Presets & CLI

| Setup (`--setup`) | Camera Placement | Solved Transform (`matrix_4x4`) | OpenCV Solvers Ranked by RMSE |
|---|---|---|---|
| `eye_in_hand` | Mounted on robot end-effector | `T_ee_cam` (`optical -> EE`) | `TSAI`, `PARK`, `HORAUD`, `ANDREFF`, `DANIILIDIS` |
| `eye_to_hand` | Stationary in workspace | `T_base_cam` (`optical -> base`) | `ROBOT_WORLD_HAND_EYE_SHAH`, `ROBOT_WORLD_HAND_EYE_LI` |

Default board presets (`BoardConfig.from_values`, all float dimensions accepted cleanly):
- `chessboard`: `11x8` inner corners (`squares_x=11`, `squares_y=8`), `square_size=0.015` m
- `charuco`: `5x7` squares, `square_size=0.04` m, `marker_size=0.02` m, `DICT_ARUCO_ORIGINAL`
- `aruco_grid`: `5x7` grid, `square_size=0.04` m, `marker_size=0.03` m, `DICT_ARUCO_ORIGINAL`
- `single_aruco`: `marker_id=582`, `marker_size=0.10` m, `DICT_ARUCO_ORIGINAL`

Input pose file convention (`poses.csv`): rows of `tx,ty,tz,rx,ry,rz` (`T_base_ee` translation in meters and extrinsic `xyz` Euler angles in degrees, `Rz @ Ry @ Rx`), sorted 1-to-1 with images in `img/`.

### CLI: Intrinsic Calibration

```bash
/home/young/miniconda3/envs/lerobot/bin/python \
  /home/young/.gemini/config/plugins/robotics/skills/handeye-calibration/scripts/handeye_pipeline.py intrinsics \
  --image-dir /path/to/samples/img \
  --board-type chessboard \
  --squares-x 11 --squares-y 8 --square-size 0.015 \
  --outlier-threshold-px 1.0 --outlier-iterations 5
```

### CLI: Hand-Eye Calibration

```bash
/home/young/miniconda3/envs/lerobot/bin/python \
  /home/young/.gemini/config/plugins/robotics/skills/handeye-calibration/scripts/handeye_pipeline.py handeye \
  --setup eye_in_hand \
  --sample-dir /path/to/samples \
  --board-type chessboard \
  --intrinsics-source auto \
  --handeye-threshold 0.005 \
  --export-cal /home/young/VLA/fr3_table_sim/.robot_calibration.json
```

### Python API (Pose Generation + In-Memory Solve)

```python
import sys
import numpy as np
sys.path.insert(0, "/home/young/.gemini/config/plugins/robotics/skills/handeye-calibration/scripts")
import handeye_pipeline as hp

# 1. Plan FOV-verified 6-DoF dome poses around detected board center
dome = hp.generate_eye_in_hand_dome_poses(
    board_center=(0.43, 0.02, 0.003),
    K=K_3x3,
    img_size=(1280, 720),
    board_size_xy=(0.18, 0.13),
    t_ee_cam_approx=T_ee_cam_prior,  # optional prior mounting transform
)
# Send robot to [p["T_base_ee"] for p in dome], capture (bgr, T_base_ee_actual)
# using hp.detect_board_with_margin(bgr, board, margin_px=20) to filter borders

# 2. Solve hand-eye calibration in memory
board = hp.BoardConfig.from_values("chessboard", squares_x=11, squares_y=8, square_size=0.015)
res = hp.calibrate_handeye(
    setup="eye_in_hand",
    images=bgr_frames,
    T_base_ee_list=ee_poses_4x4,
    board_config=board,
    K=K_3x3,
    handeye_threshold=0.005,
)
best = res["ransac_results"][0]
```

## 6. Verification Thresholds

- **Sample diversity**: `>= 12` valid detections across `>= 2` heights and `>= 6` tilted azimuths (`>= 6` RANSAC inliers).
- **Intrinsics**: `rms_px <= 0.5` px for clean D435i calibration.
- **Hand-eye extrinsics**: `rmse_m <= 0.005` m (`<= 5 mm`) and `max_dev_m <= 0.010` m (`<= 10 mm`) across inliers; inspect `ransac_vs_raw_diff` to confirm outlier rejection behaved sensibly.
