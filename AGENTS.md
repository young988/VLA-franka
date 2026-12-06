# VLA Workspace Guidelines

Single-arm **Franka Research 3 (FR3)** manipulation workspace built on **LeRobot 0.7.1**, custom hardware plugins, MuJoCo workbench simulation, remote π0/π0.5 inference (Zenoh + RTC), RLinf RECAP, and 3-DoF HIL-SERL.

## Directory Map

- `lerobot/`: Patched LeRobot 0.7.1 core (`gym_manipulator.py`, `actor.py`, `learner.py`, `teleop_keyboard.py`, `modeling_classifier.py`, `remote_inference`).
- `lerobot_robot_franka/`: Editable FR3 hardware & kinematics plugin (`FrankaRobot`, `FrankaKinematics`).
- `lerobot_teleoperator_uarm/`: Editable U-Arm leader plugin (`uarm` joint teleop and `uarm_ee` EE-delta teleop).
- `configs/`: Task configs (`teleop/`, `hilserl/`, `remote_inference/pi05_fr3_server.yaml`).
- `fr3_table_sim/`: MuJoCo workbench (`scene_builder.py`, `run_sim_pick_and_place.py`), calibration (`calibrate_all_cameras.py`), and HIL-SERL helpers (`train_franka_reward_classifier.py`).
- `scripts/`: RECAP dataset segmentation/cleaning (`prepare_recap.py`) and training launchers.
- `patches/`: Upstream diffs (`lerobot-0.7.1-franka-teleop.patch`, `rlinf-fr3-recap.patch`).
- `docs/`: Detailed operations ([`RUNBOOK.md`](docs/RUNBOOK.md)), rollout reports (`rollout_results/`), and media (`media/rollouts/`).

## Hardware & Safety

- **Hardware setup**: Single-arm **Franka Research 3 (FR3)** (`172.16.0.2`) + **Franka Hand** + dual **Intel RealSense D435i** (`front`: `420122071571`, `wrist`: `044322073013`) + optional **U-Arm** leader (`/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0`).
- **Control plugin**: This is **NOT** `fr3_duo`. Always control the robot through `lerobot_robot_franka` (`FrankaRobot` / `FrankaRobotConfig`, `control_mode="realtime"`, `connection_timeout >= 15.0`) and use the `fr3-single-control` workspace skill (`.agents/skills/fr3-single-control/SKILL.md`), rather than `fr3-duo-control` or raw `pylibfranka`. Guard scripts using `FrankaRobot` with `if __name__ == "__main__":`.
- **Teleop safety**: Before running `lerobot-teleoperate` or `lerobot-record` with U-Arm (joint-mapped mode), always align FR3 slowly to the calibrated stationary U-Arm pose via `lerobot-uarm-init`.
- **Camera & hand-eye calibration**: Use the `handeye-calibration` workspace skill (`.agents/skills/handeye-calibration/SKILL.md`) and `fr3_table_sim/calibrate_all_cameras.py` for target-based intrinsic and `eye_in_hand` / `eye_to_hand` calibration (`fr3_table_sim/.robot_calibration.json`). Never share `.robot_calibration.json` between MuJoCo simulation and the physical workbench.

## Environment & Testing

- **Python environment**: Run scripts and tests in conda env `lerobot` (`/home/young/miniconda3/envs/lerobot/bin/python`). Prefix `HF_HUB_OFFLINE=1` when using locally cached HuggingFace/ResNet weights.
- **Pytest**: Set `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1` and pass `-P`.
- **Draccus / Plugin discovery**: Standalone Python scripts parsing `RobotConfig` / `TeleoperatorConfig` via `draccus` must call `lerobot.utils.import_utils.register_third_party_plugins()` first.
- **Video encoding**: Conda's `ffmpeg` lacks `libx264` (`libopenh264` only); use `/usr/bin/ffmpeg` when generating H.264 MP4s or palette-based preview GIFs.
- **MuJoCo simulation**: Use `fr3_table_sim/scene_builder.py` (and `fr3_table_sim/run_sim_pick_and_place.py`) for single-arm workbench simulation before real-robot deployment (`fr3_table_sim/real_pick_and_place.py`, `fr3_table_sim/eval_20_trials.py`).

## Conventions & Known Gotchas

- **HIL-SERL (vanilla 3-DoF + `keyboard_ee`)**:
  - `GaussianActorPolicy` with `num_discrete_actions: 3` requires `output_features.action.shape: [3]` and 3D `dataset_stats.action` (outputs 4D `[dx, dy, dz, discrete_gripper]`).
  - Keep `FrankaKinematics(..., natural_tabletop_posture=False)` in 3-DoF mode so the wrist stays vertical-down instead of interpolating tilt by height; do not add artificial `joint_lower_limits` / `joint_upper_limits`.
  - Pass a separate `--output_dir` to `lerobot.rl.actor` so `cfg.validate()` does not collide with `lerobot.rl.learner`.
  - `lerobot.rl.gym_manipulator` (`mode: "record"`) must finalize the dataset in `finally:` (`dataset.finalize()`), otherwise Parquet footers are missing.
- **Remote π0 / π0.5 & RLinf RECAP**:
  - Remote `lerobot-policy-server` listens on `127.0.0.1:7447` (`rtc_guided`); forward port `7447` over SSH (`-L 127.0.0.1:7447:127.0.0.1:7447`).
  - `lerobot-replay` on joint trajectories should pass `--robot.cameras='{}'` to avoid claiming RealSense streams unnecessarily.
- **Docs hygiene**: Keep `README.md` concise (summary tables, `640×240` 2-episode preview GIFs, and copy-pasteable quick commands); put full deployment details, troubleshooting, and implementation notes in `docs/RUNBOOK.md`.
