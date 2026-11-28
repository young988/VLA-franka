# VLA Workspace Guidelines

- **Hardware setup**: Single-arm **Franka Research 3 (FR3)** (`172.16.0.2`) + **Franka Hand** + dual **Intel RealSense D435i** (`front`: `420122071571`, `wrist`: `044322073013`) + optional **U-Arm** leader (`/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0`).
- **Control plugin**: This is **NOT** `fr3_duo`. Always control the robot through `lerobot_robot_franka` (`FrankaRobot` / `FrankaRobotConfig`, `control_mode="realtime"`, `connection_timeout >= 15.0`) and use the `fr3-single-control` workspace skill (`.agents/skills/fr3-single-control/SKILL.md`), rather than `fr3-duo-control` or raw `pylibfranka`.
- **MuJoCo simulation**: Use `fr3_table_sim/scene_builder.py` for single-arm workbench simulation before real-robot deployment.
- **Python environment**: Run scripts and tests in conda env `lerobot` (`/home/young/miniconda3/envs/lerobot/bin/python`). For `pytest`, set `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1` and pass `-P`.
- **Teleop safety**: Before running `lerobot-teleoperate` or `lerobot-record` with U-Arm, always align FR3 slowly to the calibrated stationary U-Arm pose via `lerobot-uarm-init`.
