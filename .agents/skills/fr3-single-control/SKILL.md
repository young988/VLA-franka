---
name: fr3-single-control
description: >-
  Controls, tests, and integrates the single-arm Franka Research 3 (FR3) robot,
  Franka Hand gripper, dual RealSense D435i cameras, and U-Arm leader in this
  workspace via `lerobot_robot_franka` and `fr3_table_sim`. Use whenever
  controlling, teleoperating, recording, simulating, or building Agent/VLA/RL
  manipulation pipelines for this workspace's FR3 arm (instead of `fr3_duo`).
---

# Single-Arm Franka FR3 Control (`lerobot_robot_franka`)

This workspace operates a **single-arm Franka Research 3 (FR3)** + **Franka Hand** + **dual Intel RealSense D435i** cameras (and optional **U-Arm** leader). **Never** use `fr3-duo-control` / `Fr3DuoRobot` here.

## 1. Environment & Safety Constraints

- **Python / Conda environment**: Always run commands in conda env `lerobot` (`/home/young/miniconda3/envs/lerobot/bin/python`, Python 3.12).
- **Control mode (`realtime` only on hardware)**: Always keep `control_mode="realtime"` (1000 Hz joint-position servo loop). Do **not** switch hardware runs to `control_mode="async"` (FR3 System 5.9 does not reliably support `AsyncPositionControlHandler`).
- **Process isolation (`spawn`)**: `ArmBackend` and `GripperWorker` spawn isolated child processes. Every Python script using `FrankaRobot` **must** guard its entry point with `if __name__ == "__main__":`.
- **Connection timeout & watchdog**:
  - Set `connection_timeout >= 15.0` (cold `lerobot` + `torch` import in the spawned worker can exceed `10.0` s).
  - `command_timeout` defaults to `0.5` s; increase it (e.g., `2.0` s) or call `robot.hold()` between camera/VLM/planning steps so the watchdog does not trip during idle intervals.
- **Read-only preflight first**: Before commanding real hardware motion, inspect state with `lerobot-franka-check --robot-ip 172.16.0.2` or `FrankaRobotConfig(read_only=True, ...)`, and confirm the robot is `Idle`, unlocked, FCI is enabled, and the physical User Stop is within reach.

## 2. Python Control Contract (`FrankaRobot`)

```python
from lerobot.cameras.realsense import RealSenseCameraConfig
from lerobot_robot_franka import FrankaRobot, FrankaRobotConfig


def main() -> None:
    cfg = FrankaRobotConfig(
        robot_ip="172.16.0.2",
        control_mode="realtime",
        connection_timeout=15.0,
        command_timeout=2.0,
        use_gripper=True,
        gripper_mode="grasp",  # "grasp" (40 N default) on close, move on open; or "move"
        cameras={
            "front": RealSenseCameraConfig(
                serial_number_or_name="420122071571", width=640, height=480, fps=30
            ),
            "wrist": RealSenseCameraConfig(
                serial_number_or_name="044322073013", width=640, height=480, fps=30
            ),
        },
    )
    with FrankaRobot(cfg) as robot:
        obs = robot.get_observation()       # joint_1..7.pos [rad], gripper.pos [m], front, wrist
        state = robot.get_robot_state()     # q, dq, torques, O_T_EE (col-major 16), fault, gripper
        kin = robot.get_kinematics()        # q, q_d, O_T_EE, F_T_EE, jacobian (col-major 6x7)
        action = {k: obs[k] for k in robot.action_features}
        robot.send_action(action)


if __name__ == "__main__":
    main()
```

- **Action keys**: Exact match to `robot.action_features` (`joint_1.pos` .. `joint_7.pos` in `rad`, plus `gripper.pos` total width in `[0.0, 0.08]` m when `use_gripper=True`). Do not pass image keys or extra fields to `send_action()`.
- **Explicit gripper helpers**: `robot.home_gripper()`, `robot.grasp(width, force=40.0, epsilon_inner=0.005, epsilon_outer=0.005)` (stops arm control first).
- **Error recovery**: Call `robot.recover()` explicitly only after clearing the physical cause of a fault.
- **Offline dry-run**: Pass `mock=True` in `FrankaRobotConfig` (arms/gripper are simulated; any configured cameras still connect to hardware unless `cameras={}`).

## 3. U-Arm Teleoperation Alignment

- `lerobot-teleoperate` and `lerobot-record` do **not** auto-align FR3 to the U-Arm leader on connect.
- Before real teleop or recording, keep the U-Arm stationary near its calibrated neutral pose and run:
  ```bash
  lerobot-uarm-init --config_path=lerobot_teleoperator_uarm/examples/franka_real.json
  ```
- Only after alignment succeeds (`"status": "aligned"`), start `lerobot-teleoperate` or `lerobot-record`.

## 4. Composing Robotics Agent Skills (Sim -> Real)

Reuse the global `robotics` plugin skills (`workspace-calibration`, `rgb-object-localization`, `motion-planning`, `visual-servoing`, `pick-and-place`, `iteration`) with single-arm FR3 models:

- **MuJoCo workbench simulation**: Use `fr3_table_sim/scene_builder.py` (`build_fr3_workbench_spec`, `FR3_HOME_Q`, `DEFAULT_LAYOUT`) and reference `fr3_table_sim/run_sim_pick_and_place.py` (`SimHarness`).
- **Motion planning (`motion_planner`)**: Instantiate `mp.RobotArmPlanner(mjcf_path=..., joint_names=[f"fr3_joint{i}" for i in range(1, 8)], ...)` on the single-arm MJCF (no `add_other_arm_to_scene`). Stream planned `q_trajectory` waypoints to `SimHarness.execute_trajectory` in sim or to `FrankaRobot.send_action` at matching `dt` on hardware.
- **Camera calibration isolation**: Never share `.robot_calibration.json` between MuJoCo sim and the physical workbench. On hardware, prefer `wrist` (`044322073013`) closed-loop `Ibvs` / `fit_wrist_jacobian` + D435i depth so tripod `front` (`420122071571`) camera moves do not break grasp precision.

## 5. Verification

```bash
lerobot-franka-check --features-only
lerobot-franka-check --mock --hold-current --seconds 2
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 /home/young/miniconda3/envs/lerobot/bin/python -P -m pytest -q lerobot_robot_franka/tests
/home/young/miniconda3/envs/lerobot/bin/python -m ruff check lerobot_robot_franka lerobot_teleoperator_uarm
```
