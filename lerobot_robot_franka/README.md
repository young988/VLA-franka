# Franka FR3 · LeRobot / pylibfranka

独立 LeRobot Robot 插件，注册名 **`franka`**。按当前 LeRobot follower 示例实现完整 Robot 生命周期、动作/观测定义、相机、夹爪及数据集接口。不依赖 ROS，不修改 libfranka。当前目录的 LeRobot 增加了通用的机器人遥操作 processor 钩子，使标准 CLI 能自动选用插件映射。

## 环境与安装

当前使用 `/home/young/VLA/lerobot`（LeRobot **0.7.1**）和 conda `lerobot`（Python 3.12、pylibfranka **0.21.3**）。

```bash
conda activate lerobot
python -m pip install --no-build-isolation -e '/home/young/VLA/lerobot[core_scripts,intelrealsense]'
python -m pip install --no-build-isolation -e /home/young/VLA/lerobot_robot_franka
python -c 'import lerobot; print(lerobot.__file__)'
```

最后一行应指向 `/home/young/VLA/lerobot/src/lerobot/__init__.py`。插件按官方 `lerobot_robot_` 命名规范由标准 CLI 自动发现，Python 程序也可直接导入 `FrankaRobotConfig`、`FrankaRobot`。

## 动作与观测

| 字段 | 动作 | 观测 | 单位 |
|---|---|---|---|
| `joint_1.pos` … `joint_7.pos` | 七关节绝对目标角 | 实测七关节角 | rad |
| `gripper.pos` | 两指总开口目标，默认关闭时力控抓取、打开时 move | 最近一次实测总开口 | m |
| 相机配置名称，例如 `front` | 无 | RGB 图像 `(H,W,3)` | uint8 |
| 相机名称加 `_depth` | 无 | 深度图像 `(H,W,1)`，使用 LeRobot 原生相机约定 | 相机原生深度数据 |

默认启用夹爪，可用 `use_gripper=False` 关闭；此时 action/state 均为 7 维，启用时均为 8 维。顺序固定为七关节、夹爪。每次动作必须包含所有动作字段，不允许未知字段、NaN、Inf、向量或布尔值。支持 Python/numpy 标量与 replay 产生的 0 维 torch 标量。实机关节目标默认交给 SDK 按实际机器人限制接受或拒绝；只有显式配置应用级关节范围时，插件才提前检查该范围。

默认 `max_relative_target=None`，七关节目标原样发送，不做相对当前位置的裁剪。需要应用级步长限制时，可显式设置正数；此时相对**新鲜实测关节角**裁剪。`send_action()` 返回实际接受目标。夹爪宽度指总开口，不是单指位移、角度或 0–1 比例。归零后的实际全开读数可能略高于标称 0.08 m，插件允许配置容差内的实测读数作为输入，再将目标限制到配置宽度。

当前 LeRobot 0.7.1 的标准 `lerobot-record` 保存 teleop processor 的动作，未采用 `send_action()` 返回值。默认关节目标不裁剪，因此不会因插件的关节裁剪造成记录差异；显式启用 `max_relative_target` 或发生夹爪宽度归一化时，仍需区分操作者目标与实际接受目标。若显式启用目标裁剪，应在 processor 中统一记录动作与发送动作的范围。插件不修改上游的动作表示约定。

`get_robot_state()` 单独提供关节速度、力矩、`O_T_EE`、机器人模式和控制故障等诊断，不把这些额外字段混入默认训练状态。`O_T_EE` 是列优先的 16 元素齐次矩阵，表示机器人基座到已配置末端的变换。

## 已实现的 Robot 接口

| 方法/属性 | 行为 |
|---|---|
| `action_features` / `observation_features` | 连接前即可获取完整数据结构 |
| `connect(calibrate=True)` / `disconnect()` / 上下文管理 | 连接机械臂、可选夹爪和相机；异常时清理 |
| `is_connected` / `is_calibrated` | 检查连接；FR3 绝对编码器采用出厂校准 |
| `calibrate()` / `setup_motors()` | FR3 无串口电机 ID/零位标定需求，明确 no-op |
| `configure()` | 默认采用 SDK 原生速度设置；应用显式配置的速度、阻抗及碰撞阈值 |
| `get_observation()` / `send_action()` | 对接采集、遥操作、replay、policy rollout |
| `hold()` / `stop()` | 保留上次关节目标并续指令超时计时 / 停止控制 |
| `home_gripper()` / `grasp(...)` | 显式夹爪归零和力控抓取；会先停止机械臂控制 |
| `recover()` | 显式 libfranka 错误恢复，不自动清除实机错误 |
| `mock=True` / `read_only=True` | 无机械臂离线测试 / 实机只读检查 |

与 SO follower 示例相同，标准动作空间采用绝对关节位置。pylibfranka 的力矩、关节速度、笛卡尔位姿/速度接口属于不同的实时控制合同，不能把它们的数据直接传给这里的 `.pos` 动作。后续 uArm 插件应输出上述关节目标，或者通过 LeRobot processor 做明确的运动学映射；不能把 uArm 的角度、6D 末端动作直接当 FR3 的七关节角。

## 连接检查

无需设备，检查注册和数据结构：

```bash
conda activate lerobot
lerobot-franka-check --features-only
lerobot-franka-check --mock
lerobot-franka-check --mock --hold-current --seconds 2
```

实机只读检查（不会启动 arm controller，也不会自动归零夹爪）：

```bash
lerobot-franka-check --robot-ip 172.16.0.2
# 没有安装夹爪时：
lerobot-franka-check --robot-ip 172.16.0.2 --no-gripper
```

需要在机器人已解锁、FCI 已开启、没有其他控制器占用后进行控制测试。以下命令**会启动控制**，目标始终来自连接后的当前实测关节角，不使用固定 home 位姿：

```bash
lerobot-franka-check --robot-ip 172.16.0.2 --hold-current --seconds 2
```

FR3 native async control 需要兼容的机器人系统版本（libfranka 0.21 系列要求 FR3 System >= 5.9.0；仍需核对实际机器人版本）。`realtime=True` 默认保留 SDK 的实时调度要求。

## 回 Home 位（`lerobot-franka-home`）

使用 `lerobot-franka-home` 以默认 `realtime` 模式与余弦平滑插值将 FR3 慢速移回默认工作台 Home 关节角（并可选将夹爪打开至 `0.08 m`）：

```bash
conda activate lerobot
lerobot-franka-home --mock
lerobot-franka-home --robot-ip 172.16.0.2 --max-velocity 0.2
lerobot-franka-home --joints '[0.0, -0.7854, 0.0, -2.3562, 0.0, 1.5708, 0.7854]' --keep-gripper
```

## 官方键盘末端遥操作

使用 LeRobot 自带的 `KeyboardEndEffectorTeleop`（`keyboard_ee`）和 **`lerobot-teleoperate`**。不再使用自定义 `lerobot-franka-keyboard` 入口；旧文件仅作为历史调试代码保留。

数据路径：`keyboard_ee → FrankaKeyboardEEToJoints processor → FrankaRobot.send_action → pylibfranka`。processor 由插件自动提供，标准 teleoperate 和 record 共享同一映射，命令行无需手动创建 processor。

在本地 X11 桌面的终端运行（官方键盘使用 pynput，纯 SSH/无桌面环境不能接收这些按键）：

```bash
conda activate lerobot
lerobot-teleoperate \
  --robot.type=franka \
  --robot.robot_ip=172.16.0.2 \
  --robot.use_gripper=false \
  --robot.cameras='{}' \
  --teleop.type=keyboard_ee \
  --teleop.use_gripper=false \
  --fps=30
```

离线测试时加 `--robot.mock=true`；加 `--teleop_time_s=10` 可定时结束。连接后初始目标取机器人当前期望关节位置，启动原位保持；按方向键开始平移。方向均为**机器人基坐标系**：

| 官方按键 | 末端移动 |
|---|---|
| `←` / `→` | `+X` / `−X` |
| `↑` / `↓` | `−Y` / `+Y` |
| 右 `Shift` / 左 `Shift` | `+Z` / `−Z` |
| `Ctrl+C` | 退出，断开时停止控制 |

官方 `keyboard_ee` 提供三轴平移，没有旋转按键或 Space 使能。按住方向键持续更新目标；松开后保留最后目标并等待完成，不继续增加位移。监听覆盖整个 X11 桌面，测试期间请保持在控制终端操作。终端默认显示循环频率；`--display_data=true` 打开 LeRobot 自带的观测/动作显示。

默认每轴请求速度 `0.02 m/s`，每帧增量为速度除以 `fps`；同时按多个轴，各轴分别取此速度。可用 `--robot.teleop_translation_speed=0.02 --robot.teleop_ik_damping=0.01` 配置。运动学来自 pylibfranka 的实测 Jacobian，微分 IK 以同一状态的 `q_d` 为目标参考，避免每帧把实测跟踪误差重新叠加到目标。固定期望状态下不累计未执行的增量。DLS 与原生轨迹生成会影响实际速度，设定值不是实测速度保证。之前取消的额外关节裁剪和降速仍保持关闭。

若要操作 Franka Hand，把两处 `use_gripper` 都设为 `true`。左 Ctrl 发送关闭目标，右 Ctrl 发送打开目标，松开保持最后目标；关闭行为由 `robot.gripper_mode` 控制，默认力控抓取。只测试机械臂时保持上述两处 `false`。

`mock=true` 使用标称法兰模型，不模拟真实工具、标定或动力学，不能证明实机运动成功。

## Python 与相机

```python
from lerobot.cameras.realsense import RealSenseCameraConfig
from lerobot_robot_franka import FrankaRobot, FrankaRobotConfig


def main():
    config = FrankaRobotConfig(
        robot_ip="172.16.0.2",
        use_gripper=True,
        cameras={
            "front": RealSenseCameraConfig(
                serial_number_or_name="Intel RealSense D435I",
                width=640,
                height=480,
                fps=30,
            ),
        },
    )
    with FrankaRobot(config) as robot:
        observation = robot.get_observation()
        # 只发送动作字段，不能把图像一起传给 send_action。
        action = {key: observation[key] for key in robot.action_features}
        accepted_action = robot.send_action(action)
        print(accepted_action)


if __name__ == "__main__":
    main()
```

使用进程 `spawn` 隔离 SDK，因此自定义可执行脚本需保留 `if __name__ == "__main__"`。RealSense 名称/序列号用 `lerobot-find-cameras realsense` 获取。所有 LeRobot 原生相机类型均可通过 `cameras` 配置。

## 标准录制与回放

同一个官方键盘和自动 processor 可直接用于 `lerobot-record`，记录的是七关节绝对目标（启用夹爪时增加开口宽度），不是键盘方向值。观测仍是实测关节角和已配置的相机图像。

```bash
lerobot-record \
  --robot.type=franka --robot.robot_ip=172.16.0.2 --robot.use_gripper=false \
  --robot.cameras='{}' \
  --teleop.type=keyboard_ee --teleop.use_gripper=false \
  --dataset.repo_id=local/franka_keyboard \
  --dataset.root=/home/young/VLA/datasets/franka_keyboard \
  --dataset.single_task='move the end effector' \
  --dataset.fps=30 --dataset.num_episodes=1 \
  --dataset.episode_time_s=30 --dataset.reset_time_s=5 \
  --dataset.push_to_hub=false
```

新录制的 root 目录必须不存在；继续已有数据集使用 LeRobot 的 `--resume=true`。离线验证可加 `--robot.mock=true` 并使用另一个输出目录。正式 VLA 数据集还需配置实际相机及任务描述。

录制期间：`n` 结束本段，`r` 重录，`q` 结束录制。使用 `keyboard_ee` 时，左右方向键仅控制机械臂，不触发段落操作。

```bash
lerobot-replay \
  --robot.type=franka --robot.robot_ip=172.16.0.2 --robot.use_gripper=false \
  --robot.cameras='{}' \
  --dataset.repo_id=local/franka_keyboard \
  --dataset.root=/home/young/VLA/datasets/franka_keyboard \
  --dataset.episode=0
```

回放会执行录制的关节目标，应从对应录制的起始姿态附近启动。policy 部署使用当前版本的 `lerobot-rollout`，选择训练时相同的 action/state schema、相机名及归一化统计。旧示例的 `lerobot-record --policy...` 不适用于当前 LeRobot。

## 控制实现与边界

核对过的 pylibfranka 公开接口及用途：

| SDK 接口 | 接入方式 |
|---|---|
| `Robot`、`Robot.read_once()`、`RobotState` | 子进程连接、七关节/末端/错误状态读取 |
| `AsyncPositionControlHandler.configure`、`set_joint_position_target`、`get_target_feedback` | 标准 LeRobot 关节位置动作；控制器模式为 SDK 原生 JointImpedance |
| `stop_control()`、`Robot.stop()`、`automatic_error_recovery()` | 停止、停止确认和显式恢复 |
| `set_joint_impedance()`、`set_collision_behavior()` | 可选配置写入 |
| `Gripper.read_once/move/homing/grasp/stop` | 异步宽度目标、显式管理操作、夹爪状态 |
| `start_torque_control`、`start_joint_position_control`、`start_joint_velocity_control`、`start_cartesian_pose_control`、`start_cartesian_velocity_control` | SDK 的实时 ActiveControl 接口；不混入本插件的关节目标合同 |
| `load_model()`、模型 `mass/coriolis/gravity/zero_jacobian`；`set_load/set_EE/set_K/set_cartesian_impedance` | 已核对的模型/工具配置能力；当前插件不改机器人的负载或工具坐标配置 |

- 使用官方 `AsyncPositionControlHandler` 的原生低频 joint-position 模式；机器人侧处理目标轨迹，Python 不运行 1 kHz 实时伺服循环。该 SDK 接口仍标为 experimental。
- 机械臂进程独占一个 SDK Robot 连接并串行收发。控制器在首次有效动作时启动；连接和相机预热期间不发送运动目标，不自动回 home。
- 异步点到点目标到达且返回 Idle 时释放该次控制会话；后续不同目标启动新会话。`active=False, target_status=kTargetReached` 表示上个目标已完成，不表示仍持有原生控制器。Move 状态下即使容差内已到达，也不会提前结束控制。若新目标恰好在旧运动结束时提交，且 Idle 的期望位置/速度严格证明上一目标完成，则释放旧会话并报告新目标未执行；读状态不会自动重发。下一次显式动作决定后续目标。无法确认的 Idle 仍报错。
- 默认 `maximum_joint_velocities` 为 `[0.4, 0.4, 0.4, 0.4, 0.8, 0.4, 0.8]` rad/s；显式传入 `None` 时在插件内解析为 [FR3 官方标称速度上限](https://frankarobotics.github.io/docs/robot_specifications.html#limits-for-franka-research-3-fr3) `[2.62, 2.62, 2.62, 2.62, 5.26, 4.18, 5.26]` rad/s 并显式传给 SDK（pylibfranka 0.21.3 的 variable-rate 启动要求非空速度数组）。机器人侧仍执行自身的位置相关速度限制。可显式提供七维正数速度覆盖值。
- `joint_impedance` 默认写入 J1–J7 刚度 `[600, 600, 600, 600, 250, 150, 50] N·m/rad`。可传入七轴刚度覆盖，也可显式传入 `None` 沿用机器人当前刚度。
- `collision_torque_thresholds` 默认七轴各 `100 N·m`，`collision_force_thresholds` 默认 XYZ 各 `100 N`、旋转三轴各 `100 N·m`。后端将这两组数组用于接触和碰撞阈值。两项均设为 `None` 时沿用机器人当前设置。
- 实时模式下，`maximum_joint_acceleration` 为每个关节共用的命令轨迹加速度上限，默认 `1.0 rad/s²`，可通过 `--robot.maximum_joint_acceleration` 覆盖。
- 默认 `joint_lower_limits=None`、`joint_upper_limits=None`，不设置额外静态关节范围。实机目标由 SDK 按所连接机器人的实际限制接受或拒绝；当前 pylibfranka 不导出读取 URDF 的接口，插件不声称通过 Python 动态读取了这些限制。需要应用级范围时，显式同时配置七维上下界。`mock=True` 使用官方标称范围模拟越界拒绝，不据此限制实机。
- 工作台默认连接超时为 `15 s`，命令看门狗超时为 `30 s`。没有新动作或 `hold()` 时，看门狗超时后会停止并锁定故障。观察读取不会刷新计时。
- 默认相机为 `front`（`420122071571`）和 `wrist`（`044322073013`），均为 `640×480 @ 30 FPS` RGB。纯机械臂操作可传入 `cameras={}`。Mock 和只读模式在省略相机时使用空配置。
- SDK 拒绝目标、SDK 指令错误或观测/相机错误会触发停止。动作字段、类型及有限数值等本地校验不通过时，不发送新目标。软件停止依赖网络和机器人响应，无法替代实机停止按钮。
- 夹爪 `move`/`grasp` 会阻塞官方 Python 绑定，因此由独立进程执行，连续命令采用单个最新目标槽避免积压。默认 `gripper_mode="grasp"`，关闭时执行 `40 N` 力控抓取，打开时使用 move，重复目标不会重复抓取。默认速度 `0.08 m/s`，超时 `10 s`。`gripper_epsilon_outer=0.08` 允许以闭合目标抓住不同宽度的物体，可按任务缩小容差。纯宽度控制设置 `gripper_mode="move"`，此模式的 move 接触失败会作为错误上报。显式 `grasp()` 支持单次指定力和容差。
- 夹爪运动期间提供**最近一次实测宽度**，并在 `get_robot_state()['gripper']` 暴露 `timestamp`、`moving`、`stale`；不是实时中间宽度。样本超过 `gripper_timeout` 会报错并停止采集。不要将这段时间的夹爪状态当作同步实时测量。
- `mock=True` 模拟 arm/gripper 的接口、异常和限位，不模拟机器人动力学；配置了真实相机时，相机仍会连接硬件。

## 开发与来源

```bash
cd /home/young/VLA/lerobot_robot_franka
python -m pytest -q
python -m ruff check .
```

接口依据：[LeRobot Bring Your Own Hardware](https://huggingface.co/docs/lerobot/main/integrate_hardware)、[pylibfranka Robot API](https://frankarobotics.github.io/libfranka/pylibfranka/latest/api/robot.html)、[async Python bindings](https://github.com/frankarobotics/libfranka/blob/main/pylibfranka/src/async_control.cpp)、[native async implementation](https://github.com/frankarobotics/libfranka/blob/main/src/async_control/async_position_control_handler.cpp)、[libfranka changelog](https://github.com/frankarobotics/libfranka/blob/main/CHANGELOG.md)。显式 `grasp` 默认 40 N，上限按 [Franka Hand 连续抓持力 70 N](https://download.franka.de/documents/220010_Product%20Manual%20Franka%20Hand_1.0_EN.pdf) 限制。

### 本次验证（2026-11-27）

- conda `lerobot` 已切换到当前目录的 LeRobot 0.7.1；Franka 插件以 editable 方式安装，标准 CLI 可自动发现 `--robot.type=franka`。
- 取消默认额外限制时的历史验证结果为 `pytest` **116 passed**；当时仅验证 Python optional 属性可设为 None，未覆盖底层 variable-rate 启动校验，因此未发现空速度参数会导致启动失败。现已修正为显式传入 FR3 标称上限，并补充默认 hold 启动回归测试；显式速度设置仍原样传递。
- 修复 variable-rate 空速度参数后的全套结果：`pytest` **180 passed**，Ruff 检查及格式检查通过。通过系统 SDK 的 `Move::Request` 构造函数离线精确复现原错误，并验证显式 FR3 标称速度数组通过参数校验。见 [离线验证记录](validation/2026-11-27_variable_rate_fix.json) 及 [可复现 C++ 探针](validation/2026-11-27_variable_rate_probe.cpp)。这次修复未启动实机控制，实机保持与运动仍需重测。
- 历史自定义 `lerobot-franka-keyboard` 测试（现已停用该入口）：新增键盘/微分 IK/运动学 RPC 测试覆盖六轴映射、松键停止、状态查询期间按键变化、异常退出及跨进程 mock 运动。已在本机 X11 桌面启动真实键盘监听并以 mock 模式定时退出，结果为 Idle、无故障。
- 实机只读 `load_model()` / `zero_jacobian(state)` 校验通过：Jacobian 为 6×7、秩为 6，机械臂 Idle、无错误；使用该实测状态进行六轴离线增量求解，未发送移动指令。详见 [键盘只读检查结果](validation/2026-11-27_keyboard_readonly.json)。实际按键驱动末端运动仍待现场测试。
- 离线生成并重载 30 帧 LeRobot 数据集，通过标准 `lerobot-replay` 向 mock 机器人回放，目标频率 30 Hz。
- 实机 `172.16.0.2` 的机械臂和夹爪只读检查通过：机械臂为 Idle、无报告错误，夹爪实测开口约 0.08033 m。检查未启动运动控制、夹爪归零或抓取。
- 经现场确认后，实机完成 **2 秒原位保持测试**（60 次保持/状态采样，测试速度上限 0.02 rad/s，不连接夹爪）：观察到 `Move` 模式，最大关节偏差约 0.0000643 rad（0.0037°），停止后回到 `Idle`，无机器人错误或插件故障。详见 [原始测试结果](validation/2026-11-27_hold_current.json)。这是取消默认额外限制前的历史测试，验证了原生异步控制的启动、当前姿态保持和停止；取消限制后的配置尚未做实机运动验证。
- 纯 pylibfranka 小目标实测：J4 请求 +0.002 rad，80 ms 时实测变化 +0.001624 rad，期望关节与目标最大误差约 9.35e-8 rad；随后进入 Idle，无参反馈报 `Unexpected reply to a Move command`，两次停止调用均返回。此结果确认单次目标能驱动实机，未测最终稳态精度。原始日志及分析见 [SDK 实测记录](validation/2026-11-27_sdk_move_completion.jsonl) 和[分析结果](validation/2026-11-27_sdk_move_completion_analysis.json)。
- 据此修正完成后的 handler 生命周期，并增加独立回归测试，模拟“旧 handler 发送返回成功但新目标不执行”。全套测试 **226 passed**（76.73 秒），Ruff 检查通过。修正后的连续键盘运动尚需实机复测。连续轨迹跟踪、抓取及 RealSense 图像采集尚未验证。uArm 的输入解析及 FR3 动作映射在独立 teleoperator 插件中完成。

- 官方键盘流程接入后的验证：插件全套 **253 passed**，框架定向测试 **69 passed**，Ruff 通过。通过真实 X11 监听运行官方 `lerobot-teleoperate` mock 60 周期，官方 `lerobot-record` 保存 30 帧七关节数据，并由官方 `lerobot-replay` 完成 mock 回放，频率约 29.9 Hz。新版映射及 Idle 竞态处理尚未做实机复测。见 [验证记录](validation/2026-11-27_official_keyboard_flow.json)。
