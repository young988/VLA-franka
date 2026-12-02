# uArm 接入 LeRobot 0.7

当前工作区的 uArm 遥操插件，支持中菱 ASCII 串口、Feetech STS3215，以及无硬件 mock。
直接实现 LeRobot `Teleoperator`，不依赖 ROS；安装后标准 `lerobot-calibrate`、
`lerobot-teleoperate`、`lerobot-record` 使用 `--teleop.type=uarm` 即可发现。
遵循 [LeRobot 官方第三方硬件接口](https://huggingface.co/docs/lerobot/main/integrate_hardware)。

此版本从 `/home/young/桌面/lerobot/third_party/lerobot_teleoperator_uarm` 迁入，
适配本工作区 LeRobot 0.7.1 的 Rustypot 电机总线及
`/home/young/VLA/lerobot_robot_franka` 的 `FrankaRobot` 接口。
上游协议参考 MINT-SJTU/LeRobot-Anything-U-Arm 提交
`bd31c691e0818367e93a743bb49be4abaaff8b59`，本机映射参考
`/home/young/ros2_ws/src/franka_telep`。

## 安装

在已有 `lerobot` conda 环境中安装。`--no-deps` 保留当前已配置的 LeRobot/torch 环境，
并将旧桌面目录的 editable 安装切换到这里：

```bash
conda activate lerobot
python -m pip install --no-deps --no-build-isolation -e /home/young/VLA/lerobot_teleoperator_uarm
```

新环境使用 Python 3.12+，先安装本工作区的 `lerobot[core_scripts]`，再安装本插件。
Feetech 需要 `lerobot[feetech]`（Rustypot）；中菱需要 pyserial。
FR3 联动另需安装同级 `lerobot_robot_franka`，本插件本身无需 Franka SDK。

## 先检查编码器

```bash
# 软件编码器：不打开任何串口或机器人连接
lerobot-uarm-check --mock --duration=2

# 实际主臂：ID 0..6 为关节，ID 7 为夹爪
lerobot-uarm-check \
  --port=/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0 \
  --servo-ids=0,1,2,3,4,5,6,7 --duration=5
```

诊断输出 JSONL：`positions` 是原始编码器读数，`age_s` 包含整轮串口耗时，
`sequence` 每完成一轮完整读取递增一次。结尾汇总实际采样率。
默认只查询，不释放扭矩、不保存校准；确需手动移动主臂时加 `--release-torque`。
普通遥操连接默认释放主臂扭矩，可用 `--teleop.release_torque=false` 关闭。
不要同时运行 ROS 的中菱读取节点；串口采用独占打开。

## 七关节 FR3 配置

插件默认七关节（中菱 `[0..6]`、Feetech `[1..7]`）；本机 uArm 使用七关节加独立夹爪：

| 项目 | 本机配置 |
|---|---|
| 关节 ID | `[0,1,2,3,4,5,6]`（默认） |
| 关节输出 | `joint_1.pos` … `joint_7.pos`，弧度 |
| 方向 | `[1,1,1,-1,1,1,1]` |
| 夹爪 ID | `7`，不能复用任何关节 ID |
| FR3 夹爪输出 | `gripper.pos`，米；通常为 `0..0.08` |
| 夹爪启动阈值 | `gripper_startup_threshold=0.1`（行程 10% 死区，触发前保持 `gripper_output_open` 避免开机误抓） |
| 串口 | 115200 baud，按中菱固件时序调整延迟和超时 |

当前 Franka 插件只收绝对关节角，**没有 `robot.action_mode` 参数**。
这里也不使用旧插件的 `gripper.width`。

先将主臂放在计划使用的中立姿态，保存软件零点：

```bash
lerobot-calibrate --teleop.type=uarm --teleop.id=uarm_fr3 \
  --teleop.port=/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0 \
  --teleop.servo_ids='[0,1,2,3,4,5,6]'
```

然后以 FR3 实际参考姿态的七个关节角（弧度）设置 `FRANKA_NEUTRAL_JOINTS`。
可用只读连接读取；此命令不归位、不发送目标，也不连接夹爪：

```bash
export FRANKA_NEUTRAL_JOINTS="$(python -P - <<'PY'
import json
from lerobot_robot_franka import FrankaRobot, FrankaRobotConfig
with FrankaRobot(FrankaRobotConfig(read_only=True, use_gripper=False)) as robot:
    print(json.dumps(robot.get_robot_state()['q']))
PY
)"
```

检查 FCI 可用、机器人已解锁、工作区清空后，可先运行独立的初始化脚本将 FR3 慢速对齐到当前已标定 uArm 映射位姿，然后再启动标准 `lerobot-teleoperate` 或 `lerobot-record`（标准循环连接后不再自动执行对齐动作）：

```bash
lerobot-uarm-init \
  --config_path=/home/young/VLA/lerobot_teleoperator_uarm/examples/franka_real.json
```

对齐完成后再启动遥操或录制：

```bash
lerobot-teleoperate \
  --robot.type=franka --robot.robot_ip=172.16.0.2 --robot.use_gripper=false \
  --robot.maximum_joint_velocities='[2.62, 2.62, 2.62, 2.62, 5.26, 4.18, 5.26]' \
  --robot.maximum_joint_acceleration=4.0 \
  --teleop.type=uarm --teleop.id=uarm_fr3 \
  --teleop.port=/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0 \
  --teleop.servo_ids='[0,1,2,3,4,5,6]' \
  --teleop.joint_signs='[1,1,1,-1,1,1,1]' \
  --teleop.joint_offsets="${FRANKA_NEUTRAL_JOINTS:?先读取实际 FR3 参考姿态}" \
  --fps=30
```

需要夹爪时，先用诊断读取其闭合、张开端点，并设置 `UARM_GRIPPER_CLOSED_RAW` 和
`UARM_GRIPPER_OPEN_RAW`。上面的命令改为 `--robot.use_gripper=true`，并追加：

```bash
--teleop.gripper_servo_id=7 \
--teleop.gripper_closed_raw="${UARM_GRIPPER_CLOSED_RAW:?先测量闭合端点}" \
--teleop.gripper_open_raw="${UARM_GRIPPER_OPEN_RAW:?先测量张开端点}" \
--teleop.gripper_output_closed=0.0 --teleop.gripper_output_open=0.08
```

端点允许反向，输出在线性映射后限幅。真实最大开度以夹爪测量值为准。
两个夹爪端点只是输入标定，不会执行 Franka 夹爪 homing。

## 无硬件联调与录制

示例文件只使用软件主臂和软件 FR3（无摄像头）：

```bash
lerobot-teleoperate \
  --config_path=/home/young/VLA/lerobot_teleoperator_uarm/examples/franka_mock.json

lerobot-record \
  --config_path=/home/young/VLA/lerobot_teleoperator_uarm/examples/franka_mock_record.json
```

录制示例保存 1 个本地 episode，关闭 Hub 上传；重复运行需使用新的
`--dataset.repo_id=local/uarm_franka_mock_2` 或新的 `--dataset.root`。
实际采集把 `lerobot-teleoperate` 的机器人和主臂参数原样传给 `lerobot-record`，
再配置 `--dataset.repo_id`、`--dataset.single_task`、`--dataset.fps=30`、
`--dataset.push_to_hub=false`；相机由 Franka 插件的 `robot.cameras` 配置。
产生标准 LeRobot 数据集，不需要 uArm 专用训练格式。

## 校准、协议和失败处理

映射公式：

```text
joint = (raw_unwrapped - software_zero) * radians_per_tick * sign * scale + offset
```

- 中菱 `#<ID>PRAD!` 查询 PWM，500–2500 对应 270°；只发送查询与可选 `PULK`，
  不发送角度目标、不改 ID、不写 EEPROM，不默认发送用途不明确的 `PCSK`。
- Feetech 读取原始 STS3215 位置，4096 ticks/圈，连续采样处理单圈回绕；
  重新连接选择最接近保存零点的一圈，不保证恢复多圈绝对位置。
- 第一次未校准的普通连接保存当前主臂软件零点，后续复用；
  `connect(calibrate=False)` 允许先检查原始读数，未校准时拒绝输出动作。
- mock 校准保存在 `calibration_dir/mock/`，不会覆盖真机校准。
- 只有全体 ID 读取成功且通过跳变检查才更新样本。失败不补零、不混入旧关节；
  `get_action()` 返回最近完整样本，超过 `max_sample_age_s`（默认 0.25 s）即报错。
- 中菱带 `!`/CR/LF 的回复可立即解析；无终止符的裸四位回复要等到单次超时确认，
  避免把分片的五位错误读数当成四位。此类固件应按整轮实际耗时调整
  `read_timeout_s` 与 `max_sample_age_s`，不要用放大新鲜度门限掩盖断线。
- `poll_hz=50` 是轮询上限，实际速度以 `sequence`/诊断汇总为准；
  默认每帧关节跳变上限为 π/2 rad。关节目标限幅及速度保护由从臂驱动执行。
- 无主臂力反馈。报错/退出会关闭串口，停止读取线程。

本工作区另修复了 G0.5 和 Wall-OSS-0.5 的包入口提前加载可选模型依赖的问题，
使纯遥操录制无需加载这些模型；用户明确选择它们时仍需安装匹配模型依赖。

## 验证

```bash
conda activate lerobot
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -P -m pytest -q /home/young/VLA/lerobot_teleoperator_uarm/tests
python -m ruff check /home/young/VLA/lerobot_teleoperator_uarm
```

测试禁用环境中无关的 pytest 插件自动加载，避免 ROS Humble 的旧 `launch_testing`
与当前 pytest 冲突；`-P` 避免当前目录的同名项目目录遮蔽已安装的 Franka 包。

测试覆盖模拟串口、丢帧/超时、跳变/回绕、校准、插件工厂、诊断 CLI、
标准遥操循环和本地数据集录制重读。测试不会连接实际 uArm 或 FR3。
实机时序、主臂装配方向及真实机器人运动需另行验收。
