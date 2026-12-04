# VLA · Franka Research 3 算法复现实验仓库

[![Python 3.12+](https://img.shields.io/badge/python-3.12+-blue.svg)](https://www.python.org/downloads/)
[![LeRobot 0.7.1](https://img.shields.io/badge/lerobot-0.7.1-yellow.svg)](https://github.com/huggingface/lerobot)
[![pylibfranka 0.21.3](https://img.shields.io/badge/pylibfranka-0.21.3-orange.svg)](https://github.com/frankarobotics/libfranka)
[![License: Apache-2.0](https://img.shields.io/badge/License-Apache%202.0-green.svg)](https://www.apache.org/licenses/LICENSE-2.0)

本仓库用于记录在 **Franka Research 3 (FR3)** 机械臂上复现 **VLA（Vision-Language-Action）**、模仿学习、机器人强化学习等算法的工程与实验过程。  
硬件平台由 **FR3 机械臂 + Franka Hand 夹爪 + U-Arm 遥操作主臂 + 双目 Intel RealSense D435i** 组成，基于 **LeRobot 0.7.1** 与 **pylibfranka (`>=0.21.3`)** 构建统一的硬件控制、遥操数采、仿真验证与模型训练/部署流程。

---

## Rollout 测评

### ACT（基线与 DAgger 迭代纠正）

| 方法 | 50 条基线轨迹 | 100 条基线轨迹 | 150 条基线轨迹 |
|---|---|---|---|
| **ACT（基线）** | **15/50（30.0%–32.0%）**<br><a href="docs/media/rollouts/act_ep050_8x.mp4"><img src="docs/media/rollouts/act_ep050_preview.gif" alt="ACT 50" width="240" /></a><br>[完整 8× 视频](docs/media/rollouts/act_ep050_8x.mp4) | **16/50（32.0%）**<br><a href="docs/media/rollouts/act_ep100_8x.mp4"><img src="docs/media/rollouts/act_ep100_preview.gif" alt="ACT 100" width="240" /></a><br>[完整 8× 视频](docs/media/rollouts/act_ep100_8x.mp4) | **12/50（24.0%）**<br><a href="docs/media/rollouts/act_ep150_8x.mp4"><img src="docs/media/rollouts/act_ep150_preview.gif" alt="ACT 150" width="240" /></a><br>[完整 8× 视频](docs/media/rollouts/act_ep150_8x.mp4) |
| **ACT · DAgger R1**<br>（+21 条纠正） | **11/50（22.0%）**<br><a href="docs/media/rollouts/act_ep050_dagger_r1_8x.mp4"><img src="docs/media/rollouts/act_ep050_dagger_r1_preview.gif" alt="ACT 50 DAgger R1" width="240" /></a><br>[完整 8× 视频](docs/media/rollouts/act_ep050_dagger_r1_8x.mp4) | **25/50（50.0%）**<br><a href="docs/media/rollouts/act_ep100_dagger_r1_8x.mp4"><img src="docs/media/rollouts/act_ep100_dagger_r1_preview.gif" alt="ACT 100 DAgger R1" width="240" /></a><br>[完整 8× 视频](docs/media/rollouts/act_ep100_dagger_r1_8x.mp4) | **25/50（50.0%）**<br><a href="docs/media/rollouts/act_ep150_dagger_r1_8x.mp4"><img src="docs/media/rollouts/act_ep150_dagger_r1_preview.gif" alt="ACT 150 DAgger R1" width="240" /></a><br>[完整 8× 视频](docs/media/rollouts/act_ep150_dagger_r1_8x.mp4) |
| **ACT · DAgger R2**<br>（+21 R1 +19 R2 条纠正） | **23/50（46.0%）**<br><a href="docs/media/rollouts/act_ep050_dagger_r2_8x.mp4"><img src="docs/media/rollouts/act_ep050_dagger_r2_preview.gif" alt="ACT 50 DAgger R2" width="240" /></a><br>[完整 8× 视频](docs/media/rollouts/act_ep050_dagger_r2_8x.mp4) | **23/50（46.0%）**<br><a href="docs/media/rollouts/act_ep100_dagger_r2_8x.mp4"><img src="docs/media/rollouts/act_ep100_dagger_r2_preview.gif" alt="ACT 100 DAgger R2" width="240" /></a><br>[完整 8× 视频](docs/media/rollouts/act_ep100_dagger_r2_8x.mp4) | **43/50（86.0% · ACT 最佳）**<br><a href="docs/media/rollouts/act_ep150_dagger_r2_8x.mp4"><img src="docs/media/rollouts/act_ep150_dagger_r2_preview.gif" alt="ACT 150 DAgger R2" width="240" /></a><br>[完整 8× 视频](docs/media/rollouts/act_ep150_dagger_r2_8x.mp4) |
| **ACT · DAgger R3**<br>（+21 R1 +19 R2 +19 R3 条纠正） | **15/46（32.6%）**<br><a href="docs/media/rollouts/act_ep050_dagger_r3_8x.mp4"><img src="docs/media/rollouts/act_ep050_dagger_r3_preview.gif" alt="ACT 50 DAgger R3" width="240" /></a><br>[完整 8× 视频](docs/media/rollouts/act_ep050_dagger_r3_8x.mp4) | **38/50（76.0%）**<br><a href="docs/media/rollouts/act_ep100_dagger_r3_8x.mp4"><img src="docs/media/rollouts/act_ep100_dagger_r3_preview.gif" alt="ACT 100 DAgger R3" width="240" /></a><br>[完整 8× 视频](docs/media/rollouts/act_ep100_dagger_r3_8x.mp4) | **38/50（76.0%）**<br><a href="docs/media/rollouts/act_ep150_dagger_r3_8x.mp4"><img src="docs/media/rollouts/act_ep150_dagger_r3_preview.gif" alt="ACT 150 DAgger R3" width="240" /></a><br>[完整 8× 视频](docs/media/rollouts/act_ep150_dagger_r3_8x.mp4) |

### SmolVLA

| 微调方式 | 50 条轨迹 | 100 条轨迹 | 150 条轨迹 |
|---|---|---|---|
| **Expert-only** | **14/50（28.0%）**<br><a href="docs/media/rollouts/smolvla_expert_only_ep050_8x.mp4"><img src="docs/media/rollouts/smolvla_expert_only_ep050_preview.gif" alt="SmolVLA Expert-only 50" width="240" /></a><br>[完整 8× 视频](docs/media/rollouts/smolvla_expert_only_ep050_8x.mp4) | **20/50（40.0%）**<br><a href="docs/media/rollouts/smolvla_expert_only_ep100_8x.mp4"><img src="docs/media/rollouts/smolvla_expert_only_ep100_preview.gif" alt="SmolVLA Expert-only 100" width="240" /></a><br>[完整 8× 视频](docs/media/rollouts/smolvla_expert_only_ep100_8x.mp4) | **13/50（26.0%）**<br><a href="docs/media/rollouts/smolvla_expert_only_ep150_8x.mp4"><img src="docs/media/rollouts/smolvla_expert_only_ep150_preview.gif" alt="SmolVLA Expert-only 150" width="240" /></a><br>[完整 8× 视频](docs/media/rollouts/smolvla_expert_only_ep150_8x.mp4) |
| **Full fine-tuning** | **30/50（60.0%）**<br><a href="docs/media/rollouts/smolvla_full_finetune_ep050_8x.mp4"><img src="docs/media/rollouts/smolvla_full_finetune_ep050_preview.gif" alt="SmolVLA Full fine-tuning 50" width="240" /></a><br>[完整 8× 视频](docs/media/rollouts/smolvla_full_finetune_ep050_8x.mp4) | **33/50（66.0%）**<br><a href="docs/media/rollouts/smolvla_full_finetune_ep100_8x.mp4"><img src="docs/media/rollouts/smolvla_full_finetune_ep100_preview.gif" alt="SmolVLA Full fine-tuning 100" width="240" /></a><br>[完整 8× 视频](docs/media/rollouts/smolvla_full_finetune_ep100_8x.mp4) | **45/51（88.2% · SmolVLA 最佳）**<br><a href="docs/media/rollouts/smolvla_full_finetune_ep150_8x.mp4"><img src="docs/media/rollouts/smolvla_full_finetune_ep150_preview.gif" alt="SmolVLA Full fine-tuning 150" width="240" /></a><br>[完整 8× 视频](docs/media/rollouts/smolvla_full_finetune_ep150_8x.mp4) |
| **LoRA** | **0/10（0.0%）**<br><a href="docs/media/rollouts/smolvla_lora_ep050_8x.mp4"><img src="docs/media/rollouts/smolvla_lora_ep050_preview.gif" alt="SmolVLA LoRA 50" width="240" /></a><br>[完整 8× 视频](docs/media/rollouts/smolvla_lora_ep050_8x.mp4) | **0/10（0.0%）**<br><a href="docs/media/rollouts/smolvla_lora_ep100_8x.mp4"><img src="docs/media/rollouts/smolvla_lora_ep100_preview.gif" alt="SmolVLA LoRA 100" width="240" /></a><br>[完整 8× 视频](docs/media/rollouts/smolvla_lora_ep100_8x.mp4) | **0/10（0.0%）**<br><a href="docs/media/rollouts/smolvla_lora_ep150_8x.mp4"><img src="docs/media/rollouts/smolvla_lora_ep150_preview.gif" alt="SmolVLA LoRA 150" width="240" /></a><br>[完整 8× 视频](docs/media/rollouts/smolvla_lora_ep150_8x.mp4) |

### π0 / π0.5

| 模型与微调方式 | 50 条轨迹 | 100 条轨迹 | 150 条轨迹 |
|---|---|---|---|
| **π0 · Full fine-tuning** | — | **38/46（82.6%，远程 `rtc_guided`）**<br><a href="docs/media/rollouts/pi0_full_ep100_rtc_8x.mp4"><img src="docs/media/rollouts/pi0_full_ep100_rtc_preview.gif" alt="pi0 Full fine-tuning 100 rtc_guided" width="240" /></a><br>[完整 8× 视频](docs/media/rollouts/pi0_full_ep100_rtc_8x.mp4) | — |
| **π0.5 · Full fine-tuning** | — | **49/49（100.0% · 全场最佳，远程 `rtc_guided`）**<br><a href="docs/media/rollouts/pi05_full_ep100_rtc_8x.mp4"><img src="docs/media/rollouts/pi05_full_ep100_rtc_preview.gif" alt="pi0.5 Full fine-tuning 100 rtc_guided" width="240" /></a><br>[完整 8× 视频](docs/media/rollouts/pi05_full_ep100_rtc_8x.mp4) | — |

**结论**：和dream machine的微调报告基本一致，SmolVLA全量微调效果最好，expert_only由于VLM没有微调，定位精度很差，基本没有正确运动趋势，但是二者生成的动作和示范数据都很像，生成动作比较规范；LoRA 微调在 50/100/150 条轨迹上的实机测试均基本为 `0/10`（0.0%），未能完成有效抓取。ACT主要失败形式是末端无法对准，导致成功率没有因为数据量提升而上去，但是再加入HG-dagger后效果有很大提升，基本上再第二轮的时候都学会了对齐抓准，从第二轮dagger开始，基本都是运动轨迹不对导致的失败,第三轮dagger结果表明ACT在这个任务下的成功率上线应该就在80%左右。

---

## 实验记录

每日实验进展、踩坑与实机验证记录详见：[EXPERIMENT_LOG.md](EXPERIMENT_LOG.md)。

---

## 文件结构

```text
VLA/
├── lerobot_robot_franka/      # FR3 LeRobot Robot 插件（7-DoF 关节、夹爪、双相机与检查 CLI）
├── lerobot_teleoperator_uarm/ # U-Arm LeRobot Teleoperator 插件（串口读取、滤波与姿态对齐）
├── fr3_table_sim/             # 单臂 FR3 桌面 MuJoCo 仿真、相机外参标定与真机抓取评测脚本
├── handeye_calibration/       # 相机内参与手眼外参标定ROS2功能包（纯 Python 移植源）
├── patches/                   # LeRobot 0.7.1 遥操 processor 钩子与框架适配补丁
├── docs/                      # 实验记录配图等文档媒体资源
├── .agents/                   # 单臂 FR3 控制与手眼标定 Agent Skills
├── AGENTS.md                  # Agent 工作区全局约定（单臂 FR3 / 禁用 fr3_duo）
├── EXPERIMENT_LOG.md          # 每日实验记录
├── environment.yml            # Conda Python 3.12 基础环境定义
└── LICENSE                    # Apache-2.0 开源协议
```

---

## 系统与硬件配置

### 1. 硬件与系统要求

- **操作系统**：Ubuntu 22.04 LTS（Jammy）或 24.04 LTS（Noble），`x86_64`
- **Python**：`>= 3.10`
- **Franka 机器人**：Franka Research 3（FR3），FCI 已启用且机械臂处于解锁状态
- **网络**：主机通过有线网卡直连 FR3 控制箱（默认 IP `172.16.0.2`），使用独立千兆网口

### 2. 安装 `pylibfranka`

`lerobot_robot_franka` 依赖 `pylibfranka>=0.21.3,<0.22`（PyPI 预编译 wheel 已包含运行时依赖），直接通过 pip 安装即可：

```bash
pip install "pylibfranka>=0.21.3,<0.22"
```

> **版本兼容性与实时内核**：
> - **版本兼容性**：`libfranka` / `pylibfranka` 版本需与 FR3 控制器系统版本严格匹配。
> - **实时内核**：`realtime=True` 需主机安装 Linux `PREEMPT_RT` 实时内核并配置 `realtime` 用户组权限（`/etc/security/limits.conf` 中的 `rtprio`）。
> - `libfranka` 源码与版本信息见官方仓库：[frankarobotics/libfranka](https://github.com/frankarobotics/libfranka)；FCI 配置、控制器系统版本兼容性及 `PREEMPT_RT` 实时内核安装说明请参阅 [Franka FCI 官方文档](https://frankarobotics.github.io/docs/)。

### 3. 相机SDK（RealSense）

Intel RealSense D435i 的 SDK（`librealsense2`）与 udev 规则具体安装指南请参阅官方仓库：[IntelRealSense/librealsense](https://github.com/IntelRealSense/librealsense)，使用时接入 USB 3.0 端口。

---

## Python 环境与插件安装

```bash
# 0. 克隆本仓库（SSH 可替换为 git@github.com:young988/VLA-franka.git）
git clone https://github.com/young988/VLA-franka.git VLA
cd VLA

conda create -n lerobot python=3.12 -y
conda activate lerobot

# 1. 获取并修补 LeRobot 0.7.1
git clone https://github.com/huggingface/lerobot.git lerobot
git -C lerobot checkout b07adcc5e3ce42c26a248236dbb3571f84c28c43
git -C lerobot apply ../patches/lerobot-0.7.1-franka-teleop.patch

# 2. 安装 LeRobot（含数据录制、硬件串口与 RealSense 依赖）
python -m pip install --no-build-isolation -e "./lerobot[core_scripts,intelrealsense,feetech]"

# 3. 安装自定义 Franka 与 U-Arm 插件（editable 模式）
python -m pip install --no-deps --no-build-isolation -e ./lerobot_robot_franka
python -m pip install --no-deps --no-build-isolation -e ./lerobot_teleoperator_uarm
python -m pip install "pylibfranka>=0.21.3,<0.22" "pyserial>=3.5,<4" "pynput>=1.7.8,<1.9"
```

### 安装校验

```bash
python -P -c 'import lerobot, lerobot_robot_franka, lerobot_teleoperator_uarm; print(lerobot.__file__)'
lerobot-franka-check --features-only
lerobot-uarm-check --mock --duration=2
```

---

## Franka 插件使用 (`lerobot_robot_franka`)

本插件基于 `pylibfranka` 开发，并按照 LeRobot 第三方硬件插件规范（`--robot.type=franka`）实现，详细设计与参数说明请参阅 [lerobot_robot_franka/README.md](lerobot_robot_franka/README.md)。

### Python API 示例

```python
from lerobot.cameras.realsense import RealSenseCameraConfig
from lerobot_robot_franka import FrankaRobot, FrankaRobotConfig


def main() -> None:
    config = FrankaRobotConfig(
        robot_ip="172.16.0.2",
        use_gripper=True,
        cameras={
            "front": RealSenseCameraConfig(
                serial_number_or_name="420122071571",
                width=640,
                height=480,
                fps=30,
            ),
        },
    )
    with FrankaRobot(config) as robot:
        obs = robot.get_observation()
        action = {k: obs[k] for k in robot.action_features}
        robot.send_action(action)


if __name__ == "__main__":
    main()
```

> 驱动采用 `spawn` 多进程隔离 SDK，因此脚本入口务必保留 `if __name__ == "__main__":`。

---

## U-Arm 遥操插件使用 (`lerobot_teleoperator_uarm`)

本插件按照 LeRobot 第三方硬件插件规范（`--teleop.type=uarm`）实现主从遥操作，详细参数说明请参阅 [lerobot_teleoperator_uarm/README.md](lerobot_teleoperator_uarm/README.md)。

**遥操原理**：U-Arm 遥操作臂实际上只有编码器读数，插件采用的是**基于参考零点的增量式关节映射**（`joint_offsets + joint_signs * (q_uarm - q_uarm_zero)`），因此无法直接读取绝对世界位姿，必须先手动将主从臂摆到一致的参考姿态并完成标定；每次正式开始遥操前，还需依据该对齐姿态先将 Franka 机械臂移动到 U-Arm 当前映射姿态上，避免初始偏差导致跳变或触发安全保护。

### 1. 两边对齐标定示意

先将 U-Arm 与 FR3 手动摆至一致的中立参考姿态，分别完成 U-Arm 内部零点标定与 FR3 参考关节角读取，并将结果配置到遥操 JSON 中：

```bash
# 1. 标定 U-Arm 当前中立姿态为软件零点
lerobot-calibrate \
  --teleop.type=uarm \
  --teleop.id=uarm_fr3 \
  --teleop.port=/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0 \
  --teleop.servo_ids='[0,1,2,3,4,5,6]'

# 2. 读取当前 FR3 七关节角作为 joint_offsets 参考基准
python -P - <<'PY'
import json
from lerobot_robot_franka import FrankaRobot, FrankaRobotConfig

with FrankaRobot(FrankaRobotConfig(read_only=True, use_gripper=False)) as robot:
    print(json.dumps(robot.get_robot_state()["q"]))
PY
```

- **U-Arm 标定结果存放位置与格式**：默认保存在 `~/.cache/huggingface/lerobot/calibration/teleoperators/uarm/<teleop.id>.json`（也可通过 `calibration_dir` 指定目录，例如 [uarm_fr3_reference_2026_11_27_01.json](lerobot_teleoperator_uarm/calibration/franka_reference_2026-11-27_01/uarm_fr3_reference_2026_11_27_01.json)），记录每个关节的原始编码器零点 `homing_offset`：
  ```json
  {
    "joint_1.pos": { "id": 0, "drive_mode": 0, "homing_offset": 1238, "range_min": 500, "range_max": 2500 },
    "joint_2.pos": { "id": 1, "drive_mode": 0, "homing_offset": 930,  "range_min": 500, "range_max": 2500 }
  }
  ```
- **两边映射配置与使用方式**：将上面读到的 FR3 `q` 填入配置文件（如 [franka_real.json](lerobot_teleoperator_uarm/examples/franka_real.json)）的 `teleop.joint_offsets`，并指定 `teleop.id` 与 `teleop.calibration_dir`：
  ```json
  "teleop": {
    "type": "uarm",
    "id": "uarm_fr3_reference_2026_11_27_01",
    "calibration_dir": "/home/young/VLA/lerobot_teleoperator_uarm/calibration/franka_reference_2026-11-27_01",
    "joint_signs": [1, 1, 1, -1, 1, 1, 1],
    "joint_offsets": [-0.027, -1.209, -0.009, -2.877, -0.061, 2.499, 0.887]
  }
  ```
  运行时只需通过 `--config_path` 传入该配置，`UArm` 会自动读取对应 `<id>.json` 中的 `homing_offset` 并叠加 `joint_offsets` 映射到 FR3。

### 2. 启动前对齐示意

在保持 U-Arm 静止的前提下，传入上述配置文件运行 `lerobot-uarm-init`，将 FR3 慢速对齐到当前 U-Arm 映射姿态后再启动 `lerobot-teleoperate` 或 `lerobot-record`：

```bash
lerobot-uarm-init \
  --config_path=lerobot_teleoperator_uarm/examples/franka_real.json
```

### 3. Python API 使用示意

```python
from lerobot_teleoperator_uarm import UArm, UArmConfig


def main() -> None:
    config = UArmConfig(
        id="uarm_fr3",
        port="/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0",
        servo_ids=[0, 1, 2, 3, 4, 5, 6],
        joint_signs=[1, 1, 1, -1, 1, 1, 1],
    )
    with UArm(config) as teleop:
        action = teleop.get_action()
        print(action)


if __name__ == "__main__":
    main()
```

---

## RealSense 相机与数据集采集

### 1. 使用 U-Arm + 双目 RealSense 采集数据集

项目已提供完整参考配置 [lerobot_teleoperator_uarm/examples/franka_real_record.json](lerobot_teleoperator_uarm/examples/franka_real_record.json)（含 `front` + `wrist` 相机、30 FPS、threshold 夹爪映射与 `realtime` 控制模式）：

```bash
# 先对齐初始姿态
lerobot-uarm-init \
  --config_path=lerobot_teleoperator_uarm/examples/franka_real_record.json

# 启动标准 LeRobot 数据集采集
lerobot-record \
  --config_path=lerobot_teleoperator_uarm/examples/franka_real_record.json
```
如需本地回放已录制 episode：

```bash
lerobot-replay \
  --robot.type=franka \
  --robot.robot_ip=172.16.0.2 \
  --robot.use_gripper=true \
  --dataset.repo_id=local/franka_pick_place \
  --dataset.root=/home/young/VLA/dataset/franka/pick_place \
  --dataset.episode=0
```

---

## 常用调试指令速查

使用前先激活环境：

```bash
conda activate lerobot
```
### 1. 初始化对齐（`init`）

每次启动遥操作或数据录制前，保持 U-Arm 静止，先将 FR3 慢速对齐到 U-Arm 映射姿态：

```bash
# 数采前对齐
lerobot-uarm-init --config_path=lerobot_teleoperator_uarm/examples/franka_real_record.json
```

### 2. 遥操作（`teleoperate`）

```bash
lerobot-teleoperate \
  --config_path=lerobot_teleoperator_uarm/examples/franka_real.json
```

### 3. 数据集录制（`record`）

```bash
lerobot-record \
  --config_path=lerobot_teleoperator_uarm/examples/franka_real_record.json
```

### 4. 模型训练（`train`）

- **SmolVLA LoRA 微调**（详见 [scripts/train_smolvla_red_cube_lora.sh](scripts/train_smolvla_red_cube_lora.sh)）：

```bash
lerobot-train \
  --dataset.repo_id=local/franka_red_cube \
  --dataset.root=/home/young/VLA/dataset/franka/pick_place/red_cube \
  --policy.path=lerobot/smolvla_base \
  --policy.empty_cameras=1 \
  --policy.use_amp=true \
  --policy.use_peft=true \
  --policy.push_to_hub=false \
  --peft.method_type=LORA \
  --peft.r=16 \
  --peft.lora_alpha=32 \
  --rename_map='{"observation.images.front": "observation.images.camera1", "observation.images.wrist": "observation.images.camera2"}' \
  --output_dir=/home/young/VLA/outputs/train/smolvla_red_cube_lora \
  --job_name=smolvla_red_cube_lora \
  --batch_size=8 \
  --num_workers=4 \
  --steps=5000 \
  --log_freq=50 \
  --save_checkpoint=true \
  --save_freq=1000
```

- **ACT 训练**：

```bash
lerobot-train \
  --dataset.repo_id=local/franka_tape \
  --dataset.root=/home/young/VLA/dataset/franka/pick_place/tape \
  --policy.type=act \
  --policy.push_to_hub=false \
  --output_dir=/home/young/VLA/outputs/train/act_tape \
  --job_name=act_tape \
  --steps=20000 \
  --save_freq=10000 \
  --trackio.enable=true

```

### 5. 模型推理部署（`rollout`）

FR3 rollout、U-Arm 遥操作和录制共用 `FrankaRobotConfig` 的默认 J1–J7 关节刚度 `[600, 600, 600, 600, 250, 150, 50] N·m/rad`。阻尼由 FR3 内置控制器确定。可通过 `--robot.joint_impedance` 传入七轴刚度覆盖此默认值。

三个入口也共用碰撞阈值。关节力矩七轴各 `100 N·m`，末端平移三轴各 `100 N`、旋转三轴各 `100 N·m`。

实时模式的命令轨迹默认使用 `1.0 rad/s²` 的逐关节加速度上限。可通过 `--robot.maximum_joint_acceleration` 覆盖，或在 JSON 的 `robot` 对象内设置 `maximum_joint_acceleration`。上面的 U-Arm 遥操作与录制配置均使用 `4.0 rad/s²`。

默认 J1–J7 关节速度上限为 `[0.4, 0.4, 0.4, 0.4, 0.8, 0.4, 0.8] rad/s`，可通过 `--robot.maximum_joint_velocities` 覆盖。上面的 U-Arm 遥操作与录制配置使用 FR3 标称速度上限。

`--robot.type=franka` 会加载工作台默认配置，包括 FR3 地址 `172.16.0.2`、实时控制、夹爪以及 `front` 和 `wrist` 两路 `640×480 @ 30 FPS` 的 RealSense RGB 图像。

- **ACT 真机部署**：

```bash
lerobot-rollout \
  --strategy.type=episodic \
  --policy.path=/home/young/VLA/outputs/train/act_ep100_dagger_r3/pretrained_model \
  --robot.type=franka \
  --task="Pick up the tape and place it in the box" \
  --duration=60 \
  --dataset.num_episodes=50 \
  --dataset.reset_time_s=30 \
  --dataset.root=/media/young/D4782ECD782EAE642/rollout_dataset/act_ep100_dagger_r3 \
  --dataset.repo_id=local/rollout_pick_place_plastic_bottle_act \
  --dataset.push_to_hub=false \
  --dataset.streaming_encoding=true \
  --dataset.rgb_encoder.vcodec=h264
```
**Dagger接管**

```
    lerobot-rollout \
      --strategy.type=dagger \
      --strategy.record_autonomous=false \
      --policy.path=/home/young/VLA/outputs/train/act_ep150_dagger_r2/pretrained_model  \
      --robot.type=franka \
      --teleop.type=uarm \
      --teleop.id=uarm_fr3_reference_2026_11_27_01 \
      --teleop.port=/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0 \
      --teleop.backend=zhonglin \
      --teleop.calibration_dir=/home/young/VLA/lerobot_teleoperator_uarm/calibration/franka_reference_2026-11-27_01 \
      --teleop.servo_ids='[0, 1, 2, 3, 4, 5, 6]' \
      --teleop.joint_signs='[1, 1, 1, -1, 1, 1, 1]' \
      --teleop.joint_offsets='[-0.027048571035265923, -1.2089327573776245, -0.008645793423056602, -2.87705659866333,
      -0.06144280359148979, 2.4985125064849854, 0.8869326710700989]' \
      --teleop.gripper_servo_id=7 \
      --teleop.gripper_closed_raw=954 \
      --teleop.gripper_open_raw=1354 \
      --teleop.gripper_output_closed=0.0 \
      --teleop.gripper_output_open=0.08 \
      --teleop.gripper_mode=threshold \
      --teleop.gripper_close_threshold=0.45 \
      --teleop.gripper_open_threshold=0.65 \
      --teleop.gripper_startup_threshold=0.1 \
      --task="Pick up the tape and place it in the box." \
      --duration=0 \
      --dataset.num_episodes=30 \
      --dataset.root=/home/young/VLA/dataset/franka/pick_place/tape_dagger_r3 \
      --dataset.repo_id=local/rollout_pick_place_plastic_bottle_act \
      --dataset.push_to_hub=false \
      --dataset.streaming_encoding=true \
      --dataset.rgb_encoder.vcodec=h264 \
      --display_data=true
```
**smolvla rollout**

```

    lerobot-rollout \
      --strategy.type=episodic \
      --policy.path=/home/young/VLA/outputs/train/smolvla_full_finetune_ep150/pretrained_model \
      --rename_map='{"observation.images.front": "observation.images.camera1", "observation.images.wrist":
      "observation.images.camera2"}' \
      --robot.type=franka \
      --task="Pick up the tape and place it in the box." \
      --duration=60 \
      --dataset.num_episodes=50 \
      --dataset.reset_time_s=20 \
      --dataset.root=/media/young/D4782ECD782EAE642/rollout_dataset/smolvla_full_finetune_ep150 \
      --dataset.repo_id=local/rollout_smolvla_tape \
      --dataset.push_to_hub=false \
      --dataset.streaming_encoding=true \
      --dataset.rgb_encoder.vcodec=h264 \
      --display_data=true \
      --inference.type=rtc

```

- **π0 远程推理 + 本地真机 Rollout（`lerobot-policy-server` + SSH 隧道）**：

  当训练好的 π0 模型位于远程 GPU 服务器（如 AutoDL / Seetacloud），本地工作站仅负责 FR3 机械臂控制、RealSense 采集与数据录制时，可通过 LeRobot 内置的 `remote_inference`（Zenoh 传输）将推理与控制拆分为两端。

  1. **两端安装远程推理依赖**（当前本地 `lerobot` 与远程 `lerobot-pi0` 均需补充 `eclipse-zenoh` 与 `msgpack`）：
     ```bash
     # 远程 GPU 服务器（激活训练环境）
     source /root/autodl-tmp/vla/lerobot-pi0/bin/activate
     pip install "eclipse-zenoh>=1.9.0,<1.11.0" "msgpack>=1.1.0,<2.0.0"

     # 本地工作站
     conda activate lerobot
     pip install "eclipse-zenoh>=1.9.0,<1.11.0" "msgpack>=1.1.0,<2.0.0"
     ```

  2. **远程服务器创建部署配置 `pi0_fr3_server.yaml` 并启动推理服务**：
     ```yaml
     deployment: fr3_pi0
     model:
       repo_or_path: /root/autodl-tmp/vla/experiments/pi0-full-ep100/tuned/run/checkpoints/018915/pretrained_model
       device: cuda
     execution:
       supported_modes: [chunk]
       action_fps: 30.0
       action_deadline_s: 5.0
       idle_timeout_s: 10.0
       warmup_calls: 2
     language:
       enabled: false
     zenoh:
       mode: peer
       listen_endpoints: [tcp/127.0.0.1:7447]
     semantics: fr3-rad-gripper-meters-v1
     robot_type: franka
     features:
       - name: observation.state
         shape: [8]
         dtype: float32
         names: [joint_1.pos, joint_2.pos, joint_3.pos, joint_4.pos, joint_5.pos, joint_6.pos, joint_7.pos, gripper.pos]
         semantics: fr3-rad-gripper-meters-v1
       - name: observation.images.front
         shape: [480, 640, 3]
         dtype: uint8
         kind: rgb
         semantics: rgb-front-table-v1
       - name: observation.images.wrist
         shape: [480, 640, 3]
         dtype: uint8
         kind: rgb
         semantics: rgb-wrist-v1
     action_feature:
       name: action
       shape: [8]
       dtype: float32
       names: [joint_1.pos, joint_2.pos, joint_3.pos, joint_4.pos, joint_5.pos, joint_6.pos, joint_7.pos, gripper.pos]
       semantics: fr3-rad-gripper-meters-v1
     ```
     在远程终端启动服务端（默认推荐启用 `rtc_guided` 以保证 chunk 衔接平滑；等待日志出现 `Policy server ready`）：
     ```bash
     source /root/autodl-tmp/vla/lerobot-pi0/bin/activate
     lerobot-policy-server --config_path=pi0_fr3_server.yaml \
       --execution.supported_modes='[rtc_guided]' \
       --execution.rtc.enabled=true \
       --execution.rtc.mode=guided \
       --execution.rtc.execution_horizon=25 \
       --execution.rtc.prefix_attention_schedule=EXP \
       --execution.rtc.max_guidance_weight=10.0
     ```
     > 若网络延迟较高需退回普通 `chunk` 模式，可不加上述 `--execution.*` 覆盖参数，直接运行 `lerobot-policy-server --config_path=pi0_fr3_server.yaml`。

  3. **本地建立 SSH 端口转发**（将远程 `127.0.0.1:7447` 映射到本地 `127.0.0.1:7447`；建议对公网主机走代理直连并开启 `-C` 压缩）：
     ```bash
     ssh -C -N -o ServerAliveInterval=30 -L 7447:127.0.0.1:7447 -p 40306 root@connect.westd.seetacloud.com
     ```

  4. **本地启动 `lerobot-rollout`（无需传 `--policy.path`）**：
     ```bash
     conda activate lerobot
     lerobot-rollout \
       --strategy.type=episodic \
       --inference.type=remote \
       --inference.endpoint=tcp/127.0.0.1:7447 \
       --inference.deployment=fr3_pi0 \
       --inference.mode=rtc_guided \
       --inference.refill_seconds=0.9 \
       --inference.action_starvation_grace_s=3.0 \
       --inference.max_observation_age_s=12.0 \
       --inference.action_timeout_s=10.0 \
       --inference.semantics=fr3-rad-gripper-meters-v1 \
       --robot.type=franka \
       --fps=30 \
       --task="Pick up the tape and place it in the box." \
       --duration=60 \
       --dataset.num_episodes=50 \
       --dataset.reset_time_s=20 \
       --dataset.root=/media/young/D4782ECD782EAE642/rollout_dataset/pi0_full_ep100_rtc \
       --dataset.repo_id=local/rollout_pi0_tape \
       --dataset.push_to_hub=false \
       --dataset.streaming_encoding=true \
       --dataset.rgb_encoder.vcodec=h264 \
       --display_data=true
     ```
     > **说明**：`deployment`、`semantics`、`features` 和 `action_feature` 必须与服务端配置一致；因远程模型训练时使用 `front`/`wrist` 命名，无需额外配置 `--rename_map`。若服务端未开启 `rtc_guided`（使用普通 `chunk` 模式），本地可将 `--inference.mode=rtc_guided` 改为 `--inference.mode=chunk --inference.chunk_merge=append --inference.refill_seconds=1.2`（或 `aligned` 配合 `blend_steps=6`）。
### 6. 机械臂回 Home 位（`lerobot-franka-home`）


```bash
# 默认配置回 Home 位（172.16.0.2，自动张开夹爪到 0.08 m）
lerobot-franka-home
```

### 7. 数据集回放


```bash
# 数据集可视化
lerobot-dataset-viz \
      --repo-id=local/franka_plastic_bottle \
      --root=/media/young/D4782ECD782EAE642/rollout_dataset/pick_place_plastic_bottle_act_01 \
      --episode-index=29

# 真机回放
        lerobot-replay \
      --robot.type=franka \
      --robot.cameras='{}' \
      --dataset.repo_id=local/rollout_plastic_bottle \
      --dataset.root=/media/young/D4782ECD782EAE642/rollout_dataset/pick_place_plastic_bottle_act_01 \
      --dataset.episode=0
```

### 8. HIL-SERL 在线强化学习（`FR3 + U-Arm`）

采用与 ACT 完全一致的 8 维关节空间（`10 Hz`，`[joint_1.pos .. joint_7.pos, gripper.pos]`）+ `microsoft/resnet-18` 视觉奖励分类器 + `uarm_ee`（DAgger 7 轴关节离合接管）：

```bash
# 0.（可选）将前 15 条关节空间示教转换为 10 Hz HIL-SERL 末端增量数据集并训练 Reward Classifier
HF_HUB_OFFLINE=1 python -P fr3_table_sim/convert_demos_to_hilserl.py
HF_HUB_OFFLINE=1 python -P fr3_table_sim/train_franka_reward_classifier.py

# 1. 先回 Home 位
lerobot-franka-home

# 2. 终端 1：启动 Learner（加载离线演示与 SAC 训练）
HF_HUB_OFFLINE=1 python -P -m lerobot.rl.learner --config_path=fr3_table_sim/franka_hilserl_sac_train.json

# 3. 终端 2：等终端 1 出现 Starting learner thread 后启动 Actor（真机交互与人工接管）
HF_HUB_OFFLINE=1 python -P -m lerobot.rl.actor --config_path=fr3_table_sim/franka_hilserl_sac_train.json --output_dir=/home/young/VLA/outputs/train/franka_hilserl_sac_actor
```

> **接管与按键说明（与 DAgger 完全一致的三态机）**：
> - `Space`（`AUTONOMOUS <-> PAUSED`）：暂停策略并调用 `robot.hold()` 原地锁死 FR3（期间暂停 30s 倒计时且不往 Replay Buffer 写空帧）；在 `PAUSED` 下再按 `Space` 恢复策略自主控制。
> - `Tab`（`PAUSED <-> CORRECTING`）：在对齐姿态同步锁存 U-Arm 与 FR3 双端锚点并进入人工接管；接管中再按 `Tab`（或 `Space`）先退回 `PAUSED` 原地锁死，方便松手或换手重对齐。
> - `s` 手动标成功并结束本局，`q` 结束本局（未成功），`r` 作废重录。若重跑前目录已存在，先清理或更换 `--output_dir`。
---

## Robotics 插件测试

在测试具身 Agent 框架（如 `agy robotics`）时，针对本工作区的硬件平台做了两项 Skill 补充，并搭建了对应的单臂仿真场景：

1. **单臂 FR3 控制 Skill（[.agents/skills/fr3-single-control/SKILL.md](.agents/skills/fr3-single-control/SKILL.md)）**：
   - 官方内置控制面向双臂 `fr3_duo`，缺少单臂 Franka 控制接口；因此新增该 Skill，将底层控制统一对接到单臂插件 [lerobot_robot_franka](lerobot_robot_franka) 与单臂工作台仿真场景 [fr3_table_sim](fr3_table_sim)。
2. **手眼标定 Skill（[.agents/skills/handeye-calibration/SKILL.md](.agents/skills/handeye-calibration/SKILL.md)）**：
   - 依据此前基于 ROS 2 的 `handeye_calibration` 功能包移植并拆分而来，去除 ROS 2 依赖，提供纯 Python 的相机内参标定、PnP-RANSAC、视野保持圆顶采样以及 `eye_in_hand` / `eye_to_hand` 手眼外参标定流水线，导出 `.robot_calibration.json` 供 Robotics 插件使用。
3. **单臂仿真与实验场景包（[fr3_table_sim/](fr3_table_sim)）**：
   - 配合 Robotics 插件搭建的轻量单臂 FR3 工作台 MuJoCo 场景文件（[scene_builder.py](fr3_table_sim/scene_builder.py) / [fr3_workbench.xml](fr3_table_sim/fr3_workbench.xml)），同时包含配套的仿真抓取验证、外参标定及真机评测脚本。
