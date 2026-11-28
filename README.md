# VLA · Robot Learning & Franka Manipulation Workspace

[![Python 3.12+](https://img.shields.io/badge/python-3.12+-blue.svg)](https://www.python.org/downloads/)
[![LeRobot 0.7.1](https://img.shields.io/badge/lerobot-0.7.1-yellow.svg)](https://github.com/huggingface/lerobot)
[![pylibfranka 0.21.3](https://img.shields.io/badge/pylibfranka-0.21.3-orange.svg)](https://github.com/frankarobotics/libfranka)
[![License: Apache-2.0](https://img.shields.io/badge/License-Apache%202.0-green.svg)](https://www.apache.org/licenses/LICENSE-2.0)

用于复现 **VLA（Vision-Language-Action）**、模仿学习、**机器人强化学习（RL）** 以及 **具身 Agent 框架（如 Antigravity Robotics 等 Agent 化控制与编排）** 的个人实验与工程仓库。  
本仓库以 **Franka Research 3 (FR3)** 机械臂、**U-Arm 主臂遥操作** 与 **Intel RealSense D435i** 双视角视觉平台为基础，基于 **LeRobot 0.7.1** 与官方 **pylibfranka (`>=0.21.3`)** 构建统一的硬件抽象、遥操采集、仿真验证与模型训练/部署流程（**不依赖 ROS**）。

---

## 开发进度与路线图 (Roadmap & To-Do List)

### Phase 1：底层环境配置与 LeRobot 硬件插件集成（已完成）

- [x] **Franka 环境搭建**：完成 `libfranka` / `pylibfranka >= 0.21.3` 环境配置，打通 1 kHz 实时关节位置伺服（`realtime`）与低频异步控制（`async`）。
- [x] **Franka Robot 插件 (`lerobot_robot_franka`)**：实现标准 LeRobot `Robot` 接口（`--robot.type=franka`），支持 7-DoF 关节控制、Franka Hand 力控抓取/宽度控制、`read_only` 只读检查、`mock` 仿真与 `keyboard_ee` 末端微分 IK 遥操。
- [x] **U-Arm Teleoperator 插件 (`lerobot_teleoperator_uarm`)**：实现标准 LeRobot `Teleoperator` 接口（`--teleop.type=uarm`），支持中菱串口 / Feetech / Mock 读取、Median-3 + EMA 滤波、编码器诊断（`lerobot-uarm-check`）及安全姿态对齐（`lerobot-uarm-init`）。
- [x] **LeRobot 框架适配补丁**：沉淀 `patches/lerobot-0.7.1-franka-teleop.patch`，打通标准 `lerobot-teleoperate` / `lerobot-record` 的自动 processor 钩子、按键冲突修复与可选策略懒加载。
- [x] **视觉与仿真环境准备**：完成双目 RealSense D435i（`front` + `wrist`）采集烟雾测试（`outputs/realsense_d435i/test_camera.py`）与 FR3 工作台 MuJoCo 场景搭建（`fr3_table_sim/scene_builder.py`）。

### Phase 2：真机遥操数据采集与 Agent 实机验证（进行中 / 下一步）

- [x] **工作空间视觉标定与 Agent 真机闭环验证**：基于 `fr3_table_sim/` 完成单臂 MuJoCo 仿真闭环（`run_sim_pick_and_place.py`）、前视相机 9 点大跨度 PnP 外参标定（`real_expand_calibration.py` -> `.robot_calibration.json`）、真机全流程抓取放置（`real_pick_and_place.py`）以及带双路相机录像与分阶段作业计时（`red_s` / `chili_s` / `task_s` / `cycle_s` / `elapsed_s`）的评测脚本（`eval_20_trials.py`）。
- [ ] **U-Arm 遥操连续联调**：完成 U-Arm 与 FR3 实机全链路（7 关节 + 夹爪 + 双相机）连续遥操稳定性测试与标定参数固化。
- [ ] **基础操作数据集采集**：使用 `lerobot-record` 采集桌面抓取/放置（Pick & Place 等）多任务真机示教数据，并完成 `lerobot-replay` 回放与数据质量检查。
- [ ] **数据流水线与仿真对齐**：梳理数据集格式、归一化统计及 `fr3_table_sim` 仿真评估环境对齐。

### Phase 3：VLA / IL / RL / Agent 算法复现与对比测试（规划中）

- [ ] **模仿学习基线复现**：基于自采数据集训练并验证 ACT / Diffusion Policy 等经典策略，完成真机 `lerobot-rollout` 闭环测试。
- [ ] **VLA 模型复现与微调**：接入并微调开源 VLA 模型（如 SmolVLA、Pi0 / Pi0.5、GR00T 等），评估多任务泛化与指令遵循能力。
- [ ] **强化学习（RL）探索**：结合真机/仿真探索离线到在线 RL、HIL-SERL 等人机协同强化学习方法。
- [ ] **Robotics Agent 框架实验**：测试类似 `agy robotics` 的具身 Agent 路线（复用 VLM 视觉定位 + 无碰撞规划 + 腕部视觉伺服）；由于官方内置控制面向双臂 `fr3_duo`，本仓库改用自研单臂控制插件 `lerobot_robot_franka` 与单臂 MuJoCo 场景（详见 [Robotics Agent 实验与单臂适配](#robotics-agent-实验与单臂适配)）。

---

## 目录

- [仓库结构](#仓库结构)
- [系统与 Franka 环境配置](#系统与-franka-环境配置)
- [Python 环境与插件安装](#python-环境与插件安装)
- [Franka 插件使用 (`lerobot_robot_franka`)](#franka-插件使用-lerobot_robot_franka)
- [U-Arm 遥操插件使用 (`lerobot_teleoperator_uarm`)](#u-arm-遥操插件使用-lerobot_teleoperator_uarm)
- [RealSense 相机与数据集采集](#realsense-相机与数据集采集)
- [Robotics Agent 实验与单臂适配](#robotics-agent-实验与单臂适配)
- [测试与代码规范](#测试与代码规范)
- [安全与注意事项](#安全与注意事项)

---

## 仓库结构

```text
VLA/
├── lerobot_robot_franka/          # Franka Research 3 LeRobot Robot 插件 (--robot.type=franka)
│   ├── src/lerobot_robot_franka/  # 驱动后端、夹爪进程、微分 IK、processor 与检查 CLI
│   ├── examples/                  # pylibfranka 探针与 mock 录制示例
│   ├── tests/                     # 离线单元测试
│   ├── validation/                # 实机/离线验证日志与复现脚本
│   └── README.md                  # Franka 插件详细文档
├── lerobot_teleoperator_uarm/     # U-Arm LeRobot Teleoperator 插件 (--teleop.type=uarm)
│   ├── lerobot_teleoperator_uarm/ # 中菱/Feetech/Mock 读取、滤波映射、诊断与初始化对齐 CLI
│   ├── examples/                  # 真机/Mock JSON 配置与标定辅助脚本
│   ├── calibration/               # 标定参考姿态记录
│   ├── tests/                     # 离线单元测试
│   └── README.md                  # U-Arm 插件详细文档
├── fr3_table_sim/
│   ├── scene_builder.py             # FR3 工作台 MuJoCo 场景构建脚本
│   ├── fr3_workbench.xml            # 生成的单臂 FR3 + Franka Hand + D435i MJCF
│   ├── run_sim_pick_and_place.py    # MuJoCo 仿真抓取放置验证与拼接视频输出
│   ├── real_expand_calibration.py   # 前视 D435i 9 点 PnP 外参标定（写入 .robot_calibration.json）
│   ├── real_pick_and_place.py       # 真机单次全流程抓取放置脚本（--only all|red|chili）
│   └── eval_20_trials.py            # 真机多轮评测脚本（双路 H.264 录像、作业计时与自动回位）
├── patches/
│   └── lerobot-0.7.1-franka-teleop.patch  # LeRobot 0.7.1 框架钩子与修复补丁
├── scripts/
│   └── setup_env.sh               # 一键克隆、打补丁与 editable 安装脚本
├── outputs/
│   └── realsense_d435i/test_camera.py     # RealSense D435i 相机冒烟测试脚本
├── .agents/
│   └── skills/fr3-single-control/SKILL.md # Antigravity 单臂 FR3 专属 Agent Skill
├── AGENTS.md                      # Agent 工作区全局约定（单臂 FR3 / 禁用 fr3_duo）
├── environment.yml                # Conda Python 3.12 基础环境定义
└── .gitignore
```

> 说明：上游仓库 `lerobot/`（`huggingface/lerobot` @ `b07adcc5e`）与 `libfranka/`（`frankarobotics/libfranka` @ `0.21.3`）由 `.gitignore` 忽略，不直接嵌套进主仓库历史；通过 `scripts/setup_env.sh` 与 `patches/` 即可完整复现一致的源码和补丁状态。

---

## 系统与 Franka 环境配置

### 1. 硬件与系统要求

- **操作系统**：Ubuntu 22.04 LTS（Jammy）或 24.04 LTS（Noble），`x86_64`
- **Python**：`>= 3.12`
- **Franka 机器人**：Franka Research 3（FR3 System 建议 `>= 5.9.0`），FCI 已启用且机械臂处于解锁状态
- **网络**：主机通过有线网卡直连 FR3 控制箱（默认 IP `172.16.0.2`），建议独立千兆网口、关闭节能模式

### 2. 安装 `libfranka` 与实机实时环境

`lerobot_robot_franka` 依赖 `pylibfranka>=0.21.3,<0.22`（PyPI 预编译 wheel 已包含运行时依赖）：

- **方式 A：直接通过 PyPI 安装 `pylibfranka`（推荐）**
  ```bash
  pip install "pylibfranka>=0.21.3,<0.22"
  ```
- **方式 B：安装系统级 `libfranka` 或从源码编译（用于 C++ 探针 / 自定义开发）**
  ```bash
  # 若使用本地 .deb 包（Ubuntu 22.04）
  sudo dpkg -i libfranka_0.21.0_jammy_amd64.deb

  # 或安装源码编译依赖并从 libfranka/pylibfranka 编译
  sudo apt-get update
  sudo apt-get install -y build-essential cmake libeigen3-dev libpoco-dev python3-dev
  ```

> **⚠️ 关于控制模式与实时内核 (`PREEMPT_RT`)**：
> - **实机请保持 `control_mode="realtime"`（1000 Hz 实时插值控制）**：当前实测 `pylibfranka` 的 `async` 异步控制（`AsyncPositionControlHandler`）在实机上支持不完整，官方异步示例脚本也无法直接跑通（推测原因为当前 FR3 机械臂系统版本为 **5.9 / 9 系列**，而官方异步控制面向 **5.10+ / 10 系列**）。
> - `realtime=True` 建议主机安装 Linux `PREEMPT_RT` 实时内核并配置 `realtime` 用户组权限（`/etc/security/limits.conf` 中的 `rtprio`）；在非实时内核上做测试联调时可临时传 `--robot.realtime=false`（对应 `RealtimeConfig.kIgnore`），但**不建议切到 `control_mode=async`**。
>
> **⚠️ 关于 U-Arm 与机械臂对齐说明**：
> - 本插件采用**基于标定参考姿态的关节映射（`joint_offsets`）**，标准 `lerobot-teleoperate` 和 `lerobot-record` 在连接后**不会自动归位或大幅对齐**。
> - 每次启动实机遥操/采集前，需先确保 U-Arm 主臂与 FR3 处于标定参考姿态附近（主臂保持静止），再运行 `lerobot-uarm-init` 进行低速平滑对齐（默认上限 `0.2 rad/s`），对齐完成后再启动正式遥操或录制循环。

### 3. 串口与相机权限（U-Arm & RealSense）

```bash
# 赋予串口读写权限（配置后需重新登录生效）
sudo usermod -aG dialout "$USER"

# 检查 U-Arm 持久设备路径（推荐使用 by-id 而非易变的 /dev/ttyUSB*）
ls -l /dev/serial/by-id/
```

使用 Intel RealSense D435i 时，需确保 `librealsense2` udev 规则已配置，并接入 USB 3.0 端口。

---

## Python 环境与插件安装

### 方式一：一键脚本安装（推荐）

```bash
git clone <your-repo-url> VLA
cd VLA

# 1. 创建并激活 Python 3.12 Conda 环境
conda env create -f environment.yml
conda activate lerobot

# 2. 自动准备 LeRobot 0.7.1、应用本地补丁并安装 Franka / U-Arm 插件
bash scripts/setup_env.sh
```

### 方式二：手动分步安装

```bash
conda create -n lerobot python=3.12 -y
conda activate lerobot

# 1. 获取并修补 LeRobot 0.7.1
git clone https://github.com/huggingface/lerobot.git lerobot
git -C lerobot checkout b07adcc5e3ce42c26a248236dbb3571f84c28c43
git -C lerobot apply ../patches/lerobot-0.7.1-franka-teleop.patch  # 若在 VLA 根目录则用 patches/...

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

详细设计与接口边界请参阅 [lerobot_robot_franka/README.md](lerobot_robot_franka/README.md)。

### 1. 动作与观测空间

| 字段 | Action | Observation | 单位 / 格式 |
|---|---|---|---|
| `joint_1.pos` ~ `joint_7.pos` | 七关节绝对目标角 | 实测七关节角 | `rad` |
| `gripper.pos` | 两指总开口目标（`use_gripper=true`） | 最近一次实测总开口 | `m`（`0.0 ~ 0.08`） |
| `<camera_name>` | — | RGB 图像 `(H, W, 3)` | `uint8` |
| `<camera_name>_depth` | — | 深度图像 `(H, W, 1)` | 相机原生深度 |

### 2. 连接与状态检查

```bash
# 离线检查注册与数据结构（不连接实机）
lerobot-franka-check --features-only
lerobot-franka-check --mock --hold-current --seconds 2

# 实机只读检查（不启动控制器、不回零、不触发夹爪 homing）
lerobot-franka-check --robot-ip 172.16.0.2
lerobot-franka-check --robot-ip 172.16.0.2 --no-gripper

# 实机原位保持测试（需解锁且 FCI 开启，目标为当前实测关节角）
lerobot-franka-check --robot-ip 172.16.0.2 --hold-current --seconds 2
```

### 3. 官方键盘末端遥操作 (`keyboard_ee`)

需在本地 X11 桌面终端运行（依赖 `pynput`）：

```bash
lerobot-teleoperate \
  --robot.type=franka \
  --robot.robot_ip=172.16.0.2 \
  --robot.use_gripper=false \
  --teleop.type=keyboard_ee \
  --teleop.use_gripper=false \
  --fps=30
```

- 离线测试附加 `--robot.mock=true --teleop_time_s=10`。
- 键位映射（机器人基坐标系）：`←`/`→` (`+X`/`-X`)，`↑`/`↓` (`-Y`/`+Y`)，`右 Shift`/`左 Shift` (`+Z`/`-Z`)；启用夹爪时 `左 Ctrl` 关闭、`右 Ctrl` 打开。

### 4. Python API 示例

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

详细协议与参数说明请参阅 [lerobot_teleoperator_uarm/README.md](lerobot_teleoperator_uarm/README.md)。

### 1. 联调前快速 Mock 验证

```bash
# 仅软件主臂 + 软件 FR3（无硬件需求）
lerobot-teleoperate \
  --config_path=lerobot_teleoperator_uarm/examples/franka_mock.json

lerobot-record \
  --config_path=lerobot_teleoperator_uarm/examples/franka_mock_record.json
```

### 2. 实机完整遥操流程（7 关节 + 夹爪）

**步骤 1：检查 U-Arm 原始编码器读数（不释放扭矩、不保存校准）**

```bash
lerobot-uarm-check \
  --port=/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0 \
  --servo-ids=0,1,2,3,4,5,6,7 \
  --duration=5
```

记下夹爪在完全闭合与完全张开时的原始读数（如 `gripper_closed_raw=954`、`gripper_open_raw=1354`）。

**步骤 2：将主臂摆至中立姿态并保存软件零点**

```bash
lerobot-calibrate \
  --teleop.type=uarm \
  --teleop.id=uarm_fr3 \
  --teleop.port=/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0 \
  --teleop.servo_ids='[0,1,2,3,4,5,6]'
```

**步骤 3：读取当前 FR3 七关节角作为参考偏移 (`joint_offsets`)**

```bash
export FRANKA_NEUTRAL_JOINTS="$(python -P - <<'PY'
import json
from lerobot_robot_franka import FrankaRobot, FrankaRobotConfig
with FrankaRobot(FrankaRobotConfig(read_only=True, use_gripper=False)) as robot:
    print(json.dumps(robot.get_robot_state()['q']))
PY
)"
```

或直接使用配置文件（参见 [lerobot_teleoperator_uarm/examples/franka_real.json](lerobot_teleoperator_uarm/examples/franka_real.json) 与 [franka_real_record.json](lerobot_teleoperator_uarm/examples/franka_real_record.json)）。

**步骤 4：启动前慢速对齐（必须 / 强烈推荐）**

标准 `lerobot-teleoperate` 与 `lerobot-record` 不会在连接时自动对齐主从臂；如果 FR3 当前关节角与 U-Arm 映射目标存在偏差，直接开始遥操会引发安全报错或大幅跳变。  
确保 FCI 已开启、工作区清空且 **U-Arm 保持静止** 后，先运行 `lerobot-uarm-init`（默认以 `max_velocity=0.2 rad/s` 慢速将 FR3 对齐到当前已标定主臂位姿；对齐过程中若主臂发生晃动会自动中止）：

```bash
lerobot-uarm-init \
  --config_path=lerobot_teleoperator_uarm/examples/franka_real.json
```

对齐命令返回 `"status": "aligned"` 并安全断开后，再立即启动后续遥操或录制（启动前勿再大幅移动主臂）。

**步骤 5：启动遥操作**

```bash
lerobot-teleoperate \
  --config_path=lerobot_teleoperator_uarm/examples/franka_real.json
```

---

## RealSense 相机与数据集采集

### 1. 查找与测试相机

```bash
lerobot-find-cameras realsense
python outputs/realsense_d435i/test_camera.py
```

### 2. 使用 U-Arm + 双目 RealSense 采集数据集

项目已提供完整参考配置 [lerobot_teleoperator_uarm/examples/franka_real_record.json](lerobot_teleoperator_uarm/examples/franka_real_record.json)（含 `front` + `wrist` 相机、30 FPS、threshold 夹爪映射与 `realtime` 控制模式）：

```bash
# 先对齐初始姿态
lerobot-uarm-init \
  --config_path=lerobot_teleoperator_uarm/examples/franka_real_record.json

# 启动标准 LeRobot 数据集采集
lerobot-record \
  --config_path=lerobot_teleoperator_uarm/examples/franka_real_record.json
```

录制交互键位（若使用 `keyboard_ee`）：`n` 结束当前 episode，`r` 重录当前 episode，`q` 提前退出录制。  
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

## Robotics Agent 实验与单臂适配

在具身 Agent 框架（如 `agy robotics`）测试中，官方内置的 `fr3-duo-control` 针对的是 **双臂 FR3 Duo**（`left`/`right` 双臂 + Robotiq 2F-85 夹爪 + ZED Mini / D405），与本工作区的 **单臂 FR3 + Franka Hand + 双目 RealSense D435i** 硬件形态不同。因此本仓库保留了通用的感知/规划/伺服技能层，并将底层控制替换为自研单臂插件，核心改造如下：

1. **实机执行层替换（`Fr3DuoRobot` → `FrankaRobot`）**：
   - 不使用官方 `Fr3DuoRobot`，真机控制与状态/图像读取统一走本仓库的 [lerobot_robot_franka](lerobot_robot_franka)（`pylibfranka` 1000 Hz `realtime` 关节伺服 + Franka Hand 夹爪 + RealSense D435i）。
2. **单臂 MuJoCo 场景重构（`fr3_table_sim/`）**：
   - 使用 [fr3_table_sim/scene_builder.py](fr3_table_sim/scene_builder.py) 基于 MuJoCo Menagerie 的 `franka_fr3/fr3.xml` 与 `franka_emika_panda/hand.xml` 组装单臂 7-DoF（`fr3_joint1..7`）+ Franka Hand（`hand/actuator8`）+ 腕部/全局 D435i 工作台场景，替代双臂 `fr3_duo` MJCF；仿真闭环由单臂 `SimHarness` 驱动。
3. **复用通用感知与规划闭环**：
   - 上层直接复用构型无关模块：`rgb_localization`（射线-平面 3D 定位）、`motion_planner`（单臂 `RobotArmPlanner` + `Scene3D` 碰撞规划与 `render_scene_overlay`）、`ibvs`（腕部闭环视觉伺服）与 `workspace-calibration`（按需标定），仅将关节输入/输出与相机投影参数对接单臂 MJCF 或 `FrankaRobot`。
4. **Agent 自动识别单臂控制（`AGENTS.md` + Workspace Skill）**：
   - 工作区已内置 [AGENTS.md](AGENTS.md) 与专属技能 [.agents/skills/fr3-single-control/SKILL.md](.agents/skills/fr3-single-control/SKILL.md)（Antigravity 按项目优先级自动加载，覆盖双臂 `fr3-duo-control`），确保后续新开 Agent 会话自动调用 `lerobot_robot_franka` 与 `fr3_table_sim`。

### 仿真、标定与真机抓取评测脚本（`fr3_table_sim/`）

```bash
conda activate lerobot

# 1. 重建单臂工作台 MJCF 并运行 MuJoCo 仿真抓取验证
python fr3_table_sim/scene_builder.py
python fr3_table_sim/run_sim_pick_and_place.py

# 2. 标定前视 RealSense (420122071571) 外参并缓存到 fr3_table_sim/.robot_calibration.json
python fr3_table_sim/real_expand_calibration.py

# 3. 真机单次完整抓取放置（支持 --only all / red / chili）
python fr3_table_sim/real_pick_and_place.py --only all

# 4. 多轮真机测评（保存双路 1280x720@15 H.264 MP4、快照及分阶段作业耗时到 /media/young/D4782ECD782EAE642/video）
python fr3_table_sim/eval_20_trials.py --interactive --total 20
# 或指定单轮编号运行：
python fr3_table_sim/eval_20_trials.py --trial 1
```

> 说明：`eval_20_trials.py` 会记录每轮 `red_s`、`chili_s`、`task_s`（有效搬运耗时）、`cycle_s`（含回位周期）与 `elapsed_s`（含相机预热与视频封装总耗时），并在异常或完成后通过 `finally` 块自动恢复并发回 `TRUE_PARK_Q` 停放位。

---

## 测试与代码规范

在执行 `pytest` 时建议禁用无关插件自动加载（避免 ROS Humble 环境中的 `launch_testing` 冲突），并传入 `-P` 防止工作目录同名文件夹遮蔽已安装包：

```bash
conda activate lerobot

# Franka 插件全套单元测试
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -P -m pytest -q lerobot_robot_franka/tests

# U-Arm 插件全套单元测试
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -P -m pytest -q lerobot_teleoperator_uarm/tests

# Ruff 静态检查
python -m ruff check lerobot_robot_franka lerobot_teleoperator_uarm
```

---

## 安全与注意事项

1. **物理急停优先**：软件级超时看门狗（`command_timeout`）和异常停止依赖网络与机器人响应，**不能替代物理急停按钮（User Stop）**。
2. **禁止串口冲突**：运行 `lerobot-teleoperate` / `lerobot-record` / `lerobot-uarm-check` 时，请勿同时运行 ROS 中菱串口读取节点。
3. **启动前对齐**：标准 `lerobot-teleoperate` 与 `lerobot-record` 不会在连接后大幅自动回零；使用 U-Arm 主从映射前务必确认初始姿态一致或先执行 `lerobot-uarm-init`。
4. **本地测试与验证产物**：`dataset/`、`.vscode/`、`*.deb` 及实机采集图像默认由 `.gitignore` 忽略，请勿提交大体积二进制数据到 Git 仓库。
