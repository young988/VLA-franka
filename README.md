# 从零搭建 Franka FR3 + LeRobot 实验平台：VLA / RL / Robotics Agent 复现记录

[![Python 3.12+](https://img.shields.io/badge/python-3.12+-blue.svg)](https://www.python.org/downloads/)
[![LeRobot 0.7.1](https://img.shields.io/badge/lerobot-0.7.1-yellow.svg)](https://github.com/huggingface/lerobot)
[![pylibfranka 0.21.3](https://img.shields.io/badge/pylibfranka-0.21.3-orange.svg)](https://github.com/frankarobotics/libfranka)
[![Milestone](https://img.shields.io/badge/milestone-v0.1.0-brightgreen.svg)](#复现进度-to-do-list)

> 这是一份持续更新的个人 **Robot Learning 工程与算法复现记录**。  
> 目标是在单臂 **Franka Research 3 (FR3)** + **Franka Hand** + **U-Arm 主臂遥操作** + **双目 RealSense D435i** 这套真实硬件平台上，从零打通 **底层控制 → 数据采集 → 模型训练 / RL / Agent 编排 → 真机部署** 全链路，方便后续系统性对比 **IL / VLA / RL / Robotics Agent** 等不同技术路线。

---

## 为什么折腾这个仓库？

做机器人学习算法复现，最劝退的往往不是模型本身，而是前面那一段“硬件—驱动—框架—采集”的胶水工程：

- 官方自带的示例或框架（比如 ROS 节点、或面向双臂 `fr3_duo` 的套件）和手头这套 **单臂 FR3 + 中菱 U-Arm + D435i + LeRobot 0.7.1** 并不直接匹配；
- 为了后续能干净地同时做 **模仿学习（ACT / Diffusion）**、**VLA 微调（SmolVLA / Pi0 / GR00T）**、**强化学习（RL）** 以及 **具身 Agent（类似 `agy robotics` 的规划 + 视觉伺服工作流）**，决定先花精力把底层基础设施做成不依赖 ROS 的标准 LeRobot 插件，并把每一步踩过的坑和实操命令记成这份复现笔记。

---

## 复现进度 (To-Do List)

### Phase 1：底层硬件与 LeRobot 插件底座（2026-11-27 ~ 11-28，已完成 ✅，`v0.1.0`）

- [x] **Franka FR3 控制插件 (`lerobot_robot_franka`)**：基于官方 `pylibfranka >= 0.21.3` 实现 LeRobot `Robot` 接口，跑通 1000 Hz `realtime` 关节位置伺服、Franka Hand 抓取与进程隔离看门狗。
- [x] **U-Arm 主臂遥操插件 (`lerobot_teleoperator_uarm`)**：不依赖 ROS，直接串口读取中菱（及 Feetech/Mock），加上滤波、掉线保护与启动前慢速对齐工具 `lerobot-uarm-init`。
- [x] **LeRobot 0.7.1 框架适配补丁**：沉淀为 [patches/lerobot-0.7.1-franka-teleop.patch](patches/lerobot-0.7.1-franka-teleop.patch)，解决 `keyboard_ee` 映射、录制按键冲突和可选策略模块提前导入报错问题。
- [x] **双目相机与 MuJoCo 仿真场景**：跑通 `front` (`420122071571`) 与 `wrist` (`044322073013`) 两路 D435i，搭好单臂工作台 MuJoCo 场景 [fr3_table_sim/scene_builder.py](fr3_table_sim/scene_builder.py)。
- [x] **Agent 单臂专属约束**：配置 [AGENTS.md](AGENTS.md) 与 [.agents/skills/fr3-single-control/SKILL.md](.agents/skills/fr3-single-control/SKILL.md)，让具身 Agent 自动识别单臂 FR3 并调用自己的控制插件。

### Phase 2：真机遥操采集与数据管线（进行中 🚀）

- [ ] 固化 U-Arm + FR3 + 双目 D435i 实机标定与遥操作参数，跑顺连续多轮桌面抓取演示。
- [ ] 使用 `lerobot-record` 录制一批 Pick & Place 等基础任务数据集，并通过 `lerobot-replay` 与可视化工具检查帧率与动作对齐质量。
- [ ] 对齐真实采集数据与 `fr3_table_sim` 仿真评估基准。

### Phase 3：算法复现与多路线对比实验（规划中 📋）

- [ ] **模仿学习基线**：复现 ACT / Diffusion Policy，打通从本地数据集训练到 `lerobot-rollout` 真机推理。
- [ ] **VLA 模型微调**：接入并测试主流开源 VLA（如 SmolVLA、Pi0 / Pi0.5、GR00T 等），对比泛化性与推理延迟。
- [ ] **机器人强化学习（RL）**：探索离线到在线 RL / HIL-SERL 等人机介入训练。
- [ ] **Robotics Agent 对比测试**：复用 `rgb_localization` + `motion_planner` + `ibvs` 闭环，在单臂仿真与 FR3 实机上测试 Agent 方案并与端到端策略对比。

---

## 复现笔记与踩坑记录

### 坑 1：FR3 的异步控制（`async`）跑不通，最后切回 `realtime` 1000 Hz 插值

一开始尝试直接用 `libfranka` / `pylibfranka` 提供的 `AsyncPositionControlHandler` 做低频异步位置控制，这样 Python 侧不用自己维护 1000 Hz 循环。但实际测试下来有两个大问题：

1. `pylibfranka 0.21.3` 的 `variable-rate` 启动在 `maximum_joint_velocities` 为空时会直接校验报错（虽然注释写着可选），需要显式传入 FR3 标称速度上限 `[2.62, 2.62, 2.62, 2.62, 5.26, 4.18, 5.26]`；
2. 更关键的是，**当前实机上异步控制实现不完整**——不仅插件里遇到状态完成竞态和 `Unexpected reply to a Move command`，连官方的异步示例脚本在实机上也无法稳定跑通。

**排查结论**：推测是当前这台 FR3 控制箱系统版本还停留在 **5.9（9 系列）**，而官方这套 `AsyncPositionControlHandler` 主要是为 **5.10+（10 系列）** 准备的。  
**最终方案**：在 [lerobot_robot_franka/src/lerobot_robot_franka/backend.py](lerobot_robot_franka/src/lerobot_robot_franka/backend.py) 里把默认模式改为 **`control_mode="realtime"`**，在独立子进程中运行 **1000 Hz 实时关节位置插值控制**（`start_joint_position_control`），上层 LeRobot 依然按 30 Hz 喂目标即可。既避开了 Python GIL 对实时通信的干扰，也保证了实机运动平滑稳定。

---

### 坑 2：U-Arm 主从臂“不能开机直接连上就动”，必须先对齐

U-Arm（中菱串口）和 FR3 之间采用的是**基于参考姿态的关节映射**：

```text
joint = (raw_unwrapped - software_zero) * radians_per_tick * sign * scale + offset
```

实际测试中发现：标准 `lerobot-teleoperate` 和 `lerobot-record` 启动连接后**不会自动大幅归位或帮你把机械臂对齐到主臂**。如果重启后 FR3 当前关节角和 U-Arm 摆的位置差得比较多，直接进控制循环会触发大步长跳变保护甚至产生危险动作。

**最终方案**：
1. 每次开机遥操/采集前，先把 U-Arm 和 FR3 手动摆到标定时记录的参考姿态附近，保持主臂静止；
2. 单独运行一次我们写的 [lerobot-uarm-init](lerobot_teleoperator_uarm/lerobot_teleoperator_uarm/init.py)（默认限制最大关节速度 `0.2 rad/s`，先连续采样确认主臂未晃动，再平滑把 FR3 移动到映射位姿；过程中主臂一旦晃动立即中止）；
3. 看到输出 `"status": "aligned"` 并安全断开后，再起标准 `lerobot-teleoperate` 或 `lerobot-record`。

---

### 坑 3：改写 LeRobot 0.7.1 原生 CLI 钩子（`patches/` 的由来）

为了不自己魔改一套脱离 LeRobot 生态的采集脚本，我们尽量保持用官方标准命令 `lerobot-teleoperate`、`lerobot-record`、`lerobot-replay`。但在对接过程中还是不得不对上游 `lerobot 0.7.1` 做了几处最小化补丁（全部导出在 [patches/lerobot-0.7.1-franka-teleop.patch](patches/lerobot-0.7.1-franka-teleop.patch)）：

- **自动 processor 钩子**：在 `Robot` 基类增加了 `make_teleop_action_processor` 和 `prepare_teleoperation`，让 `keyboard_ee` 键盘末端平移能自动通过实测 Jacobian 微分 IK 转成 FR3 七关节角，保证录制存下来的是统一关节目标，可以直接喂给回放和策略训练；
- **录制按键冲突修复**：`KeyboardEndEffectorTeleop` 用左右方向键控制末端 `+X/-X`，但 `lerobot-record` 默认也拿左右方向键切 episode，导致一按方向键就结束录制；补丁里在检测到 `keyboard_ee` 时自动切换录制控制键为 `n`（下一条）/ `r`（重录）/ `q`（退出）；
- **延迟导入策略依赖**：把 `g05` 和 `wall_oss_05` 改成 `__getattr__` 懒加载，避免纯采集数据时因为没装这两个可选模型包直接 import 崩溃。

---

### 坑 4：为什么 Robotics Agent 路线没用官方 `fr3_duo`，以及感知/伺服是怎么做的？

在尝试类似 `agy robotics` 的 Agent 编排路线时，发现官方内置的 `fr3-duo-control` 是写死给 **双臂 FR3 Duo + Robotiq 2F-85 + ZED Mini / D405** 的，跟手头的**单臂 FR3 + Franka Hand + 双目 D435i**完全对不上。所以做了一套单臂适配：

1. **控制层替换**：实机直接对接自己的 `lerobot_robot_franka.FrankaRobot`；仿真用 [fr3_table_sim/scene_builder.py](fr3_table_sim/scene_builder.py) 从 Menagerie 的单臂 FR3 + Franka Hand 组装单臂工作台场景。
2. **让 Agent 自动认路**：把硬件约束和接口模板写进了 [AGENTS.md](AGENTS.md) 和工作区 Skill [.agents/skills/fr3-single-control/SKILL.md](.agents/skills/fr3-single-control/SKILL.md)，以后新开对话不用每次反复强调“我是单臂、别用 `fr3_duo`、要用 `realtime` 模式”。
3. **关于感知、标定与 IBVS 的笔记**：
   - **免标定板轻标定**：外置 `front` 相机通过 4 个非共线指尖点做平面单应性（或 5 点 `solvePnP` 求 `T_base_cam`），并用 `border_fingerprint` 检测三脚架有没有被碰偏；
   - **运行时感知**：当前实测脚本主要走 **Agent 离线看图确认外观 + 运行时 OpenCV HSV 分割 + `ray_plane_contour_pose` 几何反投影**（未调在线大模型，零网络延迟；若配置 `GEMINI_API_KEY` 也可切到 VLM 在线出框）；
   - **IBVS 视觉伺服**：到达物体上方悬停位后，用腕部 `wrist` 相机做近距离闭环修正（`Ibvs.ray_plane_contour_pose`），把外置相机视角或标定带来的 1~3 cm 误差在抓取前拉回 `< 2 mm`。

---

## 仓库结构

```text
VLA/
├── lerobot_robot_franka/               # Franka FR3 LeRobot Robot 插件 (--robot.type=franka)
│   ├── src/lerobot_robot_franka/       # 1 kHz realtime / async 后端、夹爪进程、微分 IK、检查 CLI
│   ├── examples/                       # pylibfranka 探针与 mock 录制脚本
│   ├── tests/ & validation/            # 单元测试与实机验证原始记录
│   └── README.md                       # Franka 插件完整技术文档
├── lerobot_teleoperator_uarm/          # U-Arm LeRobot Teleoperator 插件 (--teleop.type=uarm)
│   ├── lerobot_teleoperator_uarm/      # 中菱/Feetech/Mock 读取、滤波、诊断与对齐 CLI
│   ├── examples/ & calibration/        # 真机/Mock JSON 配置及参考零位记录
│   ├── tests/ & validation/            # 单元测试与探针记录
│   └── README.md                       # U-Arm 插件完整技术文档
├── fr3_table_sim/                      # 单臂 FR3 工作台 MuJoCo 仿真与 Agent 实机验证脚本
│   └── scene_builder.py                # 单臂 FR3 + Franka Hand + 双目 D435i MJCF 场景构建
├── patches/
│   └── lerobot-0.7.1-franka-teleop.patch  # LeRobot 0.7.1 本地框架修改补丁
├── scripts/setup_env.sh                # 一键拉取 LeRobot、打补丁并安装插件脚本
├── outputs/realsense_d435i/test_camera.py # D435i 双流相机冒烟测试
├── .agents/skills/fr3-single-control/  # 单臂 FR3 专属 Agent Skill
├── AGENTS.md                           # Agent 工作区全局约束
├── environment.yml                     # Conda Python 3.12 环境定义
└── .gitignore
```

> 注：`lerobot/`（`huggingface/lerobot` @ `b07adcc5e`）、`libfranka/`（`frankarobotics/libfranka` @ `0.21.3`）、本地录制数据集 `dataset/`、`.vscode/` 及 `.deb` 包均由 `.gitignore` 忽略，保持主仓库轻量。

---

## 复现操作手册 (Quick Start)

### 1. 系统与硬件前置

- **系统与硬件**：Ubuntu 22.04 / 24.04 (`x86_64`)，Python `>= 3.12`，Franka FR3（网口直连 `172.16.0.2`，FCI 开启且已解锁）。
- **实时内核 (`PREEMPT_RT`)**：由于实机需要跑 1000 Hz `realtime` 控制，建议主机安装 `PREEMPT_RT` 内核并配置 `realtime` 用户组 `rtprio` 权限（纯非实时系统调试可临时加 `--robot.realtime=false`）。
- **`libfranka` / `pylibfranka`**：
  ```bash
  pip install "pylibfranka>=0.21.3,<0.22"
  # 若需本地 C++ 探针/deb（Ubuntu 22.04）: sudo dpkg -i libfranka_0.21.0_jammy_amd64.deb
  ```
- **串口权限**：
  ```bash
  sudo usermod -aG dialout "$USER"  # 生效需重新登录
  ls -l /dev/serial/by-id/          # 确认 U-Arm 串口设备路径
  ```

### 2. 环境与插件安装

```bash
git clone <your-repo-url> VLA && cd VLA

# 创建 Python 3.12 环境并一键初始化 LeRobot + 补丁 + 两个自定义插件
conda env create -f environment.yml
conda activate lerobot
bash scripts/setup_env.sh
```

验证安装是否成功：

```bash
python -P -c 'import lerobot, lerobot_robot_franka, lerobot_teleoperator_uarm; print(lerobot.__file__)'
lerobot-franka-check --features-only
lerobot-uarm-check --mock --duration=2
```

### 3. 常用运行命令速查

#### A. Franka 状态检查与键盘遥操（`keyboard_ee`）

```bash
# 实机只读状态检查（不动机械臂、不归零夹爪）
lerobot-franka-check --robot-ip 172.16.0.2

# 实机 2 秒原位保持测试
lerobot-franka-check --robot-ip 172.16.0.2 --hold-current --seconds 2

# 键盘末端平移遥操（需在本地 X11 桌面终端运行；离线加 --robot.mock=true）
lerobot-teleoperate \
  --robot.type=franka --robot.robot_ip=172.16.0.2 --robot.use_gripper=false \
  --teleop.type=keyboard_ee --teleop.use_gripper=false --fps=30
```

#### B. U-Arm 诊断、校准与真机遥操

```bash
# 1. Mock 无硬件快速联调
lerobot-teleoperate --config_path=lerobot_teleoperator_uarm/examples/franka_mock.json
lerobot-record --config_path=lerobot_teleoperator_uarm/examples/franka_mock_record.json

# 2. 检查实机 U-Arm 编码器与夹爪端点（ID 0..6 关节，ID 7 夹爪）
lerobot-uarm-check \
  --port=/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0 \
  --servo-ids=0,1,2,3,4,5,6,7 --duration=5

# 3. 校准主臂零点（先将主臂摆至中立姿态）
lerobot-calibrate \
  --teleop.type=uarm --teleop.id=uarm_fr3 \
  --teleop.port=/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0 \
  --teleop.servo_ids='[0,1,2,3,4,5,6]'

# 4. 每次启动遥操前先慢速安全对齐（主臂保持静止）
lerobot-uarm-init --config_path=lerobot_teleoperator_uarm/examples/franka_real.json

# 5. 启动遥操作
lerobot-teleoperate --config_path=lerobot_teleoperator_uarm/examples/franka_real.json
```

#### C. 双目 RealSense 相机与数据集采集/回放

```bash
# 检查相机设备与烟雾测试
lerobot-find-cameras realsense
python outputs/realsense_d435i/test_camera.py

# 使用 U-Arm + 双目 D435i 录制数据集（先对齐，再录制）
lerobot-uarm-init --config_path=lerobot_teleoperator_uarm/examples/franka_real_record.json
lerobot-record --config_path=lerobot_teleoperator_uarm/examples/franka_real_record.json

# 回放第 0 条 episode
lerobot-replay \
  --robot.type=franka --robot.robot_ip=172.16.0.2 --robot.use_gripper=true \
  --dataset.repo_id=local/franka_pick_place \
  --dataset.root=/home/young/VLA/dataset/franka/pick_place \
  --dataset.episode=0
```

---

## 单元测试与代码检查

> 注：如果环境里同时装了 ROS Humble，运行 `pytest` 建议加上 `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1` 避免 `launch_testing` 插件冲突，并传 `-P` 防止当前目录同名包遮蔽已安装模块。另外在较慢的冷启动环境下，`ArmBackend` 子进程导入 `lerobot` + `torch` 耗时可能超过默认 `connection_timeout=10.0`，实机配置建议设为 `15.0` 以上。

```bash
conda activate lerobot
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -P -m pytest -q lerobot_robot_franka/tests
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -P -m pytest -q lerobot_teleoperator_uarm/tests
python -m ruff check lerobot_robot_franka lerobot_teleoperator_uarm
```

---

## 更多参考文档

- [lerobot_robot_franka/README.md](lerobot_robot_franka/README.md) — Franka 插件接口契约、控制边界与历史实机验证记录
- [lerobot_teleoperator_uarm/README.md](lerobot_teleoperator_uarm/README.md) — U-Arm 串口协议、滤波/跳变保护与详细映射说明
- [AGENTS.md](AGENTS.md) & [.agents/skills/fr3-single-control/SKILL.md](.agents/skills/fr3-single-control/SKILL.md) — 单臂 FR3 Agent 调用规范
