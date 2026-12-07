# 操作手册

以下命令从仓库根目录执行。首次操作真机前先阅读 [单臂控制规范](../.agents/skills/fr3-single-control/SKILL.md)。

## 目录

- [系统与硬件配置](#系统与硬件配置)
- [Python 环境与插件安装](#python-环境与插件安装)
- [Franka 插件使用 (`lerobot_robot_franka`)](#franka-插件使用-lerobot_robot_franka)
- [U-Arm 遥操插件使用 (`lerobot_teleoperator_uarm`)](#u-arm-遥操插件使用-lerobot_teleoperator_uarm)
- [RealSense 相机与数据集采集](#realsense-相机与数据集采集)
- [常用调试指令速查](#常用调试指令速查)
  - [5. 模型推理部署（`rollout`）](#5-模型推理部署rollout)
- [Robotics 插件测试](#robotics-插件测试)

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

conda env create -f configs/environment.yml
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

本插件基于 `pylibfranka` 开发，并按照 LeRobot 第三方硬件插件规范（`--robot.type=franka`）实现，详细设计与参数说明请参阅 [lerobot_robot_franka/README.md](../lerobot_robot_franka/README.md)。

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

本插件按照 LeRobot 第三方硬件插件规范（`--teleop.type=uarm`）实现主从遥操作，详细参数说明请参阅 [lerobot_teleoperator_uarm/README.md](../lerobot_teleoperator_uarm/README.md)。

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
lerobot-franka-check --robot-ip 172.16.0.2
```

- **U-Arm 标定结果存放位置与格式**：默认保存在 `~/.cache/huggingface/lerobot/calibration/teleoperators/uarm/<teleop.id>.json`（也可通过 `calibration_dir` 指定目录，例如 [uarm_fr3_reference_2026_11_27_01.json](../lerobot_teleoperator_uarm/calibration/franka_reference_2026-11-27_01/uarm_fr3_reference_2026_11_27_01.json)），记录每个关节的原始编码器零点 `homing_offset`：
  ```json
  {
    "joint_1.pos": { "id": 0, "drive_mode": 0, "homing_offset": 1238, "range_min": 500, "range_max": 2500 },
    "joint_2.pos": { "id": 1, "drive_mode": 0, "homing_offset": 930,  "range_min": 500, "range_max": 2500 }
  }
  ```
- **两边映射配置与使用方式**：将上面读到的 FR3 `q` 填入配置文件（如 [franka_real.json](../configs/teleop/franka_real.json)）的 `teleop.joint_offsets`，并指定 `teleop.id` 与 `teleop.calibration_dir`：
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
  --config_path=configs/teleop/franka_real.json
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

项目已提供完整参考配置 [configs/teleop/franka_real_record.json](../configs/teleop/franka_real_record.json)（含 `front` + `wrist` 相机、30 FPS、threshold 夹爪映射与 `realtime` 控制模式）：

```bash
# 先对齐初始姿态
lerobot-uarm-init \
  --config_path=configs/teleop/franka_real_record.json

# 启动标准 LeRobot 数据集采集
lerobot-record \
  --config_path=configs/teleop/franka_real_record.json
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
lerobot-uarm-init --config_path=configs/teleop/franka_real_record.json
```

### 2. 遥操作（`teleoperate`）

```bash
lerobot-teleoperate \
  --config_path=configs/teleop/franka_real.json
```

### 3. 数据集录制（`record`）

```bash
lerobot-record \
  --config_path=configs/teleop/franka_real_record.json
```

### 4. 模型训练（`train`）

- **SmolVLA LoRA 微调**（详见 [scripts/train_smolvla_red_cube_lora.sh](../scripts/train_smolvla_red_cube_lora.sh)）：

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

#### 5.1 默认关节刚度、速度与安全参数

FR3 rollout、U-Arm 遥操作和录制共用 `FrankaRobotConfig` 的默认 J1–J7 关节刚度 `[600, 600, 600, 600, 250, 150, 50] N·m/rad`。阻尼由 FR3 内置控制器确定。可通过 `--robot.joint_impedance` 传入七轴刚度覆盖此默认值。

三个入口也共用碰撞阈值。关节力矩七轴各 `100 N·m`，末端平移三轴各 `100 N`、旋转三轴各 `100 N·m`。

实时模式的命令轨迹默认使用 `1.5 rad/s²` 的逐关节加速度上限。可通过 `--robot.maximum_joint_acceleration` 覆盖，或在 JSON 的 `robot` 对象内设置 `maximum_joint_acceleration`。上面的 U-Arm 遥操作与录制配置均使用 `4.0 rad/s²`。

默认 J1–J7 关节速度上限为 `[0.6, 0.6, 0.6, 0.6, 1.2, 0.6, 1.2] rad/s`，可通过 `--robot.maximum_joint_velocities` 覆盖。上面的 U-Arm 遥操作与录制配置使用 FR3 标称速度上限。

`lerobot-rollout --robot.type=franka` 单独采用七轴统一 `45°/s`（约 `0.785 rad/s`）的默认速度上限，并使用 `4.0 rad/s²` 的加速度上限。速度参考 Antigravity FR3 Duo 控制代码允许的最高软件档，机器人仍执行自身的位置相关速度限制。命令行或配置文件中显式指定的 `robot.maximum_joint_velocities`、`robot.maximum_joint_acceleration` 优先；U-Arm 遥操作与录制继续使用 FR3 标称速度上限。

`--robot.type=franka` 会加载工作台默认配置，包括 FR3 地址 `172.16.0.2`、实时控制、夹爪以及 `front` 和 `wrist` 两路 `640×480 @ 30 FPS` 的 RealSense RGB 图像。

#### 5.2 ACT 与 DAgger 接管部署

```bash
# ACT 自主评测
lerobot-rollout \
  --strategy.type=episodic \
  --policy.path=/home/young/VLA/outputs/train/act_ep150_dagger_r3/pretrained_model \
  --robot.type=franka \
  --task="Pick up the tape and place it in the box" \
  --duration=60 \
  --dataset.num_episodes=50 \
  --dataset.reset_time_s=30 \
  --dataset.root=/media/young/D4782ECD782EAE642/rollout_dataset/act_ep150_dagger_r3_2 \
  --dataset.repo_id=local/rollout_pick_place_plastic_bottle_act \
  --dataset.push_to_hub=false \
  --dataset.streaming_encoding=true \
  --dataset.rgb_encoder.vcodec=h264

# ACT + U-Arm DAgger 人工纠正采集
lerobot-rollout \
  --strategy.type=dagger \
  --strategy.record_autonomous=false \
  --policy.path=/home/young/VLA/outputs/train/act_ep150_dagger_r2/pretrained_model \
  --robot.type=franka \
  --teleop.type=uarm \
  --teleop.id=uarm_fr3_reference_2026_11_27_01 \
  --teleop.port=/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0 \
  --teleop.backend=zhonglin \
  --teleop.calibration_dir=/home/young/VLA/lerobot_teleoperator_uarm/calibration/franka_reference_2026-11-27_01 \
  --teleop.servo_ids='[0, 1, 2, 3, 4, 5, 6]' \
  --teleop.joint_signs='[1, 1, 1, -1, 1, 1, 1]' \
  --teleop.joint_offsets='[-0.027048571035265923, -1.2089327573776245, -0.008645793423056602, -2.87705659866333, -0.06144280359148979, 2.4985125064849854, 0.8869326710700989]' \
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

#### 5.3 SmolVLA 部署

```bash
lerobot-rollout \
  --strategy.type=episodic \
  --policy.path=/home/young/VLA/outputs/train/smolvla_full_finetune_ep150/pretrained_model \
  --rename_map='{"observation.images.front": "observation.images.camera1", "observation.images.wrist": "observation.images.camera2"}' \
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

#### 5.4 π0 / π0.5 远程推理（Zenoh + RTC）

当训练好的 π0 / π0.5 模型位于远程 GPU 服务器，本地工作站仅负责 FR3 机械臂控制、RealSense 采集与数据录制时，通过 LeRobot 内置 `remote_inference`（Zenoh + msgpack）拆分推理与控制：

1. **两端安装远程推理依赖**：
   ```bash
   # 远程 GPU 服务器
   source /root/autodl-tmp/vla/lerobot-pi0/bin/activate
   pip install "eclipse-zenoh>=1.9.0,<1.11.0" "msgpack>=1.1.0,<2.0.0"

   # 本地工作站
   conda activate lerobot
   pip install "eclipse-zenoh>=1.9.0,<1.11.0" "msgpack>=1.1.0,<2.0.0"
   ```

2. **三杯叠放任务服务端配置与启动**：
   - 微调实验目录：`/root/autodl-tmp/vla/experiments/pi05-three-cups-stack`（`three_cups_stack` 50 回合、45,426 帧，训练 14,196 步、batch 16、bf16、seed 1000，输出 50 步动作，包含 `front`/`wrist` 双相机及 8 维状态和动作特征）。
   - 部署模板为 [`configs/remote_inference/pi05_fr3_server.yaml`](../configs/remote_inference/pi05_fr3_server.yaml)，远端实际配置位于 `/root/autodl-tmp/vla/pi05_three_cups_fr3_server.yaml`（`model.repo_or_path` 为 `.../checkpoints/014196/pretrained_model`，`deployment: fr3_pi05`，`semantics: fr3-rad-gripper-meters-v1`，监听 `tcp/127.0.0.1:7447`）。
   ```bash
   nohup /root/autodl-tmp/vla/lerobot-pi0/bin/lerobot-policy-server \
     --config_path=/root/autodl-tmp/vla/pi05_three_cups_fr3_server.yaml \
     > /root/autodl-tmp/vla/pi05_three_cups_server.log 2>&1 &
   tail -f /root/autodl-tmp/vla/pi05_three_cups_server.log
   ```
   > 等待日志出现 `Policy server ready` 后再连本地客户端；若需退回普通 `chunk` 模式，服务端改用 `supported_modes: [chunk]`，本地改为 `--inference.mode=chunk --inference.chunk_merge=append --inference.refill_seconds=1.2`。

3. **本地 SSH 端口转发 + `lerobot-rollout`**：
   ```bash
   # 本地终端 1：建立 7447 端口转发
   ssh -N -C -o ServerAliveInterval=30 \
     -L 127.0.0.1:7447:127.0.0.1:7447 \
     -p 14647 root@connect.westb.seetacloud.com

   # 本地终端 2：启动真机 rollout（无需 --policy.path）
   conda activate lerobot
   lerobot-rollout \
     --strategy.type=episodic \
     --inference.type=remote \
     --inference.endpoint=tcp/127.0.0.1:7447 \
     --inference.deployment=fr3_pi05 \
     --inference.mode=rtc_guided \
     --inference.semantics=fr3-rad-gripper-meters-v1 \
     --inference.refill_seconds=0.9 \
     --inference.action_starvation_grace_s=3.0 \
     --inference.max_observation_age_s=12.0 \
     --inference.action_timeout_s=10.0 \
     --inference.encoding=jpeg \
     --robot.type=franka \
     --robot.control_mode=realtime \
     --robot.connection_timeout=15.0 \
     --fps=30 \
     --task="Stack three cups and put them in the box" \
     --duration=90 \
     --dataset.num_episodes=50 \
     --dataset.reset_time_s=20 \
     --dataset.repo_id=local/rollout_pi05_three_cups_stack \
     --dataset.root=/media/young/D4782ECD782EAE642/rollout_dataset/pi05_three_cups_stack_recapr1 \
     --dataset.push_to_hub=false \
     --dataset.streaming_encoding=true \
     --dataset.rgb_encoder.vcodec=h264
   ```
   > `--robot.control_mode=realtime` 是 FR3 的 1 kHz 关节伺服控制；`--inference.mode=rtc_guided` 是策略推理模式。自写 `FrankaRobot` 脚本需加 `if __name__ == "__main__":` 并保持 `connection_timeout >= 15.0`。

#### 5.5 π0.5 RECAP 人类干预采集与数据清洗

保持远程推理服务和 SSH 隧道运行，对齐期间保持 U-Arm 静止：

```bash
conda activate lerobot
lerobot-uarm-init --config_path=configs/teleop/franka_real.json && \
lerobot-rollout \
  --strategy.type=dagger \
  --strategy.record_autonomous=true \
  --inference.type=remote \
  --inference.deployment=fr3_pi05 \
  --inference.mode=rtc_guided \
  --inference.semantics=fr3-rad-gripper-meters-v1 \
  --inference.refill_seconds=0.9 \
  --inference.action_starvation_grace_s=3.0 \
  --inference.max_observation_age_s=12.0 \
  --inference.action_timeout_s=10.0 \
  --inference.encoding=jpeg \
  --robot.type=franka \
  --teleop.type=uarm \
  --teleop.id=uarm_fr3_reference_2026_11_27_01 \
  --teleop.port=/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0 \
  --teleop.calibration_dir=lerobot_teleoperator_uarm/calibration/franka_reference_2026-11-27_01 \
  --teleop.joint_signs='[1,1,1,-1,1,1,1]' \
  --teleop.joint_offsets='[-0.027048571035265923,-1.2089327573776245,-0.008645793423056602,-2.87705659866333,-0.06144280359148979,2.4985125064849854,0.8869326710700989]' \
  --teleop.gripper_servo_id=7 \
  --teleop.gripper_closed_raw=954 \
  --teleop.gripper_open_raw=1354 \
  --teleop.gripper_output_open=0.08 \
  --teleop.gripper_mode=threshold \
  --task="Stack three cups and put them in the box" \
  --dataset.repo_id=local/pi05_three_cups_stack_recap_r1 \
  --dataset.root=/media/young/D4782ECD782EAE642/rollout_dataset/pi05_three_cups_stack_recap_r1 \
  --dataset.push_to_hub=false \
  --dataset.rgb_encoder.vcodec=h264
```

> 若服务端加载 RECAP CFG 模型并启用正优势条件分支，`--task` 需使用 YAML 双引号格式（避免真实换行被 `draccus` 的 `yaml.load` 误判为映射语法，最终传入模型的字符串不含双引号）：
> ```bash
> --task='"Stack three cups and put them in the box\nAdvantage: positive"'
> ```

需要纠正时按 `Space` 暂停策略，再按 `Tab` 开始人工接管；再次按 `Tab` 结束接管并保存。按 `←` 丢弃上次保存后新增的帧并返回初始位置；按 `→` 恢复自主运行。

结束录制后，使用 `scripts/prepare_recap.py` 划分任务回合并清洗接管边界静止帧：

```bash
rollout_root=/media/young/D4782ECD782EAE642/rollout_dataset/pi05_three_cups_stack_recap_r1
python scripts/prepare_recap.py "$rollout_root" --detect-home trials.csv
python scripts/prepare_recap.py "$rollout_root" --trials trials.csv
python scripts/prepare_recap.py "$rollout_root" --trials trials.csv --output "${rollout_root}_clean"
```

#### 5.6 RTC 参数与卡顿排查

| 参数 | 当前远程值 | 作用 |
|---|---:|---|
| `action_fps` | 30 Hz | 每个策略动作间隔约 33 ms；模型输出 50 步，整批约 1.67 秒。 |
| `rtc.mode` | `guided` | 新预测利用上一批尚未执行的动作作连续性引导；无需 RTC 专门训练的权重。 |
| `execution_horizon` | 25 步 | 最多对新旧批次约 0.83 秒的重叠部分施加引导；若请求往返超过 25 步，可能跳过全部引导区。 |
| `prefix_attention_schedule` | `EXP` | 新预测开头更重视旧动作，后续引导逐渐减弱。 |
| `max_guidance_weight` | 10.0 | 限制引导修正的最大强度。 |
| `warmup_calls` | 2 | 服务启动时进行两次预热推理。 |
| `action_deadline_s` / `idle_timeout_s` | 5 / 10 秒 | 分别约束服务端动作请求和客户端失联后的会话清理。 |

- 若往返耗时接近或超过 `0.833 s`，可配套调大远程 `--execution.rtc.execution_horizon=36` 与本地 `--inference.refill_seconds=1.2`。
- 若出现 `Remote action starvation` 或动作保持，优先检查完整往返耗时、`estimated submission headroom`、`waits/resumes` 与服务端日志。
- `Right arrow` 会提前结束当前 episode 并复位；边采集边用 H.264 编码（`--dataset.streaming_encoding=true --dataset.rgb_encoder.vcodec=h264`）可缩短 `save_episode()` 等待时间。

#### 5.7 π0.5 RECAP 离线 RL 训练（RLinf 框架）

使用 RLinf 离线 RL 流水线对 `pi05-three-cups-stack` 做 RECAP 迭代，代码补丁归档于 [`patches/rlinf-fr3-recap.patch`](../patches/rlinf-fr3-recap.patch)（新增 `fr3_joint` 数据键映射并修复 LeRobot OpenPI SigLIP `vision_tower` 权重前缀兼容）。

- **远端代码与环境**：仓库位于 `/root/autodl-tmp/vla/RLinf`；Step 1–3 使用 `/root/rlinf-recap-py312/bin/python`，Step 4 使用 `/root/rlinf-cfg-py312/bin/python`。
- **数据集与基座权重**：
  - SFT 示教（50 条、45,426 帧）：`/root/autodl-tmp/vla/datasets/three_cups_stack_recap_sft`
  - 首轮 Rollout（20 条、14,335 帧，6 成功 / 14 失败）：`/root/autodl-tmp/vla/datasets/pi05_three_cups_stack_rollout_recap`
  - Value 基座：`/root/autodl-tmp/vla/recap_models/siglip2-so400m-patch14-224` 与 `/root/autodl-tmp/vla/recap_models/gemma-3-270m`
- **四步执行指令与产物**：

```bash
cd /root/autodl-tmp/vla/RLinf

# Step 1：计算 Monte-Carlo 回报（产出 meta/returns_three_cups_r1.parquet）
/root/rlinf-recap-py312/bin/python examples/offline_rl/advantage_labeling/recap/process/compute_returns.py \
  --config-path /root/autodl-tmp/vla/RLinf/examples/offline_rl/config \
  --config-name recap_three_cups_compute_returns

# Step 2：训练 Value Critic 模型（权重保存至 /root/autodl-tmp/vla/recap_runs/three_cups_value_r1）
PATH="/root/rlinf-recap-py312/bin:$PATH" \
  bash examples/offline_rl/advantage_labeling/recap/run_value_sft.sh recap_three_cups_value_r1

# Step 3：计算 Advantage 标签（advantage_tag: three_cups_r1_v2000_q30）
/root/rlinf-recap-py312/bin/python examples/offline_rl/advantage_labeling/recap/process/compute_advantages.py \
  --config-path /root/autodl-tmp/vla/RLinf/examples/offline_rl/config \
  --config-name recap_three_cups_advantages_r1

# Step 4：CFG-RL 策略优化（467 步，checkpoint 保存至 /root/autodl-tmp/vla/recap_runs/three_cups_cfg_r1/checkpoints/global_step_467）
PATH="/root/rlinf-cfg-py312/bin:$PATH" REPO_PATH=/root/autodl-tmp/vla/RLinf \
  bash examples/offline_rl/policy_optimization/cfg_rl/run_cfg_rl.sh cfg_rl_three_cups_r1
```

#### 5.8 HIL-SERL 在线强化学习与常用辅助工具（回 Home / 回放）

##### HIL-SERL 在线强化学习（`FR3 + 键盘 3-DoF`）

采用 LeRobot 原版 **3-DoF 平移 + 离散夹爪**（`10 Hz`，`[dx, dy, dz, discrete_gripper]`，无人工关节限位）+ `microsoft/resnet-18` 视觉奖励分类器（仅 `front` 视角）+ `keyboard_ee` 键盘锁存接管：

- **配置文件**：[`configs/hilserl/franka_hilserl_record.json`](../configs/hilserl/franka_hilserl_record.json) 与 [`configs/hilserl/franka_hilserl_sac_train.json`](../configs/hilserl/franka_hilserl_sac_train.json)。
- **关键实现细节**：
  - **策略与动作维度**：`output_features.action.shape: [3]` 配合 `num_discrete_actions: 3`，`GaussianActorPolicy.select_action()` 会在 3 维连续平移后自动拼接 1 维离散夹爪动作，输出 4 维动作；`observation.state` 为 8 维。
  - **竖直朝下复位与 IK 保持**：`fixed_reset_joint_positions` 为 `[0.0543, -0.6418, -0.0483, -2.6249, -0.0316, 1.9835, 0.8137, 0.08]`（末端 `[0.35, 0.0, 0.45]` 竖直朝下），并在 [`gym_manipulator.py`](../lerobot/src/lerobot/rl/gym_manipulator.py#L775-L779) 固定 `FrankaKinematics(..., natural_tabletop_posture=False)`，防止 IK 按高度插值把夹爪掰斜。
  - **图像预处理**：`front` 先按 `[180, 200, 205, 360]`（`top, left, height, width`）裁剪桌面工作区，再与 `wrist` 一并缩放到 `128×128`。
  - **键盘连续移动与锁存接管**：[`teleop_keyboard.py`](../lerobot/src/lerobot/teleoperators/keyboard/teleop_keyboard.py#L160-L290) 移除每帧 `current_pressed.clear()` 以支持长按 10 Hz 连续移动；按下任意移动/夹爪键自动锁存接管（`_latched_intervention = True`），松手换方向期间 FR3 原地保持，[`actor.py`](../lerobot/src/lerobot/rl/actor.py#L387-L410) 与 `gym_manipulator.py` 自动跳过静止空帧不写入 Replay Buffer / 数据集；按 `Space` 交还策略自主控制。
  - **训练与数据落盘修复**：Reward Classifier 移除 CNN `with torch.no_grad():` 使 `SpatialLearnedEmbeddings` 正常更新；`learner.py` / `buffer.py` 在缺失 `dataset_offline` 时回退 `make_dataset(cfg)` 并原子保存；`gym_manipulator.py` 在 `finally` 中强制调用 `dataset.finalize()` 写全 Parquet 尾块。

```bash
conda activate lerobot

# 1. 采集 3-DoF HIL-SERL 演示数据（默认写至 /home/young/VLA/dataset/franka/hilserl_ee3d_demos）
HF_HUB_OFFLINE=1 python -m lerobot.rl.gym_manipulator \
  --config_path=configs/hilserl/franka_hilserl_record.json

# 2. 训练视觉奖励分类器（自动读取数据集 total_episodes 划分训练/留出验证）
HF_HUB_OFFLINE=1 python -P fr3_table_sim/train_franka_reward_classifier.py \
  --ds-root=/home/young/VLA/dataset/franka/hilserl_ee3d_demos \
  --repo-id=local/franka_hilserl_ee3d_15

# 3. 回竖直朝下 Home 位并启动 Learner + Actor
lerobot-franka-home --robot-ip 172.16.0.2 --max-velocity 0.2 --keep-gripper \
  --joints '[0.0543, -0.6418, -0.0483, -2.6249, -0.0316, 1.9835, 0.8137]'

# 终端 1：启动 Learner（加载离线演示与 SAC 训练）
HF_HUB_OFFLINE=1 python -m lerobot.rl.learner \
  --config_path=configs/hilserl/franka_hilserl_sac_train.json

# 终端 2：等终端 1 出现 Starting learner thread 后启动 Actor（单独指定 --output_dir 避免目录校验冲突）
HF_HUB_OFFLINE=1 python -m lerobot.rl.actor \
  --config_path=configs/hilserl/franka_hilserl_sac_train.json \
  --output_dir=/home/young/VLA/outputs/train/franka_hilserl_sac_ee3d_actor
```

> **按键速查**：`↑/↓`（`±X`）、`←/→`（`±Y`）、`Right/Left Shift`（`±Z`）、`Right/Left Ctrl`（开/关夹爪），步长 `0.02 m`；`Space` 退出接管回自主；`s` 成功保存结束、`r` 作废重录、`q` 提前结束。

##### 回 Home 位与数据集可视化/回放

```bash
# 默认配置回 Home 位（172.16.0.2，自动张开夹爪到 0.08 m）
lerobot-franka-home

# 数据集可视化
lerobot-dataset-viz \
  --repo-id=local/franka_plastic_bottle \
  --root=/media/young/D4782ECD782EAE642/rollout_dataset/pick_place_plastic_bottle_act_01 \
  --episode-index=29

# 真机回放（--robot.cameras='{}' 避免回放关节轨迹时重复占用 RealSense）
lerobot-replay \
  --robot.type=franka \
  --robot.cameras='{}' \
  --dataset.repo_id=local/rollout_plastic_bottle \
  --dataset.root=/media/young/D4782ECD782EAE642/rollout_dataset/pick_place_plastic_bottle_act_01 \
  --dataset.episode=0
```
---

## Robotics 插件测试

在测试具身 Agent 框架（如 `agy robotics`）时，针对本工作区的硬件平台做了两项 Skill 补充，并搭建了对应的单臂仿真场景：

1. **单臂 FR3 控制 Skill（[.agents/skills/fr3-single-control/SKILL.md](../.agents/skills/fr3-single-control/SKILL.md)）**：
   - 官方内置控制面向双臂 `fr3_duo`，缺少单臂 Franka 控制接口；因此新增该 Skill，将底层控制统一对接到单臂插件 [lerobot_robot_franka](../lerobot_robot_franka) 与单臂工作台仿真场景 [fr3_table_sim](../fr3_table_sim)。
2. **手眼标定 Skill（[.agents/skills/handeye-calibration/SKILL.md](../.agents/skills/handeye-calibration/SKILL.md)）**：
   - 依据此前基于 ROS 2 的 `handeye_calibration` 功能包移植并拆分而来，去除 ROS 2 依赖，提供纯 Python 的相机内参标定、PnP-RANSAC、视野保持圆顶采样以及 `eye_in_hand` / `eye_to_hand` 手眼外参标定流水线，导出 `.robot_calibration.json` 供 Robotics 插件使用。
3. **单臂仿真与实验场景包（[fr3_table_sim/](../fr3_table_sim)）**：
   - 配合 Robotics 插件搭建的轻量单臂 FR3 工作台 MuJoCo 场景文件（[scene_builder.py](../fr3_table_sim/scene_builder.py) / [fr3_workbench.xml](../fr3_table_sim/fr3_workbench.xml)），同时包含配套的仿真抓取验证、外参标定及真机评测脚本。
