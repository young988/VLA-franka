# VLA · Franka Research 3 实验仓库

单臂 **Franka Research 3 (FR3)**、Franka Hand、双 RealSense D435i 和可选 U-Arm 的 LeRobot 工程。这里包含硬件插件、遥操录制、MuJoCo 工作台、标定、训练和 rollout 脚本。下方汇总了实机测评结果和常用命令。安装、部署细节见 [操作手册](docs/RUNBOOK.md)，过程记录见 [实验日志](EXPERIMENT_LOG.md)。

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

| 模型与微调方式 | 25 条训练轨迹 | 50 条训练轨迹 | 100 条训练轨迹 | 150 条训练轨迹 |
|---|---|---|---|---|
| **π0 · Full fine-tuning** | — | — | **38/46（82.6%，远程 `rtc_guided`）**<br><a href="docs/media/rollouts/pi0_full_ep100_rtc_8x.mp4"><img src="docs/media/rollouts/pi0_full_ep100_rtc_preview.gif" alt="pi0 Full fine-tuning 100 rtc_guided" width="240" /></a><br>[完整 8× 视频](docs/media/rollouts/pi0_full_ep100_rtc_8x.mp4) | — |
| **π0.5 · Full fine-tuning** | **37/50（74.0%，视频初评，远程 `rtc_guided`）**<br><a href="docs/media/rollouts/pi05_full_ep025_rtc_8x.mp4"><img src="docs/media/rollouts/pi05_full_ep025_rtc_preview.gif" alt="pi0.5 全量微调 25 条训练轨迹" width="240" /></a><br>[完整 8× 视频](docs/media/rollouts/pi05_full_ep025_rtc_8x.mp4) · [逐回合判定](docs/rollout_results/pi05_full_ep25_rtc_2026-12-04.md) | — | **49/49（100.0% · 全场最佳，远程 `rtc_guided`）**<br><a href="docs/media/rollouts/pi05_full_ep100_rtc_8x.mp4"><img src="docs/media/rollouts/pi05_full_ep100_rtc_preview.gif" alt="pi0.5 Full fine-tuning 100 rtc_guided" width="240" /></a><br>[完整 8× 视频](docs/media/rollouts/pi05_full_ep100_rtc_8x.mp4) | — |

**结论**：

1. 和dream machine的微调报告基本一致，SmolVLA全量微调效果最好，expert_only由于VLM没有微调，定位精度很差，基本没有正确运动趋势，但是二者生成的动作和示范数据都很像，生成动作比较规范；LoRA 微调在 50/100/150 条轨迹上的实机测试均基本为 `0/10`（0.0%），未能完成有效抓取,基本没学到东西。
2. ACT主要失败形式是末端无法对准，导致成功率没有因为数据量提升而上去，但是再加入HG-dagger后效果有很大提升，基本上再第二轮的时候都学会了对齐抓准，从第二轮dagger开始，基本都是位置识别不对导致的失败,第三轮dagger结果表明ACT在这个任务下的成功率上线应该就在80%左右。
3. π0 与 π0.5 的 100 条训练轨迹实验分别记录为 38/46 和 49/49。π0.5 后续仅用前 25 条轨迹全量微调，在 50 回合真机 rollout 中的成功率按视频初评为 37/50（74.0%）。[逐回合记录](docs/rollout_results/pi05_full_ep25_rtc_2026-12-04.md) 没有原始成功标签或操作者逐回合确认；两批试验也不是配对控制，不能将成功率差直接归因于训练数据量。

---

## 实验记录

每日进展与实机验证见 [EXPERIMENT_LOG.md](EXPERIMENT_LOG.md)。下方是 Day 2 的 Robotics 插件实机测试（8× 预览，点击播放完整视频）：

<a href="docs/media/day2/trial_01_front.mp4"><img src="docs/media/day2/trial_01_front.gif" alt="Robotics 插件实机测试" width="420" /></a>

[完整视频](docs/media/day2/trial_01_front.mp4)

## 目录

与远程 `main` 分支的跟踪文件一致：

```text
VLA/
├── .agents/                    # 单臂控制与手眼标定 Skill
├── .gitignore                  # 本地数据和运行产物忽略规则
├── configs/                    # environment.yml、teleop/、hilserl/、remote_inference/
├── docs/                       # RUNBOOK.md、VLA_REFERENCES.md、media/、rollout_results/
├── fr3_table_sim/              # MuJoCo 工作台、标定与抓取评测
├── handeye_calibration/        # 手眼标定算法与示例
├── lerobot_robot_franka/       # FR3 Robot 插件
├── lerobot_teleoperator_uarm/  # U-Arm Teleoperator 插件
├── patches/                    # LeRobot 上游适配补丁
├── scripts/                    # 环境安装与训练脚本
├── AGENTS.md                   # 工作区约定
├── ENVIRONMENT.md              # 环境说明
├── EXPERIMENT_LOG.md           # 实验日志
├── LICENSE
└── README.md
```

本地的 `dataset/`、`outputs/`、上游源码检出 `lerobot/` 与 `libfranka/` 均被 Git 忽略，因此不在远程目录中。`fr3_table_sim/.robot_calibration.json` 是本机标定结果，不纳入版本管理；仿真与实机不能共用它。

## 安装

在仓库根目录使用 Python 3.12 的 `lerobot` 环境：

```bash
conda env create -f configs/environment.yml
conda activate lerobot
bash scripts/setup_env.sh
lerobot-franka-check --features-only
```

安装依赖、FCI 和 RealSense 设置见 [操作手册](docs/RUNBOOK.md)。

## 指令速查

在仓库根目录执行，先 `conda activate lerobot`。真机运行前检查 FR3 状态；U-Arm 保持在标定的静止姿态，先慢速对齐再遥操、录制或人工接管。模型、数据集、校准文件和远程主机路径按实际实验核对。

### 检查、对齐、遥操与录制

```bash
lerobot-franka-check
lerobot-uarm-init --config_path=configs/teleop/franka_real_record.json
lerobot-teleoperate --config_path=configs/teleop/franka_real.json
lerobot-record --config_path=configs/teleop/franka_real_record.json
lerobot-franka-home
```

### 模型训练

```bash
# ACT：按实验修改数据集和输出位置
lerobot-train \
  --dataset.repo_id=local/franka_tape \
  --dataset.root=dataset/franka/pick_place/tape \
  --policy.type=act \
  --policy.push_to_hub=false \
  --output_dir=outputs/train/act_tape \
  --job_name=act_tape

# SmolVLA 全量微调 / LoRA；脚本内含相机键映射和训练参数
bash scripts/train_smolvla_red_cube.sh
bash scripts/train_smolvla_red_cube_lora.sh

# 多物体 ACT 队列
bash scripts/train_act_pick_place_all.sh
```

Windows GPU 工作站的批量训练入口（先检查脚本内的 `BaseDir`、模型目录和 Conda 环境）：

```powershell
& ./scripts/train_scaling_benchmark.ps1
& ./scripts/train_five_objects_queue.ps1
```

### 本地真机 rollout：ACT / SmolVLA

两种方法都需要核对 `--policy.path`、任务文本及新数据集目录。数据集明确设为本地保存，避免上传 Hub。

```bash
# ACT
lerobot-rollout \
  --strategy.type=episodic \
  --policy.path=outputs/train/act_ep150_dagger_r3/pretrained_model \
  --robot.type=franka \
  --task="Pick up the tape and place it in the box." \
  --duration=60 \
  --dataset.repo_id=local/rollout_act_tape \
  --dataset.root=outputs/rollouts/act_tape \
  --dataset.push_to_hub=false

# SmolVLA：训练时的 camera1/camera2 命名需要映射
lerobot-rollout \
  --strategy.type=episodic \
  --policy.path=outputs/train/smolvla_full_finetune_ep150/pretrained_model \
  --rename_map='{"observation.images.front":"observation.images.camera1","observation.images.wrist":"observation.images.camera2"}' \
  --inference.type=rtc \
  --robot.type=franka \
  --task="Pick up the tape and place it in the box." \
  --duration=60 \
  --dataset.repo_id=local/rollout_smolvla_tape \
  --dataset.root=outputs/rollouts/smolvla_tape \
  --dataset.push_to_hub=false
```

### DAgger 人工接管

先检查 [`configs/teleop/franka_real.json`](configs/teleop/franka_real.json) 内的校准映射，并保持 U-Arm 静止完成对齐。下面的接管参数与该配置对应；改动校准后要同步更新。`Space` 暂停/恢复，`Tab` 进入/退出人工纠正。

```bash
lerobot-uarm-init --config_path=configs/teleop/franka_real.json
lerobot-rollout \
  --strategy.type=dagger \
  --policy.path=outputs/train/act_ep150_dagger_r2/pretrained_model \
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
  --task="Pick up the tape and place it in the box." \
  --dataset.repo_id=local/tape_dagger_r3 \
  --dataset.root=dataset/franka/pick_place/tape_dagger_r3 \
  --dataset.num_episodes=30 \
  --dataset.push_to_hub=false
```

### π0 / π0.5 远程推理

将 [`pi05_fr3_server.yaml`](configs/remote_inference/pi05_fr3_server.yaml) 复制到远程 GPU 服务器，先改 `model.repo_or_path`。用于 π0 时也改 `deployment`，并让本地 `--inference.deployment` 与服务端一致。两端需安装 Zenoh 与 msgpack；具体环境设置见 [操作手册](docs/RUNBOOK.md)。

远程服务器终端（`rtc_guided`）：

```bash
lerobot-policy-server --config_path=pi05_fr3_server.yaml \
  --execution.supported_modes='[rtc_guided]' \
  --execution.rtc.enabled=true \
  --execution.rtc.mode=guided \
  --execution.rtc.execution_horizon=25 \
  --execution.rtc.prefix_attention_schedule=EXP \
  --execution.rtc.max_guidance_weight=10.0
```

本地 SSH 隧道终端（替换远程登录地址和端口）：

```bash
ssh -N -L 7447:127.0.0.1:7447 -p 40306 root@connect.westd.seetacloud.com
```

本地 rollout 终端：

```bash
lerobot-rollout \
  --strategy.type=episodic \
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
  --task="Pick up the tape and place it in the box." \
  --duration=60 \
  --dataset.repo_id=local/rollout_pi05_tape \
  --dataset.root=outputs/rollouts/pi05_tape \
  --dataset.push_to_hub=false
```

远程 `chunk` 模式可直接用模板启动服务端，并在本地改为 `--inference.mode=chunk`。它和 `rtc_guided` 的参数取舍见 [操作手册](docs/RUNBOOK.md)。

### 数据集查看与真机回放

真机回放会向 FR3 发送轨迹；先核对数据集对应的关节单位、起始姿态及现场空间。

```bash
lerobot-dataset-viz \
  --repo-id=local/rollout_act_tape \
  --root=outputs/rollouts/act_tape \
  --episode-index=0

lerobot-replay \
  --robot.type=franka \
  --robot.cameras='{}' \
  --dataset.repo_id=local/rollout_act_tape \
  --dataset.root=outputs/rollouts/act_tape \
  --dataset.episode=0
```

### HIL-SERL

先核对 [`configs/hilserl/`](configs/hilserl) 中的数据、校准和输出路径。Learner 与 Actor 分别在两个终端运行，Actor 在 Learner 就绪后启动。

```bash
# 可选：转换示教数据并训练奖励分类器
HF_HUB_OFFLINE=1 python -P fr3_table_sim/convert_demos_to_hilserl.py
HF_HUB_OFFLINE=1 python -P fr3_table_sim/train_franka_reward_classifier.py

lerobot-franka-home
HF_HUB_OFFLINE=1 python -P -m lerobot.rl.learner --config_path=configs/hilserl/franka_hilserl_sac_train.json
# 另一个终端：
HF_HUB_OFFLINE=1 python -P -m lerobot.rl.actor \
  --config_path=configs/hilserl/franka_hilserl_sac_train.json \
  --output_dir=outputs/train/franka_hilserl_sac_actor
```

### 无硬件检查、仿真与标定

```bash
lerobot-franka-check --features-only
lerobot-uarm-init --config_path=configs/teleop/franka_mock.json
python -P fr3_table_sim/run_sim_pick_and_place.py
python -P fr3_table_sim/calibrate_all_cameras.py --help
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -P -m pytest -q lerobot_robot_franka/tests lerobot_teleoperator_uarm/tests
```

## 文档

- [FR3 插件](lerobot_robot_franka/README.md) · [U-Arm 插件](lerobot_teleoperator_uarm/README.md)
- [操作手册](docs/RUNBOOK.md) · [实验日志](EXPERIMENT_LOG.md)
- [单臂控制规范](.agents/skills/fr3-single-control/SKILL.md) · [手眼标定规范](.agents/skills/handeye-calibration/SKILL.md)
