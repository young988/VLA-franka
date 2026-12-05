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
| **π0.5 · Full fine-tuning** | **37/50（74.0%，远程 `rtc_guided`）**<br><a href="docs/media/rollouts/pi05_full_ep025_rtc_8x.mp4"><img src="docs/media/rollouts/pi05_full_ep025_rtc_preview.gif" alt="pi0.5 全量微调 25 条训练轨迹" width="240" /></a><br>[完整 8× 视频](docs/media/rollouts/pi05_full_ep025_rtc_8x.mp4) · [逐回合判定](docs/rollout_results/pi05_full_ep25_rtc_2026-12-04.md) | — | **49/49（100.0% · 全场最佳，远程 `rtc_guided`）**<br><a href="docs/media/rollouts/pi05_full_ep100_rtc_8x.mp4"><img src="docs/media/rollouts/pi05_full_ep100_rtc_preview.gif" alt="pi0.5 Full fine-tuning 100 rtc_guided" width="240" /></a><br>[完整 8× 视频](docs/media/rollouts/pi05_full_ep100_rtc_8x.mp4) | — |

**结论**

1. 和dream machine的微调报告基本一致，SmolVLA全量微调效果最好，expert_only由于VLM没有微调，定位精度很差，基本没有正确运动趋势，但是二者生成的动作和示范数据都很像，生成动作比较规范；LoRA 微调在 50/100/150 条轨迹上的实机测试均基本为 `0/10`（0.0%），未能完成有效抓取,基本没学到东西。
2. ACT主要失败形式是末端无法对准，导致成功率没有因为数据量提升而上去，但是再加入HG-dagger后效果有很大提升，基本上再第二轮的时候都学会了对齐抓准，从第二轮dagger开始，基本都是位置识别不对导致的失败,第三轮dagger结果表明ACT在这个任务下的成功率上线应该就在80%左右。
3. 从ACT和SmolVLA的结果来看，100条数据应该就足以支撑这个任务微调，所以为节省算力，后续pi0和pi0.5就直接在100条数据下微调。
4. π0 与 π0.5 的 100 条训练轨迹实验分别记录为 38/46 和 49/49。π0.5 后续仅用前 25 条轨迹全量微调，在 50 回合真机 rollout 中的成功率为37/50（74.0%），也已经超过SmolVLA在100条数据下的结果，表明pi0.5确实模型能力远超其余几个。
5. 尝试测试diffusion policy，但是现场推理一次2s，机械臂压根无法正常工作，遂取消。

### 五物体入盒任务

该任务用于检测对于复杂一点的任务几种模型的表现，下表已完成五物体真机评测的 π0.5、ACT 和 SmolVLA 均使用 100 条示教轨迹训练。

| 五物体策略 | 同任务真机结果 | 视频与状态 |
|---|---:|---|
| **π0.5 · Full fine-tuning** | **39/39（100%）** | <a href="docs/media/rollouts/pi05_five_objects_rtc_8x.mp4"><img src="docs/media/rollouts/pi05_five_objects_rtc_preview.gif" alt="pi0.5 五物体任务真机 rollout" width="240" /></a><br>[双视角完整 8× 视频](docs/media/rollouts/pi05_five_objects_rtc_8x.mp4) · [逐回合字幕](docs/media/rollouts/pi05_five_objects_rtc.vtt) |
| **ACT** | **0/10（0.0%）** | <a href="docs/media/rollouts/act_five_objects_8x.mp4"><img src="docs/media/rollouts/act_five_objects_preview.gif" alt="ACT 五物体任务真机 rollout" width="240" /></a><br>[双视角完整 8× 视频](docs/media/rollouts/act_five_objects_8x.mp4) · [评测记录](docs/rollout_results/act_five_objects_2026-12-05.md)；|
| **SmolVLA** | **5/20（25.0%）** | <a href="docs/media/rollouts/smolvla_five_objects_8x.mp4"><img src="docs/media/rollouts/smolvla_five_objects_preview.gif" alt="SmolVLA 五物体任务真机 rollout" width="240" /></a><br>[双视角完整 8× 视频](docs/media/rollouts/smolvla_five_objects_8x.mp4) · [评测记录](docs/rollout_results/smolvla_five_objects_2026-12-05.md)；|
| **Diffusion Policy** | **取消评测** |本地单次推理约 2 秒，无法正常连续控制。 |

**结论**

ACT对于这种多物体抓取从原理上来讲就不适配，测试结果显示机械臂根本找不到目标；而SmolVLA的失败形式主要是抓取前几个物体后，对于最后几个物品定位不准，感觉这个应该再补充数据就能有所改善；Pi0.5依旧有100%的成功率；有尝试过使用diffusion policy，但是本地推理速度2s一次，无法接受，故先不评测。

### 叠纸杯任务

直接使用pi0.5微调，主要用于测试RECAP算法，所以首轮只采集了50条数据。


****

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

运行前先执行 `lerobot-franka-check --robot-ip 172.16.0.2`，确认 FR3 处于可运行状态。各方法都需要核对 `--policy.path`、任务文本及新数据集目录。以下真机 rollout 均使用流式 H.264 视频编码，减少 episode 保存时等待；数据集明确设为本地保存，避免上传 Hub。

```bash
# ACT
lerobot-rollout \
  --strategy.type=episodic \
  --policy.path=outputs/train/act_five_objects/pretrained_model \
  --robot.type=franka \
  --task="Pick up the tape and place it in the box." \
  --duration=60 \
  --dataset.repo_id=local/rollout_act_tape \
  --dataset.root=/media/young/D4782ECD782EAE642/rollout_dataset/act_five_objects \
  --dataset.push_to_hub=false \
  --dataset.streaming_encoding=true \
  --dataset.rgb_encoder.vcodec=h264

# SmolVLA：训练时的 camera1/camera2 命名需要映射
lerobot-rollout \
  --strategy.type=episodic \
  --policy.path=outputs/train/smolvla_five_objects/pretrained_model \
  --rename_map='{"observation.images.front":"observation.images.camera1","observation.images.wrist":"observation.images.camera2"}' \
  --robot.type=franka \
  --task="Pick up and place all the objects into the box." \
  --duration=90 \
  --dataset.repo_id=local/rollout_smolvla_tape \
  --dataset.root=/media/young/D4782ECD782EAE642/rollout_dataset/smolvla_five_objects \
  --dataset.push_to_hub=false \
  --dataset.streaming_encoding=true \
  --dataset.rgb_encoder.vcodec=h264
```

Diffusion Policy 的 `ep050`、`ep100`、`ep150` 等策略不再安排真机 rollout。操作者观察到本地推理约 2 秒/次；现有 checkpoint 每次输出 32 步，在 30 Hz 下仅覆盖约 1.07 秒，推理供给跟不上动作消耗，无法正常连续工作。此前的 Diffusion rollout 命令已从执行示例中移除；这项延迟观察不等于真机成功率测评。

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
  --dataset.push_to_hub=false \
  --dataset.streaming_encoding=true \
  --dataset.rgb_encoder.vcodec=h264
```

### π0 / π0.5 远程推理

三杯叠放任务的 π0.5 微调已于 2026-12-05 在远程 GPU 上启动，使用 `three_cups_stack` 的 50 回合、45,426 帧，任务文本为 `Stack three cups and put them in the box`。实验目录为 `/root/autodl-tmp/vla/experiments/pi05-three-cups-stack`；配置和启动脚本分别为该目录的 `training_plan.yaml`、`train.sh`，日志为 `logs/train.log`。目标 14,196 步（约 5 遍数据），batch 16、bf16、seed 1000；每 2,500 步轮换保留一个可部署模型 checkpoint。查看进度：`tail -f /root/autodl-tmp/vla/experiments/pi05-three-cups-stack/logs/train.log`。训练尚未完成，推理配置需要等新 checkpoint 生成后再更新。

将 [`pi05_fr3_server.yaml`](configs/remote_inference/pi05_fr3_server.yaml) 复制到远程 GPU 服务器，先改 `model.repo_or_path`。用于 π0 时也改 `deployment`，并让本地 `--inference.deployment` 与服务端一致。两端需安装 Zenoh 与 msgpack；具体环境设置见 [操作手册](docs/RUNBOOK.md)。以下命令记录 2026-12-05 五物体 π0.5 全量微调权重的**历史部署**，任务文本为 `Pick up and place all the objects into the box`。该权重已在评测后从服务器删除，旧配置所指路径已失效；再次运行服务前须先换成实际存在的新权重。不要与此前的胶带 ep25、ep100 权重混用。

远程服务器：历史配置的 `model.repo_or_path` 曾指向 `/root/autodl-tmp/vla/experiments/pi05-five-objects/output/checkpoints/041791/pretrained_model`，现已失效。部署新权重时更新该路径，并核对 `deployment: fr3_pi05`、`semantics: fr3-rad-gripper-meters-v1`、`front`/`wrist` 两路图像及 8 维关节和夹爪特征。以下是此前使用的 `rtc_guided` 启动参数：

```bash
/root/autodl-tmp/vla/lerobot-pi0/bin/lerobot-policy-server \
  --config_path=/root/autodl-tmp/vla/pi05_fr3_server.yaml \
  --execution.supported_modes='[rtc_guided]' \
  --execution.rtc.enabled=true \
  --execution.rtc.mode=guided \
  --execution.rtc.execution_horizon=25 \
  --execution.rtc.prefix_attention_schedule=EXP \
  --execution.rtc.max_guidance_weight=10.0
```

远程配置同时使用 `action_fps: 30.0`、`action_deadline_s: 5.0`、`idle_timeout_s: 10.0`、`warmup_calls: 2`，Zenoh 只监听远程 `127.0.0.1:7447`。等待日志出现 `Policy server ready` 再运行本地客户端；本次服务日志为 `/root/autodl-tmp/vla/pi05_five_objects_server.log`。

本地终端 1：建立 SSH 隧道，保持该终端运行，并按提示输入密码：

```bash
ssh -N -C -o ServerAliveInterval=30 \
  -L 127.0.0.1:7447:127.0.0.1:7447 \
  -p 53548 root@connect.westd.seetacloud.com
```

本地终端 2：在仓库根目录先跑 1 回合，再按现场情况增加 `--dataset.num_episodes`。真机运行前检查 FR3 处于 Idle、已解锁、FCI 已启用，且可触及 User Stop；可先执行 `lerobot-franka-check --robot-ip 172.16.0.2`。默认相机配置为 `front` 与 `wrist`。这里无需传 `--policy.path`：权重已在远程服务加载。

```bash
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
  --task="Pick up and place all the objects into the box" \
  --duration=90 \
  --dataset.num_episodes=1 \
  --dataset.reset_time_s=20 \
  --dataset.repo_id=local/rollout_pi05_five_objects \
  --dataset.root=/media/young/D4782ECD782EAE642/rollout_dataset/pi05_five_objects \
  --dataset.push_to_hub=false \
  --dataset.streaming_encoding=true \
  --dataset.rgb_encoder.vcodec=h264
```

`--robot.control_mode=realtime` 是 FR3 的 1 kHz 关节伺服控制；配置还允许 `async`，但这台 FR3 真机应使用 `realtime`。`--inference.mode=rtc_guided` 是策略推理模式，与机械臂控制模式无关。使用 `FrankaRobot` 的自写脚本需有 `if __name__ == "__main__":`，并保持 `connection_timeout >= 15.0`。

#### RTC 参数与一次控制循环

| 参数 | 当前远程值 | 作用 |
|---|---:|---|
| `action_fps` | 30 Hz | 每个策略动作间隔约 33 ms；模型输出 50 步，整批约 1.67 秒。 |
| `rtc.mode` | `guided` | 新预测利用上一批尚未执行的动作作连续性引导；无需 RTC 专门训练的权重。 |
| `execution_horizon` | 25 步 | 最多对新旧批次约 0.83 秒的重叠部分施加引导；**不是**整批长度或只执行 25 步。若请求往返超过 25 步，返回后可能已没有受引导的未来动作。 |
| `prefix_attention_schedule` | `EXP` | 新预测开头更重视旧动作，后续引导逐渐减弱。 |
| `max_guidance_weight` | 10.0 | 限制引导修正的最大强度。 |
| `warmup_calls` | 2 | 服务启动时进行两次预热推理。 |
| `action_deadline_s` / `idle_timeout_s` | 5 / 10 秒 | 分别约束服务端动作请求和客户端失联后的会话清理；后者不是机器人可空等的时长。 |

稳态示例：上一批 50 步从 `t=0` 开始执行。若 `refill_seconds=0.9`，约在 `t=0.77 s`、队列还剩 27 步时采集关节状态及双相机图像并请求新预测。假设这次编码、网络、推理和解码共需 0.2 秒，本地仍执行旧动作；新动作在约 `t=0.97 s` 返回后按已执行进度对齐，只接收仍属于未来的动作。`guided` 在可用的重叠部分引导新动作开头。实际请求阈值还会参考最近完整往返耗时，因此这些时间并非固定值。FR3 的 `realtime` 底层控制在上述过程中持续运行。

`refill_seconds` 和 `execution_horizon` 不构成配置上的硬冲突：前者是客户端剩余队列达到多少秒时发起新请求，后者是服务端引导新预测的前缀长度。两者需要与**完整请求往返耗时**一起看。当前 30 Hz 下，`25` 步只覆盖 `0.833 s`；观测到的最大 `0.931 s` 约为 `ceil(0.931 × 30)=28` 步。客户端在接收时会跳过请求期间已执行的步数，因此慢请求可能跳过全部 25 步引导区。单独把 `refill_seconds` 调高只会更早发请求，不能延长引导区。

下次试运行可**配套**将远程 `--execution.rtc.execution_horizon=36`（1.2 秒）和本地 `--inference.refill_seconds=1.2` 一起使用；远程服务需在不进行 rollout 时重启才会应用新值。36 步高于这次观测到的 28 步最大往返，仍小于模型 50 步预测长度；这只是有待真机验证的起点。运行时关注往返耗时尾部、`estimated submission headroom`、`waits/resumes` 与动作衔接；若往返仍增长到 36 步以上，引导区仍可能被完全消耗。提高阈值也不能弥补持续不足的吞吐：若每次都耗时 `0.931 s`，新批次跳过约 28 步后只剩 22 步（约 `0.733 s`），下一次请求可能仍来不及。

#### 卡顿与 episode 边界

- 本次设置 `refill_seconds=0.9` 的日志出现最大往返 `0.931 s`、有效补充阈值约 `0.964 s`、最小提交余量 `0.018 s`。随后动作队列耗尽，客户端保持最后目标位姿，约 `0.820 s` 后拿到新动作恢复；这是回合内的安全保持，不是视频编码。下一次若提高补充阈值，应按上文一并检查远程引导范围；若仍暂停，应查看完整往返耗时、剩余队列、`waits/resumes` 和服务器日志，不要只增大超时。
- `Right arrow` 会提前结束当前 episode 或重置阶段。`episodic` 在 episode 间留出 `dataset.reset_time_s` 环境重置时间，默认返回启动时的关节位置，并在下一回合重置 RTC 队列和插值状态；不同 episode 本来不保持动作连续。若只希望单次任务连续执行，应在一个足够长的 episode 内完成。
- `Svt[info]` 出现在 episode 保存或退出后的 AV1 视频编码阶段。默认非流式编码可让回合切换等待；上方命令改为边采集边编码的 H.264，以缩短 `save_episode()` 等待时间，但仍需观察编码是否影响 30 Hz 采集。
- 另一段日志的 `observe worst 12974.12 ms` 表示一次观测耗时约 13 秒。`observe` 包括 FR3 状态、夹爪状态和两路相机读取；仅凭摘要无法定位是哪一步。异常发生在 tick 完成前时，`0/279 ticks over budget` 也可能不包含该次卡顿。`Episodic control loop ended`、保存数据、返回初始位姿是正常退出和异常退出都会执行的清理路径；须查看其前面的第一条异常堆栈。
- 状态日志中的 `starved 0` 只覆盖它报告的统计窗口，不会否定随后出现的 `Remote action starvation`。`queued playback` 是当前待执行动作时长，`turnaround` 包含编码、网络、模型和解码；`estimated submission headroom` 越接近零，越容易因抖动触发保持。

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

## 安装

在仓库根目录使用 Python 3.12 的 `lerobot` 环境：

```bash
conda env create -f configs/environment.yml
conda activate lerobot
bash scripts/setup_env.sh
lerobot-franka-check --features-only
```

安装依赖、FCI 和 RealSense 设置见 [操作手册](docs/RUNBOOK.md)。

## 文档

- [FR3 插件](lerobot_robot_franka/README.md) · [U-Arm 插件](lerobot_teleoperator_uarm/README.md)
- [操作手册](docs/RUNBOOK.md) · [实验日志](EXPERIMENT_LOG.md)
- [单臂控制规范](.agents/skills/fr3-single-control/SKILL.md) · [手眼标定规范](.agents/skills/handeye-calibration/SKILL.md)
