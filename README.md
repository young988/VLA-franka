# VLA · Franka Research 3 实验仓库

单臂 **Franka Research 3 (FR3)**、Franka Hand、双 RealSense D435i 和可选 U-Arm 的 LeRobot 工程。这里包含硬件插件、遥操录制、MuJoCo 工作台、标定、训练和 rollout 脚本。下方汇总了项目进展时间线、实机测评结果和常用命令。安装、部署细节见 [操作手册](docs/RUNBOOK.md)，过程记录见 [实验日志](EXPERIMENT_LOG.md)。

## Development Timeline

| 时间 | 主要进展 |
|---|---|
| Day 1 | 完成 FR3 控制器升级、实时控制环境配置及 Franka / U-Arm 的 LeRobot 硬件插件开发 |
| Day 2 | 测试antigravity robotics插件，改了下手眼标定方案、首批示教数据采集与 ACT 训练，分析腕部相机视角问题 |
| Day 3 | 定位并修复夹爪控制异常，实现定点抓取 85% 成功率，开展位置泛化实验 |
| Day 4 | 分析不同数据规模下 ACT 的失败模式，打通 DAgger 人工干预数据采集流程 |
| Day 5 | 优化腕部相机安装方案，重新采集150条示教轨迹，构建模型对比实验矩阵 |
| Day 6 | 完成多组真机评测，开展 DAgger 策略优化及机械臂参数调试 |
| Day 7 | 完成 π0、π0.5 微调与评测及ACT多轮 DAgger 迭代，ACT 最佳成功率由24%提升至86% |
| Day 8 | 开展 π0.5 小样本微调实验，25条示教达到74%成功率，探索 HIL-SERL 在线强化学习 |
| Day 9 | 完成五物体抓取对比实验，其中π0.5达到39/39成功率，构建叠杯任务数据集 |
| Day 10 | 基于 RLinf 跑通 RECAP 后训练流程，叠杯任务首轮优化后成功率由30%提升至52.6%，测试 HIL-SERL，失败  |
| Day 11 | 采集插拔任务数据集，微调pi0.5，效果不好；叠纸杯任务第二轮人工干预rollout采集
详细实验过程、失败案例及分析见 [EXPERIMENT_LOG.md](EXPERIMENT_LOG.md)。
### 已完成

- 真机部署pipeline打通
- 单物体与多物体抓取任务实现
- 叠杯子任务测试RECAP算法

### 待做

- **插拔任务**：精密插拔测试（圆柱体插拔，间隙 `3mm / 2mm / 1mm`）
- **HIL-SERL**：想办法解决真机在线强化学习碰到的问题
- **叠杯子任务 RECAP 后续迭代**：继续采集与多轮 RECAP 迭代，对比纯数据量提升与RECAP效果

## 真机Rollout 测评

### Pick and Place 任务（跑通真机pipeline，测试dagger等）

#### ACT（基线与 DAgger 迭代纠正）

| 方法 | 50 条基线轨迹 | 100 条基线轨迹 | 150 条基线轨迹 |
|---|---|---|---|
| **ACT（基线）** | **15/50（30.0%–32.0%）**<br><a href="docs/media/rollouts/act_ep050_8x.mp4"><img src="docs/media/rollouts/act_ep050_preview.gif" alt="ACT 50" width="240" /></a><br>[完整 8× 视频](docs/media/rollouts/act_ep050_8x.mp4) | **16/50（32.0%）**<br><a href="docs/media/rollouts/act_ep100_8x.mp4"><img src="docs/media/rollouts/act_ep100_preview.gif" alt="ACT 100" width="240" /></a><br>[完整 8× 视频](docs/media/rollouts/act_ep100_8x.mp4) | **12/50（24.0%）**<br><a href="docs/media/rollouts/act_ep150_8x.mp4"><img src="docs/media/rollouts/act_ep150_preview.gif" alt="ACT 150" width="240" /></a><br>[完整 8× 视频](docs/media/rollouts/act_ep150_8x.mp4) |
| **ACT · DAgger R1**<br>（+21 条纠正） | **11/50（22.0%）**<br><a href="docs/media/rollouts/act_ep050_dagger_r1_8x.mp4"><img src="docs/media/rollouts/act_ep050_dagger_r1_preview.gif" alt="ACT 50 DAgger R1" width="240" /></a><br>[完整 8× 视频](docs/media/rollouts/act_ep050_dagger_r1_8x.mp4) | **25/50（50.0%）**<br><a href="docs/media/rollouts/act_ep100_dagger_r1_8x.mp4"><img src="docs/media/rollouts/act_ep100_dagger_r1_preview.gif" alt="ACT 100 DAgger R1" width="240" /></a><br>[完整 8× 视频](docs/media/rollouts/act_ep100_dagger_r1_8x.mp4) | **25/50（50.0%）**<br><a href="docs/media/rollouts/act_ep150_dagger_r1_8x.mp4"><img src="docs/media/rollouts/act_ep150_dagger_r1_preview.gif" alt="ACT 150 DAgger R1" width="240" /></a><br>[完整 8× 视频](docs/media/rollouts/act_ep150_dagger_r1_8x.mp4) |
| **ACT · DAgger R2**<br>（+21 R1 +19 R2 条纠正） | **23/50（46.0%）**<br><a href="docs/media/rollouts/act_ep050_dagger_r2_8x.mp4"><img src="docs/media/rollouts/act_ep050_dagger_r2_preview.gif" alt="ACT 50 DAgger R2" width="240" /></a><br>[完整 8× 视频](docs/media/rollouts/act_ep050_dagger_r2_8x.mp4) | **23/50（46.0%）**<br><a href="docs/media/rollouts/act_ep100_dagger_r2_8x.mp4"><img src="docs/media/rollouts/act_ep100_dagger_r2_preview.gif" alt="ACT 100 DAgger R2" width="240" /></a><br>[完整 8× 视频](docs/media/rollouts/act_ep100_dagger_r2_8x.mp4) | **43/50（86.0% · ACT 最佳）**<br><a href="docs/media/rollouts/act_ep150_dagger_r2_8x.mp4"><img src="docs/media/rollouts/act_ep150_dagger_r2_preview.gif" alt="ACT 150 DAgger R2" width="240" /></a><br>[完整 8× 视频](docs/media/rollouts/act_ep150_dagger_r2_8x.mp4) |
| **ACT · DAgger R3**<br>（+21 R1 +19 R2 +19 R3 条纠正） | **15/46（32.6%）**<br><a href="docs/media/rollouts/act_ep050_dagger_r3_8x.mp4"><img src="docs/media/rollouts/act_ep050_dagger_r3_preview.gif" alt="ACT 50 DAgger R3" width="240" /></a><br>[完整 8× 视频](docs/media/rollouts/act_ep050_dagger_r3_8x.mp4) | **38/50（76.0%）**<br><a href="docs/media/rollouts/act_ep100_dagger_r3_8x.mp4"><img src="docs/media/rollouts/act_ep100_dagger_r3_preview.gif" alt="ACT 100 DAgger R3" width="240" /></a><br>[完整 8× 视频](docs/media/rollouts/act_ep100_dagger_r3_8x.mp4) | **38/50（76.0%）**<br><a href="docs/media/rollouts/act_ep150_dagger_r3_8x.mp4"><img src="docs/media/rollouts/act_ep150_dagger_r3_preview.gif" alt="ACT 150 DAgger R3" width="240" /></a><br>[完整 8× 视频](docs/media/rollouts/act_ep150_dagger_r3_8x.mp4) |

#### SmolVLA

| 微调方式 | 50 条轨迹 | 100 条轨迹 | 150 条轨迹 |
|---|---|---|---|
| **Expert-only** | **14/50（28.0%）**<br><a href="docs/media/rollouts/smolvla_expert_only_ep050_8x.mp4"><img src="docs/media/rollouts/smolvla_expert_only_ep050_preview.gif" alt="SmolVLA Expert-only 50" width="240" /></a><br>[完整 8× 视频](docs/media/rollouts/smolvla_expert_only_ep050_8x.mp4) | **20/50（40.0%）**<br><a href="docs/media/rollouts/smolvla_expert_only_ep100_8x.mp4"><img src="docs/media/rollouts/smolvla_expert_only_ep100_preview.gif" alt="SmolVLA Expert-only 100" width="240" /></a><br>[完整 8× 视频](docs/media/rollouts/smolvla_expert_only_ep100_8x.mp4) | **13/50（26.0%）**<br><a href="docs/media/rollouts/smolvla_expert_only_ep150_8x.mp4"><img src="docs/media/rollouts/smolvla_expert_only_ep150_preview.gif" alt="SmolVLA Expert-only 150" width="240" /></a><br>[完整 8× 视频](docs/media/rollouts/smolvla_expert_only_ep150_8x.mp4) |
| **Full fine-tuning** | **30/50（60.0%）**<br><a href="docs/media/rollouts/smolvla_full_finetune_ep050_8x.mp4"><img src="docs/media/rollouts/smolvla_full_finetune_ep050_preview.gif" alt="SmolVLA Full fine-tuning 50" width="240" /></a><br>[完整 8× 视频](docs/media/rollouts/smolvla_full_finetune_ep050_8x.mp4) | **33/50（66.0%）**<br><a href="docs/media/rollouts/smolvla_full_finetune_ep100_8x.mp4"><img src="docs/media/rollouts/smolvla_full_finetune_ep100_preview.gif" alt="SmolVLA Full fine-tuning 100" width="240" /></a><br>[完整 8× 视频](docs/media/rollouts/smolvla_full_finetune_ep100_8x.mp4) | **45/51（88.2% · SmolVLA 最佳）**<br><a href="docs/media/rollouts/smolvla_full_finetune_ep150_8x.mp4"><img src="docs/media/rollouts/smolvla_full_finetune_ep150_preview.gif" alt="SmolVLA Full fine-tuning 150" width="240" /></a><br>[完整 8× 视频](docs/media/rollouts/smolvla_full_finetune_ep150_8x.mp4) |
| **LoRA** | **0/10（0.0%）**<br><a href="docs/media/rollouts/smolvla_lora_ep050_8x.mp4"><img src="docs/media/rollouts/smolvla_lora_ep050_preview.gif" alt="SmolVLA LoRA 50" width="240" /></a><br>[完整 8× 视频](docs/media/rollouts/smolvla_lora_ep050_8x.mp4) | **0/10（0.0%）**<br><a href="docs/media/rollouts/smolvla_lora_ep100_8x.mp4"><img src="docs/media/rollouts/smolvla_lora_ep100_preview.gif" alt="SmolVLA LoRA 100" width="240" /></a><br>[完整 8× 视频](docs/media/rollouts/smolvla_lora_ep100_8x.mp4) | **0/10（0.0%）**<br><a href="docs/media/rollouts/smolvla_lora_ep150_8x.mp4"><img src="docs/media/rollouts/smolvla_lora_ep150_preview.gif" alt="SmolVLA LoRA 150" width="240" /></a><br>[完整 8× 视频](docs/media/rollouts/smolvla_lora_ep150_8x.mp4) |

#### π0 / π0.5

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

### 多目标抓取任务
提高任务难度测试几种模型的表现，下表已完成五物体真机评测的 π0.5、ACT 和 SmolVLA 均使用 100 条示教轨迹训练。

| 五物体策略 | 同任务真机结果 | 视频与状态 |
|---|---:|---|
| **π0.5 · Full fine-tuning** | **39/39（100%）** | <a href="docs/media/rollouts/pi05_five_objects_rtc_8x.mp4"><img src="docs/media/rollouts/pi05_five_objects_rtc_preview.gif" alt="pi0.5 五物体任务真机 rollout" width="240" /></a><br>[双视角完整 8× 视频](docs/media/rollouts/pi05_five_objects_rtc_8x.mp4) · [逐回合字幕](docs/media/rollouts/pi05_five_objects_rtc.vtt) |
| **ACT** | **0/10（0.0%）** | <a href="docs/media/rollouts/act_five_objects_8x.mp4"><img src="docs/media/rollouts/act_five_objects_preview.gif" alt="ACT 五物体任务真机 rollout" width="240" /></a><br>[双视角完整 8× 视频](docs/media/rollouts/act_five_objects_8x.mp4) · [评测记录](docs/rollout_results/act_five_objects_2026-12-05.md)；|
| **SmolVLA** | **5/20（25.0%）** | <a href="docs/media/rollouts/smolvla_five_objects_8x.mp4"><img src="docs/media/rollouts/smolvla_five_objects_preview.gif" alt="SmolVLA 五物体任务真机 rollout" width="240" /></a><br>[双视角完整 8× 视频](docs/media/rollouts/smolvla_five_objects_8x.mp4) · [评测记录](docs/rollout_results/smolvla_five_objects_2026-12-05.md)；|
| **Diffusion Policy** | **取消评测** |本地单次推理约 2 秒，无法正常连续控制。 |

**结论**

ACT对于这种多物体抓取从原理上来讲就不适配，测试结果显示机械臂根本找不到目标；而SmolVLA的失败形式主要是抓取前几个物体后，对于最后几个物品定位不准，感觉这个应该再补充数据就能有所改善；Pi0.5依旧有100%的成功率；有尝试过使用diffusion policy，但是本地推理速度2s一次，无法接受，故先不评测。

### 叠纸杯任务（测试RECAP算法）

直接使用pi0.5全参微调，主要用于测试RECAP算法，所以首轮只采集了40条数据。

| 策略 | 真机结果 | 视频与状态 |
|---|---:|---|
| **π0.5 · Full fine-tuning（40 条训练轨迹，远程 `rtc_guided`）** | **6/20（30.0%）** | <a href="docs/media/rollouts/pi05_three_cups_stack_rtc_8x.mp4"><img src="docs/media/rollouts/pi05_three_cups_stack_rtc_preview.gif" alt="pi0.5 叠纸杯任务真机 rollout" width="240" /></a><br>[双视角完整 8× 视频](docs/media/rollouts/pi05_three_cups_stack_rtc_8x.mp4) 
| **π0.5 · RECAP R1（40条原数据集+20条rollout，远程 `rtc_guided`）** | **10/19（52.6%）** | <a href="docs/media/rollouts/pi05_three_cups_stack_recap_r1_8x.mp4"><img src="docs/media/rollouts/pi05_three_cups_stack_recap_r1_preview.gif" alt="pi0.5 叠纸杯任务 RECAP R1 rollout" width="240" /></a><br>[双视角完整 8× 视频](docs/media/rollouts/pi05_three_cups_stack_recap_r1_8x.mp4) |

**结论**

主要失败形式还是对不准，使用RECAP虽然提高了任务成功率，但是感觉失败形式没怎么改变，更像是数据量变多带来的提升。后续可以测试多加几轮recap的效果，或者RLT？然后还有可以对比下单独使用同等数量数据集的效果，看是谁带来的提升。

### 插拔任务（待做，测试精密操作）
预计是圆柱体的插拔任务，间隙控制在3mm，2mm，1mm，现在还在准备打印件。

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
├── docs/                       # RUNBOOK.md、VLA_REFERENCES.md、media/、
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

## 指令速查

在仓库根目录执行，先 `conda activate lerobot`。真机运行前检查 FR3 状态；U-Arm 保持在标定的静止姿态，先慢速对齐再遥操、录制或人工接管。模型、数据集、校准文件和远程主机路径按实际实验核对。

### 检查、对齐、遥操与录制

```bash
lerobot-franka-check
lerobot-uarm-init --config_path=configs/teleop/franka_real_record.json
lerobot-teleoperate --config_path=configs/teleop/franka_real.json
lerobot-record --config_path=configs/teleop/franka_real_record.json
lerobot-franka-home

# 回到高位标准垂直朝下姿态（保持当前夹爪开合）
lerobot-franka-home \
  --robot-ip 172.16.0.2 \
  --max-velocity 0.2 \
  --keep-gripper \
  --joints '[0.0, -0.7854, 0.0, -2.3562, 0.0, 1.5708, 0.7854]'

# 键盘末端遥操作（X11 桌面终端）：↑/↓ ±X，←/→ ±Y，右/左 Shift ±Z，左/右 Ctrl 关/开夹爪
lerobot-teleoperate \
  --robot.type=franka \
  --robot.robot_ip=172.16.0.2 \
  --robot.use_gripper=true \
  --robot.teleop_translation_speed=0.12 \
  --robot.maximum_joint_acceleration=4.0 \
  --robot.cameras='{}' \
  --teleop.type=keyboard_ee \
  --teleop.use_gripper=true \
  --fps=30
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
观察到本地推理约 2 秒/次；现有 checkpoint 每次输出 32 步，在 30 Hz 下仅覆盖约 1.07 秒，推理供给跟不上动作消耗，无法正常连续工作。此前的 Diffusion rollout 命令已从执行示例中移除。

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

使用 [`pi05_fr3_server.yaml`](configs/remote_inference/pi05_fr3_server.yaml) 在远程 GPU 启动 `lerobot-policy-server`（支持 `rtc_guided` / `chunk`），本地通过 SSH 端口转发 `7447` 并以 `lerobot-rollout --inference.type=remote` 连接推理。完整部署参数、RECAP 人类干预采集、`scripts/prepare_recap.py` 切分清洗及 RTC 调优说明见 [操作手册](docs/RUNBOOK.md)。

```bash
# 远端 GPU：启动 π0.5 推理服务
nohup /root/autodl-tmp/vla/lerobot-pi0/bin/lerobot-policy-server \
  --config_path=/root/autodl-tmp/vla/pi05_three_cups_fr3_server.yaml \
  > /root/autodl-tmp/vla/pi05_three_cups_server.log 2>&1 &

# 本地终端 1：建立 7447 SSH 隧道
ssh -N -C -o ServerAliveInterval=30 \
  -L 127.0.0.1:7447:127.0.0.1:7447 \
  -p 14647 root@connect.westb.seetacloud.com

# 本地终端 2：启动 FR3 远程 rollout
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

> 若服务端加载 RECAP CFG 模型并启用正优势条件分支，将 `--task` 改为 `--task='"Stack three cups and put them in the box\nAdvantage: positive"'`（外层单引号保留双引号供 `draccus` 的 YAML 解析器转义 `\n`，最终传入模型的文本不含双引号）。

#### π0.5 RECAP 本地 DAgger 采集（U-Arm 人工干预）

保持远程推理服务与 `7447` SSH 隧道运行，先对齐 U-Arm（期间保持 U-Arm 静止）再启动全轨迹 DAgger 录制（`Space` 暂停、`Tab` 接管/放手打 `intervention` 标签、`Enter` 保存整条回合回初始位、`←` 丢弃回初始位、`→` 恢复自主）：

```bash
conda activate lerobot
lerobot-uarm-init --config_path=configs/teleop/franka_real.json && \
lerobot-rollout \
  --strategy.type=dagger \
  --strategy.record_autonomous=true \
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
  --teleop.type=uarm \
  --teleop.id=uarm_fr3_reference_2026_11_27_01 \
  --teleop.port=/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0 \
  --teleop.calibration_dir=lerobot_teleoperator_uarm/calibration/franka_reference_2026-11-27_01 \
  --teleop.joint_signs='[1,1,1,-1,1,1,1]' \
  --teleop.joint_offsets='[-0.027048571035265923,-1.2089327573776245,-0.008645793423056602,
-2.87705659866333,-0.06144280359148979,2.4985125064849854,0.8869326710700989]' \
  --teleop.gripper_servo_id=7 \
  --teleop.gripper_closed_raw=954 \
  --teleop.gripper_open_raw=1354 \
  --teleop.gripper_output_open=0.08 \
  --teleop.gripper_mode=threshold \
  --task='"Stack three cups and put them in the box\nAdvantage: positive"' \
  --dataset.repo_id=local/pi05_three_cups_stack_recap_r1_dagger_pos \
  --dataset.root=/media/young/D4782ECD782EAE642/rollout_dataset/pi05_three_cups_stack_recap_r1_dagger_02 \
  --dataset.push_to_hub=false \
  --dataset.rgb_encoder.vcodec=h264
```

#### π0.5 RECAP（RLinf 框架）

基于 RLinf（补丁 [`patches/rlinf-fr3-recap.patch`](patches/rlinf-fr3-recap.patch)）在远程 GPU 上执行 4 步离线 RECAP（回报计算 → Value 模型训练 → Advantage 打标 → CFG-RL 策略优化），环境与数据细节见 [操作手册](docs/RUNBOOK.md)：

```bash
cd /root/autodl-tmp/vla/RLinf

# 1. 计算 Monte-Carlo 回报标签
/root/rlinf-recap-py312/bin/python examples/offline_rl/advantage_labeling/recap/process/compute_returns.py \
  --config-path /root/autodl-tmp/vla/RLinf/examples/offline_rl/config \
  --config-name recap_three_cups_compute_returns

# 2. 训练 Value 模型（SigLIP2 + Gemma-3-270M）
PATH="/root/rlinf-recap-py312/bin:$PATH" bash examples/offline_rl/advantage_labeling/recap/run_value_sft.sh recap_three_cups_value_r1

# 3. 计算 Advantage 标签
/root/rlinf-recap-py312/bin/python examples/offline_rl/advantage_labeling/recap/process/compute_advantages.py \
  --config-path /root/autodl-tmp/vla/RLinf/examples/offline_rl/config \
  --config-name recap_three_cups_advantages_r1

# 4. CFG-RL 策略训练
PATH="/root/rlinf-cfg-py312/bin:$PATH" REPO_PATH=/root/autodl-tmp/vla/RLinf \
  bash examples/offline_rl/policy_optimization/cfg_rl/run_cfg_rl.sh cfg_rl_three_cups_r1
```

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

采用原版 **3-DoF 平移 + 离散夹爪**（`10 Hz`，`[dx, dy, dz, gripper]`，无人工关节限位）+ `keyboard_ee` 键盘锁存接管 + `front` 单视角 `microsoft/resnet-18` 视觉奖励分类器，完整参数与按键说明见 [操作手册](docs/RUNBOOK.md)。

```bash
conda activate lerobot

# 1. 采集 3-DoF HIL-SERL 演示数据
HF_HUB_OFFLINE=1 python -m lerobot.rl.gym_manipulator \
  --config_path=configs/hilserl/franka_hilserl_record.json

# 2. 训练视觉奖励分类器
HF_HUB_OFFLINE=1 python -P fr3_table_sim/train_franka_reward_classifier.py \
  --ds-root=/home/young/VLA/dataset/franka/hilserl_ee3d_demos \
  --repo-id=local/franka_hilserl_ee3d_15

# 3. 检查并回 Home 位后启动 Learner + Actor
lerobot-franka-check --robot-ip 172.16.0.2
lerobot-franka-home --robot-ip 172.16.0.2 --max-velocity 0.2 --keep-gripper \
  --joints '[0.0543, -0.6418, -0.0483, -2.6249, -0.0316, 1.9835, 0.8137]'

# 终端 1：启动 Learner
HF_HUB_OFFLINE=1 python -m lerobot.rl.learner \
  --config_path=configs/hilserl/franka_hilserl_sac_train.json

# 终端 2：等终端 1 出现 Starting learner thread 后启动 Actor
HF_HUB_OFFLINE=1 python -m lerobot.rl.actor \
  --config_path=configs/hilserl/franka_hilserl_sac_train.json \
  --output_dir=/home/young/VLA/outputs/train/franka_hilserl_sac_ee3d_actor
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
