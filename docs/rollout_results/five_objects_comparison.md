# 五物体任务策略对比

任务：`Pick up and place all the objects into the box`。比较对象为在同一五物体任务上训练和真机 rollout 的策略；此前单物体胶带入盒实验不纳入本表。

| 策略 | 已确认的权重 | 五物体真机结果 | 证据 |
|---|---|---:|---|
| π0.5 · Full fine-tuning | 远程 `/root/autodl-tmp/vla/experiments/pi05-five-objects/output/checkpoints/041791/pretrained_model` | 39/39（操作者报告） | [评测记录](pi05_five_objects_2026-12-05.md) · [双视角 8× 视频](../media/rollouts/pi05_five_objects_rtc_8x.mp4) |
| ACT | 本机 `outputs/train/act_five_objects/pretrained_model`，含配置、权重与预处理/后处理文件；输入为 `front`/`wrist` 和 8 维状态 | 0/10（操作者报告；基本无法有效抓取） | [评测记录](act_five_objects_2026-12-05.md) · [双视角 8× 视频](../media/rollouts/act_five_objects_8x.mp4)；rollout 元数据中的任务文本仍为旧胶带任务，见记录中的限制 |
| SmolVLA | 本机 `outputs/train/smolvla_five_objects/pretrained_model`，含配置、权重与预处理/后处理文件 | 5/20（操作者报告；最后 1 个保存回合不计分） | [评测记录](smolvla_five_objects_2026-12-05.md) · [双视角 8× 视频](../media/rollouts/smolvla_five_objects_8x.mp4) |
| Diffusion Policy | 本机现有 `diffusion_ep050/100/150` 权重属于此前胶带任务 | 取消评测（无成功率） | 操作者反馈本地单次推理约 2 秒，无法正常连续控制；所有 Diffusion 策略停止真机 rollout |

已完成的评测保持同一任务文本、五物体种类、相机、30 Hz 控制和成功判定；π0.5 的 `39/39`、ACT 的 `0/10` 和 SmolVLA 的 `5/20` 均由操作者报告，数据集不含自动成功标签。SmolVLA 数据集共保存 21 回合，最后一回合未计分；ACT rollout 保存的任务文本为旧胶带任务，严格对比前需核对实际启动参数。Diffusion Policy 因本地推理延迟过高不再参与真机对比，不能将“取消评测”换算为失败率。

## ACT 真机命令示例

ACT 权重的配置与五物体数据集一致：`front`/`wrist` 图像和 8 维关节、夹爪输入，输出 8 维动作。以下命令供复测时先录 1 回合确认部署与动作，再增加回合数；它不是上述 0/10 评测的已核实启动命令。新数据集目录不能与现有结果混用。`--duration=90` 是为覆盖已记录的 π0.5 最长回合而设的**后续对照上限**，并不表示原 π0.5 运行时使用了相同上限。

```bash
conda activate lerobot
lerobot-franka-check --robot-ip 172.16.0.2
lerobot-rollout \
  --strategy.type=episodic \
  --policy.path=outputs/train/act_five_objects/pretrained_model \
  --robot.type=franka \
  --robot.control_mode=realtime \
  --robot.connection_timeout=15.0 \
  --fps=30 \
  --task="Pick up and place all the objects into the box" \
  --duration=90 \
  --dataset.num_episodes=1 \
  --dataset.reset_time_s=20 \
  --dataset.repo_id=local/rollout_act_five_objects \
  --dataset.root=/media/young/D4782ECD782EAE642/rollout_dataset/act_five_objects \
  --dataset.push_to_hub=false \
  --dataset.streaming_encoding=true \
  --dataset.rgb_encoder.vcodec=h264
```

SmolVLA 的完整 checkpoint 已位于 `outputs/train/smolvla_five_objects/pretrained_model`；复测时仍需核对相机特征名映射并使用新的 `dataset.root`。Diffusion Policy 的真机评测计划已取消。
