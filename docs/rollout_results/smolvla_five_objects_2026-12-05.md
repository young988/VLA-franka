# SmolVLA · 五物体任务 · 真机 rollout

来源：`/media/young/D4782ECD782EAE642/rollout_dataset/smolvla_five_objects`。模型为使用五物体任务数据训练的 SmolVLA；数据集任务文本为 `Pick up and place all the objects into the box.`。

## 结果

| 口径 | 成功 | 计分回合 | 成功率 |
|---|---:|---:|---:|
| 操作者现场评定：全部物体放入盒中 | 5 | 20 | 25.0% |

数据集实际保存 episode `0–20` 共 **21 回合**、39,313 帧，30 FPS，合计 1,310.43 秒。操作者确认**最后一回合（episode 20）不计入成绩**；计分范围为 episode `0–19`，共 38,225 帧、1,274.17 秒，成功 5 回合、失败 15 回合。未提供哪 5 回合成功的逐回合名单，因此不在逐回合记录中推断成功标签。帧数、时长和计分状态见 [JSON](smolvla_five_objects_2026-12-05.json)。

<a href="../media/rollouts/smolvla_five_objects_8x.mp4"><img src="../media/rollouts/smolvla_five_objects_preview.gif" alt="SmolVLA 五物体任务双视角预览" width="480" /></a>

[双视角完整 8× 视频](../media/rollouts/smolvla_five_objects_8x.mp4)包括全部 21 个已保存回合；[逐回合字幕](../media/rollouts/smolvla_five_objects.vtt)标明最后一回合不计分。[封面](../media/rollouts/smolvla_five_objects.jpg)。

## 判定口径

`5/20` 来自操作者现场报告。数据集本身没有成功/失败标签；这里核对了保存回合数量、帧数、任务文本和双视角视频，未独立逐回合复核完整视频。最后一回合仅从成功率分母排除，仍保留在完整视频和数据集统计中。

其他策略的同任务结果见[五物体策略对比](five_objects_comparison.md)。
