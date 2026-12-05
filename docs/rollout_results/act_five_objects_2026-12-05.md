# ACT · 五物体任务 · 真机 rollout

来源：`outputs/rollouts/act_five_objects`。本次评测使用 ACT，目标为将五个物体放入盒中。评测数据集保存 10 回合；操作者报告成功 **0/10（0.0%）**，基本无法实现有效抓取。

## 结果

| 口径 | 成功 | 已保存回合 | 成功率 |
|---|---:|---:|---:|
| 操作者现场评定：全部物体放入盒中 | 0 | 10 | 0.0% |

数据集元信息记录 episode `0–9`，共 4,938 帧，30 FPS，合计 164.6 秒。前视和腕视视频均有 4,938 帧。逐回合帧数、时长和操作者报告的结果见 [JSON](act_five_objects_2026-12-05.json)。

<a href="../media/rollouts/act_five_objects_8x.mp4"><img src="../media/rollouts/act_five_objects_preview.gif" alt="ACT 五物体任务双视角预览" width="480" /></a>

[双视角完整 8× 视频](../media/rollouts/act_five_objects_8x.mp4)（[逐回合字幕](../media/rollouts/act_five_objects.vtt)）；[封面](../media/rollouts/act_five_objects.jpg)。

## 判定与数据限制

`0/10` 是操作者对 10 个已保存回合的现场报告；数据集没有成功/失败标签，此处未独立逐回合复核完整视频。视频画面为五物体场景，但该 rollout 数据集的 `meta/tasks.parquet` 和 episode 元数据仍写着旧任务 `Pick up the tape and place it in the box.`。目前无法从保存的数据确认这一文本不一致发生在哪一步，也不能据此断定 ACT 失败原因。若后续要做严格的同任务模型对比，应核对当时的启动命令、模型权重和任务文本。

其他策略的同任务结果见[五物体策略对比](five_objects_comparison.md)。
