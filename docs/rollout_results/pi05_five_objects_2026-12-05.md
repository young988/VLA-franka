# π0.5 · 五物体任务 · 真机 rollout

来源：`/media/young/D4782ECD782EAE642/rollout_dataset/pi05_five_objects`。模型为五物体任务 100 条示教轨迹全量微调的 π0.5，远程权重为 `/root/autodl-tmp/vla/experiments/pi05-five-objects/output/checkpoints/041791/pretrained_model`，以 `rtc_guided` 运行。任务文本为 `Pick up and place all the objects into the box`。

## 结果

| 口径 | 成功 | 已保存回合 | 成功率 |
|---|---:|---:|---:|
| 操作者现场评定：全部物体放入盒中 | 39 | 39 | 100.0% |

数据集元信息记录 episode `0–38`，共 64,938 帧，30 FPS，合计 2,164.6 秒；平均每回合 55.50 秒，中位数 51.90 秒。前视和腕视均有元数据引用的视频文件。逐回合帧数、时长和操作者报告的结果见 [JSON](pi05_five_objects_2026-12-05.json)。

[双视角完整 8× 视频](../media/rollouts/pi05_five_objects_rtc_8x.mp4)（[逐回合字幕](../media/rollouts/pi05_five_objects_rtc.vtt)）；[封面](../media/rollouts/pi05_five_objects_rtc.jpg)和[预览 GIF](../media/rollouts/pi05_five_objects_rtc_preview.gif)。

## 判定口径

成功结论来自操作者对这次真机评测的现场报告。数据集本身不含成功/失败标签；这里核对了已保存回合数量、索引连续性、总帧数及双视角文件引用，未独立逐回合复看完整视频。因此 `39/39` 表示**39 个已保存回合的操作者报告结果**，不包含任何未保存的尝试。这是五物体清理任务，不与此前单物体胶带入盒的 `49/49` 或 `37/50` 直接比较。

其他策略的同任务结果见[五物体策略对比状态](five_objects_comparison.md)。
