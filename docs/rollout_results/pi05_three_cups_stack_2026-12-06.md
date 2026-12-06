# π0.5 · 三杯叠放入盒任务 · 真机 rollout 视频初评

来源：`/media/young/D4782ECD782EAE642/rollout_dataset/pi05_three_cups_stack`。模型为使用 `three_cups_stack` 的 50 条示教轨迹全量微调的 π0.5，远程 checkpoint 为 `/root/autodl-tmp/vla/experiments/pi05-three-cups-stack/output/checkpoints/014196/pretrained_model`，以 `rtc_guided` 运行。任务文本为 `Stack three cups and put them in the box`。

## 结果

| 视频初评 | 回合数 | 比例 |
|---|---:|---:|
| 三个纸杯叠放后放入纸箱 | 6 | 30.0% |
| 未完成 | 14 | 70.0% |

成功回合（从 0 编号）：`1, 3, 4, 12, 14, 15`。

失败回合：`0, 2, 5, 6, 7, 8, 9, 10, 11, 13, 16, 17, 18, 19`。其中 Episode `2, 6, 7, 9` 虽短于 15 秒，依操作者确认仍计为失败，不从分母剔除。

数据集共保存 20 回合、14,335 帧，30 FPS，合计 477.83 秒；每回合平均 23.89 秒，中位数 23.95 秒。逐回合帧数、时长和判定见 [JSON](pi05_three_cups_stack_2026-12-06.json)。

## 判定口径

按前视角视频抽帧初评，完成条件是三个杯子叠放成一组并置于纸箱内；只将单个杯子放入纸箱不算完成。数据集元信息不含成功标签，除四个较短回合的失败归类已由操作者确认外，其余结果为视频初评。统计范围仅包括上述 20 个已保存回合。
