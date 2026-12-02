# Rollout 视频初评与复核记录

评审日期：2026-12-02；ACT100 DAgger R1 追加于 2026-12-03。来源：`/media/young/D4782ECD782EAE642/rollout_dataset`。本次只处理已有离线数据。

## 统计口径与边界

- 共 600 回合，12 组；逐组核对 `meta/info.json` 和 `meta/episodes/*.parquet`。数据只有状态、动作、图像与索引等信息，没有成功/失败标志。
- 每回合检查 front 的 0%、40%、75%、99% 时序画面，另检查 front 与 wrist 末段；ACT-50 的 19/25/29/32/40/46 回合补查末秒多帧，疑难回合也核对夹爪末段状态。这是逐回合抽帧视觉初评，并非连续逐帧人工标注或盲评。
- 成功：观察到从桌面搬运到盒内，末段胶带已释放在盒内；失败：截至记录结束未完成该过程；待确认：视觉证据不足以确认是否完成。没有把录制时长、夹爪张开、策略停止当成成功标签。
- 视频不能提供训练随机种子、终止按键原因、未录制的重试或可靠的人工介入标签。未确认不同方法完全采用相同初始布局、checkpoint 训练预算、推理模式与停止标准。因此这些结果用于当前实验诊断，不作为严格控制变量基准，也不做显著性或因果结论。
- 训练轨迹数量按目录命名解释，未独立审计训练数据包含哪些 episode。ACT-150 已统计完整 50 回合。
- 保留所有已有回合为分母。ACT-50 EP25 单列待确认，成功率给出 30–32% 的标签不确定性范围；不剔除该回合、也不把它默认算成功。

## 汇总

| 方法 | 训练轨迹数 | 评测回合 | 成功 | 失败 | 待确认 | 视频初评成功率 |
|---|---:|---:|---:|---:|---:|---:|
| ACT | 50 | 50 | 15 | 34 | 1 | **30.0%–32.0%** |
| ACT · DAgger R1 | 50 + 21 条纠正 | 50 | 11 | 39 | 0 | **22.0%** |
| ACT | 100 | 50 | 16 | 34 | 0 | **32.0%** |
| ACT · DAgger R1 | 100 + 21 条纠正 | 50 | 25 | 25 | 0 | **50.0%** |
| ACT · DAgger R2 | 100 + 21 R1 + 19 R2 | 50 | 23 | 27 | 0 | **46.0%** |
| ACT | 150 | 50 | 12 | 38 | 0 | **24.0%** |
| ACT · DAgger R1 | 150 + 21 条纠正 | 50 | 25 | 25 | 0 | **50.0%** |
| SmolVLA · Expert-only | 50 | 50 | 14 | 36 | 0 | **28.0%** |
| SmolVLA · Expert-only | 100 | 50 | 20 | 30 | 0 | **40.0%** |
| SmolVLA · Full fine-tuning | 50 | 50 | 30 | 20 | 0 | **60.0%** |
| SmolVLA · Full fine-tuning | 100 | 50 | 33 | 17 | 0 | **66.0%** |
| SmolVLA · Expert-only | 150 | 50 | 13 | 37 | 0 | **26.0%** |
| SmolVLA · Full fine-tuning | 150 | — | — | — | — | 待补充 |
| SmolVLA · LoRA | 50 | — | — | — | — | 待补充 |
| SmolVLA · LoRA | 100 | — | — | — | — | 待补充 |
| SmolVLA · LoRA | 150 | — | — | — | — | 待补充 |

## ACT-100 + DAgger R2 追加评测（2026-12-03）

50 回合、19,838 帧，原视频合计 661.27 秒。成功 **23/50（46.0%）**，失败 27 回合。对比 ACT100 基线 16/50（32%）提高 14 个百分点；对比 R1 的 25/50（50%）减少 2 个成功回合、下降 4 个百分点。本批未显示第二轮纠正进一步提高总体成功率；不同批次布局和终止规则未严格配对，不能据此断言 R2 导致性能退化。

失败现象：23 回合未完成有效抓取并搬运，占失败的 85.2%；4 回合（EP7、EP16、EP25、EP46）搬到盒内/盒上方后夹指仍伸入胶带内，未观察到完全脱离，按与 R1 一致的完整放置标准计失败。EP41 虽侧立在盒内，但已脱离夹指，计成功。主要瓶颈仍在抓取阶段；放置阶段应补充张爪后的退爪动作。抽帧只能判断可见现象，不能确认控制误差或提前终止等根因。

成功 episode（从 0 编号）：`0, 1, 5, 6, 9, 10, 11, 13, 14, 17, 19, 20, 21, 23, 28, 31, 34, 35, 40, 41, 42, 48, 49`。

数据构成为原始 100 条、R1 纠正 21 条、R2 纠正 19 条；实际微调训练 134 条（100+18+16），R2 验证 3 条，R1 原验证 3 条继续排除。纠正片段不等同于完整任务示范。

全部回合检查前视起始/中段/结束及腕视末帧；EP3/7/12/15/16/25/33/38/41/46/47 加密检查，EP7/16/25/46 另检查原分辨率末段。结果为视频抽帧初评，未获得操作者逐回合确认。

[完整双视角 8× 视频](../media/rollouts/act_ep100_dagger_r2_8x.mp4)。逐回合标签及视频时间见 annotations.json。

## ACT-100 + DAgger R1 追加评测（2026-12-03）

50 回合、19,134 帧，成功 **25/50（50.0%）**，失败 25 回合。原 ACT-100 为 16/50（32.0%），本次多成功 9 回合，提高 **18 个百分点**。与 ACT150 DAgger R1 的 50% 持平，高于 ACT50 DAgger R1 的 22%。这些是不同批次的描述性比较，未对初始布局和停止规则做严格配对，不据此断言统计显著或因果收益。

失败现象分为：20 回合未完成有效抓取/提起；2 回合（EP6、EP20）搬运后落在盒外；3 回合（EP14、EP30、EP41）到盒附近后仍挂在夹指附近，未完成释放。EP30 末帧可见夹指仍穿在胶带内，不能把张爪算作成功。EP12、EP21、EP28 虽侧立或贴盒壁，末段已脱离夹指并留在盒内，计成功。

成功 episode（从 0 编号）：`0, 1, 2, 4, 7, 10, 12, 13, 16, 18, 21, 22, 25, 28, 32, 35, 38, 39, 43, 44, 45, 46, 47, 48, 49`。

使用原始 100 条 + 21 条 R1 纠正（18 条训练、3 条验证），微调训练共 118 条。结果提示本轮纠正对 ACT100 的表现有改善，但残余失败仍以抓取阶段为主；放置阶段则需要覆盖避开盒沿、充分退爪和确认脱离的示教。

全部回合检查前视起始/中段/结束及腕视末段，EP6/12/14/20/21/25/28/30/41 加密核对，EP30 另查最后数帧。结果属于视频抽帧初评。

[完整双视角 8× 视频](../media/rollouts/act_ep100_dagger_r1_8x.mp4) · [EP30 释放失败证据](evidence/act_ep100_dagger_r1_dagger100_ep30_final.jpg)。逐回合标注和源视频时间见 annotations.json。

## ACT-50 + DAgger R1 追加评测

50 回合、12,808 帧，成功 **11/50（22.0%）**，失败 39 回合。原 ACT-50 为 15 次明确成功、1 次待确认（30%–32%）；本次低 **8–10 个百分点**。ACT-150 + DAgger 为 50%，本次低 28 个百分点。这组结果未复现 ACT-150 的提升，但测试布局和终止条件尚未配对，不能单凭本次录像断言训练退化。

37 回合截至结束未完成有效抓取/提起，胶带仍在桌面；2 回合（EP9、EP17）抓起后落在盒外。EP6 曾带起盒子，但末段盒子回落、胶带脱离夹指并留在盒内，计成功；EP29 虽有盒子倾斜和贴边落放，末段仍在盒内，计成功。主要瓶颈仍是抓取，而非所有失败都发生在释放阶段。

成功 episode（从 0 编号）：`1, 2, 3, 6, 7, 10, 12, 22, 29, 40, 49`。

使用原始 50 条轨迹和相同的 21 条纠正片段，其中 18 条纠正用于微调、3 条作验证，共 68 条训练。纠正数据来自 ACT150 的采集分布，对 ACT50 自身常见失败是否覆盖充分，需要另行验证。后续可优先针对 ACT50 的抓取失败收集纠正，再在同一布局清单比较微调前后表现。

本次检查全部回合前视起始/中段/结束和腕视末段，对 EP6/9/17/29/40/49 加密检查，并复核 EP6 最后几帧。仍为抽帧视频初评，不是操作员确认标签。

[完整双视角 8× 视频](../media/rollouts/act_ep050_dagger_r1_8x.mp4) · [EP6 末段证据](evidence/act_ep050_dagger_r1_dagger50_ep6_final.jpg)。逐回合标注与源视频时间见 annotations.json。

## ACT-150 + DAgger R1 追加评测

当前有效数据为 50 回合、16,872 帧。此前按用户要求删除的 89 帧回合不计入本次评测；后续录制重新使用了 episode 43 编号，当前 EP43 是新的有效回合。

成功 **25/50（50.0%）**，失败 25 回合。对比原 ACT-150 的 12/50（24.0%），本次多成功 13 回合，提升 **26 个百分点**。初始位置、测试难度和终止规则未做配对核验，因此是描述性提升，不能据此单独证明 DAgger 的因果收益。

训练数据为原始 150 条 + 21 条 DAgger 纠正片段；实际微调使用原始 150 条和 18 条纠正，另 3 条纠正作验证。纠正片段不等同于 21 条完整任务示范。

失败现象：23 回合截至结束未完成有效抓取/提起；2 回合（EP30、EP47）搬到盒子上方后仍挂在夹指附近。EP18 末段胶带已落到盒底，计成功。主要剩余瓶颈仍是抓取完成度，同时需要补充“张爪—退爪—胶带完全脱离”的示教。视频只能支持这些可见现象，不能直接区分对位误差、动作时序和人为提前结束。

成功 episode（从 0 编号）：`4, 5, 6, 7, 8, 9, 12, 13, 16, 17, 18, 19, 20, 21, 22, 24, 26, 28, 29, 32, 34, 37, 39, 43, 49`。

全 50 回合检查前视起始/中段/结束及腕视结束帧，并对 EP18/30/47 加密检查末段；结果仍标注为视频初评。逐回合标签和源视频时间段见 annotations.json。

[完整双视角 8× 视频](../media/rollouts/act_ep150_dagger_r1_8x.mp4) · [EP30 释放失败证据](evidence/act_ep150_dagger_r1_dagger_detail_30.jpg) · [EP47 释放失败证据](evidence/act_ep150_dagger_r1_dagger_detail_47.jpg)

## 结果分析与失败原因

Full fine-tuning 在当前 50 / 100 条设置中均领先 ACT 与 expert-only。Full 由 60% 到 66%，expert-only 的 50 / 100 / 150 条版本分别为 28% / 40% / 26%；ACT 为 24%–32%，没有随数据规模稳定增加。样本量有限且部署条件未完全审计，不能将差异全归因于模型结构或微调范围。

| 可见现象 | 具体例子（episode 从 0 编号） | 支持的判断 | 尚不能断言的根因 / 下一步验证 |
|---|---|---|---|
| 接近胶带后未完成提起，录像在抓取附近结束 | ACT-50 EP06；ACT-150 EP02；Full-100 EP24 | 抓取或提起阶段未完成 | 对位偏差、闭合时序与提前终止需结合连续视频、夹爪状态和终止日志区分 |
| 胶带仍在桌上，机械臂已移向盒子 | Expert-only-50 EP00/01；Full-50 EP11 | 未完成抓取后仍执行后续搬运动作 | 可能缺少有效的抓取后反馈；需检查观测、动作分块与恢复策略，不能只凭画面认定视觉模型失效 |
| 搬运至盒附近，但胶带最终在盒外 | Full-50 EP43/45；ACT-150 EP13 | 搬运/放置/释放阶段失败 | 可能与落点、释放时序或滑落有关，需细查夹爪命令、实际宽度及末端轨迹 |
| 夹爪已张开，胶带仍挂在夹指附近 | ACT-50 EP19 | “张爪”不等于完成释放 | 应检查胶带与夹指接触方式及退爪路径；不直接归为夹爪硬件故障 |
| 胶带靠盒壁，是否完全脱离夹指不明确 | ACT-50 EP25 | 待确认，不强行二分 | 建议操作员核对原片或现场记录 |

推荐后续按相同初始布局清单和终止规则复测；保留成功/失败按键标签、终止原因与恢复次数。针对失败位置补充示范，并分别统计抓取成功率、搬运保持率和最终放置成功率。LoRA 和SmolVLA Full-150 版本到齐后使用同一协议追加。

## 视频与复现

全部回合按原视频文件顺序连接，前视与腕视并排，时间戳压缩为原来的 1/8，输出 H.264 / yuv420p / 30 FPS；12 个成片时长均与 `sum(length)/30/8` 相差小于 0.15 秒。成片涵盖全部已保存回合，不包含未录制的复位时间。原数据未修改。

独立动图仅作预览：每方法选择编号最小的成功回合和编号最小的失败回合，仍按 8×。完整 MP4 保留所有回合。VTT 字幕提供回合编号和初评标签，画廊提供跳转按钮。播放记录时间不等于真实任务完成耗时，不使用该时长比较推理延迟。

[视频画廊](index.html) · [标签及源视频时间段](annotations.json) · [汇总数据](summary.json)

## 逐回合审计

S = 成功，F = 失败，U = 待确认。点击回合链接定位到 8× 合集中的对应时间。原视频文件与原始时间范围保存在 annotations.json 中。下方证据图按 episode 顺序排列。


### act_ep050

30.0%–32.0% · 15 成功 / 34 失败 / 1 待确认 · 50 回合。

[EP00 S](../media/rollouts/act_ep050_8x.mp4#t=0.000,1.550) [EP01 S](../media/rollouts/act_ep050_8x.mp4#t=1.550,3.688) [EP02 F](../media/rollouts/act_ep050_8x.mp4#t=3.688,5.458) [EP03 F](../media/rollouts/act_ep050_8x.mp4#t=5.458,6.275) [EP04 F](../media/rollouts/act_ep050_8x.mp4#t=6.275,8.200) [EP05 F](../media/rollouts/act_ep050_8x.mp4#t=8.200,9.408) [EP06 F](../media/rollouts/act_ep050_8x.mp4#t=9.408,10.142) [EP07 F](../media/rollouts/act_ep050_8x.mp4#t=10.142,10.796) [EP08 S](../media/rollouts/act_ep050_8x.mp4#t=10.796,12.467) [EP09 F](../media/rollouts/act_ep050_8x.mp4#t=12.467,13.258) [EP10 F](../media/rollouts/act_ep050_8x.mp4#t=13.258,13.983) [EP11 S](../media/rollouts/act_ep050_8x.mp4#t=13.983,15.812) [EP12 F](../media/rollouts/act_ep050_8x.mp4#t=15.812,16.542) [EP13 F](../media/rollouts/act_ep050_8x.mp4#t=16.542,17.254) [EP14 F](../media/rollouts/act_ep050_8x.mp4#t=17.254,17.967) [EP15 F](../media/rollouts/act_ep050_8x.mp4#t=17.967,18.758) [EP16 F](../media/rollouts/act_ep050_8x.mp4#t=18.758,19.887) [EP17 F](../media/rollouts/act_ep050_8x.mp4#t=19.887,20.608) [EP18 F](../media/rollouts/act_ep050_8x.mp4#t=20.608,21.312) [EP19 F](../media/rollouts/act_ep050_8x.mp4#t=21.312,23.329) [EP20 F](../media/rollouts/act_ep050_8x.mp4#t=23.329,24.075) [EP21 S](../media/rollouts/act_ep050_8x.mp4#t=24.075,25.542) [EP22 S](../media/rollouts/act_ep050_8x.mp4#t=25.542,26.996) [EP23 F](../media/rollouts/act_ep050_8x.mp4#t=26.996,27.708) [EP24 F](../media/rollouts/act_ep050_8x.mp4#t=27.708,29.429) [EP25 U](../media/rollouts/act_ep050_8x.mp4#t=29.429,31.225) [EP26 F](../media/rollouts/act_ep050_8x.mp4#t=31.225,31.975) [EP27 F](../media/rollouts/act_ep050_8x.mp4#t=31.975,33.617) [EP28 F](../media/rollouts/act_ep050_8x.mp4#t=33.617,34.925) [EP29 S](../media/rollouts/act_ep050_8x.mp4#t=34.925,36.579) [EP30 F](../media/rollouts/act_ep050_8x.mp4#t=36.579,37.337) [EP31 F](../media/rollouts/act_ep050_8x.mp4#t=37.337,38.542) [EP32 S](../media/rollouts/act_ep050_8x.mp4#t=38.542,40.204) [EP33 F](../media/rollouts/act_ep050_8x.mp4#t=40.204,41.021) [EP34 S](../media/rollouts/act_ep050_8x.mp4#t=41.021,42.575) [EP35 F](../media/rollouts/act_ep050_8x.mp4#t=42.575,43.225) [EP36 F](../media/rollouts/act_ep050_8x.mp4#t=43.225,44.050) [EP37 S](../media/rollouts/act_ep050_8x.mp4#t=44.050,45.587) [EP38 S](../media/rollouts/act_ep050_8x.mp4#t=45.587,47.083) [EP39 F](../media/rollouts/act_ep050_8x.mp4#t=47.083,47.792) [EP40 S](../media/rollouts/act_ep050_8x.mp4#t=47.792,49.387) [EP41 F](../media/rollouts/act_ep050_8x.mp4#t=49.387,50.129) [EP42 S](../media/rollouts/act_ep050_8x.mp4#t=50.129,51.667) [EP43 F](../media/rollouts/act_ep050_8x.mp4#t=51.667,53.446) [EP44 F](../media/rollouts/act_ep050_8x.mp4#t=53.446,54.708) [EP45 F](../media/rollouts/act_ep050_8x.mp4#t=54.708,55.867) [EP46 S](../media/rollouts/act_ep050_8x.mp4#t=55.867,57.487) [EP47 F](../media/rollouts/act_ep050_8x.mp4#t=57.487,58.254) [EP48 S](../media/rollouts/act_ep050_8x.mp4#t=58.254,59.912) [EP49 F](../media/rollouts/act_ep050_8x.mp4#t=59.912,61.729)

[前视末段 0–24](evidence/act_ep050_0.jpg) · [腕视末段](evidence/act_ep050_wrist_0.jpg)  
[前视末段 25–49](evidence/act_ep050_25.jpg) · [腕视末段](evidence/act_ep050_wrist_25.jpg)  

时序抽帧：[0–9](evidence/act_ep050_seq_0.jpg) · [10–19](evidence/act_ep050_seq_10.jpg) · [20–29](evidence/act_ep050_seq_20.jpg) · [30–39](evidence/act_ep050_seq_30.jpg) · [40–49](evidence/act_ep050_seq_40.jpg)

### act_ep100

32.0% · 16 成功 / 34 失败 / 0 待确认 · 50 回合。

[EP00 S](../media/rollouts/act_ep100_8x.mp4#t=0.000,2.413) [EP01 F](../media/rollouts/act_ep100_8x.mp4#t=2.413,4.696) [EP02 F](../media/rollouts/act_ep100_8x.mp4#t=4.696,5.879) [EP03 S](../media/rollouts/act_ep100_8x.mp4#t=5.879,9.129) [EP04 S](../media/rollouts/act_ep100_8x.mp4#t=9.129,11.150) [EP05 F](../media/rollouts/act_ep100_8x.mp4#t=11.150,12.938) [EP06 F](../media/rollouts/act_ep100_8x.mp4#t=12.938,14.425) [EP07 F](../media/rollouts/act_ep100_8x.mp4#t=14.425,15.275) [EP08 F](../media/rollouts/act_ep100_8x.mp4#t=15.275,16.708) [EP09 S](../media/rollouts/act_ep100_8x.mp4#t=16.708,19.192) [EP10 S](../media/rollouts/act_ep100_8x.mp4#t=19.192,21.225) [EP11 F](../media/rollouts/act_ep100_8x.mp4#t=21.225,22.300) [EP12 F](../media/rollouts/act_ep100_8x.mp4#t=22.300,23.304) [EP13 S](../media/rollouts/act_ep100_8x.mp4#t=23.304,25.196) [EP14 F](../media/rollouts/act_ep100_8x.mp4#t=25.196,26.254) [EP15 S](../media/rollouts/act_ep100_8x.mp4#t=26.254,28.567) [EP16 F](../media/rollouts/act_ep100_8x.mp4#t=28.567,29.454) [EP17 F](../media/rollouts/act_ep100_8x.mp4#t=29.454,31.425) [EP18 F](../media/rollouts/act_ep100_8x.mp4#t=31.425,32.508) [EP19 S](../media/rollouts/act_ep100_8x.mp4#t=32.508,34.354) [EP20 S](../media/rollouts/act_ep100_8x.mp4#t=34.354,36.267) [EP21 F](../media/rollouts/act_ep100_8x.mp4#t=36.267,37.279) [EP22 F](../media/rollouts/act_ep100_8x.mp4#t=37.279,41.879) [EP23 F](../media/rollouts/act_ep100_8x.mp4#t=41.879,44.067) [EP24 S](../media/rollouts/act_ep100_8x.mp4#t=44.067,45.996) [EP25 F](../media/rollouts/act_ep100_8x.mp4#t=45.996,47.117) [EP26 S](../media/rollouts/act_ep100_8x.mp4#t=47.117,49.054) [EP27 F](../media/rollouts/act_ep100_8x.mp4#t=49.054,50.025) [EP28 F](../media/rollouts/act_ep100_8x.mp4#t=50.025,51.729) [EP29 S](../media/rollouts/act_ep100_8x.mp4#t=51.729,53.987) [EP30 F](../media/rollouts/act_ep100_8x.mp4#t=53.987,55.475) [EP31 F](../media/rollouts/act_ep100_8x.mp4#t=55.475,57.625) [EP32 F](../media/rollouts/act_ep100_8x.mp4#t=57.625,58.679) [EP33 S](../media/rollouts/act_ep100_8x.mp4#t=58.679,60.667) [EP34 F](../media/rollouts/act_ep100_8x.mp4#t=60.667,61.571) [EP35 S](../media/rollouts/act_ep100_8x.mp4#t=61.571,63.475) [EP36 F](../media/rollouts/act_ep100_8x.mp4#t=63.475,66.204) [EP37 S](../media/rollouts/act_ep100_8x.mp4#t=66.204,68.829) [EP38 F](../media/rollouts/act_ep100_8x.mp4#t=68.829,70.396) [EP39 F](../media/rollouts/act_ep100_8x.mp4#t=70.396,71.258) [EP40 F](../media/rollouts/act_ep100_8x.mp4#t=71.258,72.125) [EP41 F](../media/rollouts/act_ep100_8x.mp4#t=72.125,74.212) [EP42 F](../media/rollouts/act_ep100_8x.mp4#t=74.212,75.175) [EP43 F](../media/rollouts/act_ep100_8x.mp4#t=75.175,76.158) [EP44 F](../media/rollouts/act_ep100_8x.mp4#t=76.158,78.721) [EP45 F](../media/rollouts/act_ep100_8x.mp4#t=78.721,79.779) [EP46 S](../media/rollouts/act_ep100_8x.mp4#t=79.779,81.717) [EP47 F](../media/rollouts/act_ep100_8x.mp4#t=81.717,84.121) [EP48 F](../media/rollouts/act_ep100_8x.mp4#t=84.121,85.946) [EP49 F](../media/rollouts/act_ep100_8x.mp4#t=85.946,88.371)

[前视末段 0–24](evidence/act_ep100_0.jpg) · [腕视末段](evidence/act_ep100_wrist_0.jpg)  
[前视末段 25–49](evidence/act_ep100_25.jpg) · [腕视末段](evidence/act_ep100_wrist_25.jpg)  

时序抽帧：[0–9](evidence/act_ep100_seq_0.jpg) · [10–19](evidence/act_ep100_seq_10.jpg) · [20–29](evidence/act_ep100_seq_20.jpg) · [30–39](evidence/act_ep100_seq_30.jpg) · [40–49](evidence/act_ep100_seq_40.jpg)

### act_ep150

24.0% · 12 成功 / 38 失败 / 0 待确认 · 50 回合。

[EP00 F](../media/rollouts/act_ep150_8x.mp4#t=0.000,1.383) [EP01 S](../media/rollouts/act_ep150_8x.mp4#t=1.383,3.225) [EP02 F](../media/rollouts/act_ep150_8x.mp4#t=3.225,4.237) [EP03 F](../media/rollouts/act_ep150_8x.mp4#t=4.237,5.446) [EP04 F](../media/rollouts/act_ep150_8x.mp4#t=5.446,6.537) [EP05 S](../media/rollouts/act_ep150_8x.mp4#t=6.537,8.567) [EP06 S](../media/rollouts/act_ep150_8x.mp4#t=8.567,10.325) [EP07 F](../media/rollouts/act_ep150_8x.mp4#t=10.325,11.496) [EP08 S](../media/rollouts/act_ep150_8x.mp4#t=11.496,13.333) [EP09 S](../media/rollouts/act_ep150_8x.mp4#t=13.333,14.954) [EP10 F](../media/rollouts/act_ep150_8x.mp4#t=14.954,15.800) [EP11 F](../media/rollouts/act_ep150_8x.mp4#t=15.800,16.812) [EP12 F](../media/rollouts/act_ep150_8x.mp4#t=16.812,17.850) [EP13 F](../media/rollouts/act_ep150_8x.mp4#t=17.850,19.725) [EP14 S](../media/rollouts/act_ep150_8x.mp4#t=19.725,21.683) [EP15 F](../media/rollouts/act_ep150_8x.mp4#t=21.683,22.617) [EP16 F](../media/rollouts/act_ep150_8x.mp4#t=22.617,23.646) [EP17 F](../media/rollouts/act_ep150_8x.mp4#t=23.646,24.125) [EP18 F](../media/rollouts/act_ep150_8x.mp4#t=24.125,25.200) [EP19 S](../media/rollouts/act_ep150_8x.mp4#t=25.200,27.275) [EP20 F](../media/rollouts/act_ep150_8x.mp4#t=27.275,28.167) [EP21 F](../media/rollouts/act_ep150_8x.mp4#t=28.167,29.000) [EP22 F](../media/rollouts/act_ep150_8x.mp4#t=29.000,29.471) [EP23 S](../media/rollouts/act_ep150_8x.mp4#t=29.471,31.387) [EP24 F](../media/rollouts/act_ep150_8x.mp4#t=31.387,32.275) [EP25 F](../media/rollouts/act_ep150_8x.mp4#t=32.275,33.200) [EP26 F](../media/rollouts/act_ep150_8x.mp4#t=33.200,34.029) [EP27 F](../media/rollouts/act_ep150_8x.mp4#t=34.029,34.979) [EP28 F](../media/rollouts/act_ep150_8x.mp4#t=34.979,35.854) [EP29 S](../media/rollouts/act_ep150_8x.mp4#t=35.854,37.571) [EP30 S](../media/rollouts/act_ep150_8x.mp4#t=37.571,39.258) [EP31 F](../media/rollouts/act_ep150_8x.mp4#t=39.258,40.133) [EP32 F](../media/rollouts/act_ep150_8x.mp4#t=40.133,41.038) [EP33 F](../media/rollouts/act_ep150_8x.mp4#t=41.038,42.317) [EP34 F](../media/rollouts/act_ep150_8x.mp4#t=42.317,43.367) [EP35 F](../media/rollouts/act_ep150_8x.mp4#t=43.367,44.154) [EP36 F](../media/rollouts/act_ep150_8x.mp4#t=44.154,45.146) [EP37 F](../media/rollouts/act_ep150_8x.mp4#t=45.146,46.046) [EP38 F](../media/rollouts/act_ep150_8x.mp4#t=46.046,46.975) [EP39 F](../media/rollouts/act_ep150_8x.mp4#t=46.975,47.996) [EP40 S](../media/rollouts/act_ep150_8x.mp4#t=47.996,49.842) [EP41 F](../media/rollouts/act_ep150_8x.mp4#t=49.842,50.767) [EP42 F](../media/rollouts/act_ep150_8x.mp4#t=50.767,51.771) [EP43 F](../media/rollouts/act_ep150_8x.mp4#t=51.771,52.629) [EP44 F](../media/rollouts/act_ep150_8x.mp4#t=52.629,53.442) [EP45 F](../media/rollouts/act_ep150_8x.mp4#t=53.442,54.233) [EP46 S](../media/rollouts/act_ep150_8x.mp4#t=54.233,55.913) [EP47 F](../media/rollouts/act_ep150_8x.mp4#t=55.913,56.638) [EP48 F](../media/rollouts/act_ep150_8x.mp4#t=56.638,57.450) [EP49 F](../media/rollouts/act_ep150_8x.mp4#t=57.450,58.404)

[前视末段 0–24](evidence/act_ep150_0.jpg) · [腕视末段](evidence/act_ep150_wrist_0.jpg)  
[前视末段 25–49](evidence/act_ep150_25.jpg) · [腕视末段](evidence/act_ep150_wrist_25.jpg)  

时序抽帧：[0–9](evidence/act_ep150_seq_0.jpg) · [10–19](evidence/act_ep150_seq_10.jpg) · [20–29](evidence/act_ep150_seq_20.jpg) · [30–39](evidence/act_ep150_seq_30.jpg) · [40–49](evidence/act_ep150_seq_40.jpg)

### smolvla_expert_only_ep050

28.0% · 14 成功 / 36 失败 / 0 待确认 · 50 回合。

[EP00 F](../media/rollouts/smolvla_expert_only_ep050_8x.mp4#t=0.000,1.496) [EP01 F](../media/rollouts/smolvla_expert_only_ep050_8x.mp4#t=1.496,2.900) [EP02 F](../media/rollouts/smolvla_expert_only_ep050_8x.mp4#t=2.900,4.592) [EP03 S](../media/rollouts/smolvla_expert_only_ep050_8x.mp4#t=4.592,6.558) [EP04 F](../media/rollouts/smolvla_expert_only_ep050_8x.mp4#t=6.558,7.854) [EP05 F](../media/rollouts/smolvla_expert_only_ep050_8x.mp4#t=7.854,9.108) [EP06 F](../media/rollouts/smolvla_expert_only_ep050_8x.mp4#t=9.108,10.642) [EP07 S](../media/rollouts/smolvla_expert_only_ep050_8x.mp4#t=10.642,12.488) [EP08 S](../media/rollouts/smolvla_expert_only_ep050_8x.mp4#t=12.488,14.388) [EP09 F](../media/rollouts/smolvla_expert_only_ep050_8x.mp4#t=14.388,15.425) [EP10 F](../media/rollouts/smolvla_expert_only_ep050_8x.mp4#t=15.425,17.758) [EP11 F](../media/rollouts/smolvla_expert_only_ep050_8x.mp4#t=17.758,18.917) [EP12 S](../media/rollouts/smolvla_expert_only_ep050_8x.mp4#t=18.917,21.246) [EP13 S](../media/rollouts/smolvla_expert_only_ep050_8x.mp4#t=21.246,23.587) [EP14 F](../media/rollouts/smolvla_expert_only_ep050_8x.mp4#t=23.587,25.783) [EP15 F](../media/rollouts/smolvla_expert_only_ep050_8x.mp4#t=25.783,26.612) [EP16 F](../media/rollouts/smolvla_expert_only_ep050_8x.mp4#t=26.612,27.775) [EP17 F](../media/rollouts/smolvla_expert_only_ep050_8x.mp4#t=27.775,29.587) [EP18 F](../media/rollouts/smolvla_expert_only_ep050_8x.mp4#t=29.587,31.092) [EP19 F](../media/rollouts/smolvla_expert_only_ep050_8x.mp4#t=31.092,33.642) [EP20 F](../media/rollouts/smolvla_expert_only_ep050_8x.mp4#t=33.642,35.012) [EP21 F](../media/rollouts/smolvla_expert_only_ep050_8x.mp4#t=35.012,36.058) [EP22 F](../media/rollouts/smolvla_expert_only_ep050_8x.mp4#t=36.058,37.008) [EP23 S](../media/rollouts/smolvla_expert_only_ep050_8x.mp4#t=37.008,38.958) [EP24 S](../media/rollouts/smolvla_expert_only_ep050_8x.mp4#t=38.958,41.413) [EP25 S](../media/rollouts/smolvla_expert_only_ep050_8x.mp4#t=41.413,43.433) [EP26 F](../media/rollouts/smolvla_expert_only_ep050_8x.mp4#t=43.433,44.879) [EP27 F](../media/rollouts/smolvla_expert_only_ep050_8x.mp4#t=44.879,46.425) [EP28 F](../media/rollouts/smolvla_expert_only_ep050_8x.mp4#t=46.425,47.842) [EP29 S](../media/rollouts/smolvla_expert_only_ep050_8x.mp4#t=47.842,49.621) [EP30 F](../media/rollouts/smolvla_expert_only_ep050_8x.mp4#t=49.621,50.458) [EP31 F](../media/rollouts/smolvla_expert_only_ep050_8x.mp4#t=50.458,51.796) [EP32 S](../media/rollouts/smolvla_expert_only_ep050_8x.mp4#t=51.796,53.712) [EP33 F](../media/rollouts/smolvla_expert_only_ep050_8x.mp4#t=53.712,55.154) [EP34 S](../media/rollouts/smolvla_expert_only_ep050_8x.mp4#t=55.154,56.925) [EP35 F](../media/rollouts/smolvla_expert_only_ep050_8x.mp4#t=56.925,57.854) [EP36 S](../media/rollouts/smolvla_expert_only_ep050_8x.mp4#t=57.854,59.758) [EP37 F](../media/rollouts/smolvla_expert_only_ep050_8x.mp4#t=59.758,60.750) [EP38 S](../media/rollouts/smolvla_expert_only_ep050_8x.mp4#t=60.750,62.642) [EP39 F](../media/rollouts/smolvla_expert_only_ep050_8x.mp4#t=62.642,63.471) [EP40 F](../media/rollouts/smolvla_expert_only_ep050_8x.mp4#t=63.471,64.496) [EP41 F](../media/rollouts/smolvla_expert_only_ep050_8x.mp4#t=64.496,65.554) [EP42 F](../media/rollouts/smolvla_expert_only_ep050_8x.mp4#t=65.554,66.346) [EP43 F](../media/rollouts/smolvla_expert_only_ep050_8x.mp4#t=66.346,67.183) [EP44 S](../media/rollouts/smolvla_expert_only_ep050_8x.mp4#t=67.183,69.129) [EP45 F](../media/rollouts/smolvla_expert_only_ep050_8x.mp4#t=69.129,70.367) [EP46 F](../media/rollouts/smolvla_expert_only_ep050_8x.mp4#t=70.367,71.338) [EP47 F](../media/rollouts/smolvla_expert_only_ep050_8x.mp4#t=71.338,72.863) [EP48 F](../media/rollouts/smolvla_expert_only_ep050_8x.mp4#t=72.863,74.742) [EP49 F](../media/rollouts/smolvla_expert_only_ep050_8x.mp4#t=74.742,77.067)

[前视末段 0–24](evidence/smolvla_expert_only_ep050_0.jpg) · [腕视末段](evidence/smolvla_expert_only_ep050_wrist_0.jpg)  
[前视末段 25–49](evidence/smolvla_expert_only_ep050_25.jpg) · [腕视末段](evidence/smolvla_expert_only_ep050_wrist_25.jpg)  

时序抽帧：[0–9](evidence/smolvla_expert_only_ep050_seq_0.jpg) · [10–19](evidence/smolvla_expert_only_ep050_seq_10.jpg) · [20–29](evidence/smolvla_expert_only_ep050_seq_20.jpg) · [30–39](evidence/smolvla_expert_only_ep050_seq_30.jpg) · [40–49](evidence/smolvla_expert_only_ep050_seq_40.jpg)

### smolvla_expert_only_ep100

40.0% · 20 成功 / 30 失败 / 0 待确认 · 50 回合。

[EP00 S](../media/rollouts/smolvla_expert_only_ep100_8x.mp4#t=0.000,1.754) [EP01 S](../media/rollouts/smolvla_expert_only_ep100_8x.mp4#t=1.754,3.729) [EP02 F](../media/rollouts/smolvla_expert_only_ep100_8x.mp4#t=3.729,5.867) [EP03 F](../media/rollouts/smolvla_expert_only_ep100_8x.mp4#t=5.867,7.746) [EP04 S](../media/rollouts/smolvla_expert_only_ep100_8x.mp4#t=7.746,9.954) [EP05 F](../media/rollouts/smolvla_expert_only_ep100_8x.mp4#t=9.954,11.858) [EP06 F](../media/rollouts/smolvla_expert_only_ep100_8x.mp4#t=11.858,14.392) [EP07 S](../media/rollouts/smolvla_expert_only_ep100_8x.mp4#t=14.392,16.387) [EP08 S](../media/rollouts/smolvla_expert_only_ep100_8x.mp4#t=16.387,18.208) [EP09 F](../media/rollouts/smolvla_expert_only_ep100_8x.mp4#t=18.208,19.325) [EP10 F](../media/rollouts/smolvla_expert_only_ep100_8x.mp4#t=19.325,22.208) [EP11 F](../media/rollouts/smolvla_expert_only_ep100_8x.mp4#t=22.208,23.817) [EP12 F](../media/rollouts/smolvla_expert_only_ep100_8x.mp4#t=23.817,25.592) [EP13 S](../media/rollouts/smolvla_expert_only_ep100_8x.mp4#t=25.592,27.425) [EP14 F](../media/rollouts/smolvla_expert_only_ep100_8x.mp4#t=27.425,29.721) [EP15 F](../media/rollouts/smolvla_expert_only_ep100_8x.mp4#t=29.721,31.396) [EP16 F](../media/rollouts/smolvla_expert_only_ep100_8x.mp4#t=31.396,32.342) [EP17 F](../media/rollouts/smolvla_expert_only_ep100_8x.mp4#t=32.342,33.438) [EP18 F](../media/rollouts/smolvla_expert_only_ep100_8x.mp4#t=33.438,35.125) [EP19 F](../media/rollouts/smolvla_expert_only_ep100_8x.mp4#t=35.125,36.513) [EP20 S](../media/rollouts/smolvla_expert_only_ep100_8x.mp4#t=36.513,38.233) [EP21 F](../media/rollouts/smolvla_expert_only_ep100_8x.mp4#t=38.233,39.575) [EP22 S](../media/rollouts/smolvla_expert_only_ep100_8x.mp4#t=39.575,41.562) [EP23 S](../media/rollouts/smolvla_expert_only_ep100_8x.mp4#t=41.562,43.475) [EP24 F](../media/rollouts/smolvla_expert_only_ep100_8x.mp4#t=43.475,46.817) [EP25 S](../media/rollouts/smolvla_expert_only_ep100_8x.mp4#t=46.817,48.825) [EP26 S](../media/rollouts/smolvla_expert_only_ep100_8x.mp4#t=48.825,50.571) [EP27 F](../media/rollouts/smolvla_expert_only_ep100_8x.mp4#t=50.571,52.487) [EP28 F](../media/rollouts/smolvla_expert_only_ep100_8x.mp4#t=52.487,54.375) [EP29 S](../media/rollouts/smolvla_expert_only_ep100_8x.mp4#t=54.375,56.267) [EP30 F](../media/rollouts/smolvla_expert_only_ep100_8x.mp4#t=56.267,57.458) [EP31 F](../media/rollouts/smolvla_expert_only_ep100_8x.mp4#t=57.458,58.921) [EP32 F](../media/rollouts/smolvla_expert_only_ep100_8x.mp4#t=58.921,60.354) [EP33 S](../media/rollouts/smolvla_expert_only_ep100_8x.mp4#t=60.354,62.704) [EP34 S](../media/rollouts/smolvla_expert_only_ep100_8x.mp4#t=62.704,64.763) [EP35 F](../media/rollouts/smolvla_expert_only_ep100_8x.mp4#t=64.763,66.642) [EP36 S](../media/rollouts/smolvla_expert_only_ep100_8x.mp4#t=66.642,68.496) [EP37 S](../media/rollouts/smolvla_expert_only_ep100_8x.mp4#t=68.496,70.317) [EP38 S](../media/rollouts/smolvla_expert_only_ep100_8x.mp4#t=70.317,72.371) [EP39 F](../media/rollouts/smolvla_expert_only_ep100_8x.mp4#t=72.371,73.429) [EP40 S](../media/rollouts/smolvla_expert_only_ep100_8x.mp4#t=73.429,75.446) [EP41 F](../media/rollouts/smolvla_expert_only_ep100_8x.mp4#t=75.446,76.513) [EP42 F](../media/rollouts/smolvla_expert_only_ep100_8x.mp4#t=76.513,78.075) [EP43 S](../media/rollouts/smolvla_expert_only_ep100_8x.mp4#t=78.075,79.900) [EP44 F](../media/rollouts/smolvla_expert_only_ep100_8x.mp4#t=79.900,81.142) [EP45 F](../media/rollouts/smolvla_expert_only_ep100_8x.mp4#t=81.142,82.529) [EP46 F](../media/rollouts/smolvla_expert_only_ep100_8x.mp4#t=82.529,83.575) [EP47 F](../media/rollouts/smolvla_expert_only_ep100_8x.mp4#t=83.575,84.679) [EP48 F](../media/rollouts/smolvla_expert_only_ep100_8x.mp4#t=84.679,85.696) [EP49 S](../media/rollouts/smolvla_expert_only_ep100_8x.mp4#t=85.696,87.758)

[前视末段 0–24](evidence/smolvla_expert_only_ep100_0.jpg) · [腕视末段](evidence/smolvla_expert_only_ep100_wrist_0.jpg)  
[前视末段 25–49](evidence/smolvla_expert_only_ep100_25.jpg) · [腕视末段](evidence/smolvla_expert_only_ep100_wrist_25.jpg)  

时序抽帧：[0–9](evidence/smolvla_expert_only_ep100_seq_0.jpg) · [10–19](evidence/smolvla_expert_only_ep100_seq_10.jpg) · [20–29](evidence/smolvla_expert_only_ep100_seq_20.jpg) · [30–39](evidence/smolvla_expert_only_ep100_seq_30.jpg) · [40–49](evidence/smolvla_expert_only_ep100_seq_40.jpg)

### smolvla_full_finetune_ep050

60.0% · 30 成功 / 20 失败 / 0 待确认 · 50 回合。

[EP00 S](../media/rollouts/smolvla_full_finetune_ep050_8x.mp4#t=0.000,1.671) [EP01 F](../media/rollouts/smolvla_full_finetune_ep050_8x.mp4#t=1.671,2.925) [EP02 S](../media/rollouts/smolvla_full_finetune_ep050_8x.mp4#t=2.925,5.108) [EP03 F](../media/rollouts/smolvla_full_finetune_ep050_8x.mp4#t=5.108,6.112) [EP04 S](../media/rollouts/smolvla_full_finetune_ep050_8x.mp4#t=6.112,7.817) [EP05 F](../media/rollouts/smolvla_full_finetune_ep050_8x.mp4#t=7.817,9.662) [EP06 S](../media/rollouts/smolvla_full_finetune_ep050_8x.mp4#t=9.662,11.262) [EP07 S](../media/rollouts/smolvla_full_finetune_ep050_8x.mp4#t=11.262,12.983) [EP08 S](../media/rollouts/smolvla_full_finetune_ep050_8x.mp4#t=12.983,14.679) [EP09 S](../media/rollouts/smolvla_full_finetune_ep050_8x.mp4#t=14.679,16.358) [EP10 S](../media/rollouts/smolvla_full_finetune_ep050_8x.mp4#t=16.358,18.250) [EP11 F](../media/rollouts/smolvla_full_finetune_ep050_8x.mp4#t=18.250,20.962) [EP12 S](../media/rollouts/smolvla_full_finetune_ep050_8x.mp4#t=20.962,24.958) [EP13 S](../media/rollouts/smolvla_full_finetune_ep050_8x.mp4#t=24.958,26.592) [EP14 S](../media/rollouts/smolvla_full_finetune_ep050_8x.mp4#t=26.592,30.583) [EP15 S](../media/rollouts/smolvla_full_finetune_ep050_8x.mp4#t=30.583,32.092) [EP16 F](../media/rollouts/smolvla_full_finetune_ep050_8x.mp4#t=32.092,34.592) [EP17 S](../media/rollouts/smolvla_full_finetune_ep050_8x.mp4#t=34.592,36.325) [EP18 S](../media/rollouts/smolvla_full_finetune_ep050_8x.mp4#t=36.325,37.996) [EP19 F](../media/rollouts/smolvla_full_finetune_ep050_8x.mp4#t=37.996,41.154) [EP20 S](../media/rollouts/smolvla_full_finetune_ep050_8x.mp4#t=41.154,42.800) [EP21 F](../media/rollouts/smolvla_full_finetune_ep050_8x.mp4#t=42.800,44.662) [EP22 F](../media/rollouts/smolvla_full_finetune_ep050_8x.mp4#t=44.662,46.100) [EP23 F](../media/rollouts/smolvla_full_finetune_ep050_8x.mp4#t=46.100,48.125) [EP24 S](../media/rollouts/smolvla_full_finetune_ep050_8x.mp4#t=48.125,49.837) [EP25 S](../media/rollouts/smolvla_full_finetune_ep050_8x.mp4#t=49.837,51.550) [EP26 S](../media/rollouts/smolvla_full_finetune_ep050_8x.mp4#t=51.550,53.200) [EP27 S](../media/rollouts/smolvla_full_finetune_ep050_8x.mp4#t=53.200,54.883) [EP28 S](../media/rollouts/smolvla_full_finetune_ep050_8x.mp4#t=54.883,56.550) [EP29 S](../media/rollouts/smolvla_full_finetune_ep050_8x.mp4#t=56.550,58.146) [EP30 S](../media/rollouts/smolvla_full_finetune_ep050_8x.mp4#t=58.146,59.850) [EP31 F](../media/rollouts/smolvla_full_finetune_ep050_8x.mp4#t=59.850,61.758) [EP32 S](../media/rollouts/smolvla_full_finetune_ep050_8x.mp4#t=61.758,63.379) [EP33 S](../media/rollouts/smolvla_full_finetune_ep050_8x.mp4#t=63.379,65.487) [EP34 F](../media/rollouts/smolvla_full_finetune_ep050_8x.mp4#t=65.487,67.958) [EP35 F](../media/rollouts/smolvla_full_finetune_ep050_8x.mp4#t=67.958,69.258) [EP36 S](../media/rollouts/smolvla_full_finetune_ep050_8x.mp4#t=69.258,71.375) [EP37 S](../media/rollouts/smolvla_full_finetune_ep050_8x.mp4#t=71.375,72.879) [EP38 F](../media/rollouts/smolvla_full_finetune_ep050_8x.mp4#t=72.879,74.042) [EP39 F](../media/rollouts/smolvla_full_finetune_ep050_8x.mp4#t=74.042,75.787) [EP40 F](../media/rollouts/smolvla_full_finetune_ep050_8x.mp4#t=75.787,77.250) [EP41 F](../media/rollouts/smolvla_full_finetune_ep050_8x.mp4#t=77.250,79.221) [EP42 F](../media/rollouts/smolvla_full_finetune_ep050_8x.mp4#t=79.221,80.787) [EP43 F](../media/rollouts/smolvla_full_finetune_ep050_8x.mp4#t=80.787,82.554) [EP44 F](../media/rollouts/smolvla_full_finetune_ep050_8x.mp4#t=82.554,83.629) [EP45 F](../media/rollouts/smolvla_full_finetune_ep050_8x.mp4#t=83.629,85.683) [EP46 S](../media/rollouts/smolvla_full_finetune_ep050_8x.mp4#t=85.683,87.425) [EP47 S](../media/rollouts/smolvla_full_finetune_ep050_8x.mp4#t=87.425,89.137) [EP48 S](../media/rollouts/smolvla_full_finetune_ep050_8x.mp4#t=89.137,90.821) [EP49 S](../media/rollouts/smolvla_full_finetune_ep050_8x.mp4#t=90.821,92.567)

[前视末段 0–24](evidence/smolvla_full_finetune_ep050_0.jpg) · [腕视末段](evidence/smolvla_full_finetune_ep050_wrist_0.jpg)  
[前视末段 25–49](evidence/smolvla_full_finetune_ep050_25.jpg) · [腕视末段](evidence/smolvla_full_finetune_ep050_wrist_25.jpg)  

时序抽帧：[0–9](evidence/smolvla_full_finetune_ep050_seq_0.jpg) · [10–19](evidence/smolvla_full_finetune_ep050_seq_10.jpg) · [20–29](evidence/smolvla_full_finetune_ep050_seq_20.jpg) · [30–39](evidence/smolvla_full_finetune_ep050_seq_30.jpg) · [40–49](evidence/smolvla_full_finetune_ep050_seq_40.jpg)

### smolvla_full_finetune_ep100

66.0% · 33 成功 / 17 失败 / 0 待确认 · 50 回合。

[EP00 S](../media/rollouts/smolvla_full_finetune_ep100_8x.mp4#t=0.000,1.725) [EP01 S](../media/rollouts/smolvla_full_finetune_ep100_8x.mp4#t=1.725,3.417) [EP02 S](../media/rollouts/smolvla_full_finetune_ep100_8x.mp4#t=3.417,5.179) [EP03 S](../media/rollouts/smolvla_full_finetune_ep100_8x.mp4#t=5.179,7.429) [EP04 S](../media/rollouts/smolvla_full_finetune_ep100_8x.mp4#t=7.429,8.954) [EP05 S](../media/rollouts/smolvla_full_finetune_ep100_8x.mp4#t=8.954,10.996) [EP06 F](../media/rollouts/smolvla_full_finetune_ep100_8x.mp4#t=10.996,13.167) [EP07 S](../media/rollouts/smolvla_full_finetune_ep100_8x.mp4#t=13.167,14.817) [EP08 S](../media/rollouts/smolvla_full_finetune_ep100_8x.mp4#t=14.817,16.588) [EP09 S](../media/rollouts/smolvla_full_finetune_ep100_8x.mp4#t=16.588,18.242) [EP10 S](../media/rollouts/smolvla_full_finetune_ep100_8x.mp4#t=18.242,20.079) [EP11 S](../media/rollouts/smolvla_full_finetune_ep100_8x.mp4#t=20.079,22.033) [EP12 S](../media/rollouts/smolvla_full_finetune_ep100_8x.mp4#t=22.033,23.604) [EP13 S](../media/rollouts/smolvla_full_finetune_ep100_8x.mp4#t=23.604,25.250) [EP14 S](../media/rollouts/smolvla_full_finetune_ep100_8x.mp4#t=25.250,26.875) [EP15 S](../media/rollouts/smolvla_full_finetune_ep100_8x.mp4#t=26.875,28.471) [EP16 S](../media/rollouts/smolvla_full_finetune_ep100_8x.mp4#t=28.471,29.887) [EP17 F](../media/rollouts/smolvla_full_finetune_ep100_8x.mp4#t=29.887,31.633) [EP18 S](../media/rollouts/smolvla_full_finetune_ep100_8x.mp4#t=31.633,33.513) [EP19 S](../media/rollouts/smolvla_full_finetune_ep100_8x.mp4#t=33.513,35.346) [EP20 S](../media/rollouts/smolvla_full_finetune_ep100_8x.mp4#t=35.346,37.358) [EP21 F](../media/rollouts/smolvla_full_finetune_ep100_8x.mp4#t=37.358,38.704) [EP22 S](../media/rollouts/smolvla_full_finetune_ep100_8x.mp4#t=38.704,40.338) [EP23 S](../media/rollouts/smolvla_full_finetune_ep100_8x.mp4#t=40.338,42.017) [EP24 F](../media/rollouts/smolvla_full_finetune_ep100_8x.mp4#t=42.017,42.983) [EP25 S](../media/rollouts/smolvla_full_finetune_ep100_8x.mp4#t=42.983,44.704) [EP26 F](../media/rollouts/smolvla_full_finetune_ep100_8x.mp4#t=44.704,45.896) [EP27 S](../media/rollouts/smolvla_full_finetune_ep100_8x.mp4#t=45.896,48.538) [EP28 F](../media/rollouts/smolvla_full_finetune_ep100_8x.mp4#t=48.538,52.083) [EP29 F](../media/rollouts/smolvla_full_finetune_ep100_8x.mp4#t=52.083,52.863) [EP30 S](../media/rollouts/smolvla_full_finetune_ep100_8x.mp4#t=52.863,54.825) [EP31 S](../media/rollouts/smolvla_full_finetune_ep100_8x.mp4#t=54.825,56.983) [EP32 F](../media/rollouts/smolvla_full_finetune_ep100_8x.mp4#t=56.983,58.600) [EP33 S](../media/rollouts/smolvla_full_finetune_ep100_8x.mp4#t=58.600,60.983) [EP34 S](../media/rollouts/smolvla_full_finetune_ep100_8x.mp4#t=60.983,62.650) [EP35 S](../media/rollouts/smolvla_full_finetune_ep100_8x.mp4#t=62.650,64.588) [EP36 S](../media/rollouts/smolvla_full_finetune_ep100_8x.mp4#t=64.588,66.242) [EP37 F](../media/rollouts/smolvla_full_finetune_ep100_8x.mp4#t=66.242,67.542) [EP38 F](../media/rollouts/smolvla_full_finetune_ep100_8x.mp4#t=67.542,68.854) [EP39 F](../media/rollouts/smolvla_full_finetune_ep100_8x.mp4#t=68.854,69.817) [EP40 F](../media/rollouts/smolvla_full_finetune_ep100_8x.mp4#t=69.817,71.067) [EP41 F](../media/rollouts/smolvla_full_finetune_ep100_8x.mp4#t=71.067,72.633) [EP42 S](../media/rollouts/smolvla_full_finetune_ep100_8x.mp4#t=72.633,74.429) [EP43 S](../media/rollouts/smolvla_full_finetune_ep100_8x.mp4#t=74.429,75.954) [EP44 F](../media/rollouts/smolvla_full_finetune_ep100_8x.mp4#t=75.954,77.471) [EP45 F](../media/rollouts/smolvla_full_finetune_ep100_8x.mp4#t=77.471,78.613) [EP46 S](../media/rollouts/smolvla_full_finetune_ep100_8x.mp4#t=78.613,82.346) [EP47 S](../media/rollouts/smolvla_full_finetune_ep100_8x.mp4#t=82.346,84.050) [EP48 F](../media/rollouts/smolvla_full_finetune_ep100_8x.mp4#t=84.050,84.979) [EP49 F](../media/rollouts/smolvla_full_finetune_ep100_8x.mp4#t=84.979,85.975)

[前视末段 0–24](evidence/smolvla_full_finetune_ep100_0.jpg) · [腕视末段](evidence/smolvla_full_finetune_ep100_wrist_0.jpg)  
[前视末段 25–49](evidence/smolvla_full_finetune_ep100_25.jpg) · [腕视末段](evidence/smolvla_full_finetune_ep100_wrist_25.jpg)  

时序抽帧：[0–9](evidence/smolvla_full_finetune_ep100_seq_0.jpg) · [10–19](evidence/smolvla_full_finetune_ep100_seq_10.jpg) · [20–29](evidence/smolvla_full_finetune_ep100_seq_20.jpg) · [30–39](evidence/smolvla_full_finetune_ep100_seq_30.jpg) · [40–49](evidence/smolvla_full_finetune_ep100_seq_40.jpg)

### smolvla_expert_only_ep150

26.0% · 13 成功 / 37 失败 / 0 待确认 · 50 回合。

[EP00 F](../media/rollouts/smolvla_expert_only_ep150_8x.mp4#t=0.000,0.929) [EP01 S](../media/rollouts/smolvla_expert_only_ep150_8x.mp4#t=0.929,2.763) [EP02 F](../media/rollouts/smolvla_expert_only_ep150_8x.mp4#t=2.763,3.742) [EP03 F](../media/rollouts/smolvla_expert_only_ep150_8x.mp4#t=3.742,6.142) [EP04 F](../media/rollouts/smolvla_expert_only_ep150_8x.mp4#t=6.142,7.604) [EP05 F](../media/rollouts/smolvla_expert_only_ep150_8x.mp4#t=7.604,8.712) [EP06 F](../media/rollouts/smolvla_expert_only_ep150_8x.mp4#t=8.712,9.642) [EP07 S](../media/rollouts/smolvla_expert_only_ep150_8x.mp4#t=9.642,11.633) [EP08 F](../media/rollouts/smolvla_expert_only_ep150_8x.mp4#t=11.633,13.112) [EP09 F](../media/rollouts/smolvla_expert_only_ep150_8x.mp4#t=13.112,14.225) [EP10 F](../media/rollouts/smolvla_expert_only_ep150_8x.mp4#t=14.225,15.475) [EP11 F](../media/rollouts/smolvla_expert_only_ep150_8x.mp4#t=15.475,16.417) [EP12 S](../media/rollouts/smolvla_expert_only_ep150_8x.mp4#t=16.417,18.312) [EP13 F](../media/rollouts/smolvla_expert_only_ep150_8x.mp4#t=18.312,19.254) [EP14 F](../media/rollouts/smolvla_expert_only_ep150_8x.mp4#t=19.254,20.025) [EP15 S](../media/rollouts/smolvla_expert_only_ep150_8x.mp4#t=20.025,21.917) [EP16 F](../media/rollouts/smolvla_expert_only_ep150_8x.mp4#t=21.917,22.808) [EP17 F](../media/rollouts/smolvla_expert_only_ep150_8x.mp4#t=22.808,23.587) [EP18 F](../media/rollouts/smolvla_expert_only_ep150_8x.mp4#t=23.587,24.367) [EP19 S](../media/rollouts/smolvla_expert_only_ep150_8x.mp4#t=24.367,26.158) [EP20 S](../media/rollouts/smolvla_expert_only_ep150_8x.mp4#t=26.158,28.054) [EP21 S](../media/rollouts/smolvla_expert_only_ep150_8x.mp4#t=28.054,29.942) [EP22 F](../media/rollouts/smolvla_expert_only_ep150_8x.mp4#t=29.942,30.962) [EP23 S](../media/rollouts/smolvla_expert_only_ep150_8x.mp4#t=30.962,32.721) [EP24 F](../media/rollouts/smolvla_expert_only_ep150_8x.mp4#t=32.721,33.754) [EP25 S](../media/rollouts/smolvla_expert_only_ep150_8x.mp4#t=33.754,35.408) [EP26 F](../media/rollouts/smolvla_expert_only_ep150_8x.mp4#t=35.408,36.287) [EP27 F](../media/rollouts/smolvla_expert_only_ep150_8x.mp4#t=36.287,38.833) [EP28 F](../media/rollouts/smolvla_expert_only_ep150_8x.mp4#t=38.833,39.896) [EP29 F](../media/rollouts/smolvla_expert_only_ep150_8x.mp4#t=39.896,40.904) [EP30 S](../media/rollouts/smolvla_expert_only_ep150_8x.mp4#t=40.904,42.758) [EP31 F](../media/rollouts/smolvla_expert_only_ep150_8x.mp4#t=42.758,43.617) [EP32 F](../media/rollouts/smolvla_expert_only_ep150_8x.mp4#t=43.617,44.662) [EP33 S](../media/rollouts/smolvla_expert_only_ep150_8x.mp4#t=44.662,46.512) [EP34 F](../media/rollouts/smolvla_expert_only_ep150_8x.mp4#t=46.512,47.525) [EP35 F](../media/rollouts/smolvla_expert_only_ep150_8x.mp4#t=47.525,47.742) [EP36 S](../media/rollouts/smolvla_expert_only_ep150_8x.mp4#t=47.742,49.204) [EP37 F](../media/rollouts/smolvla_expert_only_ep150_8x.mp4#t=49.204,50.042) [EP38 F](../media/rollouts/smolvla_expert_only_ep150_8x.mp4#t=50.042,50.587) [EP39 F](../media/rollouts/smolvla_expert_only_ep150_8x.mp4#t=50.587,51.512) [EP40 F](../media/rollouts/smolvla_expert_only_ep150_8x.mp4#t=51.512,52.250) [EP41 S](../media/rollouts/smolvla_expert_only_ep150_8x.mp4#t=52.250,53.654) [EP42 F](../media/rollouts/smolvla_expert_only_ep150_8x.mp4#t=53.654,54.750) [EP43 F](../media/rollouts/smolvla_expert_only_ep150_8x.mp4#t=54.750,55.396) [EP44 F](../media/rollouts/smolvla_expert_only_ep150_8x.mp4#t=55.396,56.021) [EP45 F](../media/rollouts/smolvla_expert_only_ep150_8x.mp4#t=56.021,56.850) [EP46 F](../media/rollouts/smolvla_expert_only_ep150_8x.mp4#t=56.850,57.583) [EP47 F](../media/rollouts/smolvla_expert_only_ep150_8x.mp4#t=57.583,58.133) [EP48 F](../media/rollouts/smolvla_expert_only_ep150_8x.mp4#t=58.133,58.887) [EP49 F](../media/rollouts/smolvla_expert_only_ep150_8x.mp4#t=58.887,59.517)

[前视末段 0–24](evidence/smolvla_expert_only_ep150_0.jpg) · [腕视末段](evidence/smolvla_expert_only_ep150_wrist_0.jpg)  
[前视末段 25–49](evidence/smolvla_expert_only_ep150_25.jpg) · [腕视末段](evidence/smolvla_expert_only_ep150_wrist_25.jpg)  

时序抽帧：[0–9](evidence/smolvla_expert_only_ep150_seq_0.jpg) · [10–19](evidence/smolvla_expert_only_ep150_seq_10.jpg) · [20–29](evidence/smolvla_expert_only_ep150_seq_20.jpg) · [30–39](evidence/smolvla_expert_only_ep150_seq_30.jpg) · [40–49](evidence/smolvla_expert_only_ep150_seq_40.jpg)

## Expert-only 150 条训练版本补充复核

50 次 rollout 中初评成功 13 次、失败 37 次，成功率 26%；比 100 条版本的 40% 低 14 个百分点。这里只比较当前录像，不将差异归因于增加训练数据：初始位置、边界条件比例、终止时机和推理配置未完全对齐。

成功回合（从 0 编号）：01、07、12、15、19、20、21、23、25、30、33、36、41。失败画面包括胶带仍留在桌上、空手移向盒子（EP03）、搬运后落在盒外（EP08、EP14、EP17）。未据视频断言具体硬件或模型根因。

对 EP05、EP15、EP20、EP36 补查末秒双视角：EP05 未完成入盒；EP15、EP20、EP36 判为入盒释放。证据：[EP05](evidence/expert150_detail_5.jpg) · [EP15](evidence/expert150_detail_15.jpg) · [EP20](evidence/expert150_detail_20.jpg) · [EP36](evidence/expert150_detail_36.jpg)。
