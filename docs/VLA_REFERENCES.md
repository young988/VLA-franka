# VLA 复现与微调参考技术报告索引

本文档整理了 **$\pi_0$ / $\pi_{0.5}$** 与 **SmolVLA** 的核心技术报告、实证微调报告及官方文档链接，便于作为本仓库（FR3 + U-Arm + LeRobot）系统性复现与消融实验的对照参考。

---

## 一、 工业/工程级微调实证报告（强烈推荐优先阅读）

### 1. Dream Machines：$\pi_{0.5}$ 真实工业任务微调实证报告（11 组消融实验）
- **标题**：*Empirical results fine-tuning π0.5 on a real manufacturing task*
- **链接**：<https://dream-machines.eu/blog/pi05-fine-tuning>
- **核心看点**：
  - 全量微调 vs. LoRA（高 rank LoRA 仍显著落后全量微调 23~40 个百分点）
  - 数据量缩放（5x 数据量收益递减：63% → 76%）vs. 场景多样性（多场景分散采集比单场景堆时长高 ~30 个百分点）
  - 高质量慢速干净数据（+1h 干净数据：76% → 90%）与人工干预纠偏（HIL：1h 干净 + 240 条干预，28% → 88%）
  - 推理阶段调优的“免费增益”（76% → 93%、90% → 98%）
  - 训练步数上限（约 30k 步平台期）与 Validation Loss 不可靠性（需真机/仿真 rollout 选模）

### 2. Gota Gando：SmolVLA 真机微调与 ACT 对比报告（SO-101）
- **标题**：*Fine-tuning SmolVLA for Cube Pick-and-Place on SO-101*
- **来源**：`ggando.com`（可直接搜索标题访问）
- **核心看点**：
  - **SmolVLA vs. ACT 直接对比**：对比两者训练 loss、梯度范数与实机抓取成功率（SmolVLA 得益于冻结 SigLIP + SmolLM2 预训练先验，只微调约 ~50M Action Expert）。
  - **相机视角消融**：双相机（Overhead + Wrist）达到 100% 成功率，去掉顶视相机或切换为 ACT 降至 ~80%，直接呼应多视角的重要性。

### 3. 消费级显卡 LoRA + 量化微调 SmolVLA（arXiv:2512.11921）
- **标题**：*Towards Accessible Physical AI: LoRA-Based Fine-Tuning of VLA Models for Real-World Robot Control*
- **arXiv 链接**：<https://arxiv.org/abs/2512.11921>
- **核心看点**：在 8GB 显存等消费级 GPU 上，结合 **LoRA + 4-bit 量化** 对 SmolVLA 进行真机微调与推理的系统评测。

### 4. 低预算 SmolVLA 微调与正则化消融（Frontiers in Neurorobotics, 2026）
- **标题**：*Low-cost fine-tuning of SmolVLA with smoothness regularization and chunk-aware auxiliary supervision for language-conditioned manipulation*
- **来源**：*Frontiers in Neurorobotics* (2026)（可通过 PubMed/Frontiers 搜索标题获取）
- **核心看点**：在低步数预算（30k 步）下对 SmolVLA 做 LoRA 微调，对比固定 Action Chunk 基线与时序平滑正则化/辅助损失的消融（给出了极具价值的**负向消融结果**：未充分调优的平滑正则反而使轨迹抖动 jerk 增至 3 倍、成功率从 10.9% 降至 3.5%）。

---

## 二、 官方论文与架构技术报告

### 2. $\pi_{0.5}$ 原始论文（Physical Intelligence）
- **标题**：*$\pi_{0.5}$: a Vision-Language-Action Model with Open-World Generalization*
- **arXiv 摘要页**：<https://arxiv.org/abs/2504.16054>
- **PDF 原文**：<https://arxiv.org/pdf/2504.16054>
- **核心看点**：异构数据联合训练（跨具身机器人数据 + 网络数据 + 高层语义规划）、知识隔离与开放世界泛化消融。

### 3. SmolVLA 原始论文（Hugging Face）
- **标题**：*SmolVLA: A Vision-Language-Action Model for Affordable and Efficient Robotics*
- **arXiv 摘要页**：<https://arxiv.org/abs/2506.01844>
- **PDF 原文**：<https://arxiv.org/pdf/2506.01844>
- **核心看点**：~450M 轻量级 VLA 架构、视觉层跳层（$N = L/2$）、交替 Cross-Attention + Causal Self-Attention、Flow Matching 动作专家与异步推理在 LIBERO / 真机上的消融实验。

---

## 三、 Hugging Face LeRobot 官方技术博客

### 4. SmolVLA 发布与使用指南
- **链接**：<https://huggingface.co/blog/smolvla>
- **核心看点**：基于社区 LeRobot 数据集预训练的 `lerobot/smolvla_base`、单卡微调命令与消费级硬件部署实践。

### 5. $\pi_0$ 与 $\pi_0$-FAST（LeRobot 移植与说明）
- **链接**：<https://huggingface.co/blog/pi0>
- **核心看点**：$\pi_0$ / $\pi_0$-FAST 在 LeRobot 中的集成方式、动作分块（Action Chunking）与动作表征说明。

### 6. 异步机器人推理指南（Async Inference）
- **链接**：<https://huggingface.co/blog/async-inference>
- **核心看点**：解耦动作预测与机械臂控制执行，解决大模型 VLA 真机推理卡顿、提升控制频率与任务完成速度。
