# Local ACT training environment

2026-12-02: RTX 4060 Laptop, 8 GB; conda `lerobot`, Python 3.12. GPU access requires execution outside the Codex filesystem sandbox (inside sandbox /dev/nvidia* is absent).

ACT two 640×480 cameras, action chunk100, bf16. Real forward/backward probe passed batch1/2/4/8; batch8 left only 1.09 GB free with the desktop running. Recommended batch4, initially 2 data workers, no augmentation, original checkpoint normalization. Probe: `outputs/experiments/act_ep150_dagger_r1/resource_probe.json`.

Real merged-dataset smoke passed 4 steps, eval and checkpoint. Two workers keep data wait at 1–2ms vs 180ms/update after startup. Preserve pretrained normalizers (tensor equality checked). Hugging Face dataset cache must be set to experiment cache inside sandbox. Source tape_merged has stale episode metadata shard indices; merge.py fixes a staging copy. W&B uses offline mode only following automatic approval review.

act_ep050_dagger_r1: fresh GPU probe and 4-step actual selected-dataset training passed, validation and checkpoint verified; original normalization unchanged. Batch4, bf16, workers2.

act_ep100_dagger_r1: fresh GPU probe and 4-step actual selected-dataset training passed, validation and checkpoint verified; original normalization unchanged. Batch4, bf16, workers2.

2026-12-03 R2: native aggregate leaves stale episode metadata shard indices in R1 merged dataset; fix metadata in staging copy before aggregation and in new derived output only. R2 has 19 all-intervention episodes /7377 frames. Active robot rollout must exit before GPU probe/training.

act_ep150_dagger_r2: fresh GPU probe and 4-step actual selected-dataset training passed, validation and checkpoint verified; original normalization unchanged. Batch4, bf16, workers2.

act_ep050_dagger_r2: fresh GPU probe and 4-step actual selected-dataset training passed, validation and checkpoint verified; original normalization unchanged. Batch4, bf16, workers2.

act_ep100_dagger_r2: fresh GPU probe and 4-step actual selected-dataset training passed, validation and checkpoint verified; original normalization unchanged. Batch4, bf16, workers2.
