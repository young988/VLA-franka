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

2026-12-05 remote PI0.5 three-cup stacking: Seetacloud Linux instance, NVIDIA RTX PRO 6000 Blackwell Server Edition (95.6 GiB), Python `/root/autodl-tmp/vla/lerobot-pi0/bin/python`, workdir `/root/autodl-tmp/vla`, dataset `/root/autodl-tmp/vla/datasets/three_cups_stack`, base `/root/autodl-tmp/vla/experiments/pi05-full-ep100/base`. Dataset 50 episodes / 45,426 frames, SHA256 manifest matched local upload. Two-step actual-data probe passed with batch16, bf16, workers8: finite losses 0.220 and 0.194, peak allocated GPU memory 84.58 GiB, steady step 17 samples/s. Probe evidence: `/root/autodl-tmp/vla/experiments/pi05-three-cups-stack/resource_probe.json`. Use `/root/autodl-tmp/vla/experiments/pi05-three-cups-stack/train.sh`; planned 14,196 steps, seed1000, local Trackio logging. The installed LeRobot trainer exposes Trackio as its native logger. A DataLoader worker abort message can appear during interpreter teardown after the two-step smoke completes, as in the prior PI0.5 smoke; monitor the long run for actual worker failures.
