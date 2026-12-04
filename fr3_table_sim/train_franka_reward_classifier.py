"""Train a class-balanced HIL-SERL reward classifier on local/franka_hilserl_tape_15."""

from pathlib import Path
import shutil

import torch
import torch.nn.functional as F
from torch.utils.data import DataLoader, WeightedRandomSampler

from lerobot.configs.types import FeatureType, PolicyFeature
from lerobot.datasets.lerobot_dataset import LeRobotDataset
from lerobot.rewards.classifier.configuration_classifier import RewardClassifierConfig
from lerobot.rewards.classifier.modeling_classifier import Classifier

DS_ROOT = Path("/home/young/VLA/dataset/franka/hilserl_tape_demos_15")
OUT_DIR = Path("/home/young/VLA/outputs/train/franka_hilserl_reward_classifier/checkpoints/last/pretrained_model")


def main() -> None:
    if OUT_DIR.parent.parent.parent.exists():
        shutil.rmtree(OUT_DIR.parent.parent.parent)

    train_ds = LeRobotDataset(
        "local/franka_hilserl_tape_15",
        root=DS_ROOT,
        episodes=list(range(12)),
        video_backend="pyav",
    )
    eval_ds = LeRobotDataset(
        "local/franka_hilserl_tape_15",
        root=DS_ROOT,
        episodes=[12, 13, 14],
        video_backend="pyav",
    )

    rewards = torch.tensor([float(train_ds.hf_dataset[i]["next.reward"].item()) for i in range(len(train_ds))])
    pos_mask = rewards > 0.5
    n_pos = int(pos_mask.sum().item())
    n_neg = len(train_ds) - n_pos
    weights = torch.where(pos_mask, 0.5 / n_pos, 0.5 / n_neg)
    sampler = WeightedRandomSampler(weights.double(), num_samples=len(train_ds), replacement=True)
    loader = DataLoader(train_ds, batch_size=32, sampler=sampler, num_workers=2, drop_last=True)

    cfg = RewardClassifierConfig(
        model_name="microsoft/resnet-18",
        trust_remote_code=False,
        model_type="cnn",
        num_cameras=2,
        num_classes=2,
        hidden_dim=256,
        dropout_rate=0.1,
        learning_rate=1e-4,
        device="cuda",
        input_features={
            "observation.images.front": PolicyFeature(type=FeatureType.VISUAL, shape=(3, 128, 128)),
            "observation.images.wrist": PolicyFeature(type=FeatureType.VISUAL, shape=(3, 128, 128)),
        },
        push_to_hub=False,
    )
    clf = Classifier(cfg).to("cuda").train()
    opt = torch.optim.AdamW(clf.parameters(), lr=1e-4, weight_decay=0.01)

    step = 0
    max_steps = 250
    while step < max_steps:
        for batch in loader:
            batch_cuda = {
                "observation.images.front": batch["observation.images.front"].to("cuda"),
                "observation.images.wrist": batch["observation.images.wrist"].to("cuda"),
                "next.reward": batch["next.reward"].to("cuda"),
            }
            loss, _ = clf(batch_cuda)
            opt.zero_grad(set_to_none=True)
            loss.backward()
            torch.nn.utils.clip_grad_norm_(clf.parameters(), 10.0)
            opt.step()
            step += 1
            if step % 50 == 0 or step == max_steps:
                print(f"step {step}/{max_steps} loss={loss.item():.4f}", flush=True)
            if step >= max_steps:
                break

    clf.eval()
    pos_probs, neg_probs = [], []
    for i in range(len(eval_ds)):
        item = eval_ds[i]
        rew = float(item["next.reward"].item())
        if rew < 0.5 and i % 30 != 0:
            continue
        xs = [
            item["observation.images.front"].unsqueeze(0).to("cuda"),
            item["observation.images.wrist"].unsqueeze(0).to("cuda"),
        ]
        with torch.no_grad():
            p = float(clf.predict(xs).probabilities.squeeze().item())
        (pos_probs if rew > 0.5 else neg_probs).append(p)

    print("Held-out positive (ep12-14 end) probs:", [round(x, 4) for x in pos_probs])
    print(
        f"Held-out negative sample probs (n={len(neg_probs)}): "
        f"min={min(neg_probs):.4f}, max={max(neg_probs):.4f}, mean={sum(neg_probs)/len(neg_probs):.4f}"
    )

    OUT_DIR.mkdir(parents=True, exist_ok=True)
    clf.save_pretrained(OUT_DIR)
    print("Saved reward classifier to:", OUT_DIR)


if __name__ == "__main__":
    main()
