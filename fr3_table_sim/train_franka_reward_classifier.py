"""Train a class-balanced HIL-SERL reward classifier on a 10 Hz HIL-SERL dataset."""

import argparse
from pathlib import Path
import shutil

import torch
from torch.utils.data import DataLoader, WeightedRandomSampler

from lerobot.configs.types import FeatureType, PolicyFeature
from lerobot.datasets.dataset_metadata import LeRobotDatasetMetadata
from lerobot.datasets.lerobot_dataset import LeRobotDataset
from lerobot.rewards.classifier.configuration_classifier import RewardClassifierConfig
from lerobot.rewards.classifier.modeling_classifier import Classifier

DEFAULT_DS_ROOT = Path("/home/young/VLA/dataset/franka/hilserl_three_cups_demos_15")
DEFAULT_REPO_ID = "local/franka_hilserl_three_cups_15"
DEFAULT_OUT_DIR = Path(
    "/home/young/VLA/outputs/train/franka_hilserl_reward_classifier/checkpoints/last/pretrained_model"
)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ds-root", type=Path, default=DEFAULT_DS_ROOT)
    parser.add_argument("--repo-id", type=str, default=DEFAULT_REPO_ID)
    parser.add_argument("--out-dir", type=Path, default=DEFAULT_OUT_DIR)
    parser.add_argument("--num-episodes", type=int, default=None)
    parser.add_argument("--eval-count", type=int, default=3)
    parser.add_argument("--steps", type=int, default=400)
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    ds_root = args.ds_root
    out_dir = args.out_dir
    num_episodes = args.num_episodes
    if num_episodes is None:
        num_episodes = LeRobotDatasetMetadata(args.repo_id, root=ds_root).total_episodes
    eval_count = min(args.eval_count, max(1, num_episodes // 4))
    train_eps = list(range(num_episodes - eval_count))
    eval_eps = list(range(num_episodes - eval_count, num_episodes))

    if out_dir.parent.parent.parent.exists():
        shutil.rmtree(out_dir.parent.parent.parent)

    train_ds = LeRobotDataset(
        args.repo_id,
        root=ds_root,
        episodes=train_eps,
        video_backend="pyav",
    )
    eval_ds = LeRobotDataset(
        args.repo_id,
        root=ds_root,
        episodes=eval_eps,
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
        num_cameras=1,
        num_classes=2,
        hidden_dim=256,
        dropout_rate=0.1,
        learning_rate=1e-4,
        device="cuda",
        input_features={
            "observation.images.front": PolicyFeature(type=FeatureType.VISUAL, shape=(3, 128, 128)),
        },
        push_to_hub=False,
    )
    clf = Classifier(cfg).to("cuda").train()
    opt = torch.optim.AdamW(clf.parameters(), lr=1e-4, weight_decay=0.01)

    step = 0
    max_steps = args.steps
    while step < max_steps:
        for batch in loader:
            batch_cuda = {
                "observation.images.front": batch["observation.images.front"].to("cuda"),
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
        ]
        with torch.no_grad():
            p = float(clf.predict(xs).probabilities.squeeze().item())
        (pos_probs if rew > 0.5 else neg_probs).append(p)

    print(f"Held-out positive (ep{eval_eps[0]}-{eval_eps[-1]} end) probs:", [round(x, 4) for x in pos_probs])
    print(
        f"Held-out negative sample probs (n={len(neg_probs)}): "
        f"min={min(neg_probs):.4f}, max={max(neg_probs):.4f}, mean={sum(neg_probs)/len(neg_probs):.4f}"
    )

    out_dir.mkdir(parents=True, exist_ok=True)
    clf.save_pretrained(out_dir)
    print("Saved reward classifier to:", out_dir)


if __name__ == "__main__":
    main()
