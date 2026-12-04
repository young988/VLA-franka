"""Convert the first 15 episodes of the joint-space FR3 dataset to 10 Hz 8-dim joint HIL-SERL format."""

from pathlib import Path
import glob
import json
import shutil

import cv2
import numpy as np
import pandas as pd

from lerobot.datasets.lerobot_dataset import LeRobotDataset

SRC_ROOT = Path("/home/young/VLA/dataset/franka/pick_place/tape_act150_dagger_r3_merged")
DST_ROOT = Path("/home/young/VLA/dataset/franka/hilserl_tape_demos_15")
DST_REPO_ID = "local/franka_hilserl_tape_15"
TASK = "Pick up the tape and place it in the box."
EPISODES = list(range(15))
SUBSAMPLE = 3  # 30 Hz -> 10 Hz
IMG_SIZE = (128, 128)  # (width, height)


def main() -> None:
    if DST_ROOT.exists():
        shutil.rmtree(DST_ROOT)

    ep_files = sorted(glob.glob(str(SRC_ROOT / "meta/episodes/**/*.parquet"), recursive=True))
    ep_meta = pd.concat([pd.read_parquet(f) for f in ep_files], ignore_index=True)
    ep_meta = ep_meta[ep_meta["episode_index"].isin(EPISODES)].sort_values("episode_index")

    data_files = sorted(glob.glob(str(SRC_ROOT / "data/**/*.parquet"), recursive=True))
    df_all = pd.concat([pd.read_parquet(f) for f in data_files], ignore_index=True)
    df_all = df_all[df_all["episode_index"].isin(EPISODES)]

    action_names = [f"joint_{i}.pos" for i in range(1, 8)] + ["gripper.pos"]
    features = {
        "observation.state": {"dtype": "float32", "shape": (8,), "names": action_names},
        "observation.images.front": {
            "dtype": "video",
            "shape": (3, IMG_SIZE[1], IMG_SIZE[0]),
            "names": ["channels", "height", "width"],
        },
        "observation.images.wrist": {
            "dtype": "video",
            "shape": (3, IMG_SIZE[1], IMG_SIZE[0]),
            "names": ["channels", "height", "width"],
        },
        "action": {
            "dtype": "float32",
            "shape": (8,),
            "names": action_names,
        },
        "next.reward": {"dtype": "float32", "shape": (1,), "names": None},
        "next.done": {"dtype": "bool", "shape": (1,), "names": None},
        "complementary_info.discrete_penalty": {
            "dtype": "float32",
            "shape": (1,),
            "names": ["discrete_penalty"],
        },
    }

    dst = LeRobotDataset.create(
        DST_REPO_ID,
        fps=10,
        root=DST_ROOT,
        robot_type="franka",
        use_videos=True,
        image_writer_threads=4,
        image_writer_processes=0,
        features=features,
    )

    all_states = []
    all_actions = []

    try:
        for _, erow in ep_meta.iterrows():
            ep = int(erow["episode_index"])
            ep_df = df_all[df_all["episode_index"] == ep].sort_values("frame_index").reset_index(drop=True)
            indices = list(range(0, len(ep_df), SUBSAMPLE))

            caps = {}
            for cam in ("front", "wrist"):
                cidx = int(erow[f"videos/observation.images.{cam}/chunk_index"])
                fidx = int(erow[f"videos/observation.images.{cam}/file_index"])
                vpath = SRC_ROOT / f"videos/observation.images.{cam}/chunk-{cidx:03d}/file-{fidx:03d}.mp4"
                cap = cv2.VideoCapture(str(vpath))
                fps = cap.get(cv2.CAP_PROP_FPS) or 30.0
                start_f = int(round(float(erow[f"videos/observation.images.{cam}/from_timestamp"]) * fps))
                caps[cam] = (cap, start_f)

            for k, src_idx in enumerate(indices):
                row = ep_df.iloc[src_idx]
                state = np.asarray(row["observation.state"], dtype=np.float32)
                # Use the 0.1s-ahead commanded joint target to match 10 Hz control step
                target_idx = indices[k + 1] if k + 1 < len(indices) else src_idx
                act = np.asarray(ep_df.iloc[target_idx]["action"], dtype=np.float32)

                is_last = k == len(indices) - 1
                reward = 1.0 if is_last else 0.0

                imgs = {}
                for cam, (cap, start_f) in caps.items():
                    cap.set(cv2.CAP_PROP_POS_FRAMES, start_f + src_idx)
                    ok, bgr = cap.read()
                    if not ok:
                        raise RuntimeError(f"Failed reading {cam} ep={ep} frame={src_idx}")
                    rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
                    rgb_128 = cv2.resize(rgb, IMG_SIZE, interpolation=cv2.INTER_AREA)
                    imgs[cam] = rgb_128

                all_states.append(state)
                all_actions.append(act)

                dst.add_frame(
                    {
                        "observation.state": state,
                        "observation.images.front": imgs["front"],
                        "observation.images.wrist": imgs["wrist"],
                        "action": act,
                        "next.reward": np.array([reward], dtype=np.float32),
                        "next.done": np.array([is_last], dtype=bool),
                        "complementary_info.discrete_penalty": np.array([0.0], dtype=np.float32),
                        "task": TASK,
                    }
                )

            for cap, _ in caps.values():
                cap.release()
            dst.save_episode()
            print(f"Saved episode {ep} ({len(indices)} frames @ 10 Hz)")
    finally:
        dst.finalize()

    states_arr = np.stack(all_states, axis=0)
    actions_arr = np.stack(all_actions, axis=0)
    stats_summary = {
        "state_min": np.minimum(states_arr.min(axis=0), actions_arr.min(axis=0)).tolist(),
        "state_max": np.maximum(states_arr.max(axis=0), actions_arr.max(axis=0)).tolist(),
        "action_min": actions_arr.min(axis=0).tolist(),
        "action_max": actions_arr.max(axis=0).tolist(),
    }
    print("STATS_JSON:", json.dumps(stats_summary))
    print(f"Done! Total frames: {dst.num_frames}, episodes: {dst.num_episodes}")


if __name__ == "__main__":
    main()
