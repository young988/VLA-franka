"""Convert a joint-space FR3 dataset to 10 Hz HIL-SERL format (6D task space or 8D joint space)."""

import argparse
from pathlib import Path
import glob
import json
import shutil

import cv2
import numpy as np
import pandas as pd
from scipy.spatial.transform import Rotation

from lerobot.datasets.lerobot_dataset import LeRobotDataset
from lerobot_robot_franka.cartesian import FrankaKinematics

DEFAULT_SRC_ROOT = Path("/home/young/VLA/dataset/franka/pick_place/hile_serl_demo15")
DEFAULT_DST_ROOT = Path("/home/young/VLA/dataset/franka/hilserl_three_cups_ee3d_15")
DEFAULT_DST_REPO_ID = "local/franka_hilserl_three_cups_ee3d_15"
DEFAULT_TASK = "Stack three cups and put them in the box"
DEFAULT_FRONT_CROP = (180, 200, 205, 360)  # (top, left, height, width)
SUBSAMPLE = 3  # 30 Hz -> 10 Hz
IMG_SIZE = (128, 128)  # (width, height)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--src-root", type=Path, default=DEFAULT_SRC_ROOT)
    parser.add_argument("--dst-root", type=Path, default=DEFAULT_DST_ROOT)
    parser.add_argument("--dst-repo-id", type=str, default=DEFAULT_DST_REPO_ID)
    parser.add_argument("--task", type=str, default=DEFAULT_TASK)
    parser.add_argument("--space", choices=("ee_3d", "ee_6d", "joint"), default="ee_3d")
    parser.add_argument("--ee-step-size", type=float, default=0.04)
    parser.add_argument("--ee-rot-step-size", type=float, default=0.12)
    parser.add_argument("--num-episodes", type=int, default=15)
    parser.add_argument("--pos-tail-frames", type=int, default=15)
    parser.add_argument(
        "--front-crop",
        type=str,
        default="180,200,205,360",
        help="top,left,height,width crop for front camera, or 'none'",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    src_root = args.src_root
    dst_root = args.dst_root
    dst_repo_id = args.dst_repo_id
    task = args.task
    episodes = list(range(args.num_episodes))
    front_crop = (
        None
        if args.front_crop.strip().lower() == "none"
        else tuple(int(v) for v in args.front_crop.split(","))
    )
    kin = FrankaKinematics() if args.space in ("ee_3d", "ee_6d") else None

    if dst_root.exists():
        shutil.rmtree(dst_root)

    ep_files = sorted(glob.glob(str(src_root / "meta/episodes/**/*.parquet"), recursive=True))
    ep_meta = pd.concat([pd.read_parquet(f) for f in ep_files], ignore_index=True)
    ep_meta = ep_meta[ep_meta["episode_index"].isin(episodes)].sort_values("episode_index")

    data_files = sorted(glob.glob(str(src_root / "data/**/*.parquet"), recursive=True))
    df_all = pd.concat([pd.read_parquet(f) for f in data_files], ignore_index=True)
    df_all = df_all[df_all["episode_index"].isin(episodes)]

    if args.space == "ee_3d":
        state_names = [f"joint_{i}.pos" for i in range(1, 8)] + ["gripper.pos"]
        action_names = ["delta_x", "delta_y", "delta_z", "gripper"]
    elif args.space == "ee_6d":
        state_names = ["ee.x", "ee.y", "ee.z", "ee.rx", "ee.ry", "ee.rz", "gripper.pos"]
        action_names = [
            "delta_x",
            "delta_y",
            "delta_z",
            "delta_rx",
            "delta_ry",
            "delta_rz",
            "gripper.pos",
        ]
    else:
        state_names = [f"joint_{i}.pos" for i in range(1, 8)] + ["gripper.pos"]
        action_names = state_names

    features = {
        "observation.state": {"dtype": "float32", "shape": (len(state_names),), "names": state_names},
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
            "shape": (len(action_names),),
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
        dst_repo_id,
        fps=10,
        root=dst_root,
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
                vpath = src_root / f"videos/observation.images.{cam}/chunk-{cidx:03d}/file-{fidx:03d}.mp4"
                cap = cv2.VideoCapture(str(vpath))
                fps = cap.get(cv2.CAP_PROP_FPS) or 30.0
                start_f = int(round(float(erow[f"videos/observation.images.{cam}/from_timestamp"]) * fps))
                caps[cam] = (cap, start_f)

            for k, src_idx in enumerate(indices):
                row = ep_df.iloc[src_idx]
                raw_state = np.asarray(row["observation.state"], dtype=np.float32)
                if args.space == "ee_3d":
                    assert kin is not None
                    state = raw_state
                    raw_cmd = np.asarray(row["action"], dtype=np.float32)
                    t_curr = kin.forward_kinematics(raw_state[:7])
                    t_cmd = kin.forward_kinematics(raw_cmd[:7])
                    dxyz = np.clip((t_cmd[:3, 3] - t_curr[:3, 3]) / args.ee_step_size, -1.0, 1.0)
                    g_cmd = float(raw_cmd[7])
                    g_disc = 0.0 if g_cmd < 0.035 else (2.0 if g_cmd > 0.055 else 1.0)
                    act = np.array([*dxyz, g_disc], dtype=np.float32)
                elif args.space == "ee_6d":
                    assert kin is not None
                    state = kin.joints_to_ee_state_7d(raw_state[:7], float(raw_state[7]))
                    raw_cmd = np.asarray(row["action"], dtype=np.float32)
                    t_curr = kin.forward_kinematics(raw_state[:7])
                    t_cmd = kin.forward_kinematics(raw_cmd[:7])
                    dxyz = np.clip((t_cmd[:3, 3] - t_curr[:3, 3]) / args.ee_step_size, -1.0, 1.0)
                    drot = np.clip(
                        Rotation.from_matrix(t_cmd[:3, :3] @ t_curr[:3, :3].T).as_rotvec()
                        / args.ee_rot_step_size,
                        -1.0,
                        1.0,
                    )
                    act = np.array([*dxyz, *drot, float(raw_cmd[7])], dtype=np.float32)
                else:
                    state = raw_state
                    target_idx = indices[k + 1] if k + 1 < len(indices) else src_idx
                    act = np.asarray(ep_df.iloc[target_idx]["action"], dtype=np.float32)

                is_last = k == len(indices) - 1
                is_pos = k >= max(0, len(indices) - args.pos_tail_frames)
                reward = 1.0 if is_pos else 0.0

                imgs = {}
                for cam, (cap, start_f) in caps.items():
                    cap.set(cv2.CAP_PROP_POS_FRAMES, start_f + src_idx)
                    ok, bgr = cap.read()
                    if not ok:
                        raise RuntimeError(f"Failed reading {cam} ep={ep} frame={src_idx}")
                    rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
                    if cam == "front" and front_crop is not None:
                        top, left, ch, cw = front_crop
                        rgb = rgb[top : top + ch, left : left + cw]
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
                        "task": task,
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
        "state_min": states_arr.min(axis=0).tolist(),
        "state_max": states_arr.max(axis=0).tolist(),
        "action_min": actions_arr.min(axis=0).tolist(),
        "action_max": actions_arr.max(axis=0).tolist(),
    }
    print("STATS_JSON:", json.dumps(stats_summary))
    print(f"Done! Total frames: {dst.num_frames}, episodes: {dst.num_episodes}")


if __name__ == "__main__":
    main()
