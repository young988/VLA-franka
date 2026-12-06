"""Inspect a finalized FR3 rollout or export labeled, cleaned LeRobot episodes."""

import argparse
import csv
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import pandas as pd


def load_frames(root):
    info = json.loads((root / "meta/info.json").read_text())
    paths = sorted(root.glob("data/chunk-*/file-*.parquet"))
    if not paths or not info["total_frames"]:
        raise ValueError("没有已保存的帧，请先结束录制并确认数据集已写盘。")
    columns = ["index", "episode_index", "frame_index", "intervention", "action", "observation.state"]
    frames = pd.concat([pd.read_parquet(p, columns=columns) for p in paths]).sort_values("index")
    if not np.array_equal(frames["index"], np.arange(info["total_frames"])):
        raise ValueError("帧索引与元数据不一致，请使用已完成写盘的数据集。")
    names = [f"joint_{i}.pos" for i in range(1, 8)] + ["gripper.pos"]
    for key in ("action", "observation.state"):
        if info["features"][key]["names"] != names:
            raise ValueError(f"{key} 的维度顺序与 FR3 关节和夹爪不一致")
    return info, frames.reset_index(drop=True)


def mode_changes(modes):
    return np.flatnonzero(modes[1:] != modes[:-1]) + 1


def home_trials(states, home, fps, radius, departure, dwell_s):
    """End a trial after a sustained return, rearming only after a fresh departure."""
    distance = np.max(np.abs(states[:, :7] - home), axis=1)
    if not np.isfinite(distance).all():
        raise ValueError("home 或关节状态包含非有限数值")
    dwell = max(1, math.ceil(dwell_s * fps))
    start = 0
    away = False
    inside = 0
    for i, error in enumerate(distance):
        if error >= departure:
            away = True
        if away:
            inside = inside + 1 if error <= radius else 0
            if inside >= dwell:
                yield start, i + 1, "return"
                start, away, inside = i + 1, False, 0
    if away:
        yield start, len(states), "unfinished"


def kept_frames(signals, modes, fps, args):
    """Trim only static plateaus touching a mode edge, keeping both endpoints."""
    keep = np.ones(len(modes), dtype=bool)
    switches = mode_changes(modes)
    bounds = np.r_[0, switches, len(modes)]
    limit = math.ceil(args.window_s * fps)
    minimum = max(3, math.ceil(args.min_static_s * fps) + 1)
    tolerance = np.tile([args.joint_rad] * 7 + [args.gripper_m], 2)
    for k, edge in enumerate(switches):
        sides = (range(edge - 1, max(bounds[k], edge - limit) - 1, -1),
                 range(edge, min(bounds[k + 2], edge + limit)))
        for side in sides:
            low = high = signals[side.start]
            plateau = []
            for i in side:
                low = np.minimum(low, signals[i])
                high = np.maximum(high, signals[i])
                if np.any(high - low > tolerance):
                    break
                plateau.append(i)
            if len(plateau) >= minimum:
                keep[plateau[1:-1]] = False
    return np.flatnonzero(keep)


def export(root, output, info, trials):
    from lerobot.configs.video import RGBEncoderConfig
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    from lerobot.utils.constants import DEFAULT_FEATURES

    if output.exists() or root.resolve() in output.resolve().parents:
        raise ValueError("输出须为源数据集以外的新目录。")
    source = LeRobotDataset(root.name, root=root, return_uint8=True)
    features = {k: v for k, v in source.features.items() if k not in DEFAULT_FEATURES}
    extra = {"source_index": "int64", "task_success": "bool"}
    if extra.keys() & features.keys():
        raise ValueError("源数据已含导出标记字段。")
    schema = {k: {"dtype": dtype, "shape": (1,), "names": None} for k, dtype in extra.items()}
    output.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=output.parent) as tmp:
        staging = Path(tmp) / "dataset"
        dest = LeRobotDataset.create(output.name, root=staging, fps=info["fps"],
                                     robot_type=info["robot_type"], features=features | schema,
                                     streaming_encoding=True, rgb_encoder=RGBEncoderConfig(vcodec="h264"))
        try:
            for episode, (start, stop, success, indices) in enumerate(trials):
                for idx in indices:
                    item = source[int(idx)]
                    frame = {"task": item["task"], "source_index": np.array([idx], dtype="int64"),
                             "task_success": np.array([success])}
                    for key, feature in features.items():
                        value = item[key].numpy()
                        if feature["dtype"] == "video":
                            value = np.ascontiguousarray(value.transpose(1, 2, 0))
                        frame[key] = value.reshape(feature["shape"])
                    dest.add_frame(frame)
                dest.save_episode()
                print(f"episode {episode}: [{start},{stop}) -> {len(indices)} frames")
        finally:
            dest.finalize()
        staging.rename(output)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("--trials", type=Path, help="CSV: start,stop,outcome (global indices, stop exclusive)")
    parser.add_argument("--output", type=Path)
    parser.add_argument("--window-s", type=float, default=1.0)
    parser.add_argument("--min-static-s", type=float, default=0.3)
    parser.add_argument("--joint-rad", type=float, default=0.002)
    parser.add_argument("--gripper-m", type=float, default=0.0005)
    parser.add_argument("--detect-home", type=Path, metavar="CSV",
                        help="Write candidate trial intervals with blank outcomes to a new CSV")
    parser.add_argument("--home-joints", type=float, nargs=7, help="Home joint angles in radians (default: first frame)")
    parser.add_argument("--home-radius", type=float, default=0.08)
    parser.add_argument("--home-departure", type=float, default=0.20)
    parser.add_argument("--home-dwell-s", type=float, default=0.3)
    args = parser.parse_args()
    for value in (args.window_s, args.min_static_s, args.joint_rad, args.gripper_m):
        if not math.isfinite(value) or value < 0:
            parser.error("清洗参数必须是非负有限数值")
    info, frames = load_frames(args.source)
    modes = np.stack(frames.intervention).reshape(-1).astype(bool)
    if args.detect_home:
        if args.trials or args.output:
            parser.error("--detect-home 单独生成任务区间表")
        if not (0 < args.home_radius < args.home_departure < math.inf and 0 < args.home_dwell_s < math.inf):
            parser.error("需要 0 < home-radius < home-departure，且 home-dwell-s 为有限正数")
        states = np.stack(frames["observation.state"])
        home = np.asarray(args.home_joints) if args.home_joints is not None else states[0, :7]
        ranges = list(home_trials(states, home, info["fps"], args.home_radius, args.home_departure, args.home_dwell_s))
        print("home (rad):", home.tolist())
        with args.detect_home.open("x", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(["start", "stop", "outcome", "boundary"])
            for start, stop, reason in ranges:
                writer.writerow([start, stop, "", reason])
                print(f"[{start},{stop}) {reason}")
        if not ranges:
            print("未检测到离开 home 的任务")
        return
    if args.trials is None:
        if args.output:
            parser.error("--output 需要 --trials")
        for ep, group in frames.groupby("episode_index", sort=False):
            print(f"source episode {ep}: [{group.index[0]}, {group.index[-1] + 1})")
        for edge in mode_changes(modes):
            print(f"global {edge}, source frame {frames.frame_index[edge]}: "
                  f"{'human' if modes[edge] else 'policy'}")
        return
    signals = np.column_stack([np.stack(frames[k]) for k in ("action", "observation.state")])
    trials = []
    previous_stop = 0
    with args.trials.open() as f:
        for row in csv.DictReader(f):
            start, stop = int(row["start"]), int(row["stop"])
            if not previous_stop <= start < stop <= len(frames) or row["outcome"] not in ("success", "failure"):
                parser.error(f"无效或重叠的任务区间或结果: {row}")
            if not np.isfinite(signals[start:stop]).all():
                parser.error(f"[{start},{stop}) 存在非有限动作或状态，请核对原始数据")
            indices = start + kept_frames(signals[start:stop], modes[start:stop], info["fps"], args)
            print(f"[{start},{stop}) {row['outcome']}: keep {len(indices)}, remove {stop-start-len(indices)}")
            trials.append((start, stop, row["outcome"] == "success", indices))
            previous_stop = stop
    if not trials:
        parser.error("任务区间表为空")
    if args.output:
        export(args.source, args.output, info, trials)


if __name__ == "__main__":
    main()
