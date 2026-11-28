"""Bounded raw-encoder diagnostics without calibration or follower commands."""

import argparse
import json
import math
import sys
import time
from pathlib import Path
from tempfile import TemporaryDirectory

from .config_uarm import UArmConfig
from .uarm import UArm


def _positive_float(value: str) -> float:
    number = float(value)
    if not math.isfinite(number) or number <= 0:
        raise argparse.ArgumentTypeError("must be finite and positive")
    return number


def _nonnegative_float(value: str) -> float:
    number = float(value)
    if not math.isfinite(number) or number < 0:
        raise argparse.ArgumentTypeError("must be finite and nonnegative")
    return number


def _boolean(value: str) -> bool:
    if value.lower() in ("true", "1", "yes"):
        return True
    if value.lower() in ("false", "0", "no"):
        return False
    raise argparse.ArgumentTypeError("must be true or false")


def _servo_ids(value: str) -> list[int]:
    try:
        ids = [int(part.strip()) for part in value.split(",")]
    except ValueError as error:
        raise argparse.ArgumentTypeError("must be comma-separated integer IDs") from error
    if len(set(ids)) != len(ids):
        raise argparse.ArgumentTypeError("IDs must be unique")
    return ids


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description=(
            "Read U-Arm raw encoders for a bounded interval and print JSON lines. "
            "No follower is connected and no calibration is saved. Positions are raw "
            "encoder values, not radians: Zhonglin 500..2500, Feetech 0..4095."
        )
    )
    parser.add_argument("--port", default="/dev/ttyUSB0", help="serial port (unused with --mock)")
    parser.add_argument("--backend", choices=("zhonglin", "feetech"), default="zhonglin")
    parser.add_argument(
        "--servo-ids", type=_servo_ids, help="comma-separated IDs; default 0..7 Zhonglin or 1..8 Feetech"
    )
    parser.add_argument("--duration", type=_positive_float, default=5.0, help="seconds after connection (5)")
    parser.add_argument("--hz", type=_positive_float, default=10.0, help="JSON sample output rate (10 Hz)")
    parser.add_argument(
        "--mock",
        nargs="?",
        const=True,
        type=_boolean,
        default=False,
        help="use simulated encoders (true/false)",
    )
    parser.add_argument(
        "--release-torque",
        action="store_true",
        help="explicitly disable leader servo torque; default leaves torque state unchanged",
    )
    parser.add_argument(
        "--poll-hz", type=_positive_float, default=50.0, help="requested encoder sweep rate (50 Hz)"
    )
    parser.add_argument(
        "--read-timeout-s", type=_positive_float, default=0.05, help="serial read timeout (0.05 s)"
    )
    parser.add_argument(
        "--command-delay-s",
        type=_nonnegative_float,
        default=0.008,
        help="delay between serial commands (0.008 s)",
    )
    parser.add_argument(
        "--max-sample-age-s", type=_positive_float, default=1.0, help="reject samples older than this (1 s)"
    )
    return parser


def _observe(device: UArm, config: UArmConfig, duration: float, hz: float) -> None:
    started = time.monotonic()
    deadline = started + duration
    next_output = started
    first_sequence: int | None = None
    last_sequence = 0
    first_time = last_time = started
    samples = 0
    while time.monotonic() < deadline:
        raw = device.get_raw_sample()
        now = time.monotonic()
        last_sequence = raw["sequence"]
        if first_sequence is None:
            first_sequence, first_time = last_sequence, now
        last_time = now
        print(
            json.dumps(
                {
                    "type": "sample",
                    "backend": config.backend,
                    "mock": config.mock,
                    "unit": "raw_encoder_value",
                    "elapsed_s": now - started,
                    "positions": raw["positions"],
                    "age_s": raw["age_s"],
                    "sequence": last_sequence,
                },
                sort_keys=True,
            ),
            flush=True,
        )
        samples += 1
        next_output += 1.0 / hz
        # If output takes longer than one interval, skip missed print slots.
        now = time.monotonic()
        if next_output < now:
            next_output = now + 1.0 / hz
        time.sleep(max(0.0, min(next_output, deadline) - now))
    elapsed = last_time - first_time
    sweeps = last_sequence - first_sequence if first_sequence is not None else 0
    print(
        json.dumps(
            {
                "type": "summary",
                "duration_s": time.monotonic() - started,
                "samples": samples,
                "observed_new_sweeps": sweeps,
                "observed_sweep_hz": sweeps / elapsed if elapsed > 0 else None,
            },
            sort_keys=True,
        ),
        flush=True,
    )


def main(argv: list[str] | None = None) -> int:
    parser = _parser()
    args = parser.parse_args(argv)
    first_id = 0 if args.backend == "zhonglin" else 1
    with TemporaryDirectory(prefix="lerobot-uarm-check-") as calibration_dir:
        try:
            config = UArmConfig(
                port=args.port,
                backend=args.backend,
                servo_ids=args.servo_ids
                if args.servo_ids is not None
                else list(range(first_id, first_id + 8)),
                calibration_dir=Path(calibration_dir),
                mock=args.mock,
                release_torque=args.release_torque,
                poll_hz=args.poll_hz,
                read_timeout_s=args.read_timeout_s,
                command_delay_s=args.command_delay_s,
                max_sample_age_s=args.max_sample_age_s,
            )
        except ValueError as error:
            parser.error(str(error))
        device = UArm(config)
        status = 0
        try:
            device.connect(calibrate=False)
            _observe(device, config, args.duration, args.hz)
        except KeyboardInterrupt:
            print("U-Arm diagnostics interrupted.", file=sys.stderr)
            status = 130
        except Exception as error:
            print(f"U-Arm diagnostics failed: {error}", file=sys.stderr)
            status = 1
        finally:
            try:
                device.disconnect()
            except Exception as error:
                print(f"U-Arm disconnect failed: {error}", file=sys.stderr)
                status = status or 1
        return status


if __name__ == "__main__":
    raise SystemExit(main())
