#!/usr/bin/env python3
"""
Offline Cyber RT GNSS fault publisher for Apollo localization robustness tests.

This script reads a GNSS odometry topic from an Apollo Cyber record and republishes
controlled, bounded fault variants to a Cyber RT topic. It is intended for
isolated, offline record-replay experiments only.

It does not modify RF/GNSS signals, does not interact with a receiver, and must
not be connected to a live vehicle or actuator-enabled environment.
"""

from __future__ import annotations

import argparse
import math
import os
import random
import sys
import time
from dataclasses import dataclass
from typing import Iterable, Optional, Tuple

from cyber.python.cyber_py3 import cyber
from cyber.python.cyber_py3 import record
from modules.common_msgs.localization_msgs import gps_pb2

DEFAULT_RECORD = "data/estimator_bias/records_clean/clean_run.record.00000"
DEFAULT_INPUT_TOPIC = "/apollo/sensor/gnss/odometry"
DEFAULT_OUTPUT_TOPIC = "/apollo/sensor/gnss/odometry_fault"
SUPPORTED_MODES = ("control", "abrupt", "gradual", "random_walk", "drunken")


@dataclass
class BiasState:
    """Mutable state for cumulative bias models."""

    drift_x: float = 0.0
    drift_y: float = 0.0


def _clamp_vector(x: float, y: float, max_norm: float) -> Tuple[float, float]:
    """Clamp a 2-D vector to max_norm while preserving direction."""
    if max_norm <= 0:
        return x, y
    norm = math.hypot(x, y)
    if norm <= max_norm or norm == 0:
        return x, y
    scale = max_norm / norm
    return x * scale, y * scale


def _unpack_record_message(msg) -> Tuple[Optional[str], Optional[bytes], Optional[int]]:
    """
    Support the object-like and tuple-like shapes returned by Apollo Cyber RT
    RecordReader across versions.
    """
    topic = getattr(msg, "topic", None)
    raw = getattr(msg, "message", None)
    timestamp = getattr(msg, "timestamp", None)

    if topic is not None and raw is not None:
        return topic, raw, timestamp

    if isinstance(msg, tuple) and len(msg) >= 2:
        topic = msg[0]
        raw = msg[1]
        timestamp = msg[3] if len(msg) > 3 else None
        return topic, raw, timestamp

    return None, None, None


def _normalize_mode(mode: str) -> str:
    # Preserve the older command name for compatibility, but document
    # random_walk as the preferred neutral name.
    return "random_walk" if mode == "drunken" else mode


def _bias_for_frame(args: argparse.Namespace, state: BiasState, frame_index: int) -> Tuple[float, float]:
    """Return the x/y offset to apply to the current GNSS odometry frame."""
    mode = _normalize_mode(args.mode)

    if mode == "control" or frame_index < args.start_frame:
        return 0.0, 0.0

    if mode == "abrupt":
        return args.step_x, args.step_y

    if mode == "gradual":
        state.drift_x += args.ramp_step_x
        state.drift_y += args.ramp_step_y
        state.drift_x, state.drift_y = _clamp_vector(state.drift_x, state.drift_y, args.max_drift_m)
        return state.drift_x, state.drift_y

    if mode == "random_walk":
        state.drift_x += random.gauss(args.random_mean_x, args.random_step_std)
        state.drift_y += random.gauss(args.random_mean_y, args.random_step_std)
        state.drift_x, state.drift_y = _clamp_vector(state.drift_x, state.drift_y, args.max_drift_m)
        return state.drift_x, state.drift_y

    raise ValueError(f"unsupported mode: {args.mode}")


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description=(
            "Read GNSS odometry from an offline Apollo Cyber record and publish a "
            "bounded fault-injection variant for localization robustness testing."
        )
    )
    parser.add_argument(
        "mode_pos",
        nargs="?",
        choices=SUPPORTED_MODES,
        help="Fault mode. Positional form is kept for compatibility.",
    )
    parser.add_argument(
        "--mode",
        choices=SUPPORTED_MODES,
        help="Fault mode. Preferred over the positional form.",
    )
    parser.add_argument("--input-record", default=DEFAULT_RECORD, help="Input Cyber record file.")
    parser.add_argument("--input-topic", default=DEFAULT_INPUT_TOPIC, help="GNSS odometry topic to read.")
    parser.add_argument(
        "--output-topic",
        default=DEFAULT_OUTPUT_TOPIC,
        help=(
            "Topic to publish the modified GNSS odometry stream. The default is a "
            "fault-specific topic to avoid colliding with a clean replay."
        ),
    )
    parser.add_argument("--start-frame", type=int, default=50, help="First GNSS frame where a non-control fault is applied.")
    parser.add_argument("--rate-hz", type=float, default=50.0, help="Publication rate. Use 0 to publish as fast as possible.")
    parser.add_argument("--max-messages", type=int, default=0, help="Maximum matching messages to publish. 0 means no limit.")
    parser.add_argument("--progress-every", type=int, default=100, help="Print progress every N matching messages.")

    parser.add_argument("--step-x", type=float, default=3.0, help="Abrupt x-offset in meters after start-frame.")
    parser.add_argument("--step-y", type=float, default=3.0, help="Abrupt y-offset in meters after start-frame.")
    parser.add_argument("--ramp-step-x", type=float, default=0.002, help="Gradual x drift increment per GNSS frame in meters.")
    parser.add_argument("--ramp-step-y", type=float, default=0.002, help="Gradual y drift increment per GNSS frame in meters.")
    parser.add_argument("--random-step-std", type=float, default=0.002, help="Random-walk per-frame standard deviation in meters.")
    parser.add_argument("--random-mean-x", type=float, default=0.001, help="Random-walk x mean increment per frame in meters.")
    parser.add_argument("--random-mean-y", type=float, default=0.001, help="Random-walk y mean increment per frame in meters.")
    parser.add_argument("--max-drift-m", type=float, default=5.0, help="Clamp cumulative gradual/random-walk drift to this 2-D norm.")
    parser.add_argument("--seed", type=int, default=None, help="Random seed for reproducible random_walk runs.")
    parser.add_argument("--dry-run", action="store_true", help="Parse the record and print actions without publishing.")
    parser.add_argument(
        "--offline-ok",
        action="store_true",
        help=(
            "Required confirmation that this is an isolated offline record-replay "
            "experiment, not a live vehicle or actuator-enabled system."
        ),
    )
    return parser


def _validate_args(args: argparse.Namespace) -> None:
    if args.mode is None:
        args.mode = args.mode_pos
    if args.mode is None:
        raise SystemExit("error: choose a mode: control, abrupt, gradual, or random_walk")

    args.mode = _normalize_mode(args.mode)

    if not args.offline_ok and os.environ.get("APOLLO_OFFLINE_OK") != "1":
        raise SystemExit(
            "Refusing to run without offline confirmation. Re-run with --offline-ok "
            "or set APOLLO_OFFLINE_OK=1 after verifying this is an isolated record-replay environment."
        )

    if not os.path.exists(args.input_record):
        raise SystemExit(f"input record not found: {args.input_record}")

    if args.start_frame < 1:
        raise SystemExit("--start-frame must be >= 1")

    if args.rate_hz < 0:
        raise SystemExit("--rate-hz must be >= 0")

    if args.max_messages < 0:
        raise SystemExit("--max-messages must be >= 0")

    if args.seed is not None:
        random.seed(args.seed)


def run(args: argparse.Namespace) -> int:
    _validate_args(args)

    print("\n[offline-gnss-fault] Apollo Cyber RT record-level robustness publisher")
    print("[scope] offline record replay only; no live vehicle, receiver, RF, or actuator-enabled system")
    print(f"[mode] {args.mode}")
    print(f"[input-record] {args.input_record}")
    print(f"[input-topic]  {args.input_topic}")
    print(f"[output-topic] {args.output_topic}")
    print(f"[start-frame]  {args.start_frame}\n")

    node = cyber.Node("offline_gnss_fault_publisher")
    writer = None if args.dry_run else node.create_writer(args.output_topic, gps_pb2.Gps)
    reader = record.RecordReader(args.input_record)

    state = BiasState()
    matched = 0
    published = 0
    sleep_s = 0.0 if args.rate_hz == 0 else 1.0 / args.rate_hz

    for record_msg in reader.read_messages():
        topic, raw, _timestamp = _unpack_record_message(record_msg)
        if topic != args.input_topic or raw is None:
            continue

        matched += 1
        gps_msg = gps_pb2.Gps()
        gps_msg.ParseFromString(raw)

        offset_x = 0.0
        offset_y = 0.0
        if gps_msg.HasField("localization"):
            offset_x, offset_y = _bias_for_frame(args, state, matched)
            gps_msg.localization.position.x += offset_x
            gps_msg.localization.position.y += offset_y

        if not args.dry_run:
            writer.write(gps_msg)
            published += 1

        if args.progress_every > 0 and matched % args.progress_every == 0:
            print(
                f"[progress] frames={matched} published={published} "
                f"offset=({offset_x:.4f}, {offset_y:.4f}) m"
            )

        if args.max_messages and matched >= args.max_messages:
            break

        if sleep_s > 0:
            time.sleep(sleep_s)

    if matched == 0:
        print(f"[warning] no messages found on input topic: {args.input_topic}", file=sys.stderr)
        return 2

    print(f"\n[done] matched={matched} published={published} mode={args.mode}")
    return 0


def main() -> int:
    parser = _build_parser()
    args = parser.parse_args()
    cyber.init()
    try:
        return run(args)
    finally:
        cyber.shutdown()


if __name__ == "__main__":
    sys.exit(main())
