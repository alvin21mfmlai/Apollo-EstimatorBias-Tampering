#!/usr/bin/env python3
"""
Offline MSF-style localization consistency monitor for Apollo Cyber RT demos.

This script subscribes to a GNSS odometry-like topic and reports two simple
checks:
  1. temporal jump magnitude between consecutive GNSS odometry frames;
  2. displacement from a configurable fixed reference point.

It is a lightweight demonstrator for record-replay robustness experiments. It is
not Apollo's production MSF localization module and does not consume LiDAR or HD
map data directly.
"""

from __future__ import annotations

import argparse
import csv
import datetime as _dt
import math
import os
import sys
from dataclasses import dataclass
from typing import Optional, TextIO

from cyber.python.cyber_py3 import cyber
from modules.common_msgs.localization_msgs import gps_pb2

DEFAULT_INPUT_TOPIC = "/apollo/sensor/gnss/odometry_fault"


def apollo_time() -> str:
    return _dt.datetime.now().strftime("%m%d %H:%M:%S.%f")


@dataclass
class MonitorState:
    count: int = 0
    prev_x: Optional[float] = None
    prev_y: Optional[float] = None


class ConsistencyMonitor:
    def __init__(self, args: argparse.Namespace) -> None:
        self.args = args
        self.state = MonitorState()
        self.csv_file: Optional[TextIO] = None
        self.csv_writer: Optional[csv.DictWriter] = None

        if args.csv:
            os.makedirs(os.path.dirname(args.csv) or ".", exist_ok=True)
            self.csv_file = open(args.csv, "w", newline="")
            self.csv_writer = csv.DictWriter(
                self.csv_file,
                fieldnames=[
                    "frame",
                    "x",
                    "y",
                    "temporal_delta_m",
                    "reference_delta_m",
                    "temporal_flag",
                    "reference_flag",
                ],
            )
            self.csv_writer.writeheader()

    def close(self) -> None:
        if self.csv_file:
            self.csv_file.close()

    def callback(self, data: gps_pb2.Gps) -> None:
        if not data.HasField("localization"):
            return

        self.state.count += 1
        x = data.localization.position.x
        y = data.localization.position.y

        temporal_delta = 0.0
        temporal_flag = False
        if self.state.prev_x is not None and self.state.prev_y is not None:
            temporal_delta = math.hypot(x - self.state.prev_x, y - self.state.prev_y)
            temporal_flag = temporal_delta > self.args.temporal_threshold_m

        reference_delta = math.hypot(x - self.args.reference_x, y - self.args.reference_y)
        reference_flag = reference_delta > self.args.reference_threshold_m

        if temporal_flag:
            print(
                f"\033[91mE{apollo_time()} offline_monitor.cc:120] "
                f"TEMPORAL_JUMP: delta={temporal_delta:.3f} m exceeds "
                f"threshold={self.args.temporal_threshold_m:.3f} m\033[0m"
            )

        if reference_flag:
            print(
                f"\033[93mW{apollo_time()} offline_monitor.cc:160] "
                f"REFERENCE_DIVERGENCE: displacement={reference_delta:.3f} m exceeds "
                f"threshold={self.args.reference_threshold_m:.3f} m\033[0m"
            )

        if self.csv_writer:
            self.csv_writer.writerow(
                {
                    "frame": self.state.count,
                    "x": f"{x:.9f}",
                    "y": f"{y:.9f}",
                    "temporal_delta_m": f"{temporal_delta:.9f}",
                    "reference_delta_m": f"{reference_delta:.9f}",
                    "temporal_flag": int(temporal_flag),
                    "reference_flag": int(reference_flag),
                }
            )

        if self.args.status_every > 0 and self.state.count % self.args.status_every == 0:
            print(
                f"I{apollo_time()} offline_monitor.cc:45] frames={self.state.count} "
                f"latest=({x:.3f}, {y:.3f}) m temporal_delta={temporal_delta:.3f} m "
                f"reference_delta={reference_delta:.3f} m"
            )

        self.state.prev_x = x
        self.state.prev_y = y


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Offline GNSS odometry consistency monitor for Apollo Cyber RT demos."
    )
    parser.add_argument("--input-topic", default=DEFAULT_INPUT_TOPIC, help="Topic to monitor.")
    parser.add_argument("--temporal-threshold-m", type=float, default=0.5, help="Flag consecutive-frame jumps above this distance.")
    parser.add_argument("--reference-threshold-m", type=float, default=1.5, help="Flag displacement from the fixed reference above this distance.")
    parser.add_argument("--reference-x", type=float, default=0.0, help="Reference x position for the synthetic cross-check.")
    parser.add_argument("--reference-y", type=float, default=0.0, help="Reference y position for the synthetic cross-check.")
    parser.add_argument("--status-every", type=int, default=100, help="Print an info line every N frames. 0 disables periodic info.")
    parser.add_argument("--csv", default="", help="Optional CSV output path for per-frame metrics.")
    return parser


def main() -> int:
    args = build_parser().parse_args()

    print(f"I{apollo_time()} offline_monitor.cc:30] Offline MSF-style consistency monitor started")
    print("[scope] This is a lightweight monitor, not Apollo's production MSF localization module.")
    print(f"[input-topic] {args.input_topic}")
    print(
        f"[thresholds] temporal={args.temporal_threshold_m:.3f} m, "
        f"reference={args.reference_threshold_m:.3f} m, "
        f"reference_point=({args.reference_x:.3f}, {args.reference_y:.3f})\n"
    )

    cyber.init()
    monitor = ConsistencyMonitor(args)
    try:
        node = cyber.Node("offline_msf_style_consistency_monitor")
        node.create_reader(args.input_topic, gps_pb2.Gps, monitor.callback)
        node.spin()
        return 0
    finally:
        monitor.close()
        cyber.shutdown()


if __name__ == "__main__":
    sys.exit(main())
