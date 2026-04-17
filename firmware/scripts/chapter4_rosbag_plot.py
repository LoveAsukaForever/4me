#!/usr/bin/env python3
"""
Minimal helper for thesis chapter 4:
  - Read a ROS1 bag (rosbag) if rosbag is available
  - Or read CSV with columns: t_cmd, t_board, delta_s

Example (after installing rospy/rosbag for Python 2/3 in your ROS env):
  python3 chapter4_rosbag_plot.py latency.bag --out-csv events.csv --plot latency.png

If rosbag is not importable, convert bag to CSV offline (rqt_bag / rostopic echo -b) and pass --csv.
"""

from __future__ import annotations

import argparse
import csv
import sys


def try_plot(csv_path: str, png_path: str) -> None:
    try:
        import matplotlib.pyplot as plt
    except ImportError as e:
        print("matplotlib not installed; skip plot:", e, file=sys.stderr)
        return
    xs = []
    with open(csv_path, newline="") as f:
        r = csv.DictReader(f)
        for row in r:
            if "delta_s" in row and row["delta_s"]:
                xs.append(float(row["delta_s"]))
    if not xs:
        print("No delta_s column or empty", file=sys.stderr)
        return
    plt.figure(figsize=(6, 3))
    plt.hist(xs, bins=30, color="#3366cc", edgecolor="white")
    plt.xlabel("Latency (s), ROS receive time")
    plt.ylabel("Count")
    plt.tight_layout()
    plt.savefig(png_path, dpi=150)
    print("Wrote", png_path)


def main() -> int:
    p = argparse.ArgumentParser()
    p.add_argument("input_path", help=".bag or .csv")
    p.add_argument("--out-csv", default="chapter4_events.csv")
    p.add_argument("--plot", default="")
    args = p.parse_args()

    if args.input_path.endswith(".csv"):
        if args.plot:
            try_plot(args.input_path, args.plot)
        return 0

    try:
        import rosbag  # type: ignore
    except ImportError:
        print(
            "Python rosbag not available. Record CSV manually or use ROS docker.\n"
            "Stub: write template CSV.",
            file=sys.stderr,
        )
        with open(args.out_csv, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["note", "delta_s"])
            w.writerow(["replace_with_real_samples", "0.0"])
        return 1

    t_action = None
    rows = []
    with rosbag.Bag(args.input_path, "r") as bag:
        for topic, msg, t in bag.read_messages(topics=["/action", "/board_action"]):
            ts = t.to_sec()
            if topic == "/action" and int(getattr(msg, "action_flag", -1)) == 3:
                t_action = ts
            elif topic == "/board_action" and t_action is not None:
                code = int(msg.data)
                if code == 31:  # SHOOT_DONE
                    rows.append({"t_cmd": t_action, "t_board": ts, "delta_s": ts - t_action})
                    t_action = None

    with open(args.out_csv, "w", newline="") as f:
        if rows:
            w = csv.DictWriter(f, fieldnames=["t_cmd", "t_board", "delta_s"])
            w.writeheader()
            w.writerows(rows)
        else:
            w = csv.writer(f)
            w.writerow(["t_cmd", "t_board", "delta_s"])
            w.writerow(["", "", ""])
    print("Wrote", args.out_csv, "rows", len(rows))
    if args.plot and rows:
        try_plot(args.out_csv, args.plot)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
