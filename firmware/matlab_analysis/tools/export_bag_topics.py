#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
从 ROS1 .bag 导出指定话题为 CSV（依赖：Python3 + rosbag，无 pandas/numpy 要求）。
用法示例：
  python3 export_bag_topics.py my.bag -o matlab_analysis/data/exported \\
    -t /robot2/cmd_vel -t /odom -t /cmd_vel -t /action -t /board_action

每个话题一个 CSV，首列为 t_sec（bag 记录时间，秒）。
"""
from __future__ import annotations

import argparse
import csv
import math
import os
import sys


def _safe_topic_filename(topic: str) -> str:
    return topic.strip("/").replace("/", "_") + ".csv"


def _quat_to_yaw(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def _write_rows(path: str, header: list[str], rows: list[list]) -> None:
    os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(header)
        w.writerows(rows)


def export_twist(ts: float, msg) -> dict:
    lin = msg.linear
    ang = msg.angular
    return {
        "t_sec": ts,
        "linear_x": float(lin.x),
        "linear_y": float(lin.y),
        "linear_z": float(lin.z),
        "angular_x": float(ang.x),
        "angular_y": float(ang.y),
        "angular_z": float(ang.z),
    }


def export_odom(ts: float, msg) -> dict:
    p = msg.pose.pose.position
    o = msg.pose.pose.orientation
    tw = msg.twist.twist
    yaw = _quat_to_yaw(float(o.x), float(o.y), float(o.z), float(o.w))
    return {
        "t_sec": ts,
        "pose_x": float(p.x),
        "pose_y": float(p.y),
        "pose_yaw": yaw,
        "twist_linear_x": float(tw.linear.x),
        "twist_linear_y": float(tw.linear.y),
        "twist_linear_z": float(tw.linear.z),
        "twist_angular_z": float(tw.angular.z),
    }


def export_std_int32(ts: float, msg) -> dict:
    return {"t_sec": ts, "data": int(msg.data)}


def export_action_generic(ts: float, msg) -> dict:
    # 常见字段名 action_flag；否则导出整型属性
    if hasattr(msg, "action_flag"):
        return {"t_sec": ts, "action_flag": int(getattr(msg, "action_flag"))}
    return {"t_sec": ts, "raw_note": str(msg)}


def main() -> int:
    ap = argparse.ArgumentParser(description="Export selected topics from ROS1 bag to CSV.")
    ap.add_argument("bag_path", help="Path to .bag")
    ap.add_argument("-o", "--out-dir", required=True, help="Output directory")
    ap.add_argument("-t", "--topic", action="append", dest="topics", default=[], help="Topic name (repeatable)")
    args = ap.parse_args()
    if not args.topics:
        print("请至少指定一个 -t /topic", file=sys.stderr)
        return 2
    try:
        import rosbag  # type: ignore
    except ImportError:
        print("未找到 rosbag：请在已 source 的 ROS 环境中运行。", file=sys.stderr)
        return 1

    os.makedirs(args.out_dir, exist_ok=True)
    topic_set = set(args.topics)
    buffers: dict[str, list] = {tp: [] for tp in topic_set}

    with rosbag.Bag(args.bag_path, "r") as bag:
        for topic, msg, t in bag.read_messages(topics=list(topic_set)):
            ts = t.to_sec()
            mtype = msg._type  # noqa: SLF001
            if mtype == "geometry_msgs/Twist":
                row = export_twist(ts, msg)
                hdr = list(row.keys())
            elif mtype == "geometry_msgs/TwistStamped":
                row = export_twist(float(msg.header.stamp.to_sec()), msg.twist)
                hdr = list(row.keys())
            elif mtype == "nav_msgs/Odometry":
                row = export_odom(ts, msg)
                hdr = list(row.keys())
            elif mtype == "std_msgs/Int32":
                row = export_std_int32(ts, msg)
                hdr = list(row.keys())
            elif mtype == "std_msgs/UInt8":
                row = {"t_sec": ts, "data": int(msg.data)}
                hdr = list(row.keys())
            else:
                row = export_action_generic(ts, msg)
                hdr = list(row.keys())
            buffers[topic].append((hdr, row))

    for topic, items in buffers.items():
        if not items:
            print("警告：话题无消息", topic, file=sys.stderr)
            continue
        # 以第一条的字段顺序为准
        hdr = items[0][0]
        rows = []
        for _, row in items:
            rows.append([row.get(k, "") for k in hdr])
        out_path = os.path.join(args.out_dir, _safe_topic_filename(topic))
        _write_rows(out_path, hdr, rows)
        print("Wrote", out_path, "rows", len(rows))

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
