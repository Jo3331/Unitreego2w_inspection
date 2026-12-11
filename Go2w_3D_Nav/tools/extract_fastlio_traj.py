#!/usr/bin/env python3
"""Extract FAST-LIO /Odometry_loc poses to a TUM trajectory file.

Writes "timestamp tx ty tz qx qy qz qw" per line.  normal_filter_multifloor_pcd.py
only consumes the position columns (tx ty tz) to orient normals toward the
nearest sensor pose, but the quaternion is written for completeness.
"""
import argparse
from pathlib import Path

from rosbags.rosbag2 import Reader
from rosbags.typesys import Stores, get_typestore


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bag", type=Path)
    ap.add_argument("output", type=Path)
    ap.add_argument("--topic", default="/Odometry_loc")
    args = ap.parse_args()

    store = get_typestore(Stores.ROS2_HUMBLE)
    lines = []
    with Reader(args.bag) as reader:
        conns = [c for c in reader.connections if c.topic == args.topic]
        if not conns:
            raise RuntimeError(f"topic {args.topic} not found in {args.bag}")
        for conn, _, raw in reader.messages(connections=conns):
            msg = store.deserialize_cdr(raw, conn.msgtype)
            t = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            lines.append(f"{t:.9f} {p.x:.6f} {p.y:.6f} {p.z:.6f} {q.x:.6f} {q.y:.6f} {q.z:.6f} {q.w:.6f}")

    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text("\n".join(lines) + "\n")
    print(f"wrote {len(lines)} poses to {args.output}")


if __name__ == "__main__":
    main()
