#!/usr/bin/env python3
"""Extract Point-LIO odometry to a TUM trajectory file.

Point-LIO publishes its odometry on /aft_mapped_to_init (or /odom_corrected in
odom_only mode).  This tool extracts it to a TUM-format traj.tum
("timestamp tx ty tz qx qy qz qw") for normal_filter_multifloor_pcd.py, which
only consumes the position columns (tx ty tz) to orient normals.
"""
import argparse
from pathlib import Path

from rosbags.rosbag2 import Reader
from rosbags.typesys import Stores, get_typestore


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bag", type=Path)
    ap.add_argument("output", type=Path)
    ap.add_argument("--topic", default="/aft_mapped_to_init")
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
