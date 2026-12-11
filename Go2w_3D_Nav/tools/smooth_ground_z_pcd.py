#!/usr/bin/env python3
"""Median-smooth floor-point Z of an existing signed-normals PCD.

Standalone counterpart to the --ground-smooth-radius step in
normal_filter_multifloor_pcd.py, for when the source map or trajectory is no
longer retained.  Reads a signed-normals PCD (points + normals), flattens the
high-frequency Z ripple on floor points, and writes the result in place.
"""
import argparse
from pathlib import Path

import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree


def smooth_ground_z(points, normals, horizontal_normal_z, radius, z_tol=0.15):
    idx = np.flatnonzero(normals[:, 2] > horizontal_normal_z)
    if idx.size < 3:
        return 0
    xy = points[idx, :2]
    z = points[idx, 2]
    tree = cKDTree(xy)
    for k, nb in enumerate(tree.query_ball_point(xy, radius)):
        nb = np.asarray(nb)
        sel = nb[np.abs(z[nb] - z[k]) <= z_tol]
        if sel.size >= 3:
            points[idx[k], 2] = np.median(z[sel])
    return int(idx.size)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("input", type=Path)
    ap.add_argument("output", type=Path)
    ap.add_argument("--horizontal-normal-z", type=float, default=0.70)
    ap.add_argument("--radius", type=float, default=0.15)
    args = ap.parse_args()

    pcd = o3d.io.read_point_cloud(str(args.input))
    points = np.asarray(pcd.points).astype(np.float64)
    normals = np.asarray(pcd.normals).astype(np.float64)
    if points.shape[0] == 0:
        raise RuntimeError("input PCD is empty")

    n_floor = smooth_ground_z(points, normals, args.horizontal_normal_z, args.radius)

    out = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(points))
    out.normals = o3d.utility.Vector3dVector(normals)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    if not o3d.io.write_point_cloud(str(args.output), out, write_ascii=False, compressed=False):
        raise RuntimeError(f"failed to write {args.output}")

    print(f"smoothed floor points: {n_floor}")
    print(f"wrote {args.output}")


if __name__ == "__main__":
    main()
