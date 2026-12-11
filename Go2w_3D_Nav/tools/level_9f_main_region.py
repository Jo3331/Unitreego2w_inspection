#!/usr/bin/env python3
"""Level the largest 9F floor region (the drift-corrupted main slab) to its
median height, leaving smaller regions (stair tops / real ledges) untouched.

FAST-LIO leaves the 9F floor as one big connected component whose Z drifts
smoothly over ~0.4 m.  Region-growing on XY + Z separates it from the smaller
flat ledges (stair tops etc.); we snap only the main component to its median.
"""
import argparse
from collections import deque
from pathlib import Path

import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree


def region_grow(xy, z, conn_r, z_tol):
    tree = cKDTree(xy)
    visited = np.zeros(len(z), dtype=bool)
    comps = []
    for i in range(len(z)):
        if visited[i]:
            continue
        comp = []
        q = deque([i])
        visited[i] = True
        while q:
            c = q.popleft()
            comp.append(c)
            for j in tree.query_ball_point(xy[c], conn_r):
                if not visited[j] and abs(z[j] - z[c]) < z_tol:
                    visited[j] = True
                    q.append(j)
        comps.append(np.array(comp))
    return comps


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("input", type=Path)
    ap.add_argument("output", type=Path)
    # NOTE: z-min must stay above the stair-top landing (~2.4-2.5m).
    # A lower value pulls the stair landing into the main region and flattens it.
    ap.add_argument("--z-min", type=float, default=2.55)
    ap.add_argument("--z-max", type=float, default=3.5)
    ap.add_argument("--horizontal-normal-z", type=float, default=0.70)
    ap.add_argument("--conn-r", type=float, default=0.2)
    ap.add_argument("--z-tol", type=float, default=0.10)
    args = ap.parse_args()

    pcd = o3d.io.read_point_cloud(str(args.input))
    pts = np.asarray(pcd.points).astype(np.float64)
    nrm = np.asarray(pcd.normals).astype(np.float64)

    floor = nrm[:, 2] > args.horizontal_normal_z
    region = floor & (pts[:, 2] > args.z_min) & (pts[:, 2] < args.z_max)
    idx_abs = np.flatnonzero(region)
    P = pts[idx_abs]

    comps = region_grow(P[:, :2], P[:, 2], args.conn_r, args.z_tol)
    sizes = [len(c) for c in comps]
    main_i = int(np.argmax(sizes))
    main = comps[main_i]
    z_ref = float(np.median(P[main, 2]))

    pts[idx_abs[main], 2] = z_ref

    out = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(pts))
    out.normals = o3d.utility.Vector3dVector(nrm)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    if not o3d.io.write_point_cloud(str(args.output), out, write_ascii=False, compressed=False):
        raise RuntimeError(f"failed to write {args.output}")

    n_small = sum(sizes) - len(main)
    print(f"区域数 {len(comps)} | 主体 {len(main)} 点 -> 拉平到 {z_ref:.3f} | 保留小区域 {n_small} 点")
    print(f"wrote {args.output}")


if __name__ == "__main__":
    main()
