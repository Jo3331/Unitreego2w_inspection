#!/usr/bin/env python3
"""Re-orient point-cloud normals by gravity + local vertical occupancy (signed).

Problem it solves:
  The bag-based tools (fastlio_bag_to_signed_normals.py and friends) orient each
  normal toward the sensor position that observed the point
  (orient_normals_towards_camera_location). In a multi-floor / stair map the
  same surface is seen from above AND from below, so its normal ends up flipping
  sign -- roughly half +Z, half -Z. PCT then drops the -Z half via
  normal_ground_min_z, leaving the bottom (ground) layer half-empty.

What this tool does:
  It removes the viewpoint dependence. For every point it decides whether the
  point sits on the TOP of a surface (walkable floor -> normal points up) or the
  BOTTOM of a surface (ceiling/underside -> normal points down), using only the
  gravity-aligned Z and the local vertical density:

    * look at neighbours within `radius` in the (x, y) plane;
    * count neighbours strictly ABOVE (dz > +height_tol) and strictly BELOW
      (dz < -height_tol);
    * more material BELOW  -> top surface  -> flip normal so nz >= 0 (up);
    * more material ABOVE  -> bottom surface -> flip normal so nz <  0 (down);
    * neither / vertical wall -> leave the sign as-is.

  The result keeps the floor/ceiling sign distinction that PCT expects, but the
  sign is now a function of the geometry (where the material is), not of where
  the robot happened to be looking from.
"""

import argparse
from pathlib import Path

import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree


def orient_normals_signed(points, normals, radius, height_tol, min_nbrs):
    """Return normals with sign fixed by gravity + vertical occupancy."""
    tree = cKDTree(points[:, :2])  # horizontal (x, y) neighbourhood only
    out = normals.copy()
    n = len(points)

    for i in range(n):
        nz = normals[i, 2]
        # Vertical-ish normals only; walls (|nz| small) are left untouched.
        if abs(nz) < 0.30:
            continue

        neighbours = tree.query_ball_point(points[i, :2], radius)
        if len(neighbours) < min_nbrs:
            continue

        dz = points[neighbours, 2] - points[i, 2]
        above = int(np.count_nonzero(dz > height_tol))
        below = int(np.count_nonzero(dz < -height_tol))

        if above > below and nz < 0.0:        # top surface, want up
            out[i] = -normals[i]
        elif below > above and nz > 0.0:      # bottom surface, want down
            out[i] = -normals[i]
        # else: already correct, or ambiguous -> keep

    return out


def main():
    parser = argparse.ArgumentParser(
        description="Re-orient PCD normals by gravity + vertical occupancy (signed)."
    )
    parser.add_argument("input", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--radius", type=float, default=0.30,
                        help="horizontal neighbourhood radius in metres (default 0.30)")
    parser.add_argument("--height-tol", type=float, default=0.10,
                        help="vertical offset that counts as above/below (default 0.10)")
    parser.add_argument("--min-nbrs", type=int, default=3,
                        help="minimum neighbours required to decide sign (default 3)")
    parser.add_argument("--normal-radius", type=float, default=0.25,
                        help="normal estimation search radius if PCD has no normals")
    args = parser.parse_args()

    cloud = o3d.io.read_point_cloud(str(args.input))
    points = np.asarray(cloud.points).astype(np.float64)
    normals = np.asarray(cloud.normals)

    has_normals = normals.shape == points.shape and np.any(
        np.linalg.norm(normals, axis=1) > 1e-4
    )
    if not has_normals:
        print("PCD has no usable normals; estimating them first ...")
        cloud.estimate_normals(
            o3d.geometry.KDTreeSearchParamHybrid(
                radius=args.normal_radius, max_nn=40
            )
        )
        normals = np.asarray(cloud.normals)

    normals = normals.astype(np.float64)
    normals /= np.maximum(np.linalg.norm(normals, axis=1, keepdims=True), 1e-12)

    before_up = int(np.count_nonzero(normals[:, 2] >= 0.0))
    oriented = orient_normals_signed(
        points, normals, args.radius, args.height_tol, args.min_nbrs
    )
    after_up = int(np.count_nonzero(oriented[:, 2] >= 0.0))

    cloud.normals = o3d.utility.Vector3dVector(oriented)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    if not o3d.io.write_point_cloud(str(args.output), cloud, write_ascii=False):
        raise RuntimeError(f"Failed to write {args.output}")

    print(f"points={len(points)}  normal_z>=0: {before_up} -> {after_up}")
    print(f"up(>0.5)={int((oriented[:,2]>0.5).sum())}  "
          f"down(<-0.5)={int((oriented[:,2]<-0.5).sum())}  "
          f"~horizontal={int((np.abs(oriented[:,2])<0.3).sum())}")
    print(f"wrote {args.output}")


if __name__ == "__main__":
    main()
