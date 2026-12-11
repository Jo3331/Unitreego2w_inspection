#!/usr/bin/env python3
"""Generate the PCT tomogram pickle from the signed-normals PCD (offline).

Mirrors tomography_node.loadPCD/process/exportTomogram without ROS.  Reads the
symlinked go2w_mid360_signed_normals.pcd and writes go2w_mid360_signed_normals.pickle.
Run with ROS sourced so sensor_msgs is importable (prototype.py needs it).
"""
import sys, os, pickle
import numpy as np
import open3d as o3d

sys.path.insert(0, "/home/unitree/Go2w_3D_Nav/src/pct/tomography")
from tomography.tomogram import Tomogram
from tomography.config.scene_go2 import SceneGo2

RSG_ROOT = "/home/unitree/Go2w_3D_Nav/pct_go2"
scene_cfg = SceneGo2()

pcd_file = scene_cfg.pcd.file_name
resolution = scene_cfg.map.resolution
ground_h = scene_cfg.map.ground_h
slice_dh = scene_cfg.map.slice_dh

pcd = o3d.io.read_point_cloud(f"{RSG_ROOT}/pcd/{pcd_file}")
points = np.asarray(pcd.points).astype(np.float32)
normals = np.asarray(pcd.normals).astype(np.float32)
if points.shape[1] > 3:
    points = points[:, :3]

points_max = np.max(points, axis=0)
points_min = np.min(points, axis=0)
points_min[-1] = ground_h
map_dim_x = int(np.ceil((points_max[0] - points_min[0]) / resolution)) + 4
map_dim_y = int(np.ceil((points_max[1] - points_min[1]) / resolution)) + 4
n_slice_init = int(np.ceil((points_max[2] - points_min[2]) / slice_dh))
center = (points_max[:2] + points_min[:2]) / 2
slice_h0 = points_min[-1] + slice_dh

tomogram = Tomogram(scene_cfg)
tomogram.initMappingEnv(center, map_dim_x, map_dim_y, n_slice_init, slice_h0)

normal_threshold = tomogram.normal_ground_min_z
has_normals = normals.shape == points.shape and np.any(np.linalg.norm(normals, axis=1) > 1e-4)
if normal_threshold > -1.0 and has_normals:
    ground_flags = normals[:, 2] >= normal_threshold
else:
    ground_flags = np.ones(len(points), dtype=bool)

layers_t, trav_grad_x, trav_grad_y, layers_g, layers_c, t_gpu = tomogram.point2map(points, ground_flags)

n_slice = layers_g.shape[0]
map_file = os.path.splitext(pcd_file)[0]
data = np.stack((layers_t, trav_grad_x, trav_grad_y, layers_g, layers_c))
data_dict = {
    "data": data.astype(np.float16),
    "resolution": resolution,
    "center": center,
    "slice_h0": slice_h0,
    "slice_dh": slice_dh,
}
export_dir = RSG_ROOT + "/tomogram/"
os.makedirs(export_dir, exist_ok=True)
file_name = export_dir + map_file + ".pickle"
with open(file_name, "wb") as h:
    pickle.dump(data_dict, h, protocol=pickle.HIGHEST_PROTOCOL)
print("导出:", file_name)
print("data shape", data.shape, "n_slice", n_slice, "use_gpu", tomogram.use_gpu)
