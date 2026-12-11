# elevator_lio 建图 -> DDDMR / PCT 命令清单

elevator_lio 包名是 `lio`,订阅 `/livox/lidar` + `/go2/imu`。
建图结束自动保存地图到 `src/elevator_lio/PCD/<时间戳>_scans.pcd`,并配一份 `traj.tum`。

## 0. 环境

```bash
source ~/Go2w_3D_Nav/tools/source_humanoid_localization.sh
```

## 1. elevator_lio 建图

```bash
# 前置节点(若没在跑):livox 驱动 + IMU bridge
ros2 launch livox_ros_driver2 rviz_MID360s_launch.py   # /livox/lidar
ros2 run lio go2_lowstate_imu_bridge                    # /go2/imu

# 建图(默认 config=root_config.yaml,已指向 mapping 模式 + 保存全局 PCD)
ros2 launch lio start_ros2.launch.py config_path:=root_config.yaml
```

- 建图完 Ctrl+C,地图存到 `src/elevator_lio/PCD/`,文件 `<时间戳>_scans.pcd`(带时间戳前缀)。
- 重定位模式:把 `root_config.yaml` 的 `runtime_config` 改成 `runtime/relocation.yaml`。
- odometry 话题:`/LIO/odom_vehicle`(body)、`/LIO/odom_imu`(IMU)。

## 2. 法向量 signed-normals(DDDMR/PCT 共用前置)

```bash
cd ~/Go2w_3D_Nav/tools
python3 normal_filter_multifloor_pcd.py \
  ../src/elevator_lio/PCD/<时间戳>_scans.pcd \
  ../src/elevator_lio/traj.tum \
  ../pct_go2/pcd/go2w_elevator_signed_normals.pcd
```

## 3. 喂给 DDDMR

DDDMR 直接吃 signed-normals PCD,链路 = DDDMR + scan_planner。

```bash
ros2 launch go2_3d_nav_viz go2w_online_navigation.launch.py \
  pcd_file:=/home/unitree/Go2w_3D_Nav/pct_go2/pcd/go2w_elevator_signed_normals.pcd
```

- 该 launch 内 DDDMR 的 `odom_topic` 默认 `/baselink2map_kalman`(super_lio 的);
  用 elevator_lio 时需改成 `/LIO/odom_vehicle`(见 launch 内 `launch_arguments`)。

## 4. 喂给 PCT

PCT 需要先层析再规划。链路 = lio 定位 + open3d 定位 + tomography + pct_planner + scan_planner。

```bash
# 4a. 层析 pickle(读 symlink 的 signed-normals)
cd ~/Go2w_3D_Nav/pct_go2/pcd
ln -sf go2w_elevator_signed_normals.pcd go2w_mid360_signed_normals.pcd
cd ~/Go2w_3D_Nav && source /opt/ros/foxy/setup.bash
python3 tools/gen_tomogram.py

# 4b. open3d 全局定位(内部拉起 FAST-LIO;用 elevator_lio 则自行换 lio 定位)
ros2 launch open3d_loc_py localization_go2w_py.launch.py \
  map_file:=/home/unitree/Go2w_3D_Nav/src/elevator_lio/PCD/<时间戳>_scans.pcd

# 4c. pct planner(读 pickle)
ros2 launch pct_planner planner.launch.py \
  rsg_root:=/home/unitree/Go2w_3D_Nav/pct_go2 scene_name:=go2
```

## 关键话题对照

| 方案 | 点云 | IMU | odometry |
|---|---|---|---|
| elevator_lio | /livox/lidar | /go2/imu | /LIO/odom_vehicle |
| FAST-LIO | /livox/lidar | /go2/imu | /Odometry_loc |
| super_lio | /livox/lidar | /go2/imu | /baselink2map_kalman |
