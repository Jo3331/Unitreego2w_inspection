# Go2W FAST-LIO 建图 -> PCT 层析图 全流程

从录图到生成 PCT 可用的 tomogram pickle 的完整命令链。所有脚本在 `tools/`。

## 0. 环境

```bash
source ~/Go2w_3D_Nav/tools/source_humanoid_localization.sh
```

前提节点(常驻,确认在跑):mid360/livox driver、`/go2/imu`(go2_lowstate_imu_bridge)。

## 1. FAST-LIO 建图(带保存地图)

```bash
ros2 launch fast_lio mapping.launch.py pcd_save_en:=true config_file:=go2w_mid360.yaml
```

- 建图时 `pcd_save_en:=true`,结束后 map 自动保存到
  `src/FAST_LIO_LOCALIZATION_HUMANOID/FAST_LIO/PCD/go2w_fastlio_map.pcd`。
- 不建图(纯定位)时不要加 `pcd_save_en`,默认 false。

## 2. 同时录 bag(另一个终端,用于提取轨迹)

```bash
ros2 bag record /livox/lidar /go2/imu /Odometry_loc
```

- **不要加 `--max-cache-size`**(Foxy 里单位是消息条数不是字节,给大值会 std::bad_alloc)。

## 3. 提取轨迹 traj.tum

```bash
python3 tools/extract_fastlio_traj.py <录的bag目录> pct_go2/pcd/fastlio_traj.tum
```

- 默认读 `/Odometry_loc`;若话题名不同用 `--topic` 覆盖。

## 4. 生成 signed_normals(法向量 + 去天花板 + 重力对齐)

```bash
cd tools
python3 normal_filter_multifloor_pcd.py \
  ../src/FAST_LIO_LOCALIZATION_HUMANOID/FAST_LIO/PCD/go2w_fastlio_map.pcd \
  ../pct_go2/pcd/fastlio_traj.tum \
  ../pct_go2/pcd/go2w_fastlio_signed_normals.pcd
```

- 可选 `--ground-smooth-radius 0.15`(中值平滑,只压高频毛刺,对分段漂移无效)。

## 5. 拉平 9F 分段漂移(可选,针对 FAST-LIO z 漂移)

FAST-LIO 会让同一楼层地面在 XY 上连续渐变漂移(9F 曾达 ~0.25m std)。
区域生长识别最大连通分量并拉平到其中位数,保留小平台/楼梯顶端:

```bash
python3 tools/level_9f_main_region.py \
  pct_go2/pcd/go2w_fastlio_signed_normals.pcd \
  pct_go2/pcd/go2w_fastlio_signed_normals_leveled.pcd
```

- 参数:`--z-min/--z-max` 楼层高度范围,`--conn-r` XY 连通半径,`--z-tol` 水平面判定。

## 6. 更新符号链接

```bash
cd pct_go2/pcd
ln -sf go2w_fastlio_signed_normals_leveled.pcd go2w_mid360_signed_normals.pcd
```

## 7. 生成层析 pickle

```bash
cd ~/Go2w_3D_Nav
source /opt/ros/foxy/setup.bash   # gen_tomogram 里 prototype.py 需要 sensor_msgs
python3 tools/gen_tomogram.py
```

- 输出 `pct_go2/tomogram/go2w_mid360_signed_normals.pickle`。
- 读的是 symlink `go2w_mid360_signed_normals.pcd`,配置来自 `src/pct/tomography/tomography/config/scene_go2.py`。

## 8. 重启 planner(必须)

pickle 在 planner 启动时载入内存,重新生成后**必须重启 planner 节点**才生效。

## 关键配置

- `scene_go2.py`:`resolution=0.10`、`ground_h=0.0`、`normal_ground_min_z=0.7`、`slice_dh=0.15`
- `pct_planner`:`astar_cost_threshold=20`(planner_wrapper.py)、跨层 `step_cost_weight=0.2`

## 注意

- normal_filter 依赖 `level_pcd_from_floor.py`(同目录),需在 tools 目录运行或保证同目录。
- FAST-LIO 话题:`/Odometry_loc`(odom)、`/cloud_registered_1`(世界系点云)、`/cloud_registered_body_1`(机体点云)。
