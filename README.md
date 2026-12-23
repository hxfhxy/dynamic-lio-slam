# Dynamic LIO SLAM

Dynamic LIO SLAM 是一个面向实车多数据集的 ROS 2 三维激光-惯性 SLAM 系统，支持 **15 维紧耦合点面 IESKF** 与 **GICP 子图配准** 双前端切换，集成源头多帧动静分离、Scan Context + GICP 回环检测、6-DoF 位姿图优化、基于有限回波穿透的在线动态清障建图以及历史地图只读重定位。

系统以 ROS 2 工作空间形式组织，包含五个核心功能包：

| 功能包 | 角色 |
|---|---|
| `my_nav2_frontend` | 前端里程计：15 维点面 IESKF、IMU 去畸变与断流恢复、GICP 退化兜底与对照基线 |
| `my_nav2_costmap` | 源头感知：`dynamic_point_filter` 利用自由空间穿透、聚类与多帧跟踪过滤动态点 |
| `my_nav2_mapping` | 建图与闭环：Scan Context + GICP 回环检测、SE(3) 位姿图优化、自适应体素清障、历史全局定位 |
| `my_nav2_interfaces` | 前后端核心接口：`MappingKeyframe` 关键帧消息与 `MapFile` 地图快照/加载服务 |
| `my_m2dgr_bringup` | 一键启动、ROS 1/2 转包、多数据集预设、RViz2 可视化及多坐标系真值评测 |

## 系统架构

```text
PointCloud2 + IMU
    |
    +---> dynamic_point_filter（源头动静分离与多帧速度跟踪）
    |         |-- /dynamic_clusters, /dynamic_points, /static_points
    |         v
    +---> gicp_frontend（前端里程计：默认 IESKF / 备选 GICP）
              |-- 静态外参 TF：base_footprint -> imu -> lidar
              |-- /odom, /lidar_odom, /frontend/keyframe_path
              |-- odom -> base_footprint TF
              |-- /frontend/mapping_keyframe（建图）/ /frontend/localization_scan（定位）
              v
          cloud_mapper（后端建图、闭环与定位节点）
              |-- LoopClosureDetector：XY 半径召回 + Scan Context + small_gicp 验证
              |-- PoseGraphOptimizer：SE(3) 右扰动 LM + Huber 稀疏位姿图优化
              |-- VoxelMap（AdaptiveFiniteReturns）：自适应有限回波渗透清障与重建
              |-- MapLocalizer：历史归档 Scan Context 全局定位与持续跟踪
              |-- map -> odom TF, /mapping/map, /mapping/trajectory, /localization/pose
              v
          m2dgr_gt_eval.py（全频里程计 / 同关键帧闭环 SE(3) ATE 在线及收尾评测）
```

### 前端（`my_nav2_frontend`）

前端节点 `gicp_frontend` 根据配置运行紧耦合 **IESKF**（M2DGR / Hilti 默认）或 **GICP**（KITTI / 无 IMU / 平面约束兜底），并统一从 TF 树解析车体、IMU 与雷达外参：

- **紧耦合 IESKF（`LioFilter` + `PlaneMatcher`）**：在首帧雷达坐标系下维护 15 维名义与误差状态 `[p, R, v, bg, ba]`；利用中点法传播 IMU 状态与 `15×15` 协方差，按点云相对时间 `[-0.25, +0.25] s` 执行前后向帧内去畸变，每轮从有界关键帧子图中搜索 8 近邻拟合局部平面并按特征值比、法向方差与杠杆度过滤后迭代更新状态。支持超过 `200 ms` IMU 断流后的自动状态保持与 `IESKF recovered` 恢复。
- **GICP 子图配准（`frontend:=gicp`）**：结合陀螺仪角速度积分做帧间旋转预测和逐点旋转去畸变，通过 `small_gicp` 执行 `scan_to_submap`（或 `scan_to_scan`）配准，配合速度/步长/Z 轴跳变门控与 `planar_motion_constraint` 平面约束，作为无 IMU、运动起步及消融对比基线。

### 源头动静分离（`my_nav2_costmap`）

`dynamic_point_filter`（核心类 `StaticDynamicFilter`）在前端写入局部子图和归档关键帧前剔除已知运动目标：通过历史体素与当前激光射线自由空间穿透提取种子，执行二维网格聚类与多帧速度跟踪，确认移动目标后向前端发布 `/dynamic_clusters` 包络框及 `/dynamic_points`、`/static_points`（可选三维过滤和二维静态 `/static_scan`）。

### 后端建图、闭环与重定位（`my_nav2_mapping`）

- **自适应有限回波清障（`VoxelMap`）**：独立库已抽离至 [dynamic-voxel-mapping](https://github.com/hxfhxy/dynamic-voxel-mapping)。默认启用 `AdaptiveFiniteReturns`（有效命中封顶 `cap=5`），仅依据后续真实激光回波提供的自由空间穿透证据清理历史动态体素，对持久体素与近地体素追加精确射线-AABB 相交复验，避免单次穿透误删静态立面并保留局部地面。
- **回环检测与 SE(3) 位姿图优化**：`LoopClosureDetector` 按关键帧间隔、累计里程与 XY 半径召回候选，利用 Scan Context 估计相似度与偏航初值，再用局部子图 `small_gicp` 验证内点率与 RMSE；`PoseGraphOptimizer` 使用基于 SE(3) 右扰动的 `Eigen::SimplicialLDLT` + Levenberg-Marquardt + Huber 核优化全 6-DoF 轨迹，通过验收后按优化位姿重放关键帧重建全局体素地图并更新 `map -> odom`。
- **只读全局定位（`MapLocalizer`）**：加载历史归档目录、快照目录或独立 `.pcd` 地图进入只读重定位模式，冻结建图与在线回环；在 `searching -> verifying -> tracking / degraded` 状态机下输出 `/localization/pose` 并持续刷新 `map -> odom`。

## 依赖

- Ubuntu 22.04 + ROS 2 Humble
- C++17 编译器与 CMake（首次 `colcon build` 会通过 FetchContent 拉取 `small_gicp v1.0.0`）
- Eigen3、PCL、yaml-cpp、`pcl_conversions`、`tf2_ros`、`tf2_eigen`、`rviz2`、`rosbag2`
- Python 3 + `numpy`、`pyyaml`、`scipy`（仅转换 ROS 1 `.bag` 时需要 `rosbags`）

```bash
sudo apt update
sudo apt install -y git build-essential cmake python3-pip python3-colcon-common-extensions \
  python3-numpy python3-yaml python3-scipy libpcl-dev libeigen3-dev libyaml-cpp-dev libusb-1.0-0-dev \
  ros-humble-pcl-conversions ros-humble-tf2-eigen ros-humble-yaml-cpp-vendor \
  ros-humble-rviz2 ros-humble-rosbag2 ros-humble-rosbag2-py ros-humble-sensor-msgs-py
```

## 构建

```bash
git clone https://github.com/hxfhxy/dynamic-lio-slam.git
cd dynamic-lio-slam
source /opt/ros/humble/setup.bash
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

## 运行

所有运行统一由根目录脚本 [run_m2dgr.sh](run_m2dgr.sh) 驱动：先读取 [config/launch.json](config/launch.json)（支持 `//` 与 `/* */` 注释），再由位置参数与 `key:=value` 单次覆盖。可用 `--dry-run` 仅检查解析结果不实际启动，用 `--config <json>` 指定自定义配置。

### 模式一：实车回放与闭环建图（默认 IESKF）

直接传入 ROS 2 bag 目录，启动解析器会自动按目录名识别数据集预设并匹配 `gt/<序列>.txt`：

```bash
# 首次验证：不带参数自动选用门卫/建筑入口序列，若无实车包则自动生成合成测试包
./run_m2dgr.sh

# M2DGR 实车序列（默认 IESKF + 逐点去畸变 + 动静分离 + 6-DoF 回环 + 5 cm 自适应清障）
./run_m2dgr.sh bags/door_02_ros2
./run_m2dgr.sh bags/gate_01_ros2    # 选择 ieskf 时自动叠加 gate_01_ieskf.yaml 预设

# Hilti 2022 地下室/楼梯退化序列（自动识别 hilti 预设）
./run_m2dgr.sh bags/exp14_basement_2_ros2

# KITTI 07 序列（同步包无逐点时间且运动起步，预设自动选用 GICP）
./run_m2dgr.sh bags/kitti_07_ros2
```

> 播完后在终端按 **一次 `Ctrl+C`** 触发正常退出归档，等待 `[Mapping drain]`（`pending=0`）与 `[Mapping final] ... path=".../map.pcd"` 打印完成后再退出。

### 模式二：前端消融与无 IMU / 平面退化运行

保留 `GICP` 前端分支用于消融对照或传感器降级运行。当未显式指定 `frontend:=ieskf` 时，传入 `use_imu:=false` 或 `planar:=true` 会自动平滑回落至 `gicp`：

```bash
# 固定同一条序列对比 GICP 与 IESKF
./run_m2dgr.sh bags/exp14_basement_2_ros2 frontend:=gicp rviz:=false
./run_m2dgr.sh bags/exp14_basement_2_ros2 frontend:=ieskf rviz:=false

# 室内纯平地启用 SE(2) 平面约束（自动回落至 GICP）
./run_m2dgr.sh bags/hall_01_ros2 planar:=true

# 关闭 IMU、去畸变与源头动态过滤跑纯雷达 GICP 里程计
./run_m2dgr.sh bags/door_02_ros2 use_imu:=false deskew:=false dynamic_filter:=false
```

### 模式三：历史地图只读全局定位

传入 `load_path:=<归档/快照/PCD路径>` 进入只读重定位模式，关闭关键帧归档与在线回环，并在索引加载就绪（`/localization/status`）后才开始回放 bag：

```bash
# 1. 先运行建图并正常 Ctrl+C 退出，记录生成的归档目录 maps/<session>
./run_m2dgr.sh bags/gate_01_ros2

# 2. 基于历史归档重定位（也可加 start_offset:=60 测试中途重定位）
./run_m2dgr.sh bags/gate_01_ros2 load_path:=maps/gate_01_ros2
./run_m2dgr.sh bags/gate_01_ros2 frontend:=gicp start_offset:=60 load_path:=maps/gate_01_ros2
```

> 若传入独立 `.pcd` 或无关键帧快照，需在 RViz2 中使用 `2D Pose Estimate`（或向 `/initialpose` 发布 `map` 系初值）提供粗位姿。也可在运行中通过 `/mapping/load_map` 服务热切换至只读定位。

### 各模式启动的节点

| 节点 | 模式一（闭环建图） | 模式二（GICP / 关动态过滤） | 模式三（只读定位） |
|---|---|---|---|
| `tf_base_to_imu` / `tf_imu_to_lidar` | ✓ | ✓ | ✓ |
| `gicp_frontend` | ✓（默认 `ieskf`） | ✓（`gicp`） | ✓（并补发 `/frontend/localization_scan`） |
| `dynamic_point_filter` | ✓ | `dynamic_filter:=true` 时开启 | ✓ |
| `cloud_mapper` | ✓（建图 + 回环） | ✓（`loop_closure:=false` 可关回环） | ✓（只读定位，冻结归档） |
| `m2dgr_gt_eval.py` | 传入 `gt_file` 或 `output_traj` 时启动 | 同左 | 同左（额外输出 `*_traj_est_map.txt`） |

### 数据集转换与准备

```bash
# M2DGR ROS 1 .bag 转 ROS 2 bag（剥离图像，保留点云/IMU/2D Scan）
python3 -m pip install --user rosbags
./convert_bag.sh /path/to/door_02.bag bags/door_02_ros2

# KITTI 07 序列下载（按 HTTP Range 提取 Velodyne + OXTS IMU + 生成底盘 TUM 真值）
source /opt/ros/humble/setup.bash
python3 src/my_m2dgr_bringup/scripts/download_kitti_07_bag.py \
  --bag-out bags/kitti_07_ros2 --gt-out gt/kitti_07.txt
```

### 坐标契约与传感器外参

所有节点通过静态 TF 树 `base_footprint -> imu_frame -> lidar_frame` 统一坐标契约，不能混用前端外参与全局校正：

- 前端里程计发布 `odom -> base_footprint`；只有 `cloud_mapper` 发布 `map -> odom`（建图模式下为位姿图优化增量，定位模式下为实时 `T_map_lidar · T_odom_lidar⁻¹`）。
- 建图归档与后端位姿图均直接记录雷达传感器系位姿（`T_mapping_lidar`），真值评测器 `m2dgr_gt_eval.py` 按数据集约定换算杆臂后再执行固定尺度 SE(3) 对齐。

各数据集预设外参如下（定义在 [m2dgr_replay.launch.py](src/my_m2dgr_bringup/launch/m2dgr_replay.launch.py)）：

| 数据集预设 | 触发目录前缀 | `points_topic` / `imu_topic` | `base_footprint -> imu` | `imu -> lidar` |
|---|---|---|---|---|
| `m2dgr` | 默认兜底 | `/velodyne_points` · `/handsfree/imu` | `[0, 0, 0.72]` m | `[0.27255, -0.00053, 0.17954]` m |
| `kitti` | `kitti*` | `/velodyne_points` · `/kitti/imu` | `[0, 0, 0.93]` m | `[0.810544, -0.307054, 0.802724]` m, RPY `[-0.014824, 0.002036, 0.000755]` |
| `hilti` | `hilti*` / `exp*` | `/hesai/pandar` · `/alphasense/imu` | `[0, 0, 0]` m, q `[0.7071068, -0.7071068, 0, 0]` | `[-0.001, -0.00855, 0.055]` m, q `[0.7071068, -0.7071068, 0, 0]` |

> Hilti 2022 官方 IMU 朝下安装；通过 `base_footprint -> imu` 纯旋转将底盘 `+Z` 摆正朝上，同时零平移使 `base_footprint` 原点与官方 IMU 真值原点精确重合。

## 配置

### 统一启动配置（`config/launch.json`）

| 参数 | 默认值 | 说明 |
|---|---|---|
| `dataset` | `""` | `""` 自动识别；支持 `m2dgr`、`kitti`、`hilti` |
| `bag` / `gt_file` | `""` | ROS 2 bag 目录及真值路径（留空按 `gt/<bag去_ros2后缀>.txt` 自动匹配） |
| `frontend` | `""` | 留空跟随 YAML（M2DGR/Hilti 默认 `ieskf`，KITTI 默认 `gicp`） |
| `use_imu` / `deskew` | `true` / `""` | 启用 IMU 与逐点去畸变（`""` 为 KITTI 关、其余开） |
| `planar` | `false` | 平地 SE(2) 约束（未显式指定 `ieskf` 时自动切回 `gicp`） |
| `dynamic_filter` / `loop_closure` | `true` / `true` | 源头动静分离与后端 3D 回环优化开关 |
| `load_path` | `""` | 非空时进入只读历史地图定位模式 |
| `archive_dir` / `output_traj` | `""` | 归档与 TUM 轨迹输出路径，冲突时自动追加时间戳 |
| `rate` / `start_offset` / `rviz` | `1.0` / `0.0` / `true` | 回放倍速、跳过开头秒数与 RViz2 开关 |
| `rtk_reference` / `gt_diagnostic_offset_sec` | `xsens_imu` / `0.0` | M2DGR RTK 参考点（`xsens_imu`/`gnss_antenna`）与时间偏移诊断 |
| `points_topic` / `imu_topic` / `*_frame` | `""` | 留空按数据集预设选择，可单次覆盖 |

### 前端里程计参数（`src/my_m2dgr_bringup/config/*.yaml`）

以公共配置 [m2dgr_params.yaml](src/my_m2dgr_bringup/config/m2dgr_params.yaml) 为代表，另有 [gate_01_ieskf.yaml](src/my_m2dgr_bringup/config/gate_01_ieskf.yaml)、[kitti_params.yaml](src/my_m2dgr_bringup/config/kitti_params.yaml)、[hilti_params.yaml](src/my_m2dgr_bringup/config/hilti_params.yaml) 按设备特性微调：

| 参数 | M2DGR 默认值 | Hilti 默认值 | 说明 |
|---|---:|---:|---|
| `frontend` | `"ieskf"` | `"ieskf"` | 前端类型：`ieskf` 或 `gicp` |
| `imu_bias_samples` / `lio_init_samples` | `150` / `150` | `400` / `400` | 静止初始化 IMU 采样数（`gate_01` 用 `50`；KITTI 用 `"moving"` `30`） |
| `deskew_points` / `point_time_unit` | `true` / `"s"` | `true` / `"s"` | 逐点运动补偿与点时间字段单位（`s`/`ms`/`ns`/`auto`） |
| `lio_iterations` / `lio_min_planes` | `5` / `50` | `5` / `40` | IESKF 迭代次数与最小有效平面约束数 |
| `lio_neighbor_radius` / `lio_max_residual` | `1.2` / `0.25` | `0.9` / `0.18` | 局部平面 8 近邻半径与点面残差门限（m） |
| `lio_plane_sigma` | `0.08` | `0.06` | 点面观测标准差（m） |
| `voxel_leaf` / `submap_voxel_leaf` | `0.25` / `0.30` | `0.15` / `0.20` | 配准降采样与子图体素分辨率（m） |
| `submap_max_keyframes` / `submap_radius` | `24` / `25.0` | `30` / `18.0` | 局部子图关键帧数与检索半径（m） |
| `self_filter_min` / `self_filter_max` | `[-0.5,-0.55,-0.1]`~`[0.82,0.55,1.35]` | `[-0.5,-0.3,-0.55]`~`[0.45,0.62,0.3]` | 自车体或手持操作员躯干自遮挡剔除盒（m） |
| `min_registration_height` | `-0.25` | `-4.0` | 保留地面点以约束高程；手持上下楼需放宽下限（m） |

### 源头动静分离（`dynamic_point_filter`）

| 参数 | M2DGR 默认值 | 说明 |
|---|---:|---|
| `voxel_xy` / `voxel_z` | `0.16` / `0.25` | 动态点筛选体素尺寸（m） |
| `min_range` / `max_range` / `free_ray_max_range` | `0.60` / `8.0` / `12.0` | 聚类与自由射线检测有效距离（m） |
| `min_free_count` / `track_confirm_frames` | `5` / `3` | 自由空间穿透确认次数与多帧跟踪确认阈值 |
| `track_confirm_speed` / `track_confirm_displacement` | `0.20` / `0.45` | 确认运动目标的最小速度（m/s）与位移（m） |

### 后端建图、回环与重定位（`cloud_mapper`）

| 参数 | M2DGR 默认值 | 说明 |
|---|---:|---|
| `map_voxel_leaf` / `max_voxels` | `0.05` / `5000000` | 全局体素分辨率（m）与体素上限 |
| `remove_dynamic_voxels` / `min_voxel_points` | `true` / `2` | 开启 `AdaptiveFiniteReturns`（`cap=5`）与输出最少点数 |
| `enable_loop_closure` | `true` | 回环检测、PGO 与重建全局地图开关 |
| `loop_min_keyframe_gap` / `loop_min_travel_distance` | `40` / `35.0` | 回环最小帧间隔与最小累计里程（m） |
| `loop_search_radius_xy` / `loop_sc_max_distance` | `12.0` / `0.42` | XY 候选检索半径（m）与 Scan Context 距离门限 |
| `loop_min_inlier_ratio` / `loop_max_fitness_rmse` | `0.62` / `0.28` | 子图 `small_gicp` 几何验证最小内点率与最大 RMSE（m） |
| `localization_sc_distance` / `localization_min_overlap` | `0.22` / `0.72` | 历史定位全局召回距离与局部重叠率门限 |

## 保存地图与评测

### 归档与在线快照

建图正常 `Ctrl+C` 退出时会自动写出完整归档与轨迹文件；也可在运行中通过 ROS 服务另存快照（单独终端中先 `source install/setup.bash`）：

```bash
ros2 service call /mapping/save_map my_nav2_interfaces/srv/MapFile "{path: '$PWD/maps/door_02_snapshot'}"
```

| 输出路径 | 内容 |
|---|---|
| `maps/<session>/map.pcd` | 收尾导出的全局三维点云地图 |
| `maps/<session>/session.yaml` | 建图体素大小、清障开关与输出阈值元数据 |
| `maps/<session>/keyframes/<id>/` | 传感器系 `cloud.pcd` 及 `pose.yaml` |
| `maps/<session>/trajectory_lidar_ns.txt` | 纳秒级雷达位姿轨迹（`t x y z qx qy qz qw`） |
| `results/<session>_traj_est.txt` | 前端全频 `/odom` TUM 轨迹 |
| `results/<session>_traj_est_slam.txt` | 后端关键帧闭环 TUM 轨迹 |
| `results/<session>_traj_est_map.txt` | 只读全局定位模式 `/localization/pose` 轨迹 |

### 轨迹精度评测与 RViz2 图层

提供匹配真值文件后，`m2dgr_gt_eval.py` 会按原始时间戳执行固定尺度 SE(3) 对齐，自动输出 `[M2DGR Eval Final]` 的开环全频指标（`Open-Loop /odom`）及同关键帧前后对照指标（`Same keyframes`）。外部可用 `evo_ape tum gt/kitti_07.txt results/kitti_07_ros2_traj_est.txt -a -p` 复核。

RViz2 固定坐标系为 `map`（配置文件 [m2dgr_3d.rviz](src/my_m2dgr_bringup/rviz/m2dgr_3d.rviz)），核心话题如下：

| 话题 / 服务 | 类型 | 用途 |
|---|---|---|
| `/odom`、`/lidar_odom` | `nav_msgs/Odometry` | 全频底盘 / 雷达里程计 |
| `/frontend/mapping_keyframe` | `my_nav2_interfaces/MappingKeyframe` | 建图归档关键帧（`T_mapping_lidar` + 去自车点云） |
| `/dynamic_points`、`/dynamic_markers` | `PointCloud2` / `MarkerArray` | 动态点与跟踪包围盒可视化 |
| `/mapping/map`、`/mapping/trajectory` | `PointCloud2` / `Path` | 优化重建全局三维地图与轨迹 |
| `/mapping/loop_edges` | `visualization_msgs/MarkerArray` | 已接受的 3D 回环约束边 |
| `/localization/status`、`/localization/pose` | `String` / `PoseStamped` | 重定位状态机与全局底盘位姿 |
| `/mapping/save_map`、`/mapping/load_map` | `my_nav2_interfaces/MapFile` | 在线保存快照 / 运行时切入只读定位 |

## 实车验证结果

### 1. Hilti 2022 `exp14_basement_2`（地下室与多层楼梯几何退化）

序列时长 `74.01 s`（740 帧 PandarXT-32 + 29,539 条 400 Hz IMU，官方 6-DoF GT 总长 `37.80 m`，含 `3.8 m` 上下楼高差）：

| 前端配置 | 匹配帧数 / 总里程 | SE(3) ATE RMSE | XY RMSE | Z RMSE | 最大误差 | 全局垂向倾角漂移 | 备注 |
|---|---|---:|---:|---:|---:|---:|---|
| `GICP`（对照基线） | `676/726` · `41.01 m` | `0.175 m` | `0.118 m` | `0.128 m` | `0.498 m` | `5.53°` | 上楼梯段 `14` 帧未收敛，起始时间戳模式未覆盖去畸变 |
| **`IESKF`（默认）** | **`679/729` · `38.00 m`** | **`0.044 m`** | **`0.020 m`** | **`0.040 m`** | **`0.156 m`** | **`1.97°`** | **0 拒帧，闭环关键帧 RMSE `0.037 m`** |

### 2. M2DGR `gate_01`（校园广场闭环与历史定位）

序列时长 `172.5 s`（1,722 帧 VLP-32C + 24,545 条 IMU），1,711 个共同雷达时间戳下对比 `rtk_reference` 两种真值参考点假设（`1.0x` 回放）：

| 前端 | Xsens 原点 3D RMSE | GNSS 天线原点 3D RMSE | Xsens 最大误差 | 1 s 位置增量 RMSE |
|---|---:|---:|---:|---:|
| 原 GICP | `27.82 cm` | `9.91 cm` | `61.64 cm` | `11.94 cm` |
| 调参后 IESKF（`gate_01_ieskf.yaml`） | `28.76 cm` | **`8.64 cm`** | **`46.80 cm`** | **`9.16 cm`** |

采用 GNSS 天线假设且各接受 11 条回环约束时，310 个相同关键帧闭环前后三维 RMSE 为 `9.034 cm -> 8.815 cm`（P95 `14.241 cm -> 13.458 cm`）；使用 296 帧 IESKF 归档执行只读重定位从 `start_offset:=60` 仅 `0.50 s` 即完成收敛。

### 3. M2DGR `door_02`（建筑入口坡道与动态清障）

<p align="center">
  <img src="results/door_02_cloud.png" width="92%" alt="M2DGR door_02 三维点云地图" />
</p>

<details>
<summary>展开 door_02 历史轨迹对比图与清障同输入对照数据</summary>

<p align="center">
  <img src="results/door_02_trajectory.png" width="92%" alt="door_02 估计轨迹与误差曲线" />
</p>

- **里程计精度**：2026-12-15 `GICP` 基线在 `door_02` 上 3D ATE RMSE 为 `6.73 cm`（145 关键帧、124.4 万地图点）；1,259 共同时间戳同帧对照中，GICP 为 `6.30 cm`（高度 `1.81 cm`），IESKF 为 `7.57 cm`（高度仅 `0.68 cm`）。
- **后端清障对比**：固定 146 帧未过滤点云与位姿（0.05 m 体素），默认 `AdaptiveFiniteReturns (cap=5)` 将全图疑似残影从 `5,067` 降至 `1,026`（`-79.8%`）、门口残影降至 `127`，静态结构覆盖率维持 `97.66%` / `99.43%`，峰值内存 `195 MB`（完整对比见 [dynamic-voxel-mapping](https://github.com/hxfhxy/dynamic-voxel-mapping)）。

</details>

### 4. KITTI Odometry 07（城市街区大尺度回环）

<p align="center">
  <img src="results/kitti_07_loop_closure.png" width="92%" alt="KITTI 07 开环与闭环轨迹对比" />
</p>

全长约 `695 m`（1,101 帧 HDL-64E，GICP 接受 2 条回环 `365 -> 3` 与 `375 -> 0`），同一批 382 个关键帧上三维 RMSE 由 `0.699 m` 降至 **`0.482 m`**（高度误差 `0.585 m -> 0.243 m`，首末位移误差 `2.014 m -> 0.053 m`）。

## 测试

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon test --event-handlers console_direct+
colcon test-result --verbose
```

## 项目结构

```text
.
├── config/
│   └── launch.json                       # 统一启动配置（支持注释与命令行单次覆盖）
├── convert_bag.sh / run_m2dgr.sh         # ROS 1 转包与一键编译运行脚本
├── src/
│   ├── my_nav2_interfaces/               # MappingKeyframe.msg、MapFile.srv
│   ├── my_nav2_frontend/                 # gicp_frontend、LioFilter、PlaneMatcher、KeyframeSubmap
│   ├── my_nav2_costmap/                  # StaticDynamicFilter、dynamic_point_filter_node
│   ├── my_nav2_mapping/                  # cloud_mapper、LoopClosureDetector、PoseGraphOptimizer、MapLocalizer、dynamic_voxel_mapping
│   └── my_m2dgr_bringup/                 # m2dgr_replay.launch.py、各数据集预设 YAML、RViz、转包与评测脚本
├── gt/                                   # 自带合成测试真值（实车真值本地存放不入库）
├── bags/ / maps/                         # 本地 bag 与地图归档（不入库）
└── results/                              # 示例可视化预览与离线评测输出
```

## 已知限制

- 仅支持离线 rosbag 回放；`ieskf` 在无有效 IMU 初始化或 IMU 长时断流且几何退化时可能无法恢复，此时建议显式切换 `frontend:=gicp`。
- 回环候选按 XY 欧氏距离半径召回，当水平漂移超过 `loop_search_radius_xy` 或重访视角遮挡较大时可能漏检。
- `AdaptiveFiniteReturns` 对半静态障碍（`cap=5`）可稳定在离开后第 6 次精确穿透清除，但对全程不动物体、后方无回波区域或离开清障半径（`10 m`）的目标无法事后清除。

## 第三方库与致谢

| 项目 | 用途 | 协议 |
|---|---|---|
| [Eigen3](https://gitlab.com/libeigen/eigen) | 矩阵运算与 LDLT 稀疏求解 | MPL 2.0 |
| [PCL](https://pointclouds.org/) | 点云数据结构与 `.pcd` 读写 | BSD-3-Clause |
| [small_gicp](https://github.com/koide3/small_gicp) | 高性能 GICP 与多线程 KD 树配准 | MIT |
| [yaml-cpp](https://github.com/jbeder/yaml-cpp) | 归档 `session.yaml` 与关键帧元数据读写 | MIT |

代码采用 [MIT License](LICENSE)。传感器回放与实车对比验证采用 [SJTU-ViSYS/M2DGR](https://github.com/SJTU-ViSYS/M2DGR)、[KITTI Odometry](https://www.cvlibs.net/datasets/kitti/eval_odometry.php) 与 [Hilti SLAM Challenge 2022](https://hilti-challenge.com/) 数据集，动态分离与体素清障思路参考 [Dynablox](https://github.com/ethz-asl/dynablox)。
