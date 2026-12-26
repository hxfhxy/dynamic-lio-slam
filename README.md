# Dynamic LIO SLAM

Dynamic LIO SLAM 是一个面向**动态障碍干扰**与**极端几何退化场景**的纯 C++17 / ROS 2 三维激光-惯性 SLAM 系统，以 **15 维紧耦合点面 + Schur 退化感知 3D 反射强度互补 IESKF** 为统一里程计前端，集成源头多帧动静分离、Scan Context + 双向局部空间子图 180° 反向回环、Hessian 退化投影 6-DoF 位姿图优化、基于有限回波穿透的在线动态清障建图以及历史地图只读重定位。同一套默认核心算法与配置跨 Livox / Hesai / Velodyne 三种雷达运行，无需针对退化隧道单独特化调参。

系统以 ROS 2 工作空间形式组织，包含五个核心功能包：

| 功能包 | 角色 |
|---|---|
| `my_nav2_frontend` | 激光-惯性前端：15 维紧耦合点面 + 3D 反射强度互补 IESKF（`LioFilter` + `PlaneMatcher`）、帧内 IMU 去畸变、断流恢复与强度感知有界局部子图 |
| `my_nav2_costmap` | 源头感知：`dynamic_point_filter` 利用自由空间穿透、聚类与多帧速度跟踪过滤动态点 |
| `my_nav2_mapping` | 建图与闭环：Scan Context + 双向空间子图反向回环、Hessian 退化投影 SE(3) 位姿图优化、自适应有限回波体素清障、历史全局定位 |
| `my_nav2_interfaces` | 前后端核心接口：`MappingKeyframe` 关键帧消息与 `MapFile` 地图快照/加载服务 |
| `my_m2dgr_bringup` | 一键启动、ROS 1/2 转包、多传感器数据集预设、RViz2 可视化及多坐标系真值评测 |

## 系统架构

```text
PointCloud2 (XYZ + Time + Intensity) + IMU
    |
    +---> dynamic_point_filter（源头动静分离与多帧速度跟踪）
    |         |-- /dynamic_clusters, /dynamic_points, /static_points
    |         v
    +---> lio_frontend（15 维紧耦合点面 + Schur 退化感知 3D 反射强度互补 IESKF）
              |-- 静态外参 TF：base_footprint -> imu -> lidar
              |-- /odom, /lidar_odom, /frontend/keyframes, /frontend/local_submap
              |-- odom -> base_footprint TF
              |-- /frontend/mapping_keyframe（建图）/ /frontend/localization_scan（定位）
              v
          cloud_mapper（后端建图、闭环与定位节点）
              |-- LoopClosureDetector：XY 半径召回 + Scan Context + 双向空间子图 180° 反向回环
              |-- PoseGraphOptimizer：Hessian 退化投影各向异性信息矩阵 + SE(3) 右扰动 LM/Huber PGO
              |-- VoxelMap（AdaptiveFiniteReturns）：自适应有限回波渗透清障与重建
              |-- MapLocalizer：历史归档 Scan Context 全局定位与持续跟踪
              |-- map -> odom TF, /mapping/map, /mapping/trajectory, /localization/pose
              v
          m2dgr_gt_eval.py（全频里程计 / 同关键帧闭环 SE(3) ATE 在线及收尾评测）
```

### 前端（`my_nav2_frontend`）

前端节点 `lio_frontend` 统一从静态 TF 树解析车体、IMU 与雷达外参，核心算法封装在独立的纯 C++17 静态库 `keyframe_submap` 与 `lio_filter` 中：

- **紧耦合点面 IESKF（`LioFilter` + `PlaneMatcher`）**：在首帧雷达坐标系下维护 15 维名义与误差状态 `[p, R, v, bg, ba]`；利用中点法传播 IMU 状态与 `15×15` 协方差，按点云相对时间 `[-0.25, +0.25] s` 执行前后向帧内去畸变；每轮从有界关键帧子图（`KeyframeSubmap`）中通过 `small_gicp` KD 树检索 8 近邻拟合局部平面，按特征值比、法向方差与杠杆度过滤后迭代更新状态。
- **几何退化感知与 3D 反射强度互补约束**：兼容 `intensity` / `reflectivity` 多数据类型并保留非有限强度 `NaN` 掩码（合法 `0.0` 反射点完整保留），在降采样与子图融合阶段执行强度感知体素化；通过 `applySmoothHighPassIntensity` 进行对数压缩（`log1p`）与 `3×3×3` 平滑局部高通滤波，并以有效样本覆盖率（`>= 25%`）与稳健分位差 `p95 - p05 >= 1e-3` 屏蔽缺失、恒定或含孤立异常点的强度帧。`PlaneMatcher` 直接复用 8 近邻局部平面正交切基 `(e1, e2)` 拟合无投影 3D 切平面强度梯度；`LioFilter` 对几何信息矩阵执行平移 Schur 补特征分解，良态几何下零扰动自动降权，仅在弱约束平移子空间内通过嵌套子空间 Abel 加权融合光度残差，消除部分退化场景的迭代振荡。
- **工程防护与恢复**：支持静止/运动两种初始化模式，内置车体自遮挡盒剔除、动态聚类点剥离、基于时间步长的 6-DoF 平移/旋转/垂向 Z 跳变门控，以及超过 `200 ms` IMU 断流后的自动状态保持与 `IESKF recovered` 恢复。

### 源头动静分离（`my_nav2_costmap`）

`dynamic_point_filter`（核心类 `StaticDynamicFilter`）在前端写入局部子图和归档关键帧前剔除已知运动目标：通过历史体素与当前激光射线自由空间穿透提取种子，执行二维网格聚类与多帧速度跟踪，确认移动目标后向前端发布 `/dynamic_clusters` 包络框及 `/dynamic_points`、`/static_points`（可选三维过滤和二维静态 `/static_scan`）。

同一帧内，静态占用优先于自由空间证据，每个体素只更新一次。常用参数下，节点用局部数组标记已访问的体素。超出窗口的点或大于 8 MiB 的窗口改用哈希集合。

节点按点云时间戳查询 TF，最多缓存 16 帧。等待超时、队列溢出或时间戳为零时，原始点云直通 `/static_points`，同时发布空的动态点云和聚类。退出日志 `[Dynamic TF summary]` 中的 `matched / skipped / pending` 分别表示匹配、跳过判定和仍在等待的帧数。

### 后端建图、闭环与重定位（`my_nav2_mapping`）

- **自适应有限回波清障（`VoxelMap`）**：独立清障库已抽离至 [dynamic-voxel-mapping](https://github.com/hxfhxy/dynamic-voxel-mapping)。默认启用 `AdaptiveFiniteReturns`（有效命中封顶 `cap=5`），建图关键帧降采样时，从每个体素选取最靠近质心的输入点，避免把两束激光的均值当成一束新射线。后端先检查角度邻域内的有限回波。对累计命中至少 4 帧或靠近地面的体素，还要确认射线穿过体素内部，每个面内缩边长的 2%（5 cm 体素对应 1 mm）。配准用的降采样方式保持原样。
- **回环检测与退化感知 SE(3) 位姿图优化**：
  - 常规路径按关键帧间隔、累计里程与 XY 半径召回候选，利用 Scan Context 估计相似度与偏航初值，结合 `max_yaw_diff_rad`（默认 `45°`）航向一致性门控拦截对称走廊/隧道反向重访时的 180° 翻转误匹配，再经局部子图 `small_gicp` 验证内点率与 RMSE；
  - 针对前向窄视场固态雷达背对背重访单帧无重合的问题，新增**双向局部空间子图反向回环**（不交历史/当前空间子图各 `>= 3` 帧、初值重叠率 `>= 50%` 预检、原始 GICP 达迭代上限时的可观测方向 1 步探测收敛判据、投影位姿重叠率复检）；
  - 对 GICP 的 6×6 Hessian 做平移与旋转 Schur 补特征分解生成各向异性信息缩放矩阵（`loop_degeneracy_ratio_thresh` 默认 `0.08`；设为 `0` 时在双路径统一关闭退化降权并要求 6 轴全收敛），`PoseGraphOptimizer` 使用基于 SE(3) 右扰动的 `Eigen::SimplicialLDLT` + Levenberg-Marquardt + Huber 核优化全 6-DoF 轨迹，锁紧可靠横向/垂向约束并释放退化纵向避免滑移，验收通过后重建全局体素地图并更新 `map -> odom`。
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

### 模式一：实车回放与闭环建图

直接传入 ROS 2 bag 目录，启动解析器会自动按目录名识别数据集预设并匹配 `gt/<序列>.txt`：

```bash
# 首次验证：不带参数自动选用门卫/建筑入口序列，若无实车包则自动生成合成测试包
./run_m2dgr.sh

# M2DGR 实车序列（VLP-32C + 150 Hz IMU，默认动静分离 + 6-DoF 回环 + 5 cm 自适应清障）
./run_m2dgr.sh bags/door_02_ros2
./run_m2dgr.sh bags/gate_01_ros2    # 自动叠加 gate_01_ieskf.yaml 调参预设

# Hilti 2022 地下室/楼梯退化序列（自动识别 hilti 预设）
./run_m2dgr.sh bags/exp14_basement_2_ros2

# GEODE 盾构隧道退化序列（Livox AVIA + 100 Hz Xsens IMU，自动识别 geode_gamma 预设）
./run_m2dgr.sh bags/shield_tunnel3_gamma_ros2
```

> 播完后在终端按 **一次 `Ctrl+C`** 触发正常退出归档，等待 `[Mapping drain]`（`pending=0`）与 `[Mapping final] ... path=".../map.pcd"` 打印完成后再退出。

### 模式二：无头评测与模块消融

支持在命令行临时关闭去畸变、源头动静分离或后端回环，用于无头评测或单模块消融对照：

```bash
# 无头快速回放与精度评测
./run_m2dgr.sh bags/exp14_basement_2_ros2 rviz:=false

# 单独关闭去畸变、源头动态过滤或后端回环做对照
./run_m2dgr.sh bags/door_02_ros2 deskew:=false rviz:=false
./run_m2dgr.sh bags/door_02_ros2 dynamic_filter:=false loop_closure:=false rviz:=false
```

### 模式三：历史地图只读全局定位

传入 `load_path:=<归档/快照/PCD路径>` 进入只读重定位模式，关闭关键帧归档与在线回环，并在索引加载就绪（`/localization/status`）后才开始回放 bag：

```bash
# 1. 先运行建图并正常 Ctrl+C 退出，记录生成的归档目录 maps/<session>
./run_m2dgr.sh bags/gate_01_ros2

# 2. 基于历史归档重定位（可配合 start_offset 测试中途切入重定位）
./run_m2dgr.sh bags/gate_01_ros2 load_path:=maps/gate_01_ros2
./run_m2dgr.sh bags/gate_01_ros2 start_offset:=60 load_path:=maps/gate_01_ros2
```

> 若传入独立 `.pcd` 或无关键帧快照，需在 RViz2 中使用 `2D Pose Estimate`（或向 `/initialpose` 发布 `map` 系初值）提供粗位姿。也可在运行中通过 `/mapping/load_map` 服务热切换至只读定位。

### 各模式启动的节点

| 节点 | 模式一（闭环建图） | 模式二（模块消融） | 模式三（只读定位） |
|---|---|---|---|
| `tf_base_to_imu` / `tf_imu_to_lidar` | ✓ | ✓ | ✓ |
| `lio_frontend` | ✓（15 维 IESKF） | ✓（可切换 `deskew:=false`） | ✓（并补发 `/frontend/localization_scan`） |
| `dynamic_point_filter` | ✓ | `dynamic_filter:=true` 时开启 | ✓ |
| `cloud_mapper` | ✓（建图 + 回环） | ✓（`loop_closure:=false` 可关回环） | ✓（只读定位，冻结归档） |
| `m2dgr_gt_eval.py` | 传入 `gt_file` 或 `output_traj` 时启动 | 同左 | 同左（额外输出 `*_traj_est_map.txt`） |

### 数据集转换与准备

```bash
# M2DGR ROS 1 .bag 转 ROS 2 bag（剥离图像，保留点云/IMU/2D Scan）
python3 -m pip install --user rosbags
./convert_bag.sh /path/to/door_02.bag bags/door_02_ros2
```

`convert_bag.sh` 只处理 M2DGR 的话题。Hilti 与 GEODE 示例使用事先转换的 ROS 2 包，仓库未附这两种原始格式的转换器。自行转包时，保留同一时钟下的传感器时间戳，按下表写出 `sensor_msgs/msg/PointCloud2` 和 `sensor_msgs/msg/Imu`。点云保留 `x/y/z` 与 `intensity`（或 `reflectivity`，缺失时自动回退纯几何），`time` 用 FLOAT32 表示相对 `header.stamp` 的有符号秒数。

| 预设 | 点云话题与 frame_id | IMU 话题与 frame_id | 本次回放包的时间约定 |
|---|---|---|---|
| Hilti | `/hesai/pandar` · `PandarXT-32` | `/alphasense/imu` · `imu_sensor_frame` | 帧头为扫描起点，`time = 点的绝对时间 − 帧头时间`，约 0 到 0.10 s |
| GEODE Gamma | `/livox/lidar` · `livox_frame` | `/imu/data` · `imu_link` | 帧头为扫描终点，`time` 约 −0.10 到 0 s |

如果输入是 Livox 自定义消息，且 `timebase` 和 `offset_time` 都以纳秒计，可用 `timebase + max(offset_time)` 作为帧头，把每点的偏移先转成有符号数，再计算 `(offset_time − max(offset_time)) × 1e-9`。仅修改话题名无法完成消息类型转换。

合成测试包生成器在临时目录完成写入后再移动到目标路径，拒绝覆盖已有 bag 目录和内容不同的真值文件。重新生成请使用新路径，真值文件置于 bag 目录外。旧包若按 0.60 m 的 IMU 高度生成，需用当前 0.72 m 外参重新生成。

### 坐标契约与传感器外参

所有节点通过静态 TF 树 `base_footprint -> imu_frame -> lidar_frame` 统一坐标契约，不能混用前端外参与全局校正：

- 前端里程计 `lio_frontend` 发布 `odom -> base_footprint`；只有 `cloud_mapper` 发布 `map -> odom`（建图模式下为位姿图优化增量，定位模式下为实时 `T_map_lidar · T_odom_lidar⁻¹`）。
- 建图归档与后端位姿图均直接记录雷达传感器系位姿（`T_mapping_lidar`），真值评测器 `m2dgr_gt_eval.py` 按数据集约定换算杆臂后再执行固定尺度 SE(3) 对齐。

[extrinsics.yaml](src/my_m2dgr_bringup/config/extrinsics.yaml) 统一保存静态 TF、合成包和轨迹导出使用的外参，顺序为 `x y z qx qy qz qw`。自定义 `config_dir` 也需要包含该文件。关键帧导出使用 `T_world_base = T_world_lidar · inverse(T_base_lidar)`，同时转换位置和姿态。

| 数据集预设 | 触发目录规则 | `points_topic` / `imu_topic` | `base_footprint -> imu` | `imu -> lidar` |
|---|---|---|---|---|
| `m2dgr` | 默认兜底 | `/velodyne_points` · `/handsfree/imu` | `[0, 0, 0.72]` m | `[0.27255, -0.00053, 0.17954]` m |
| `hilti` | `hilti*` / `exp*` | `/hesai/pandar` · `/alphasense/imu` | `[0, 0, 0]` m, q `[0.7071068, -0.7071068, 0, 0]` | `[-0.001, -0.00855, 0.055]` m, q `[0.7071068, -0.7071068, 0, 0]` |
| `geode_gamma` | 含 `gamma` 或 `geode*` / `shield_tunnel*` | `/livox/lidar` · `/imu/data` | `[0, 0, 0]` m | `[0.049258, -0.012500, 0.026946]` m, q `[-0.0127157, 0.0010479, -0.0137474, 0.9998241]` |

> Hilti 2022 官方 IMU 朝下安装；通过 `base_footprint -> imu` 纯旋转将底盘 `+Z` 摆正朝上，同时零平移使 `base_footprint` 原点与官方 IMU 真值原点重合。显示真值轨迹时，保留重力方向，按首次匹配的底盘姿态、IMU 外参和真值姿态确定航向与平移。独立计算 ATE 时仍采用固定尺度 SE(3) 对齐。

## 配置

### 统一启动配置（`config/launch.json`）

| 参数 | 默认值 | 说明 |
|---|---|---|
| `dataset` | `""` | `""` 自动识别；支持 `m2dgr`、`hilti`、`geode_gamma` |
| `bag` / `gt_file` | `""` | ROS 2 bag 目录及真值路径（留空按 `gt/<bag去_ros2后缀>.txt` 自动匹配） |
| `deskew` | `""` | 逐点 IMU 去畸变开关（`""` 跟随数据集预设，默认 `true`） |
| `dynamic_filter` / `loop_closure` | `true` / `true` | 源头动静分离与后端 3D 回环优化开关 |
| `load_path` | `""` | 非空时进入只读历史地图定位模式 |
| `archive_dir` / `output_traj` | `""` | 归档与 TUM 轨迹输出路径，冲突时自动追加时间戳 |
| `rate` / `start_offset` / `rviz` | `1.0` / `0.0` / `true` | 回放倍速、跳过开头秒数与 RViz2 开关 |
| `rtk_reference` / `gt_diagnostic_offset_sec` | `xsens_imu` / `0.0` | M2DGR RTK 参考点（`xsens_imu`/`gnss_antenna`）与时间偏移诊断 |
| `points_topic` / `imu_topic` / `*_frame` | `""` | 留空按数据集预设选择，可单次覆盖 |

### 前端里程计参数（`src/my_m2dgr_bringup/config/*.yaml`）

各传感器预设分别为 [m2dgr_params.yaml](src/my_m2dgr_bringup/config/m2dgr_params.yaml)、[gate_01_ieskf.yaml](src/my_m2dgr_bringup/config/gate_01_ieskf.yaml)、[hilti_params.yaml](src/my_m2dgr_bringup/config/hilti_params.yaml) 与 [geode_gamma_params.yaml](src/my_m2dgr_bringup/config/geode_gamma_params.yaml)：

| 参数 | M2DGR | Hilti | GEODE Gamma | 说明 |
|---|---:|---:|---:|---|
| `lio_init_samples` | `150`（`gate_01`: `50`） | `400` | `200` | 静止初始化 IMU 采样数 |
| `deskew_points` / `point_time_unit` | `true` / `"s"` | `true` / `"s"` | `true` / `"s"` | 逐点运动补偿与点时间字段单位（`s`/`ms`/`ns`/`auto`） |
| `lio_iterations` / `lio_min_planes` | `5` / `50` | `5` / `40` | `5` / `40` | IESKF 迭代次数与最小有效平面约束数 |
| `lio_neighbor_radius` / `lio_max_residual` | `1.2` / `0.25` | `0.9` / `0.18` | `0.8` / `0.15` | 局部平面 8 近邻半径与点面残差门限（m） |
| `lio_plane_sigma` | `0.08` | `0.06` | `0.05` | 点面观测标准差（m） |
| `voxel_leaf` / `submap_voxel_leaf` | `0.25` / `0.30` | `0.15` / `0.20` | `0.15` / `0.15` | 配准降采样与子图体素分辨率（m） |
| `submap_max_keyframes` / `submap_radius` | `24` / `25.0` | `30` / `18.0` | `30` / `35.0` | 局部子图关键帧数与检索半径（m） |
| `min_registration_height` | `-0.25` | `-4.0` | `-3.0` | 保留地面点以约束高程；手持上下楼或坡道需放宽下限（m） |
| `lio_enable_complementary_intensity` | `true`（内置默认） | `true`（内置默认） | `true`（内置默认） | 开启 Schur 退化感知 + 3D 反射强度梯度互补约束（三数据集零特化覆盖） |
| `lio_intensity_highpass_cell_size` / `lio_intensity_comp_thresh` | `0.75` / `0.06` | `0.75` / `0.06` | `0.75` / `0.06` | 局部高通网格尺寸（m）与几何平移 Schur 特征值退化判定比值 |
| `lio_intensity_min_r2` / `lio_intensity_max_stiffness_ratio` | `0.50` / `0.25` | `0.50` / `0.25` | `0.50` / `0.25` | 切平面强度线性拟合判定系数下限与相对几何观测的最大刚度比 |

### 源头动静分离（`dynamic_point_filter`）

| 参数 | M2DGR 默认值 | 说明 |
|---|---:|---|
| `tf_wait_timeout` | `0.06` | 等待同时间戳 TF 的最长墙钟时间（秒）。Hilti 采用 `0.30`，给帧尾 IMU 和里程计计算留出时间 |
| `voxel_xy` / `voxel_z` | `0.16` / `0.25` | 动态点筛选体素尺寸（m） |
| `min_range` / `max_range` / `free_ray_max_range` | `0.60` / `8.0` / `12.0` | 聚类与自由射线检测有效距离（m） |
| `min_free_count` / `track_confirm_frames` | `5` / `3` | 自由空间穿透确认次数与多帧跟踪确认阈值 |
| `track_confirm_speed` / `track_confirm_displacement` | `0.20` / `0.45` | 确认运动目标的最小速度（m/s）与位移（m） |

### 后端建图、回环与重定位（`cloud_mapper`）

| 参数 | M2DGR 默认值 | 说明 |
|---|---:|---|
| `map_voxel_leaf` / `max_voxels` | `0.05` / `5000000` | 全局体素分辨率（m）与体素上限 |
| `remove_dynamic_voxels` / `min_voxel_points` | `true` / `2` | 开启 `AdaptiveFiniteReturns`（`cap=5`）与输出最少点数（Livox 窄视场固态雷达预设中关闭） |
| `enable_loop_closure` | `true` | 回环检测、PGO 与重建全局地图开关 |
| `loop_min_keyframe_gap` / `loop_min_travel_distance` | `40` / `35.0` | 回环最小帧间隔与最小累计里程（m） |
| `loop_search_radius_xy` / `loop_sc_max_distance` | `12.0` / `0.42` | XY 候选检索半径（m）与 Scan Context 距离门限 |
| `loop_min_inlier_ratio` / `loop_max_fitness_rmse` | `0.62` / `0.28` | 子图 `small_gicp` 几何验证最小内点率与最大 RMSE（m） |
| `loop_max_yaw_diff_rad` | `0.7854`（45°） | 空间半径召回内的最大相对航向偏差，拦截 180° 翻转误匹配 |
| `loop_enable_submap_revisit` / `loop_submap_spatial_radius` | `true` / `22.0` | 双向局部空间子图反向重访回环开关与子图空间半径（m） |
| `loop_submap_attempt_stride` / `loop_degeneracy_ratio_thresh` | `5` / `0.08` | 反向子图尝试步长与 Hessian 退化衰减比值门限（`0` 表示关闭退化降权并要求 6 轴全收敛） |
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

提供匹配真值文件后，`m2dgr_gt_eval.py` 会按原始时间戳执行固定尺度 SE(3) 对齐，自动输出 `[M2DGR Eval Final]` 的开环全频指标（`Open-Loop /odom`）及同关键帧前后对照指标（`Same keyframes`）。外部可用 `evo_ape tum gt/exp14_basement_2.txt results/exp14_basement_2_ros2_traj_est.txt -a -p` 复核。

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

### 1. Hilti 2022 `exp14_basement_2`（地下室与多层楼梯）

序列时长 `74.01 s`（740 帧 PandarXT-32 + 29,539 条 400 Hz IMU，官方 6-DoF GT 总长 `37.80 m`，含 `3.8 m` 上下楼高差）。在开启默认反射强度互补与双向子图反向回环后零回归（0 次误回环、0 跳变）：

| 评估范围 | 匹配帧数 / 总帧数 | SE(3) ATE RMSE | XY RMSE | Z RMSE | 最大误差 |
|---|---:|---:|---:|---:|---:|
| 开环前端 `/odom` | 679 / 729 | **0.041 m** | 0.020 m | 0.036 m | 0.160 m |
| 后端关键帧 | 124 / 142 | **0.0371 m** | 0.019 m | 0.0318 m | 0.141 m |

### 2. M2DGR `gate_01`（校园广场闭环与历史定位）

原速回放 172.5 s，使用 `gate_01_ieskf.yaml`（开启默认反射强度互补与双向子图反向回环）。1,718 帧前端与真值匹配，11 / 11 条真实回环全部正常闭合，310 个关键帧归档，最终地图 `1,172,733` 点：

| RTK 真值参考点假设 | 全频里程计三维 ATE RMSE | 同一批 310 个关键帧优化前 → 优化后 |
|---|---:|---:|
| GNSS 天线原点（`gnss_antenna`） | **8.63 cm** | 9.03 cm → **8.75 cm** |
| Xsens 原点（`xsens_imu`） | 28.70 cm | 29.52 cm → **29.21 cm** |

两行使用同一条轨迹，仅切换评测时的参考点假设。默认配置仍为 `xsens_imu`。复现第一行可运行 `./run_m2dgr.sh bags/gate_01_ros2 rtk_reference:=gnss_antenna rviz:=false`。此前的只读重定位实验使用 296 帧历史归档，从 `start_offset:=60` 切入后约 0.50 s 收敛。

### 3. M2DGR `door_02`（建筑入口坡道与动态清障）

<p align="center">
  <img src="results/door_02_cloud.png" width="92%" alt="M2DGR door_02 三维点云地图" />
</p>

<details>
<summary>展开 door_02 轨迹、误差与历史清障对照</summary>

<p align="center">
  <img src="results/door_02_trajectory.png" width="92%" alt="door_02 估计轨迹与误差曲线" />
</p>

- 开启默认反射强度互补与双向子图回环后复测：三维 ATE RMSE 为 **7.6 cm**，Z 轴 RMSE 为 **0.89 cm**（0 次误回环、0 跳变，与关闭强度时零回归）。详见历史[指标](results/door_02_metrics.json)和[逐帧误差](results/door_02_position_errors.csv)。
- 固定新版 143 个关键帧及其位姿，仅切换后端求交规则。新规则多保留 157 个体素，其中 96 个在至少 4 帧里有 5 cm 以内的回波。真实场景缺少逐点动静标签，无法直接确定全部 157 个体素的类别。
- **历史后端清障对比（旧版采样与求交规则）**：固定 146 帧未过滤点云与位姿（0.05 m 体素），默认 `AdaptiveFiniteReturns (cap=5)` 将全图疑似残影从 `5,067` 降至 `1,026`（`-79.8%`）、门口残影降至 `127`，静态结构覆盖率维持 `97.66%` / `99.43%`，峰值内存 `195 MB`（完整对比见 [dynamic-voxel-mapping](https://github.com/hxfhxy/dynamic-voxel-mapping)）。

</details>

### 4. GEODE `Shield_tunnel3_gamma`（504 m 长直盾构隧道极端退化往返）

<p align="center">
  <img src="results/geode_tunnel_preview.png" width="92%" alt="GEODE 盾构隧道退化实测对比" />
</p>

序列时长 `338.9 s`（3,389 帧 Livox AVIA 前向固态雷达 + 33,886 条 100 Hz Xsens MTi-30 IMU，往返总长 `~504 m` 的 5.8 m 直径圆形盾构隧道，返程沿隧道轴线最小/最大特征值比仅 `1.5%`）。使用默认内置参数、未修改 `geode_gamma_params.yaml`：

#### 前端消融（同一版 IESKF 仅切换反射强度互补开关）

| 指标 | 关闭反射强度（纯几何基线） | 开启 3D 反射强度互补 | 说明 |
|---|---:|---:|---|
| 去程 ATE RMSE（`0 ~ 155 s`） | `0.581 m` | **`0.451 m`** | 去程精度同步提升 |
| 掉头后 `160 ~ 170 s` 纵向位移（真值 `-15.81 m`） | `+7.69 m`（反向前冲） | **`-15.33 m`** | 彻底解决 `162.8 s` 速度反转 |
| 前 `286 s` 有效段 ATE RMSE | `203.23 m`（发散至 `733.1 m`） | **`1.67 m`** | 基线在 `286.3 s` 触发跳变失效，末尾 506 帧丢失 |
| 完整 `504 m` 往返开环全频 ATE RMSE | 发散 | **`1.69 m`** | `3,369` 帧完整输出，0 次跳变拒收 |

#### 后端同输入对照（固定同一批 878 个关键帧，回环前 vs 双向子图反向回环 + 退化投影 PGO）

| 指标 | 无反向回环（仅前端开环） | + 双向子图反向回环 & 退化投影 PGO | 变化 |
|---|---:|---:|---|
| 接受 180° 反向回环数 | `0` | **`38`**（相对航向中位数 `176.3°`，0 误匹配） | 38 / 38 次 PGO 均收敛 |
| 24 处截面平均管壁圆心间距（`X = 10 ~ 240 m`） | `196.1 mm` | **`6.2 mm`** | **`-96.8%`**（24 处中 23 处改善） |
| 最大 / 入口段截面错位（`X = 70 m` / `40 m`） | `357.0 mm` / `318.3 mm` | **`10.1 mm` / `1.3 mm`** | 双层管壁重影合并为单层 |
| 垂直隧道轴（横向 + 垂向）合成 RMSE | `0.173 m` | **`0.128 m`** | **`-26%`** |
| 归档三维点云地图（`10 cm` 体素） | `1,177,484` 点（双层） | **`900,736` 点（单层）** | 消除约 `27.7 万` 重复重影点 |
| 266 个匹配真值关键帧 SE(3) 三维 ATE | `1.7072 m` | `1.7074 m` | 退化投影冻结纵向零滑移 |

> 口径说明：管壁圆心间距衡量去程与返程两趟点云的**地图内部一致性**，不能等同于毫米级绝对全局定位精度；隧道沿轴纵向累积漂移仍是三维整体 ATE（`~1.71 m`）的主要来源。

## 测试

当前工作区包含 **77 项单元测试与 ROS 2 集成测试**（覆盖 IESKF 雅可比/退化互补单调收敛/异常强度屏蔽、强度感知子图体素化、180° 翻转拦截、双向空间子图反向回环、未收敛强约束反例、零退化阈值统一语义、PGO、有限回波清障与历史重定位）：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon test --executor sequential --event-handlers console_direct+
colcon test-result --all --verbose
```

## 项目结构

```text
.
├── config/
│   └── launch.json                       # 统一启动配置（支持注释与命令行单次覆盖）
├── convert_bag.sh / run_m2dgr.sh         # ROS 1 转包与一键编译运行脚本
├── src/
│   ├── my_nav2_interfaces/               # MappingKeyframe.msg、MapFile.srv
│   ├── my_nav2_frontend/                 # lio_frontend、LioFilter、PlaneMatcher、KeyframeSubmap
│   ├── my_nav2_costmap/                  # StaticDynamicFilter、dynamic_point_filter_node
│   ├── my_nav2_mapping/                  # cloud_mapper、LoopClosureDetector、PoseGraphOptimizer、MapLocalizer、dynamic_voxel_mapping
│   └── my_m2dgr_bringup/                 # m2dgr_replay.launch.py、extrinsics.yaml、M2DGR/Hilti/GEODE 预设 YAML、RViz、转包与评测脚本
├── gt/                                   # 自带合成测试真值（实车真值本地存放不入库）
├── bags/ / maps/                         # 本地 bag 与地图归档（不入库）
└── results/                              # 示例可视化预览与离线评测输出
```

## 已知限制

- 仅支持带 IMU 的离线 rosbag 回放；虽然 3D 反射强度互补与双向子图反向回环已解决 `Shield_tunnel3_gamma` 504 m 往返的掉头发散与双层管壁重影问题，但在**既无几何变化又完全缺乏反射纹理**的极长直通道中，若无外部轮速/里程计辅助，沿轴纵向漂移仍会缓慢累积。
- 回环候选按 XY 欧氏距离半径召回，当水平漂移超过 `loop_search_radius_xy` 或重访视角遮挡较大时可能漏检；退化走廊上的双向子图反向回环主要矫正可观测的横向、垂向与姿态漂移，沿退化轴的纵向绝对尺度仍由前端决定。
- `AdaptiveFiniteReturns` 面向 360° 机械旋转雷达。累计命中至少 5 帧的体素需要 6 个关键帧提供有效穿透证据，漏扫保留计数，重新命中清零。缺乏后续观测或有效背景回波时仍会有残影。GEODE 的 Livox 预设关闭了后端清障。
- 旧归档中已经平均过的坐标无法还原为实测点，验证新采样策略需要从原始 bag 重新建图。

## 第三方库与致谢

| 项目 | 用途 | 协议 |
|---|---|---|
| [Eigen3](https://gitlab.com/libeigen/eigen) | 矩阵运算与 LDLT 稀疏求解 | MPL 2.0 |
| [PCL](https://pointclouds.org/) | 点云数据结构与 `.pcd` 读写 | BSD-3-Clause |
| [small_gicp](https://github.com/koide3/small_gicp) | 前端多线程 KD 树近邻搜索与后端回环/定位 GICP 配准 | MIT |
| [yaml-cpp](https://github.com/jbeder/yaml-cpp) | 归档 `session.yaml` 与关键帧元数据读写 | MIT |

代码采用 [MIT License](LICENSE)。实车验证采用 [SJTU-ViSYS/M2DGR](https://github.com/SJTU-ViSYS/M2DGR)、[Hilti SLAM Challenge 2022](https://hilti-challenge.com/) 与 [GEODE](https://github.com/PengYu-Team/GEODE_dataset) 数据集，动态分离与体素清障思路参考 [Dynablox](https://github.com/ethz-asl/dynablox)。
