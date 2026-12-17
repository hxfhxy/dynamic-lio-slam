# dynamic-lio-slam

<p align="center">
  <strong>ROS 2 Humble · 3D LiDAR-IMU 里程计 · 在线动态去重影 · 回环检测 &amp; 6-DoF 位姿图优化 · 稠密三维体素建图</strong>
</p>

<p align="center">
  <img src="https://img.shields.io/badge/ROS_2-Humble-22314E?logo=ros&logoColor=white" alt="ROS 2 Humble" />
  <img src="https://img.shields.io/badge/Ubuntu-22.04-E95420?logo=ubuntu&logoColor=white" alt="Ubuntu 22.04" />
  <img src="https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus&logoColor=white" alt="C++17" />
  <img src="https://img.shields.io/badge/GICP-small__gicp-4B8BBE" alt="small_gicp" />
  <img src="https://img.shields.io/badge/License-MIT-green.svg" alt="MIT License" />
</p>

本项目将差速机器人仿真工程 [personal_nav2_robot](https://github.com/hxfhxy/personal_nav2_robot) 中的感知、里程计、动态过滤与三维建图模块移植并深度优化到实车数据集上，进一步补齐了**手写 6-DoF SE(3) 位姿图优化、Scan Context + GICP 几何验证回环检测与全局地图在线重建**，形成完整的 **3D LiDAR-IMU SLAM** 系统。已在 **SJTU-ViSYS M2DGR**（Velodyne VLP-32C + 150 Hz Handsfree IMU）与 **KITTI Odometry `07`**（Velodyne HDL-64E + 100 Hz OXTS IMU）实车序列上完成定量验证。

> **声明**：本仓库为实车 **ROS 2 bag 离线回放工程**，不包含任何第三方原始 bag 或官方真值（`bags/`、`maps/`、`gt/*.txt` 已在 `.gitignore` 中忽略）。内置合成验证包支持克隆后免数据集一键跑通。

---

## 效果预览

<p align="center">
  <img src="results/door_02_cloud.png" width="92%" alt="M2DGR door_02 3D Point Cloud Map" />
</p>

<p align="center">
  <img src="results/door_02_trajectory.png" width="92%" alt="M2DGR door_02 Trajectory and Error" />
</p>

> 上图为当前主分支在 M2DGR `door_02` 上的实测效果（`0.05 m` 稠密体素 / 145 关键帧 / 124.4 万体素 / 仅 1 帧未收敛，Leica ENU 棱镜 SE(3) 对齐后 3D ATE RMSE **6.73 cm**，95% 分位 **10.4 cm**）。

---

## 核心特性

- **6-DoF / SE(2) 可切换 GICP 局部子地图前端**
  - 基于多线程 `small_gicp` 局部平面协方差配准，维护有界关键帧局部子图并复用 KD 树与协方差；
  - 保留地面点参与 6-DoF 配准维持垂向满秩，配合随 `dt` 自适应的平移、旋转及 **垂向 Z 跳变门控**，消除进楼/过门处的错层重影；室内纯平地可传 `planar:=true` 切 SE(2)。
- **陀螺仪辅助松耦合 LIO**
  - 启动静止段自动估计三轴陀螺仪零偏，按点云逐点时间偏移做 64 档查表旋转去畸变与帧间旋转初值预测（不做加速度预积分）；IMU 缺失或越界时自动平滑回退纯雷达预测。
- **三道防线在线动态去重影（纯几何、无需深度学习检测）**
  1. **源头拦截**：`StaticDynamicFilter`（参考 [Dynablox](https://github.com/ethz-asl/dynablox) 3×3×3 腐蚀自由空间一致性 + 2D 网格聚类 + 多帧质心速度跟踪与折返记忆）实时输出 `/dynamic_clusters` 圆柱包络，前端在写入局部子图和建图关键帧前直接剥离动态点；
  2. **事后擦除**：`MappingSession` 在每帧关键帧融合后构建 `360×24` 球面深度图，对仅出现少数帧且随后被激光射线反复穿透的漏网残影体素执行在线删除；
  3. **飞点抑制**：`min_voxel_points: 2` 过滤仅被单次命中的孤立噪点，同时保证首帧不空白。
- **手写 6-DoF 闭环后端与全局地图重建（零外部图优化依赖）**
  - **回环检测**：2D XY 漂移有界半径召回（免疫垂向 Z 漂移）+ 手写 **Scan Context**（20×60 极坐标描述子，支持反向重访与 0~360° 偏航角初值）+ 候选帧 ±5 局部子图 `small_gicp` 精配准 + 欧氏内点率 / RMSE / 倾角三重门控；
  - **6-DoF SE(3) 位姿图优化（PGO）**：纯 C++17 / Eigen 稀疏 Cholesky（`SimplicialLDLT`）+ Levenberg-Marquardt 阻尼 + **Huber 鲁棒核** + 事务式收敛/残差提交门控；
  - **全局体素地图在线重建**：闭环优化后更新全部归档关键帧位姿与 `map → odom` 漂移补偿，重投影归档点云无缝合拢错层重影，并在 RViz 实时发布 `/mapping/loop_edges` 闭环连线。
- **稠密稀疏体素建图与归档**
  - 按 `0.05 m`（M2DGR）/`0.15 m`（KITTI）累积体素质心，每帧关键帧以 `binary_compressed` PCD + `pose.yaml` 原子落盘归档（预留后端闭环重建接口），支持 `/mapping/save_map` 与 `/mapping/load_map` 异步快照服务。
- **自动化 TUM 实时评测与消融实验**
  - `m2dgr_gt_eval.py` 实时发布 `/m2dgr/gt_path`、计算 Umeyama SE(3) 对齐后的 3D / XY ATE RMSE，并导出标准 TUM 轨迹兼容 `evo` 离线评测；支持一键开关 `use_imu`、`deskew`、`dynamic_filter`、`planar` 做消融对照。

---

## 系统架构与数据流

```text
ros2 bag play (--clock)
  ├── /velodyne_points (32/64 线点云) ───────────────┬───────────────────────────────┐
  └── /handsfree/imu 或 /kitti/imu (150/100 Hz)      │                               │
                                                     ▼                               ▼
  static TF: base_footprint ──► imu_link ──► velodyne                     ┌───────────────────────┐
                                                     │                    │ dynamic_point_filter  │
                                                     ▼                    │  (StaticDynamicFilter)│
                                         ┌─────────────────────────┐      │  查 TF: odom→velodyne │
                                         │     gicp_frontend       │◄─────┤  /dynamic_clusters    │
                                         │  (small_gicp + 陀螺去畸变)│      │  /dynamic_points      │
                                         └───────┬─────────┬───────┘      │  /dynamic_markers     │
                                                 │         │              │  /static_points       │
                    TF: odom → base_footprint ───┘         │              └───────────────────────┘
                    /odom, /lidar_odom                     │
                    /frontend/local_submap                 │ /frontend/mapping_keyframe
                    /frontend/keyframes                    │ (id + stamp + 6-DoF T_odom_lidar + 静态稠密点云)
                                │                          ▼
                                ▼             ┌─────────────────────────┐
                    ┌───────────────────┐     │      cloud_mapper       │
                    │   m2dgr_gt_eval   │     │    (MappingSession)     │
                    │  SE(3) ATE & TUM  │     │  /mapping/map           │
                    │  /m2dgr/gt_path   │     │  /mapping/trajectory    │
                    └───────────────────┘     │  /mapping/save_map 服务  │
                                              └─────────────────────────┘
```

---

## 仓库结构

```text
.
├── src/
│   ├── my_nav2_interfaces/   # MappingKeyframe 消息、MapFile 快照服务
│   ├── my_nav2_frontend/     # GICP 前端、IMU 陀螺仪去畸变、关键帧子图、6-DoF/平面位姿
│   ├── my_nav2_mapping/      # 三维体素建图、球面可见性动态体素清理、PCD/快照保存与加载
│   ├── my_nav2_costmap/      # StaticDynamicFilter 源头动静分离（沿用的 TemporalVoxelLayer 回放时不启动）
│   └── my_m2dgr_bringup/     # M2DGR / KITTI 回放 launch、参数、RViz、转包与评测脚本
├── convert_bag.sh            # M2DGR ROS 1 .bag → ROS 2 bag（剥离相机，只保留雷达与 IMU）
├── run_m2dgr.sh              # 一键编译、回放、建图、可视化与精度评测
├── gt/                       # 仅自带合成测试真值；M2DGR / KITTI 官方真值不入库
├── bags/                     # 本地 ROS 2 bag，不入库
├── maps/                     # 关键帧与三维地图归档，不入库
└── results/                  # 轨迹与评测输出（默认不入库，仅保留 door_02 基线预览图/指标）
```

---

## 环境与编译

- **系统**：Ubuntu 22.04 + ROS 2 Humble
- **安装 ROS 与 C++ 依赖**：

```bash
sudo apt update && sudo apt install -y \
  ros-humble-nav2-costmap-2d ros-humble-nav2-util \
  ros-humble-pcl-conversions ros-humble-tf2-eigen \
  ros-humble-pluginlib ros-humble-rviz2 ros-humble-rosbag2 \
  libpcl-dev libeigen3-dev libusb-1.0-0-dev
```

- **Python 工具**（转换 M2DGR ROS 1 bag / 可选离线评测）：

```bash
pip install --user rosbags
pip install --user evo   # 可选
```

- **编译**（首次编译由 CMake FetchContent 自动拉取 `small_gicp v1.0.0`，建议 Release 构建）：

```bash
git clone https://github.com/hxfhxy/dynamic-lio-slam.git
cd dynamic-lio-slam

source /opt/ros/humble/setup.bash
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

---

## 快速开始

### 1. 免数据集一键验通（内置合成验证包）

```bash
./run_m2dgr.sh            # 无本地 door_02_ros2 时自动生成 bags/m2dgr_smoke_test 并启动 RViz
./run_m2dgr.sh rviz:=false
```

### 2. 回放真实 M2DGR 序列

1. 从 [SJTU-ViSYS/M2DGR](https://github.com/SJTU-ViSYS/M2DGR) 下载 `.bag`（推荐 `door_02.bag`、`gate_01.bag`、`hall_01.bag`）及对应 `gt/*.txt`（放至本仓库 `gt/`）。
2. 剥离无压缩相机、瘦身转换为 ROS 2 bag（如 `door_02.bag` 9.8 GB → `bags/door_02_ros2` 1.4 GB）：

```bash
./convert_bag.sh /path/to/door_02.bag bags/door_02_ros2
# 可选仅截取前 120 秒：
./convert_bag.sh /path/to/gate_01.bag bags/gate_01_120s --duration 120
```

3. 启动回放、3D 建图与实时评测：

```bash
# 室外 / 进楼，完整 6-DoF
./run_m2dgr.sh bags/door_02_ros2 gt/door_02.txt

# 室内纯平地大厅，启用 SE(2) 平面约束
./run_m2dgr.sh bags/hall_01_ros2 gt/hall_01.txt planar:=true

# 消融对照：关 IMU / 关去畸变 / 关源头动静分离
./run_m2dgr.sh bags/door_02_ros2 gt/door_02.txt use_imu:=false deskew:=false dynamic_filter:=false
```

### 3. 一键拉取并回放 KITTI Odometry `07`（695 m 城市大闭环）

内置脚本支持通过 HTTP Range 只拉取官方 S3 中的 64 线 Velodyne 点云与 100 Hz OXTS IMU（跳过 2.3 GB 相机图像，生成约 2.0 GB ROS 2 bag + TUM 真值）：

```bash
source /opt/ros/humble/setup.bash
python3 src/my_m2dgr_bringup/scripts/download_kitti_07_bag.py --bag-out bags/kitti_07_ros2 --gt-out gt/kitti_07.txt

# run_m2dgr.sh 自动识别 kitti* 前缀并切换至 KITTI 官方外参与参数预设
./run_m2dgr.sh bags/kitti_07_ros2
```

### 常用启动参数

`run_m2dgr.sh` 前两个位置参数依次为 bag 路径和真值路径，后续支持 `key:=value`：

| 参数 | 默认 | 说明 |
|---|---:|---|
| `dataset` | `m2dgr` | 数据集预设：`m2dgr` 或 `kitti`（`kitti*` 包名自动启用） |
| `rate` | `1.0` | bag 回放倍速 |
| `planar` | `false` | `true` 强制平面 SE(2) 位姿（室内平地推荐） |
| `use_imu` | `true` | 使用 IMU 陀螺仪旋转预测 |
| `deskew` | 按预设 | 逐点 IMU 去畸变（`m2dgr` 默认 `true`，`kitti` sync 包默认 `false`） |
| `dynamic_filter` | `true` | 源头 `StaticDynamicFilter` 动静分离 |
| `loop_closure` | `true` | 3D 回环检测 + 6-DoF 位姿图优化 + 全局体素地图重建 |
| `rviz` | `true` | 是否启动 RViz2（`m2dgr_3d.rviz`，3D Orbit 视角） |
| `points_topic` | `/velodyne_points` | 3D 点云输入话题 |
| `imu_topic` | 按预设 | IMU 输入话题（`m2dgr` 为 `/handsfree/imu`，`kitti` 为 `/kitti/imu`） |

完整参数见 [m2dgr_replay.launch.py](src/my_m2dgr_bringup/launch/m2dgr_replay.launch.py)。

---

## 输出与地图快照

- **TUM 轨迹**：`results/<session>_traj_est.txt`（同名已存在时自动加时间戳）
- **三维地图归档**：`maps/<session>/`（含每帧 `keyframes/<id>/{cloud.pcd,pose.yaml}`）
- **RViz 默认图层**（[m2dgr_3d.rviz](src/my_m2dgr_bringup/rviz/m2dgr_3d.rviz)）：
  - `/mapping/map`（1 px、Alpha 0.6、固定 `-0.4~6.5 m` Invert Rainbow 色带）
  - `/mapping/trajectory`（0.06 m 白色估计轨迹）、`/mapping/loop_edges`（金黄/青色回环约束连线与节点）与 `/m2dgr/gt_path`（青绿色官方真值）
  - `/dynamic_points` 与 `/dynamic_markers`（橙色动态点与跟踪框），另可按需勾选 `/static_points`
- **保存 PCD 快照**：

```bash
source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 service call /mapping/save_map my_nav2_interfaces/srv/MapFile "{path: 'maps/door_02_snapshot'}"
```

- **离线 `evo` 评测**：

```bash
evo_ape tum gt/door_02.txt results/door_02_ros2_traj_est.txt -a -p
```

---

## 实车验证结果

### 1. M2DGR `door_02`（室外上坡进楼，127 s，1,271 帧 VLP-32C + 18,271 条 IMU）

| 版本 | 体素边长 | GICP 未收敛 | 最大单帧 \|dz\| | 轨迹长（GT 55.90 m） | 关键帧 / 体素数 | 3D ATE RMSE |
|---|---:|---:|---:|---:|---:|---:|
| 早期基线（升级前对照） | `0.15 m` | 13 帧 | 43.52 cm | 61.19 m | 91 / 30.5 万 | 10.15 cm（ENU 棱镜口径；未换 ENU 旧脚本为 30.6 cm） |
| **当前版本（保留地面 + Z 门控 + 去重影）** | **`0.05 m`** | **1 帧** | **6.42 cm** | **56.88 m** | **145 / 124.4 万** | **6.73 cm**（XY 5.99 / Z 3.07 cm，P95 10.4 cm，Max 18.3 cm） |

> 评测口径说明：M2DGR `door_02.txt` 为 Leica 全站仪输出的左手系 `(N, E, H)` 棱镜位置；[m2dgr_gt_eval.py](src/my_m2dgr_bringup/scripts/m2dgr_gt_eval.py) 已将前两列换算为右手系 ENU `(E, N, H)` 并叠加 Velodyne 前向棱镜杆臂偏移后做固定尺度 `SE(3)`（`det=+1`）刚体对齐，完整逐帧数据见 [door_02_metrics.json](results/door_02_metrics.json) 与 [door_02_position_errors.csv](results/door_02_position_errors.csv)。

### 2. KITTI Odometry `07`（城市街区 695 m 闭环，115 s，1,101 帧 HDL-64E + 11,532 条 IMU）

<p align="center">
  <img src="results/kitti_07_loop_closure.png" width="92%" alt="KITTI 07 Open-Loop vs Closed-Loop 3D SLAM" />
</p>

| 模式 | 3D ATE RMSE | XY RMSE | Z RMSE | 最大 3D 误差 | 起终点 3D 闭环错位（XY / dZ） | 回环触发 |
|---|---:|---:|---:|---:|---:|---|
| 开环 LIO（`/odom`，1,101 帧，0 拒帧） | 0.723 m | 0.402 m | 0.601 m | 1.302 m | 2.021 m（1.13 m / -1.68 m） | 无 |
| **闭环 3D SLAM（PGO + 地图重建，382 KFs）** | **0.482 m** | 0.416 m | **0.243 m** | **0.963 m** | **5.3 cm（4.3 cm / -3.1 cm）** | **2 次真回环，0 误回环**（KF 365→3，KF 375→0 内点率 98.3% / RMSE 0.204 m） |

> 注：上述均为轨迹位置误差，不等同于地图几何误差。开启闭环后，695 m 绕圈回到起点时的 2.02 m 错层直接收口 **38 倍至 5.3 cm**，整圈 Z 轴误差下降 **60%**，并在线重建 245 万稠密体素全局地图；同一套配置在无大闭环的 `door_02` 上保持 **0 误回环**。

---

## 单元测试

```bash
source /opt/ros/humble/setup.bash && source install/setup.bash
colcon test --packages-select my_nav2_frontend my_nav2_mapping my_nav2_costmap --event-handlers console_direct+
colcon test-result --verbose
```

共 **42 项测试**，覆盖 GICP 帧间/子图配准与跳变拒绝、陀螺仪分段积分与缺测回退、SE(3) 李代数雅可比/大闭环 PGO/Huber 抗误回环、Scan Context 旋转恢复与垂向漂移下 GICP 回环验证、三维体素融合/球面可见性动态清理/孤立飞点过滤/快照往返，以及 `StaticDynamicFilter` 自由空间一致性与跟踪回归。

---

## 已知限制

- 当前为 **rosbag 离线回放**，不含实车闭环控制；
- 前端为**陀螺仪辅助松耦合**（旋转预测 + 逐点去畸变），不做加速度预积分；
- 回环检测默认在 2D XY 漂移有界半径内结合 Scan Context 与 GICP 精验，可免疫垂向 Z 漂移和反向重访；若面对极端长距离（数公里级）百米水平漂移，仍需结合全局视觉/语义描述子或 GNSS 先验；
- 在线去重影覆盖常见移动行人/车辆，长期停放后移走的物体仍需离线清理。

---

## 许可与致谢

本仓库代码使用 **MIT License**，详见 [LICENSE](LICENSE)。M2DGR 与 KITTI 原始数据及官方真值均不包含在本仓库中，使用时请遵循对应官方数据集的许可与引用要求。

- 实车数据集：[SJTU-ViSYS/M2DGR](https://github.com/SJTU-ViSYS/M2DGR) · [KITTI Odometry](https://www.cvlibs.net/datasets/kitti/eval_odometry.php)
- 仿真上游工程：[personal_nav2_robot](https://github.com/hxfhxy/personal_nav2_robot)
- 前端 GICP 配准：[small_gicp](https://github.com/koide3/small_gicp)
- 源头动静分离思路参考：[Dynablox](https://github.com/ethz-asl/dynablox)
