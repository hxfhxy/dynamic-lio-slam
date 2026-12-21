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
- **两种前端共用局部子地图、动态点过滤、里程计和建图接口**
  - 默认 `gicp` 使用陀螺仪做旋转预测和逐点旋转去畸变，位姿由 GICP 配准求出。
  - 可选 `ieskf` 使用陀螺仪与加速度计传播状态，直接用点到局部平面的残差进行迭代误差状态更新。前端跳过 GICP 位姿求解，后端仍可用 GICP 验证回环。
- **三道防线在线动态去重影（纯几何、无需深度学习检测）**
  1. **源头拦截**：`StaticDynamicFilter`（参考 [Dynablox](https://github.com/ethz-asl/dynablox) 3×3×3 腐蚀自由空间一致性 + 2D 网格聚类 + 多帧质心速度跟踪与折返记忆）实时输出 `/dynamic_clusters` 圆柱包络，前端在写入局部子图和建图关键帧前直接剥离动态点；
  2. **事后擦除**：`MappingSession` 使用 [Dynamic Voxel Mapping](src/my_nav2_mapping/dynamic_voxel_mapping/) 模块（核心算法已独立发布于 [hxfhxy/dynamic-voxel-mapping](https://github.com/hxfhxy/dynamic-voxel-mapping)）构建 360×24 球面深度图，只有实际有限回波反复穿透历史体素才累计清障证据，未测量到的方向保留历史观测。闭环重建和归档加载复用同一实现。
  3. **飞点抑制**：`min_voxel_points: 2` 过滤仅被单次命中的孤立噪点，同时保证首帧不空白。
- **手写 6-DoF 闭环后端与全局地图重建（零外部图优化依赖）**
  - **回环检测**：2D XY 漂移有界半径召回（免疫垂向 Z 漂移）+ 手写 **Scan Context**（20×60 极坐标描述子，支持反向重访与 0~360° 偏航角初值）+ 候选帧 ±5 局部子图 `small_gicp` 精配准 + 欧氏内点率 / RMSE / 倾角三重门控；
  - **6-DoF SE(3) 位姿图优化（PGO）**：纯 C++17 / Eigen 稀疏 Cholesky（`SimplicialLDLT`）+ Levenberg-Marquardt 阻尼 + **Huber 鲁棒核** + 事务式收敛/残差提交门控；
  - **全局体素地图在线重建**：闭环优化后更新全部归档关键帧位姿与 `map → odom` 漂移补偿，重投影归档点云无缝合拢错层重影，并在 RViz 实时发布 `/mapping/loop_edges` 闭环连线。
- **稠密稀疏体素建图与归档**
  - 按 `0.05 m`（M2DGR）/`0.15 m`（KITTI）累积体素质心，每帧关键帧以 `binary_compressed` PCD + `pose.yaml` 原子落盘归档（供后端闭环重投影与离线快照复用），支持 `/mapping/save_map` 与 `/mapping/load_map` 异步快照服务。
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
                                         │    GICP 或点面 IESKF    │      │  /dynamic_points      │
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
│   ├── my_nav2_frontend/     # GICP、点面 IESKF、IMU 去畸变、关键帧子图
│   ├── my_nav2_mapping/      # 三维体素建图、回环优化、归档与只读全局定位、map → odom
│   ├── my_nav2_costmap/      # StaticDynamicFilter 源头动静分离节点
│   └── my_m2dgr_bringup/     # M2DGR / KITTI 回放 launch、参数、RViz、转包与评测脚本
├── config/
│   └── launch.json           # 统一启动配置文件（支持 // 注释；修改后直接 ./run_m2dgr.sh 生效）
├── convert_bag.sh            # M2DGR ROS 1 .bag → ROS 2 bag（剥离相机，只保留雷达与 IMU）
├── run_m2dgr.sh              # 一键编译、读 config/launch.json 回放、建图、可视化与精度评测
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
  ros-humble-pcl-conversions ros-humble-tf2-eigen \
  ros-humble-rviz2 ros-humble-rosbag2 \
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
./run_m2dgr.sh "$PWD/bags/m2dgr_smoke_test"  # 使用合成包验证节点与 TF，并启动 RViz
./run_m2dgr.sh "$PWD/bags/m2dgr_smoke_test" rviz:=false
```

### 2. 回放真实 M2DGR 序列

1. 从 [SJTU-ViSYS/M2DGR](https://github.com/SJTU-ViSYS/M2DGR) 下载 `.bag` 及对应 `gt/*.txt`（放至本仓库 `gt/`）。主要调参序列使用带 RTK/INS 真值的 `gate_01`，补充验证使用带 Leica 全站仪真值的 `door_02`。
2. 提取雷达和 IMU 消息，转换为 ROS 2 bag：

```bash
./convert_bag.sh /path/to/gate_01.bag bags/gate_01_ros2
./convert_bag.sh /path/to/door_02.bag bags/door_02_ros2
```

3. 启动回放、3D 建图与实时评测：

```bash
# 默认优先使用完整的 gate_01_ros2 及其真值；其次使用 door_02_ros2，最后使用合成包
./run_m2dgr.sh
# 主调参序列：同样开启去畸变，分别运行两种前端
./run_m2dgr.sh bags/gate_01_ros2 gt/gate_01.txt frontend:=gicp deskew:=true
./run_m2dgr.sh bags/gate_01_ros2 gt/gate_01.txt frontend:=ieskf deskew:=true

# 室外 / 进楼，完整 6-DoF 补充验证
./run_m2dgr.sh bags/door_02_ros2 gt/door_02.txt

# 室内纯平地大厅，启用 SE(2) 平面约束
./run_m2dgr.sh bags/hall_01_ros2 gt/hall_01.txt planar:=true

# 消融对照：关 IMU / 关去畸变 / 关源头动静分离
./run_m2dgr.sh bags/door_02_ros2 gt/door_02.txt use_imu:=false deskew:=false dynamic_filter:=false
```

### 3. 在 M2DGR 上切换到紧耦合 IESKF

```bash
./run_m2dgr.sh frontend:=ieskf
```

如果希望直接用 `./run_m2dgr.sh` 默认启动紧耦合模式，直接把根目录 [config/launch.json](config/launch.json) 中的 `"frontend"` 改为 `"ieskf"` 即可生效，无需重新编译。命令行传 `frontend:=gicp` 可单次切回基线。

回放 `gate_01_ros2` 且选择 IESKF 时，启动文件会在公共参数后加载 [gate_01_ieskf.yaml](src/my_m2dgr_bringup/config/gate_01_ieskf.yaml)。后续针对该序列的调参可直接修改这份预设。显式传入 `params_file` 可指定完整实验配置，例如复现实验前的 IESKF 基线：

```bash
./run_m2dgr.sh frontend:=ieskf deskew:=true params_file:="$PWD/src/my_m2dgr_bringup/config/m2dgr_params.yaml"
```

1. [LioFilter](src/my_nav2_frontend/src/lio_filter.cpp) 在首帧雷达坐标系维护 IMU 位姿、速度和两类三轴零偏。初始静止窗口使用 150 条 IMU 样本，估计陀螺仪零偏、重力方向和沿重力轴的加速度偏差。静止时倾角与横向加速度偏差无法独立辨识。重力向量与外参随后固定。
2. 按雷达时间戳插值 IMU 边界样本，中点积分角速度和比力，同步传播 15×15 协方差。对 M2DGR 以扫描末尾为基准的相对点时间，使用帧内轨迹补偿平移、旋转与雷达杆臂。
3. [PlaneMatcher](src/my_nav2_frontend/src/plane_matcher.cpp) 每轮从历史关键帧子地图重新找 8 个近邻，按平面厚度、切向支撑范围和残差门限筛选。设 `q = T_imu_lidar · p_lidar`，平面单位法向为 `n`，中心为 `c`。单点残差为 `r = nᵀ(Rq + p − c)`。对右扰动误差 `[δp, δθ, δv, δbg, δba]`，局部雅可比为 `[nᵀ, (q × Rᵀn)ᵀ, 0, 0, 0]`。
4. 每次迭代在线性化点累加各点的 `HᵀWH` 与 `HᵀWr`，拉回同一预测先验的切空间求解。位置、姿态与速度、零偏之间的交叉协方差使几何观测能够修正整个状态。同一帧只更新一次后验协方差，经过运动门控再提交状态和关键帧。观测不足或跳变时保留上一接受帧。
5. 当 IMU 样本间隔超过 200 ms，或缓存已淘汰上次接受状态附近的样本时，暂停惯性积分。重新获得至少 50 ms 连续样本后，保留原坐标系、重力和零偏，使用最多 0.5 s 的恒速外推作为初值。开启逐点去畸变时，整帧扫描仍须有完整的 IMU 覆盖。只有通过局部点面匹配和运动门控才恢复发布，日志中可查找 `IESKF recovered`。断流期间位移过大或缺少可匹配平面时，恢复可能失败。

比较回环效果时查看最终日志的 `(Same keyframes)`。评测节点取 `/odom` 和后端 `/mapping/trajectory` 共有且能匹配真值的时间戳，分别做固定尺度的 SE(3) 对齐，报告前端和优化后的三维、水平、垂直 RMSE 及最大三维误差。全频 `/odom` 的统计还包含非关键帧，适合单独评估前端。初始化期间暂不发布里程计和 TF，动态点节点可能短暂提示等待 `odom`。

### 4. 一键拉取并回放 KITTI Odometry `07`（695 m 城市大闭环）

内置脚本支持通过 HTTP Range 只拉取官方 S3 中的 64 线 Velodyne 点云与 100 Hz OXTS IMU（跳过 2.3 GB 相机图像，生成约 2.0 GB ROS 2 bag + TUM 真值）：

```bash
source /opt/ros/humble/setup.bash
python3 src/my_m2dgr_bringup/scripts/download_kitti_07_bag.py --bag-out bags/kitti_07_ros2 --gt-out gt/kitti_07.txt

# run_m2dgr.sh 自动识别 kitti* 前缀并切换至 KITTI 官方外参与参数预设
./run_m2dgr.sh bags/kitti_07_ros2
```

### 常用启动参数（`config/launch.json` 与命令行覆盖）

所有启动开关集中放在根目录的 [config/launch.json](config/launch.json)（支持 `//` 注释，改完直接运行 `./run_m2dgr.sh` 生效，无需重新编译；底层节点算法参数仍保持 ROS 2 原生 YAML 放在 `src/my_m2dgr_bringup/config/`）。

也可以用 `--dry-run` 预览实际启动命令、用 `--config path/to/custom.json` 指定其他预设，或在命令行传位置参数与 `key:=value` 单次临时覆盖 `config/launch.json`：

| 参数 | 默认 | 说明 |
|---|---:|---|
| `dataset` | `m2dgr` | 数据集预设：`m2dgr` 或 `kitti`（`kitti*` 包名自动启用） |
| `rate` | `1.0` | bag 回放倍速 |
| `load_path` | 空 | 建图时留空。历史关键帧归档或快照支持自动全局定位，独立 PCD 需要给初值 |
| `start_offset` | `0.0` | 从 bag 第几秒开始回放。运动中冷启动建议用 GICP |
| `params_file` | 按数据集选择 | 显式提供完整 YAML 参数配置时，跳过 `gate_01` 的自动 IESKF 预设 |
| `frontend` | YAML 中的 `gicp` | 可选 `ieskf`，要求静止起步、启用 IMU、6-DoF 和局部子地图 |
| `planar` | `false` | `true` 强制平面 SE(2) 位姿（室内平地推荐） |
| `use_imu` | `true` | GICP 使用角速度，IESKF 使用角速度和线加速度 |
| `deskew` | 按预设 | 逐点 IMU 去畸变（`m2dgr` 默认 `true`，`kitti` sync 包默认 `false`） |
| `rtk_reference` | `xsens_imu` | M2DGR RTK/INS 真值参考点假设，可设为 `gnss_antenna` 检查杆臂敏感性 |
| `dynamic_filter` | `true` | 源头 `StaticDynamicFilter` 动静分离 |
| `loop_closure` | `true` | 3D 回环检测 + 6-DoF 位姿图优化 + 全局体素地图重建 |
| `rviz` | `true` | 是否启动 RViz2（`m2dgr_3d.rviz`，3D Orbit 视角） |
| `points_topic` | `/velodyne_points` | 3D 点云输入话题 |
| `imu_topic` | 按预设 | IMU 输入话题（`m2dgr` 为 `/handsfree/imu`，`kitti` 为 `/kitti/imu`） |

完整参数见 [m2dgr_replay.launch.py](src/my_m2dgr_bringup/launch/m2dgr_replay.launch.py)。

---

## 在已有三维地图里定位

运行 `./run_m2dgr.sh` 时默认读取根目录 [config/launch.json](config/launch.json)（底层节点参数读取源码目录里的 [M2DGR 参数](src/my_m2dgr_bringup/config/m2dgr_params.yaml) 或 [KITTI 参数](src/my_m2dgr_bringup/config/kitti_params.yaml)）。在 `config/launch.json` 中填写 `"load_path"` 即可切换为只读全局定位，留空继续建图；命令行传 `load_path:=...` 可临时覆盖配置。定位模式只读取历史地图，不写新关键帧，不执行在线回环优化。

```bash
# 先运行一次建图，记下终端打印的实际归档路径。相同名称已存在时会自动加时间戳。
./run_m2dgr.sh bags/gate_01_ros2 frontend:=ieskf

# 将路径替换成上次完整建图生成的目录。程序等历史索引加载完成后再播放。
./run_m2dgr.sh bags/gate_01_ros2 frontend:=ieskf load_path:=maps/gate_01_ros2

# 从中途启动，新里程计从零开始，在整张历史地图上搜索位置
./run_m2dgr.sh bags/gate_01_ros2 frontend:=gicp start_offset:=60 load_path:=maps/gate_01_ros2
```

| 历史数据 | 初始化流程 |
|---|---|
| 含 `session.yaml` 与 `keyframes/` 的归档 | 用归档位姿重新投影点云，加载关键帧索引。老版本标为 `odom` 的历史坐标保留数值并发布在 `map` |
| 含 `metadata.yaml`、`map.pcd` 与关键帧的快照 | 直接显示保存的点云，使用关键帧全局搜索。传入快照里的 `map.pcd` 也会读取整份快照 |
| 独立 PCD 或无关键帧的快照 | 在 RViz2 的 `2D Pose Estimate` 上点选底盘位置并拖出车头朝向。可向 `/initialpose` 发送 `map` 系底盘三维初值。需接近真实位置并通过 GICP 验证 |

也可以在运行中切到只读定位。先保存需要保留的建图结果，然后在已加载 ROS 工作区的终端执行以下命令。加载失败会保留原会话，成功只代表地图已就绪。重新建图需重启。

```bash
ros2 service call /mapping/load_map my_nav2_interfaces/srv/MapFile "{path: '$PWD/maps/gate_01_ros2'}"
ros2 topic echo /localization/status --qos-durability transient_local
ros2 run tf2_ros tf2_echo map base_footprint
```

### 定位与 TF

- [MapLocalizer](src/my_nav2_mapping/src/map_localizer.cpp) 在全部历史关键帧上比较 Scan Context，估计候选位置与朝向，用邻近关键帧子地图进行 GICP 验证。默认连续两帧通过后开始跟踪，随后用里程计预测和地图配准更新位置。算法不读取历史时间戳来查询位置，GNSS 真值只用于评测。
- `/localization/status` 从 `searching` 进入 `verifying` 和 `tracking`。少量匹配失败时 `degraded` 暂用最近一次校正。连续失败 3 次，或里程计继续前进而有效配准过期 2 秒，停止广播新全局位姿并重新搜索。纯 PCD 会等待 `waiting_for_initialpose`。定位前不会用单位变换假装已定位。TF 缓冲区可能仍保留之前的数据，请同时检查状态与时间戳。
- 前端发布 `odom → base_footprint`，两段静态外参连接 `base_footprint → imu_link → velodyne`。只有 `cloud_mapper` 发布 `map → odom`。建图时使用位姿图校正，定位时采用同一雷达时间戳的 `T_map_odom = T_map_lidar × inverse(T_odom_lidar)`，并随每帧 `/odom` 更新时间戳。静止时前端通过 `/frontend/localization_scan` 补充观测，不进入建图归档。
- RViz2 固定坐标系为 `map`，白线 `/mapping/trajectory` 在定位模式下只画本次配准成功的雷达轨迹。底盘全局位姿为 `/localization/pose`（`geometry_msgs/PoseStamped`）。`*_traj_est.txt` 保留原始里程计，`*_traj_est_map.txt` 记录定位模式下的全局底盘轨迹。

### 同一录制序列复测

用 `gate_01` 的 296 帧 IESKF 历史归档回放验证。IESKF 从头启动得到 1,713 个全局位姿，采用 GNSS 天线参考点假设、经固定尺度 SE(3) 对齐的三维 ATE RMSE 约 8.6 cm。GICP 从第 60 秒开始，约 0.50 秒后完成定位。直接比较 200 个时间戳相差小于 1 ms 的历史底盘位姿，未经轨迹对齐的三维位置差 RMSE 为 6.55 cm。该结果用于检查历史地图坐标一致性，同一录制重复使用，不能代表跨时段泛化精度。

## 输出与地图快照

建图时，接收队列最多缓存 128 帧。队列满时等待空位，按编号顺序归档。回环优化完成后立即发布更新的关键帧轨迹和 TF 修正。点云单独按发布频率增量投影，回环修改历史位姿时从头重放清障，连续回环期间 RViz 中的点云可能暂时落后于轨迹。新归档在 `session.yaml` 中记录 `remove_dynamic_voxels` 和 `min_voxel_points`，旧归档按当前加载参数重建。

完整回放后按一次 Ctrl+C，等待终端出现 `[Mapping final]`。节点会先处理已接收的关键帧，打印 `[Mapping drain]` 中的接收数、归档数、剩余数和峰值。归档根目录下的 `trajectory_lidar_ns.txt` 保存最终雷达位姿，列顺序为纳秒时间戳、xyz、四元数 xyzw。`map.pcd` 保存最终点云。评测读取这份轨迹生成底盘坐标的 `*_slam.txt`。直接强杀进程会跳过收尾，已写入的关键帧仍可从归档目录重建。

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

### 1. M2DGR `gate_01`（主要调参序列，172.5 s，1,722 帧 VLP-32C + 24,545 条 IMU）

2026-12-19 完成原始 16.4 GB ROS 1 bag 下载及 1.81 GB 雷达/IMU ROS 2 bag 转换。官方 RTK/INS 真值包含 18,084 个位姿。两种前端各以 1 倍速全程回放，IMU 和逐点去畸变均开启。对四组开环 `/odom` 的 1,711 个共同雷达帧按原始时间戳插值匹配真值，并分别做固定尺度 SE(3) 刚体对齐。

| 前端 / IMU 初始化样本 | Xsens 原点三维 RMSE | GNSS 天线原点三维 RMSE | Xsens 原点最大误差 | Xsens 原点 1 s 位置增量 RMSE | 输出帧数 |
|---|---:|---:|---:|---:|---:|
| GICP / 150（基线） | 27.82 cm | 9.91 cm | 61.64 cm | 11.94 cm | 1,722 |
| IESKF / 150 | 29.48 cm | 8.90 cm | 47.49 cm | 9.21 cm | 1,711 |
| GICP / 50 | 27.85 cm | 9.42 cm | 66.40 cm | 11.02 cm | 1,722 |
| IESKF / 50 | 29.46 cm | 8.88 cm | 47.36 cm | 9.20 cm | 1,718 |

IESKF 的两种初始化均在完成初始化后连续输出至序列最后一帧。150 样本约 1.1 s 才完成初始化，50 样本约 0.4 s，最终三维 RMSE 接近。以当前 150 样本基线比较，IESKF 的最大误差与约 1 s 的位置增量误差更小。两种参考点均显示这个趋势。

官方真值以 WGS84 ECEF 保存位置，评测节点先转换到局部 ENU，再依据 [官方外参](https://github.com/SJTU-ViSYS/M2DGR/blob/main/calibration_results.txt) 补偿底盘至参考点的杆臂。数据发布方确认真值来自 Xsens MTi-680G RTK/INS，但未在 [真值参考系问题](https://github.com/SJTU-ViSYS/M2DGR/issues/23) 中明确说明位置输出所采用的实际杆臂配置。因此默认按 Xsens IMU 原点评估，同时给出天线原点的敏感性结果。两种假设使整体 ATE 的排名发生变化。

全序列的逐点时间范围为 −105.87 ms 至 +0.643 ms，1,721 帧扫描完整处于 IMU 时间范围内。原始 IMU 角速度积分与 RTK/INS 姿态增量对照时，最小角增量误差对应约 +55 ms 的真值查询时间偏移，正式指标采用零时间偏移。

完整本地结果见 `results/gate_01_comparison_20261219_164300/`（四组参数及轨迹、`metrics.json`、`errors.csv`、`comparison.png`、时间统计与输入校验和）。建图关键帧归档位于 `maps/gate_01_comparison_20261219_164300/`。

#### IESKF 全序列调参（2026-12-19）

使用 `gate_01` 筛选 27 组参数，全程开启逐点去畸变。筛选以 1.25–1.35 倍速回放，保持开环前端和动态点筛选开启，关闭后端回环优化以降低计算开销。26 组完整输出初始化后的雷达帧，过密局部地图的一组存在缺帧。选型依据是两种 RTK/INS 参考点假设下，相对于原 GICP 的最大 RMSE 比值，统一采用原始时间戳与 1,711 个共同帧。最终参数通过正常 `./run_m2dgr.sh frontend:=ieskf deskew:=true` 入口以 1 倍速、开启回环复测。

| 前端 | Xsens 原点三维 RMSE | GNSS 天线原点三维 RMSE | Xsens 最大误差 | Xsens 1 s 位置增量 RMSE |
|---|---:|---:|---:|---:|
| 原 GICP | 27.82 cm | 9.91 cm | 61.64 cm | 11.94 cm |
| 原 IESKF | 29.48 cm | 8.90 cm | 47.49 cm | 9.21 cm |
| 调参后 IESKF（1 倍速确认） | 28.76 cm | 8.64 cm | 46.80 cm | 9.16 cm |

最终预设 [gate_01_ieskf.yaml](src/my_m2dgr_bringup/config/gate_01_ieskf.yaml) 使用 50 个 IMU 初始化样本、35 m 配准范围、0.10 m 点面残差门限、1.0 m 邻域半径，保存 400 个历史关键帧，每次局部子地图选择最多 12 个关键帧、15 m 半径。1 倍速确认输出 1,718 帧，覆盖初始化后的所有雷达帧。同期复测的 GICP 因单帧平移跳变而拒绝一次更新，共输出 1,721 帧；双方在 1,710 个共同帧上的 RMSE 分别为 Xsens 原点 28.04 / 28.76 cm，GNSS 天线原点 9.61 / 8.64 cm。

以相同的 150 样本静止初始化将筛选出的几何参数应用到独立的 `door_02` 序列，在 1,260 个共同帧上的 Leica 棱镜三维 RMSE 由 7.60 cm 增至 8.22 cm，Z RMSE 由 1.00 cm 降至 0.61 cm。因此 `gate_01` 的专用 IESKF 预设按数据集加载，`door_02` 继续作为参数泛化验证序列。

所有实验的参数、日志、轨迹和排名位于本地 `results/gate_01_tuning_20261219_165601/`，其中 `comparison.png` 为最终对照图，`metrics.json` 与 `ranking.csv` 为筛选结果，`confirmation_pairwise.json` 为同期复测对照，`door_validation/metrics.json` 为补充测试结果。

#### 回环约束和位姿图优化（2026-12-20）

```bash
./run_m2dgr.sh bags/gate_01_ros2 frontend:=ieskf deskew:=true rtk_reference:=gnss_antenna rviz:=false
```

只有 `gate_01_ros2` 的 IESKF 自动预设调整了后端。复现原后端时，在 [gate_01_ieskf.yaml](src/my_m2dgr_bringup/config/gate_01_ieskf.yaml) 的 `cloud_mapper.ros__parameters` 下把前三项改回原值，保持同一套前端参数。

| 参数 | 原值 | 调整后 | 含义 |
|---|---:|---:|---|
| `pgo_loop_translation_scale` | 1.0 | 2.0 | 回环平移信息的倍率 |
| `pgo_loop_yaw_scale` | 1.0 | 0.02 | 雷达局部 Z 轴旋转信息的倍率，X、Y 轴的旋转权重保持不变 |
| `pgo_initial_lambda` | 0.0001 | 0.00001 | LM 求解器的初始阻尼 |
| `pgo_max_iterations` | 25 | 25 | 单次求解的迭代上限 |
| `loop_huber_delta` | 2.0 | 2.0 | 回环边加权残差的 Huber 阈值 |

倍率作用于信息矩阵，平移信息为 `scale / clamp(fitness_rmse, 0.06, 0.25)²`，绕雷达局部 Z 轴的旋转信息为 `2000 × scale`。相邻里程计约束和回环候选筛选条件保持不变。先固定回环边筛选参数，再用相同的关键帧点云和前端位姿重放两组后端，重新执行回环检测、配准和优化。真值只用于离线选参和评测。

本次采用 GNSS 天线参考点假设，1 倍速完整回放，逐点去畸变开启。全频 1,718 帧里程计三维 RMSE 为 8.630 cm。下表统一取此次回放的 310 个关键帧，原参数使用记录的原始雷达位姿和点云重跑后端。调参后的在线结果与同输入离线重放结果一致。

| 同一组关键帧 | 三维 RMSE | 水平 RMSE | 垂直 RMSE | P95 | 最大误差 | 末关键帧误差 |
|---|---:|---:|---:|---:|---:|---:|
| 前端 | 9.034 cm | 8.371 cm | 3.397 cm | 14.241 cm | 24.479 cm | 9.259 cm |
| 原闭环 | 8.917 cm | 8.251 cm | 3.382 cm | 13.631 cm | 25.042 cm | 8.599 cm |
| 调参后闭环 | 8.815 cm | 8.145 cm | 3.371 cm | 13.458 cm | 24.650 cm | 9.093 cm |

新旧参数均接受 11 条回环，全部收敛，累计迭代次数从 85 降至 68。原参数单次迭代次数为 7 到 9，低于 25 次上限。原参数在每次优化开始时的最大回环加权残差约 0.39，低于 Huber 阈值 2。调参后关键帧三维 RMSE 比原闭环降低 1.14%，末关键帧误差增加约 0.49 cm。这是调参序列内的对照，跨场景效果还需独立验证。交互图、逐帧误差与日志保存在本地 `results/pgo_gate_20261220/`。

### 2. M2DGR `door_02`（补充测试，室外上坡进楼，127 s，1,271 帧 VLP-32C + 18,271 条 IMU）

| 版本 | 体素边长 | GICP 未收敛 | 最大单帧 \|dz\| | 轨迹长（GT 55.90 m） | 关键帧 / 体素数 | 3D ATE RMSE |
|---|---:|---:|---:|---:|---:|---:|
| 早期基线（升级前对照） | `0.15 m` | 13 帧 | 43.52 cm | 61.19 m | 91 / 30.5 万 | 10.15 cm（ENU 棱镜口径；未换 ENU 旧脚本为 30.6 cm） |
| **当前版本（保留地面 + Z 门控 + 去重影）** | **`0.05 m`** | **1 帧** | **6.42 cm** | **56.88 m** | **145 / 124.4 万** | **6.73 cm**（XY 5.99 / Z 3.07 cm，P95 10.4 cm，Max 18.3 cm） |

> 评测口径说明：M2DGR `door_02.txt` 为 Leica 全站仪输出的左手系 `(N, E, H)` 棱镜位置；[m2dgr_gt_eval.py](src/my_m2dgr_bringup/scripts/m2dgr_gt_eval.py) 已将前两列换算为右手系 ENU `(E, N, H)` 并叠加 Velodyne 前向棱镜杆臂偏移后做固定尺度 `SE(3)`（`det=+1`）刚体对齐，完整逐帧数据见 [door_02_metrics.json](results/door_02_metrics.json) 与 [door_02_position_errors.csv](results/door_02_position_errors.csv)。

#### 同一批时间戳上的前端对照

在 `door_02` 上分别以 1 倍速重新回放两种前端，取两组 `/odom` 输出时间戳的交集，共 1,259 个样本。使用上述 ENU 棱镜口径和相同真值，各自做一次固定尺度 SE(3) 对齐。以下是单条序列的实验记录，前表的历史结果采用了另一轮回放的完整轨迹。

| 前端 | 三维 RMSE | 水平 RMSE | 高度 RMSE | 三维误差 P95 |
|---|---:|---:|---:|---:|
| GICP + 陀螺仪辅助 | 6.30 cm | 6.04 cm | 1.81 cm | 9.88 cm |
| 点面 IESKF | 7.57 cm | 7.54 cm | 0.68 cm | 12.34 cm |

GICP 输出 1,270 帧，有 1 帧未收敛。IESKF 静止初始化等待了 11 帧，随后连续输出 1,260 帧。此次 IESKF 高度误差较小，水平和三维误差较大，保留 GICP 为默认前端。

#### IESKF 参数敏感性（2026-12-19）

在同一条 `door_02` 上完成 13 组 IESKF 单倍速回放，全部在静止初始化后输出 1,260 帧，没有后续缺帧。下表以 1,259 个共同时间戳评测开环前端。

| 设置 | 三维 RMSE | 水平 RMSE | 高度 RMSE |
|---|---:|---:|---:|
| GICP + 陀螺仪辅助 | 6.30 cm | 6.04 cm | 1.81 cm |
| IESKF 原参数复测 | 7.57 cm | 7.53 cm | 0.73 cm |
| 点面观测噪声 0.20 m | 7.53 cm | 7.49 cm | 0.73 cm |
| 关键帧间距 0.25 m / 子图 32 帧 | 7.52 cm | 7.50 cm | 0.54 cm |
| IESKF 关闭逐点去畸变 | 5.95 cm | 5.87 cm | 0.99 cm |

关闭逐点去畸变的实验命令为 `./run_m2dgr.sh bags/door_02_ros2 frontend:=ieskf deskew:=false`。IMU 惯性传播和点面 IESKF 更新依然开启。噪声、邻域和体素参数在本序列上的影响较小，去畸变与参考时间的关系值得继续核实。

离线将 Leica 真值查询时间平移约 +165 ms 时，原 IESKF 的拟合误差降到 3.66 cm，而关闭去畸变时对应的最小拟合误差为 4.26 cm（+105 ms）。这组偏移由本序列误差搜索得到，仅用于时间敏感性诊断。正式评测保持原始时间戳，默认仍开启逐点去畸变。两组配准的 IMU 角速度积分对照也支持保留去畸变设置。全部实验配置、评测、轨迹和日志存放于本地 `results/tuning_door_02_20261219_105400/`。

#### 时间同步与去畸变修正（2026-12-19）

对 `door_02` 的全部 1,271 帧点云检查了帧头、逐点时间及 IMU 时间戳。点时间中位数约 −49.46 ms，最迟点可在帧头后 +0.643 ms。修复后的 IESKF 等待 IMU 覆盖整个扫描区间，以原始点云帧头时间为参考进行前后向惯性轨迹重建和逐点 SE(3) 插值。时间字段单位由 `point_time_unit` 指定，支持 `s`、`ms`、`ns` 和按字段类型选择的 `auto`。`imu_time_offset_sec` 表示加到 IMU 原时间戳的外部标定值，默认 0。自车回波在运动补偿前过滤。

独立的纯雷达 GICP 与原始陀螺仪角速度积分对照显示，最佳查询时间接近扫描中点，支持雷达与 IMU 已基本同步。使用原始 IMU 和 Leica 棱镜位置、结合底盘横向速度约束，后半段的估计真值滞后约 0.18–0.21 s。该估计受轨迹平滑、杆臂和底盘运动模型影响，仅用于诊断，设备延迟的精确值仍需独立标定。

| 前端 | 原始时间戳三维 RMSE | 真值查询 +180 ms 诊断 RMSE |
|---|---:|---:|
| GICP + 陀螺仪辅助 | 6.30 cm | 5.26 cm |
| 原 IESKF 去畸变 | 7.57 cm | 3.71 cm |
| 原 IESKF 关闭去畸变 | 5.95 cm | 5.28 cm |
| 修正后的 IESKF | 7.60 cm | 3.74 cm |
| 修正 + IMU 时间补偿 −3.5 ms | 7.60 cm | 3.71 cm |
| 修正 + 后验关键帧去畸变 | 7.58 cm | 3.74 cm |

三组修正后的紧耦合实验均完整覆盖初始化后的 1,260 帧。时序处理的修复未带来明显的轨迹精度提升，因此采用零 IMU 时间偏移、开启逐点去畸变以及默认关闭可选的 `lio_redeskew_keyframes`。使用下方命令可额外输出统一 +180 ms 的真值时间诊断，正式评测仍由原始时间戳计算。该参数仅传给评测节点。

```bash
./run_m2dgr.sh bags/door_02_ros2 frontend:=ieskf deskew:=true gt_diagnostic_offset_sec:=0.18
```

原始时间统计、两个独立时序检验、完整轨迹、对照图与复测日志位于本地 `results/timing_audit_door_02_20261219_110443/`。

### 3. KITTI Odometry `07`（城市街区 695 m 闭环，115 s，1,101 帧 HDL-64E + 11,532 条 IMU）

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
colcon test --event-handlers console_direct+
colcon test-result --verbose
```

全工作区共 65 项回归测试：前端覆盖 GICP 帧间与子图配准、陀螺仪积分、IESKF 静止/运动初始化、时间插值与断流恢复、杆臂去畸变、点面雅可比数值验证、交叉协方差、重复线性化和拒帧回滚；其他功能包覆盖回环检测、位姿图优化、体素清障、归档与全局定位、动态点过滤以及 `config/launch.json` 解析与评测脚本。

---

## 已知限制

- 当前为 **rosbag 离线回放**，不含实车闭环控制；
- IESKF 默认面向静止起步的 M2DGR 回放（虽然代码支持 `lio_initialization_mode: "moving"`，但 KITTI 07 起步已在运动，仍保留 GICP 预设）。IMU 缺口在 50–200 ms 内会跳过缺口扫描并放大预测不确定度；超过 200 ms 时暂停惯性积分，待恢复至少 50 ms 连续样本后通过局部平面匹配与运动门控自动尝试恢复（断流期间位移过大或缺少可匹配平面时恢复可能失败）。
- `lio_*` 噪声参数为经验初值。局部平面和历史关键帧按固定地图处理，输出协方差只描述此条件下的滤波不确定度，未计入全局地图漂移。
- 回环检测默认在 2D XY 漂移有界半径内结合 Scan Context 与 GICP 精验，可免疫垂向 Z 漂移和反向重访；若面对极端长距离（数公里级）百米水平漂移，仍需结合全局视觉/语义描述子或 GNSS 先验；
- 在线去重影覆盖常见移动行人/车辆，长期停放后移走的物体仍需离线清理。

---

## 许可与致谢

本仓库代码使用 **MIT License**，详见 [LICENSE](LICENSE)。M2DGR 与 KITTI 原始数据及官方真值均不包含在本仓库中，使用时请遵循对应官方数据集的许可与引用要求。

- 实车数据集：[SJTU-ViSYS/M2DGR](https://github.com/SJTU-ViSYS/M2DGR) · [KITTI Odometry](https://www.cvlibs.net/datasets/kitti/eval_odometry.php)
- 仿真上游工程：[personal_nav2_robot](https://github.com/hxfhxy/personal_nav2_robot)
- 前端 GICP 配准：[small_gicp](https://github.com/koide3/small_gicp)
- 源头动静分离思路参考：[Dynablox](https://github.com/ethz-asl/dynablox)
