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

本项目用 ROS 2 回放 M2DGR 和 KITTI 的实车数据，从激光雷达与 IMU 估计运动轨迹，生成三维点云地图，并支持在历史地图中重新定位。默认前端为 **GICP 帧到局部子图配准**，也可切换到 **紧耦合点面 IESKF**。后端通过 Scan Context 检测回环，用 GICP 验证约束，再优化位姿图、重建地图。

[快速开始](#快速开始) · [启动配置](#启动配置) · [输出与地图快照](#输出与地图快照) · [历史地图定位](#历史地图定位) · [系统架构](#系统架构) · [实车验证结果](#实车验证结果) · [测试](#测试)

## 效果预览

<p align="center">
  <img src="results/door_02_cloud.png" width="92%" alt="M2DGR door_02 的室外坡道和建筑入口三维点云地图" />
</p>

上图来自 2026-12-15 的 `door_02` **GICP 历史基线**。本次建图使用 145 个关键帧和 5 cm 体素，输出约 124.4 万个地图点。按 Leica 棱镜位置评测，三维绝对轨迹误差（ATE）的均方根为 **6.73 cm**，P95 为 10.4 cm。[实验指标](results/door_02_metrics.json) · [逐帧误差](results/door_02_position_errors.csv)

<details>
<summary>查看这次 GICP 回放的轨迹和误差图</summary>

<p align="center">
  <img src="results/door_02_trajectory.png" width="92%" alt="door_02 历史 GICP 基线的估计轨迹、真值与逐帧位置误差" />
</p>

</details>

## 快速开始

### 编译并运行合成数据

开发环境为 Ubuntu 22.04、ROS 2 Humble 和 C++17。安装好 ROS 2 Humble 后，在 Bash 中执行以下命令。首次编译时 CMake 会通过 Git 下载 `small_gicp v1.0.0`。

```bash
sudo apt update
sudo apt install -y git build-essential cmake python3-pip python3-colcon-common-extensions \
  python3-numpy python3-yaml libpcl-dev libeigen3-dev libyaml-cpp-dev libusb-1.0-0-dev \
  ros-humble-pcl-conversions ros-humble-tf2-eigen ros-humble-yaml-cpp-vendor \
  ros-humble-rviz2 ros-humble-rosbag2 ros-humble-rosbag2-py ros-humble-sensor-msgs-py

git clone https://github.com/hxfhxy/dynamic-lio-slam.git
cd dynamic-lio-slam
source /opt/ros/humble/setup.bash
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
./run_m2dgr.sh
```

首次克隆后，脚本会生成合成测试包并打开 RViz2。已有实车数据时，默认顺序为 `gate_01_ros2`、`door_02_ros2`、合成包。要在无图形界面的环境中验证合成数据流程，运行 `./run_m2dgr.sh bags/m2dgr_smoke_test rviz:=false`。

**播放结束后，在启动终端按一次 `Ctrl+C` 保存地图。** 等待 `[Mapping final]` 打印 `map.pcd` 路径。核对 `[Mapping drain]` 中的 `received` 和 `archived` 一致，且 `pending=0`。后续可直接修改配置并运行 `./run_m2dgr.sh`。[启动配置文件](config/launch.json)

### 回放 M2DGR

从数据集下载所需的 ROS 1 `.bag` 和对应真值文件，将真值按原序列名保存为 `gt/gate_01.txt` 或 `gt/door_02.txt`。转换脚本默认提取雷达、IMU 和可用的 `/scan` 话题。[M2DGR 数据集](https://github.com/SJTU-ViSYS/M2DGR) · [转换脚本](src/my_m2dgr_bringup/scripts/convert_m2dgr_bag.py)

```bash
# 仅转换 ROS 1 bag 时需要 rosbags
python3 -m pip install --user rosbags
./convert_bag.sh /path/to/door_02.bag bags/door_02_ros2
./run_m2dgr.sh bags/door_02_ros2
```

对于带 RTK/INS 真值的 `gate_01`，可用以下命令生成 ROS 2 包并运行紧耦合前端。

```bash
./convert_bag.sh /path/to/gate_01.bag bags/gate_01_ros2
./run_m2dgr.sh bags/gate_01_ros2 frontend:=ieskf deskew:=true
```

### 回放 KITTI 07

下载脚本按 HTTP Range 提取 Velodyne 点云和 OXTS IMU，生成 ROS 2 bag 和底盘坐标系的 TUM 真值。下列命令使用 KITTI 外参和适合运动起步的 GICP 配置。[下载脚本](src/my_m2dgr_bringup/scripts/download_kitti_07_bag.py)

```bash
source /opt/ros/humble/setup.bash
python3 src/my_m2dgr_bringup/scripts/download_kitti_07_bag.py \
  --bag-out bags/kitti_07_ros2 --gt-out gt/kitti_07.txt
./run_m2dgr.sh bags/kitti_07_ros2 frontend:=gicp
```

## 启动配置

统一入口为 [config/launch.json](config/launch.json)，支持 `//` 和 `/* … */` 注释。JSON 内的相对路径从仓库根目录解析，命令行中的相对路径从当前目录解析。命令行参数仅覆盖本次启动。可用 `./run_m2dgr.sh --dry-run` 检查路径和启动参数，用 `--config 路径` 指定另一份配置。

例如，以下内容可单独保存为 `config/door_02.json`，再运行 `./run_m2dgr.sh --config config/door_02.json`。省略的字段使用解析器内置默认值。

```json
{
  "bag": "bags/door_02_ros2",
  "frontend": "ieskf",
  "use_imu": true,
  "deskew": true,
  "dynamic_filter": true,
  "loop_closure": true,
  "rviz": true
}
```

| 配置项 | 默认值 | 用途 |
|---|---|---|
| `bag`、`gt_file` | 自动查找 | 指定含 `metadata.yaml` 的 ROS 2 包目录。真值按去掉 `_ros2` 后缀的名称匹配 `gt/<序列>.txt` |
| `dataset` | 自动识别 | 目录名以 `kitti` 开头选择 `kitti`，其余选择 `m2dgr` |
| `frontend` | 跟随预设，默认 `gicp` | `ieskf` 要求 `use_imu=true`、`planar=false` 和 `scan_to_submap` |
| `use_imu`、`deskew` | `true`、自动 | M2DGR 默认逐点去畸变，KITTI 同步包默认关闭 |
| `planar` | `false` | GICP 可在平坦场景启用 SE(2) 约束 |
| `dynamic_filter` | `true` | 控制源头动静分离节点，后端清障由 YAML 独立控制 |
| `loop_closure` | `true` | 建图时启用回环检测、位姿图优化和地图重建 |
| `load_path` | 空 | 填历史归档、快照或独立 PCD，进入只读定位 |
| `archive_dir`、`output_traj` | 自动生成 | 建图归档目录和 TUM 轨迹文件。自动路径遇到同名结果会添加时间戳 |
| `rate`、`start_offset` | `1.0`、`0.0` | 回放倍速和起始偏移秒数 |
| `rviz` | `true` | 启动 RViz2，批量实验或无显示环境可设为 `false` |
| `rtk_reference` | `xsens_imu` | RTK/INS 参考点假设，另可选 `gnss_antenna` |
| `gt_diagnostic_offset_sec` | `0.0` | 额外评估真值时间偏移，正式指标使用原始时间戳 |
| `points_topic`、`imu_topic` | `/velodyne_points`、自动 | M2DGR 选 `/handsfree/imu`，KITTI 选 `/kitti/imu` |
| `lidar_frame`、`imu_frame` | `velodyne`、`imu_link` | 与输入消息的传感器坐标系匹配 |
| `params_file` | 按数据集选择 | 指定完整 YAML 时跳过 `gate_01` 专用预设 |

### 算法参数与清障开关

启动脚本直接读取源码目录下的参数文件。M2DGR 公共配置使用 150 个 IMU 样本进行静止初始化。`gate_01_ros2` 选择 IESKF 时会额外加载专用预设，改用 50 个初始化样本，并调整点面匹配、局部子地图和回环约束。KITTI 预设为可选的 IESKF 配置了运动初始化。[M2DGR 参数](src/my_m2dgr_bringup/config/m2dgr_params.yaml) · [gate_01 预设](src/my_m2dgr_bringup/config/gate_01_ieskf.yaml) · [KITTI 参数](src/my_m2dgr_bringup/config/kitti_params.yaml)

| 处理阶段 | 配置位置 | 对地图的影响 |
|---|---|---|
| 源头动静分离 | JSON 的 `dynamic_filter` | 发布动态目标包络，影响局部子图和归档关键帧的输入点云 |
| 历史体素清障 | YAML 的 `cloud_mapper.ros__parameters.remove_dynamic_voxels` | 使用后续关键帧的有限回波清理旧体素 |
| 地图输出过滤 | 同一 YAML 节点的 `min_voxel_points` | 按体素累计点数筛选输出，默认阈值为 2，首帧可直接显示 |

做后端消融时固定前端和关键帧输入。主项目与独立库现已同步默认启用 `AdaptiveFiniteReturns`：对持久占据（`hits >= 4`）与近地体素追加精确射线-AABB 复验，并对有效命中次数设封顶（`cap=5`，久停后移走的半静态目标累计 6 次精确穿透即清除，未扫到时不重置，再次命中才清零）。[主项目清障实现](src/my_nav2_mapping/dynamic_voxel_mapping/src/voxel_map.cpp) · [独立清障库及消融结果](https://github.com/hxfhxy/dynamic-voxel-mapping)

<details>
<summary>单次覆盖示例，包括前端切换、平面约束与消融</summary>

```bash
# 固定同一条序列，分别运行 GICP 和使用公共参数的 IESKF
./run_m2dgr.sh bags/gate_01_ros2 frontend:=gicp deskew:=true
./run_m2dgr.sh bags/gate_01_ros2 frontend:=ieskf deskew:=true \
  params_file:=src/my_m2dgr_bringup/config/m2dgr_params.yaml

# 平坦室内场景
./run_m2dgr.sh bags/hall_01_ros2 frontend:=gicp planar:=true

# 关闭 GICP 的 IMU 辅助、去畸变与源头动静分离
./run_m2dgr.sh bags/door_02_ros2 frontend:=gicp use_imu:=false deskew:=false dynamic_filter:=false
```

启动参数合并和节点启动逻辑可查阅 [配置解析器](src/my_m2dgr_bringup/scripts/resolve_launch_config.py) 与 [ROS 2 启动文件](src/my_m2dgr_bringup/launch/m2dgr_replay.launch.py)。

</details>

## 输出与地图快照

建图过程中，`cloud_mapper` 按编号归档关键帧，接收队列最多缓存 128 帧。回环优化提交后先更新关键帧轨迹和 TF，再按发布频率重建点云。连续回环期间，RViz2 中的地图可能短暂落后于轨迹。

| 默认路径 | 内容 |
|---|---|
| `maps/<session>/map.pcd` | 正常退出时生成的最终三维地图 |
| `maps/<session>/session.yaml` | 建图分辨率、清障模式开关与输出阈值等参数 |
| `maps/<session>/keyframes/<id>/` | 传感器系 `cloud.pcd` 和对应的 `pose.yaml` |
| `maps/<session>/trajectory_lidar_ns.txt` | 收尾后的雷达位姿，依次为纳秒时间戳、xyz、四元数 xyzw |
| `results/<session>_traj_est.txt` | 前端全频底盘里程计，TUM 格式，时间单位为秒 |
| `results/<session>_traj_est_slam.txt` | 建图模式的后端关键帧底盘轨迹 |
| `results/<session>_traj_est_map.txt` | 定位模式的全局底盘轨迹 |

新归档在加载时使用记录的清障和输出阈值，缺少这些字段的旧归档使用当前加载参数。需要在运行中保存快照时，从仓库根目录打开另一个终端，指定新的快照目录。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 service call /mapping/save_map my_nav2_interfaces/srv/MapFile "{path: '$PWD/maps/door_02_snapshot'}"
```

### RViz2 图层

固定坐标系为 `map`。只看最终点云时，在 Displays 面板仅勾选 **Global 3D Map**。查看动态物体时打开 **Dynamic Obstacles** 和 **Dynamic Tracks**。[RViz2 配置](src/my_m2dgr_bringup/rviz/m2dgr_3d.rviz)

| 话题 | 显示内容 |
|---|---|
| `/mapping/map` | 按 Z 高度着色的全局三维地图 |
| `/mapping/trajectory`、`/mapping/loop_edges` | 雷达轨迹和已接受的回环约束 |
| `/dynamic_points`、`/dynamic_markers`、`/static_points` | 当前动态点、跟踪框和可选的静态扫描 |
| `/m2dgr/gt_path` | 参考轨迹。带杆臂的 M2DGR 真值需要积累足够运动后才显示 |

### 轨迹评测

提供匹配的真值文件后，评测节点会输出 `[M2DGR Eval Final]`。评价前端精度查看 `Open-Loop /odom`。比较回环前后的变化查看 `Same keyframes`，两条轨迹使用相同时间戳，分别进行固定尺度 SE(3) 对齐。[评测实现](src/my_m2dgr_bringup/scripts/m2dgr_gt_eval.py)

- `door_02.txt` 的 Leica 真值按北、东、高顺序记录棱镜位置。评测器将其转换为 ENU，并将估计的底盘位姿换算到棱镜参考点。
- `gate_01.txt` 的 RTK/INS 位置由 ECEF 转为局部 ENU，再根据 `rtk_reference` 补偿对应杆臂。保留原始序列文件名，便于评测器识别真值格式。
- KITTI 07 下载脚本直接生成底盘参考点的 TUM 真值。可使用下列命令额外检查全频里程计，将估计轨迹路径替换为本次实际输出。

```bash
python3 -m pip install --user evo
evo_ape tum gt/kitti_07.txt results/kitti_07_ros2_traj_est.txt -a -p
```

M2DGR 的正式评测使用工程内置的坐标转换、杆臂补偿和真值插值。若使用外部工具复核，请先统一两条轨迹的坐标轴、参考点与采样时刻。

## 历史地图定位

在 `config/launch.json` 中将 `bag` 设为待定位的序列，`load_path` 指向已有地图，运行 `./run_m2dgr.sh`。定位模式只读历史地图，关闭关键帧归档和在线回环优化。也可以用下面的命令逐次覆盖配置。

```bash
# 首次建图时保持 load_path 为空。播放结束后按 Ctrl+C，记下终端打印的实际归档路径。
./run_m2dgr.sh bags/gate_01_ros2 frontend:=ieskf

# 将路径替换成上次完整建图生成的目录。程序等历史索引加载完成后再播放。
./run_m2dgr.sh bags/gate_01_ros2 frontend:=ieskf load_path:=maps/gate_01_ros2

# 从中途启动，新里程计从零开始，在整张历史地图上搜索位置
./run_m2dgr.sh bags/gate_01_ros2 frontend:=gicp start_offset:=60 load_path:=maps/gate_01_ros2
```

| 历史数据 | 初始化流程 |
|---|---|
| 含 `session.yaml` 与 `keyframes/` 的归档 | 用归档位姿重新投影点云，加载关键帧索引。早期版本标为 `odom` 的历史坐标保留数值并发布在 `map` |
| 含 `metadata.yaml`、`map.pcd` 与关键帧的快照 | 直接显示保存的点云，使用关键帧全局搜索。传入快照里的 `map.pcd` 也会读取整份快照 |
| 独立 PCD 或无关键帧的快照 | 在 RViz2 的 `2D Pose Estimate` 上点选底盘位置并拖出车头朝向。可向 `/initialpose` 发送 `map` 系底盘三维初值。需接近真实位置并通过 GICP 验证 |

也可以在运行中切到只读定位。先保存需要保留的建图结果，然后在已加载 ROS 工作区的终端执行以下命令。加载失败会保留原会话，成功只代表地图已就绪。重新建图需重启。

```bash
ros2 service call /mapping/load_map my_nav2_interfaces/srv/MapFile "{path: '$PWD/maps/gate_01_ros2'}"
ros2 topic echo /localization/status --once --qos-durability transient_local
ros2 run tf2_ros tf2_echo map base_footprint
```

### 定位与 TF

- 定位器在全部历史关键帧上比较 Scan Context，估计候选位置与朝向，用邻近关键帧子地图进行 GICP 验证。默认连续两帧通过后开始跟踪，随后用里程计预测和地图配准更新位置。[MapLocalizer 实现](src/my_nav2_mapping/src/map_localizer.cpp)
- `/localization/status` 从 `searching` 进入 `verifying` 和 `tracking`。少量匹配失败时 `degraded` 暂用最近一次校正。连续失败 3 次，或里程计继续前进而有效配准过期 2 秒，停止广播新全局位姿并重新搜索。纯 PCD 会等待 `waiting_for_initialpose`。全局校正通过验证后开始发布 `map → odom`。TF 缓冲区可能仍保留之前的数据，请同时检查状态与时间戳。
- 前端发布 `odom → base_footprint`，两段静态外参连接 `base_footprint → imu_link → velodyne`。只有 `cloud_mapper` 发布 `map → odom`。建图时使用位姿图校正，定位时采用同一雷达时间戳的 `T_map_odom = T_map_lidar × inverse(T_odom_lidar)`，并随每帧 `/odom` 更新时间戳。静止时前端通过 `/frontend/localization_scan` 补充观测，不进入建图归档。
- RViz2 固定坐标系为 `map`，白线 `/mapping/trajectory` 在定位模式下只画本次配准成功的雷达轨迹。底盘全局位姿为 `/localization/pose`（`geometry_msgs/PoseStamped`）。`*_traj_est.txt` 保留原始里程计，`*_traj_est_map.txt` 记录定位模式下的全局底盘轨迹。

### 同一录制序列复测

用 `gate_01` 的 296 帧 IESKF 历史归档回放验证。IESKF 从头启动得到 1,713 个全局位姿，采用 GNSS 天线参考点假设、经固定尺度 SE(3) 对齐的三维 ATE RMSE 约 8.6 cm。GICP 从第 60 秒开始，约 0.50 秒后完成定位。直接比较 200 个时间戳相差小于 1 ms 的历史底盘位姿，未经轨迹对齐的三维位置差 RMSE 为 6.55 cm。本次复用同一录制序列，衡量历史地图坐标的一致性。跨时段定位精度仍需单独测试。

## 系统架构

```mermaid
flowchart TD
    L["雷达点云"] --> F["前端 GICP 或 IESKF"]
    I["IMU"] --> F
    L --> D["动静分离与多帧跟踪"]
    D -->|动态目标包络| F
    F -->|里程计| E["轨迹评测"]
    GT["数据集真值"] --> E
    F -->|关键帧| B["建图与关键帧归档"]
    B --> P["Scan Context + GICP 回环验证"]
    P -->|通过验证| O["SE(3) 位姿图优化"]
    B --> M["体素融合与自适应有限回波清障"]
    O -->|修正历史位姿| M
    B -->|关键帧轨迹| E
    M --> V["全局点云与地图快照"]
    H["历史归档或地图快照"] --> R["只读全局定位"]
    F -->|当前扫描与里程计| R
```

### 前端与动态过滤

- **GICP** 使用陀螺仪旋转预测和逐点旋转补偿，将当前帧与有界关键帧子地图配准。保留地面点提供垂向约束，并按帧间时间检查平移、旋转和 Z 方向跳变。[前端实现](src/my_nav2_frontend/src/gicp_frontend.cpp)
- **IESKF** 使用陀螺仪和加速度计传播状态，将点到局部平面的残差直接用于迭代更新，联合估计位置、姿态、速度及两类 IMU 零偏。[惯性滤波器](src/my_nav2_frontend/src/lio_filter.cpp) · [平面匹配](src/my_nav2_frontend/src/plane_matcher.cpp)
- **动态过滤** 利用历史自由空间、二维网格聚类和多帧速度跟踪估计目标区域。`dynamic_point_filter` 查询 `odom → velodyne`，向前端发布 `/dynamic_clusters`。前端写入局部子图和建图关键帧时过滤这些区域内的动态点。[动静分离实现](src/my_nav2_costmap/src/static_dynamic_filter.cpp)

<details>
<summary>展开 IESKF 的状态传播、去畸变、几何残差与断流恢复</summary>

1. [LioFilter](src/my_nav2_frontend/src/lio_filter.cpp) 在首帧雷达坐标系维护 IMU 位姿、速度和两类三轴零偏。M2DGR 公共配置的初始静止窗口使用 150 条 IMU 样本，估计陀螺仪零偏、重力方向和沿重力轴的加速度偏差。静止时倾角与横向加速度偏差无法独立辨识。重力向量与外参随后固定。
2. 按雷达时间戳插值 IMU 边界样本，中点积分角速度和比力，同步传播 15×15 协方差。对 M2DGR 以点云帧头为基准的有符号相对点时间，使用帧内轨迹补偿平移、旋转与雷达杆臂。
3. [PlaneMatcher](src/my_nav2_frontend/src/plane_matcher.cpp) 每轮从历史关键帧子地图重新找 8 个近邻，按平面厚度、切向支撑范围和残差门限筛选。设 `q = T_imu_lidar · p_lidar`，平面单位法向为 `n`，中心为 `c`。单点残差为 `r = nᵀ(Rq + p − c)`。对右扰动误差 `[δp, δθ, δv, δbg, δba]`，局部雅可比为 `[nᵀ, (q × Rᵀn)ᵀ, 0, 0, 0]`。
4. 每次迭代在线性化点累加各点的 `HᵀWH` 与 `HᵀWr`，拉回同一预测先验的切空间求解。位置、姿态与速度、零偏之间的交叉协方差使几何观测能够修正整个状态。同一帧只更新一次后验协方差，经过运动门控再提交状态和关键帧。观测不足或跳变时保留上一接受帧。
5. 当 IMU 样本间隔超过 200 ms，或缓存已淘汰上次接受状态附近的样本时，暂停惯性积分。重新获得至少 50 ms 连续样本后，保留原坐标系、重力和零偏，使用最多 0.5 s 的恒速外推作为初值。开启逐点去畸变时，整帧扫描仍须有完整的 IMU 覆盖。只有通过局部点面匹配和运动门控才恢复发布，日志中可查找 `IESKF recovered`。断流期间位移过大或缺少可匹配平面时，恢复可能失败。

</details>

### 回环与全局地图

1. 在 XY 平面按半径召回候选帧，用 20 × 60 的 Scan Context 描述子估计相似度和偏航初值。对候选局部子图做 GICP 配准，通过内点率、RMSE 和倾角门限筛选回环。[回环检测](src/my_nav2_mapping/src/loop_closure_detector.cpp)
2. 位姿图联合优化相邻里程计边和回环边，使用 Eigen 稀疏 LDLT 分解、Levenberg–Marquardt 阻尼与 Huber 鲁棒核。优化结果通过收敛及残差检查后提交。[位姿图优化](src/my_nav2_mapping/src/pose_graph_optimizer.cpp)
3. 按优化后的历史位姿重放关键帧，重建全局体素地图并更新 `map → odom`。M2DGR、KITTI 默认体素边长分别为 5 cm 和 15 cm。地图重建和归档加载复用同一套清障逻辑。[建图会话](src/my_nav2_mapping/src/mapping_session.cpp)

<details>
<summary>仓库结构与 ROS 2 功能包</summary>

```text
.
├── src/
│   ├── my_nav2_interfaces/   # MappingKeyframe 消息、MapFile 快照服务
│   ├── my_nav2_frontend/     # GICP、点面 IESKF、IMU 去畸变、关键帧子图
│   ├── my_nav2_mapping/      # 三维体素建图、回环优化、归档与只读全局定位、map → odom
│   ├── my_nav2_costmap/      # StaticDynamicFilter 源头动静分离节点
│   └── my_m2dgr_bringup/     # M2DGR / KITTI 回放 launch、参数、RViz、转包与评测脚本
├── config/
│   └── launch.json           # 统一启动配置文件（支持 // 注释。修改后直接 ./run_m2dgr.sh 生效）
├── convert_bag.sh            # M2DGR ROS 1 .bag → ROS 2 bag（剥离相机，只保留雷达与 IMU）
├── run_m2dgr.sh              # 一键编译、读 config/launch.json 回放、建图、可视化与精度评测
├── gt/                       # 仅自带合成测试真值。M2DGR / KITTI 官方真值不入库
├── bags/                     # 本地 ROS 2 bag，不入库
├── maps/                     # 关键帧与三维地图归档，不入库
└── results/                  # 轨迹与评测输出（仓库收录 door_02 基线图、指标和 KITTI 07 回环图）
```

</details>

## 实车验证结果

[gate_01 前端调参与回环](#m2dgr-gate_01) · [door_02 坡道与去畸变](#m2dgr-door_02) · [KITTI 07 城市回环](#kitti-odometry-07)

ATE 按原始时间戳匹配真值，经固定尺度 SE(3) 对齐后计算位置误差。前端比较取共同的雷达时间戳，回环比较取共同的关键帧。真值只参与评测和离线选参。

### M2DGR gate_01

该序列包含 1,722 帧激光点云和 24,545 条 IMU 数据，时长 172.5 s。下表为前端调参实验，统计 1,711 个共同时间戳。两种参考点假设会改变前端的三维 RMSE 排名，报告结果时需注明 `rtk_reference`。

| 前端 | Xsens 原点三维 RMSE | GNSS 天线原点三维 RMSE | Xsens 最大误差 | Xsens 1 s 位置增量 RMSE |
|---|---:|---:|---:|---:|
| 原 GICP | 27.82 cm | 9.91 cm | 61.64 cm | 11.94 cm |
| 原 IESKF | 29.48 cm | 8.90 cm | 47.49 cm | 9.21 cm |
| 调参后 IESKF（1 倍速确认） | 28.76 cm | 8.64 cm | 46.80 cm | 9.16 cm |

采用 GNSS 天线参考点假设，另一次回环实验在 310 个相同关键帧上得到以下结果。两个后端各接受 11 条回环约束。

| 同一组关键帧 | 三维 RMSE | 水平 RMSE | 垂直 RMSE | P95 | 最大误差 | 末关键帧误差 |
|---|---:|---:|---:|---:|---:|---:|
| 前端 | 9.034 cm | 8.371 cm | 3.397 cm | 14.241 cm | 24.479 cm | 9.259 cm |
| 原闭环 | 8.917 cm | 8.251 cm | 3.382 cm | 13.631 cm | 25.042 cm | 8.599 cm |
| 调参后闭环 | 8.815 cm | 8.145 cm | 3.371 cm | 13.458 cm | 24.650 cm | 9.093 cm |

<details>
<summary>展开参考点选择、初始化样本数、参数筛选及跨序列验证</summary>

官方真值以 WGS84 ECEF 保存位置，评测节点先转换到局部 ENU，再依据 [官方外参](https://github.com/SJTU-ViSYS/M2DGR/blob/main/calibration_results.txt) 补偿底盘至参考点的杆臂。数据发布方确认真值来自 Xsens MTi-680G RTK/INS，但未在 [真值参考系问题](https://github.com/SJTU-ViSYS/M2DGR/issues/23) 中明确说明位置输出所采用的实际杆臂配置。因此默认按 Xsens IMU 原点评估，同时给出天线原点的敏感性结果。两种假设使整体 ATE 的排名发生变化。

#### IMU 初始化

官方 RTK/INS 真值包含 18,084 个位姿。两种前端各以 1 倍速全程回放，IMU 和逐点去畸变均开启。对四组开环 `/odom` 的 1,711 个共同雷达帧按原始时间戳插值匹配真值，并分别做固定尺度 SE(3) 刚体对齐。

| 前端 / IMU 初始化样本 | Xsens 原点三维 RMSE | GNSS 天线原点三维 RMSE | Xsens 原点最大误差 | Xsens 原点 1 s 位置增量 RMSE | 输出帧数 |
|---|---:|---:|---:|---:|---:|
| GICP / 150（基线） | 27.82 cm | 9.91 cm | 61.64 cm | 11.94 cm | 1,722 |
| IESKF / 150 | 29.48 cm | 8.90 cm | 47.49 cm | 9.21 cm | 1,711 |
| GICP / 50 | 27.85 cm | 9.42 cm | 66.40 cm | 11.02 cm | 1,722 |
| IESKF / 50 | 29.46 cm | 8.88 cm | 47.36 cm | 9.20 cm | 1,718 |

IESKF 的两种初始化均在完成初始化后连续输出至序列最后一帧。150 样本约 1.1 s 才完成初始化，50 样本约 0.4 s，最终三维 RMSE 接近。以当前 150 样本基线比较，IESKF 的最大误差与约 1 s 的位置增量误差更小。两种参考点均显示这个趋势。

全序列的逐点时间范围为 −105.87 ms 至 +0.643 ms，1,721 帧扫描完整处于 IMU 时间范围内。原始 IMU 角速度积分与 RTK/INS 姿态增量对照时，最小角增量误差对应约 +55 ms 的真值查询时间偏移，正式指标采用零时间偏移。

#### IESKF 全序列调参（2026-12-19）

使用 `gate_01` 筛选 27 组参数，全程开启逐点去畸变。筛选以 1.25–1.35 倍速回放，保持开环前端和动态点筛选开启，关闭后端回环优化以降低计算开销。26 组完整输出初始化后的雷达帧，过密局部地图的一组存在缺帧。选型依据是两种 RTK/INS 参考点假设下，相对于原 GICP 的最大 RMSE 比值，统一采用原始时间戳与 1,711 个共同帧。最终参数通过正常 `./run_m2dgr.sh frontend:=ieskf deskew:=true` 入口以 1 倍速、开启回环复测。

最终预设 [gate_01_ieskf.yaml](src/my_m2dgr_bringup/config/gate_01_ieskf.yaml) 使用 50 个 IMU 初始化样本、35 m 配准范围、0.10 m 点面残差门限、1.0 m 邻域半径，前端最多缓存 400 个历史关键帧，每次局部子地图选择最多 12 个关键帧、15 m 半径。1 倍速确认输出 1,718 帧，覆盖初始化后的所有雷达帧。同期复测的 GICP 因单帧平移跳变而拒绝一次更新，共输出 1,721 帧。双方在 1,710 个共同帧上的 RMSE 分别为 Xsens 原点 28.04 / 28.76 cm，GNSS 天线原点 9.61 / 8.64 cm。

以相同的 150 样本静止初始化将筛选出的几何参数应用到独立的 `door_02` 序列，在 1,260 个共同帧上的 Leica 棱镜三维 RMSE 由 7.60 cm 增至 8.22 cm，Z RMSE 由 1.00 cm 降至 0.61 cm。因此 `gate_01` 的专用 IESKF 预设按数据集加载，`door_02` 继续作为参数泛化验证序列。

</details>

<details>
<summary>展开回环实验命令、约束权重与求解器参数</summary>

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

本次采用 GNSS 天线参考点假设，1 倍速完整回放，逐点去畸变开启。全频 1,718 帧里程计三维 RMSE 为 8.630 cm。上方回环对照表统一取此次回放的 310 个关键帧，原参数使用记录的原始雷达位姿和点云重跑后端。调参后的在线结果与同输入离线重放结果一致。

两组优化均收敛，累计迭代次数从 85 降至 68。原参数单次迭代次数为 7 到 9，低于 25 次上限。原参数在每次优化开始时的最大回环加权残差约 0.39，低于 Huber 阈值 2。调参后关键帧三维 RMSE 比原闭环降低 1.14%，末关键帧误差增加约 0.49 cm。这是调参序列内的对照，跨场景效果还需独立验证。

</details>

### M2DGR door_02

这条 127 s 的序列包含室外坡道和建筑入口，共 1,271 帧点云、18,271 条 IMU 数据。下表是两种前端在 1 倍速回放时的同时间戳对照，取 1,259 个共同的底盘位姿，换算至 Leica 棱镜参考点。

| 前端 | 三维 RMSE | 水平 RMSE | 高度 RMSE | 三维误差 P95 |
|---|---:|---:|---:|---:|
| GICP + 陀螺仪辅助 | 6.30 cm | 6.04 cm | 1.81 cm | 9.88 cm |
| 点面 IESKF | 7.57 cm | 7.54 cm | 0.68 cm | 12.34 cm |

GICP 输出 1,270 帧，有 1 帧未收敛。IESKF 静止初始化等待了 11 帧，随后连续输出 1,260 帧。此次 IESKF 高度误差较小，水平和三维误差较大，保留 GICP 为默认前端。

2026-12-21 使用 IESKF、150 条 IMU 初始化样本、逐点去畸变、源头动态过滤与有限回波清障进行独立复测。1,260 帧里程计的三维 ATE RMSE 为 **7.59 cm**，146 个关键帧全部归档，最终地图含 674,763 个点。此次未接受回环约束，前后端在同一批关键帧上的 RMSE 均为 8.16 cm。

#### 后端动态清障升级与同输入对照（2026-12-21）

建图后端现已由 `FiniteReturns`（命中 4 帧锁死）默认升级为 `AdaptiveFiniteReturns`（精确射线-AABB 复验 + 半静态有效命中封顶 `cap=5`，久停后离开累计 6 次精确穿透即清，未扫到时不重置，重命中才清零）。以下在固定相同输入点云与位姿下汇总纯后端清障对比（完整 50 帧半静态消融与 DUFOMap 对比细节见 [dynamic-voxel-mapping](https://github.com/hxfhxy/dynamic-voxel-mapping)）：

| 序列 / 模式 | 全图残影 (降幅) | 门口 / 车道残余 | 静态 / 地面保留 | 纯计算耗时 | 峰值内存 |
|---|---:|---:|---:|---:|---:|
| `door_02` 146 帧未过滤 · `Disabled` (0.05 m) | 5,067 (0.0%) | 1,119 | 98.20% / 99.67% | 1.14 s | — |
| `door_02` 146 帧未过滤 · `FiniteReturns` (0.05 m) | 1,148 (-77.3%) | 218 | 97.74% / 99.45% | 6.55 s | 191 MB |
| **`door_02` 146 帧未过滤 · `AdaptiveFiniteReturns` (`cap=5`, 0.05 m)** | **1,026 (-79.8%)** | **127** | **97.66% / 99.43%** | 8.07 s | **195 MB** |
| `door_02` 146 帧未过滤 · `DUFOMap` 同边长 0.05 m（离线多线程） | 1,010 (-80.1%) | 162 | 97.63% / 99.17% | 4.57 s | 922 MB |
| `door_02` 146 帧未过滤 · `DUFOMap` 官方默认 0.10 m（离线多线程） | 517 (-89.8%) | 22 | 96.19% / 98.33% | 2.03 s | 462 MB |
| **`gate_01` 310 帧广场 · `AdaptiveFiniteReturns` (`cap=5`, 0.08 m)** | 广场清 29,634 点 | **1,372** *(原 10,778)* | **地面 99.89%** | **6.19 s** | **162 MB** |
| `gate_01` 310 帧广场 · `DUFOMap` 0.10 m / 0.08 m（离线多线程） | 广场清 28,995 / 33,246 点 | 1,552 / 1,649 | 地面 99.66% / 99.73% | 7.24 / 9.00 s | 640 / 796 MB |

<details>
<summary>展开首页历史 GICP 基线与早期版本的完整轨迹对比</summary>

| 版本 | 体素边长 | GICP 未收敛 | 最大单帧 \|dz\| | 轨迹长（GT 55.90 m） | 关键帧 / 体素数 | 3D ATE RMSE |
|---|---:|---:|---:|---:|---:|---:|
| 早期基线（升级前对照） | `0.15 m` | 13 帧 | 43.52 cm | 61.19 m | 91 / 30.5 万 | 10.15 cm（ENU 棱镜口径） |
| **2026-12-15 GICP（保留地面 + Z 门控 + 去重影）** | **`0.05 m`** | **1 帧** | **6.42 cm** | **56.88 m** | **145 / 124.4 万** | **6.73 cm**（XY 5.99 / Z 3.07 cm，P95 10.4 cm，Max 18.3 cm） |

首页的 6.73 cm 使用历史 GICP 回放中可匹配的 1,257 个位置。上方 6.30 cm 来自另一次回放中两个前端共有的 1,259 个位置。[历史指标](results/door_02_metrics.json) · [逐帧数据](results/door_02_position_errors.csv)

</details>

<details>
<summary>展开 IESKF 参数敏感性、时间同步与去畸变实验</summary>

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

离线将 Leica 真值查询时间平移约 +165 ms 时，原 IESKF 的拟合误差降到 3.66 cm，而关闭去畸变时对应的最小拟合误差为 4.26 cm（+105 ms）。这组偏移由本序列误差搜索得到，仅用于时间敏感性诊断。正式评测保持原始时间戳，默认仍开启逐点去畸变。两组配准的 IMU 角速度积分对照也支持保留去畸变设置。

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

</details>

### KITTI Odometry 07

这条城市街区路线约 695 m，时长 115 s，包含 1,101 帧 HDL-64E 点云和 11,532 条 IMU 数据。历史回放使用 GICP 前端并接受了两条回环约束，分别连接关键帧 365 → 3 和 375 → 0。

**在相同的 382 个关键帧上**，回环优化后，三维 RMSE 下降约 31.1%。主要改善来自高度方向，水平 RMSE 增加约 3.3 cm。

| 轨迹 | 三维 RMSE | 水平 RMSE | 垂直 RMSE | 三维 P95 | 最大三维误差 | 首末位移误差 |
|---|---:|---:|---:|---:|---:|---:|
| 前端里程计 | 0.699 m | 0.383 m | 0.585 m | 1.172 m | 1.222 m | 2.014 m |
| 回环优化后 | **0.482 m** | 0.416 m | **0.243 m** | 0.763 m | 0.963 m | **0.053 m** |

这组数据由同次回放保存的 TUM 轨迹重新计算。以 `*_traj_est_slam.txt` 的时间戳筛选 `*_traj_est.txt`，匹配同一时刻的底盘真值，分别做固定尺度 SE(3) 对齐。首末位移误差单独使用原始轨迹计算，取估计位移向量与真值位移向量之差的模。最后一个关键帧对应的真值位置距起点约 9.44 m，表中的 5.3 cm 描述位移估计误差。

<p align="center">
  <img src="results/kitti_07_loop_closure.png" width="92%" alt="KITTI 07 Open-Loop vs Closed-Loop 3D SLAM" />
</p>

历史图中前端使用全部 1,101 帧，三维 RMSE 为 0.723 m，水平为 0.402 m，垂直为 0.601 m。图中后端使用 382 帧。比较优化前后的误差时请采用上表的相同关键帧。

## 测试

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon test --event-handlers console_direct+
colcon test-result --verbose
```

测试覆盖前端配准、惯性传播与去畸变、IMU 断流恢复、动态点过滤、关键帧队列、体素清障（含 50 帧半静态停留与线束间隙回归）、回环与位姿图优化、地图归档和重定位，还包括启动配置解析与轨迹评测。2026-12-21 的主工程验证通过全部 14 个 CTest 测试目标，`colcon test-result` 汇总为 65 条测试记录。

## 已知限制

- 当前工作流使用实车 rosbag 离线回放。真值和原始数据由使用者从数据集获取，仓库提供合成测试包生成脚本。
- IESKF 的初始化方式取决于场景。IMU 断流且缺少可匹配平面时，惯性预测恢复可能失败。滤波协方差采用固定局部地图假设，全局地图漂移需另外评估。
- 回环候选按水平距离筛选，水平漂移超出搜索半径时可能漏检。场景对称、几何退化和重访角度也会影响几何验证。
- 在线动态清障对半静态目标采用有界命中封顶（`cap=5`，离开后累计 6 次精确射线穿透清除），但全程未移动的物体、移走后缺少背景有限回波或超出清障半径的区域，以及未再重访的区域仍会保留残影。

## 许可与致谢

代码采用 [MIT License](LICENSE)。项目从 [personal_nav2_robot](https://github.com/hxfhxy/personal_nav2_robot) 的感知、里程计和建图模块发展而来，配准使用 [small_gicp](https://github.com/koide3/small_gicp)，动静分离思路参考 [Dynablox](https://github.com/ethz-asl/dynablox)。

实车数据的使用和引用遵循各数据集的许可要求。[SJTU-ViSYS/M2DGR](https://github.com/SJTU-ViSYS/M2DGR) · [KITTI Odometry](https://www.cvlibs.net/datasets/kitti/eval_odometry.php)
