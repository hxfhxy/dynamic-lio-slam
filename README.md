# m2dgr-lio-mapping

把 `personal_nav2_robot` 里的感知 / 里程计 / 动态过滤 / 三维建图模块移植到 **SJTU-ViSYS M2DGR** 实车数据集上，用 ROS 2 bag 回放真实 Velodyne VLP-32C 点云、Handsfree A9 IMU 和官方 TUM 真值，验证**陀螺仪辅助松耦合 3D LiDAR-IMU 前端**、帧到局部子地图 GICP 配准、在线动静分离与去重影、三维稀疏体素建图和轨迹精度。

这是**数据集回放工程**，不是 Gazebo 仿真仓库，也**不包含 M2DGR 原始 bag 和官方真值**。数据集与官方真值请从 SJTU-ViSYS 官方仓库自行下载。

---

## 主要功能

- **GICP 帧到局部子地图里程计**：关键帧管理、局部子图配准、保留地面点约束 6-DoF 垂向自由度、带 Z 向跳变门控与恒速初值预测
- **IMU 实用化处理**：静止段陀螺仪零偏标定、帧间旋转预测、Velodyne 逐点运动去畸变（不做加速度积分）
- **6-DoF / 平面模式切换**：室外用完整 SE(3)，室内平地可切 SE(2)
- **在线动态去重影**：源头 `StaticDynamicFilter` 动静点云分离（基于 Dynablox 腐蚀自由空间一致性与多帧速度跟踪）+ 建图端球面可见性动态体素在线清理 + `min_voxel_points` 孤立飞点过滤
- **三维稀疏体素建图与可视化**：关键帧点云归档、PCD 快照、地图保存 / 加载服务；RViz 使用 1 px 半透明固定色带与 3D Orbit 视角
- **TUM 格式轨迹输出**：配合官方真值实时计算 SE(3) 对齐后的位置 ATE RMSE，也可用 `evo` 离线评测

---

## 仓库结构

```text
.
├── src/
│   ├── my_nav2_interfaces/   # MappingKeyframe 消息、MapFile 服务
│   ├── my_nav2_frontend/     # GICP 前端、IMU 陀螺仪去畸变、关键帧子图、6-DoF/平面位姿
│   ├── my_nav2_mapping/      # 三维体素建图、在线动态体素清理、PCD/快照保存与加载
│   ├── my_nav2_costmap/      # StaticDynamicFilter 源头动静分离（保留的 TemporalVoxelLayer 插件回放时不启动）
│   └── my_m2dgr_bringup/     # M2DGR 回放 launch、配置、RViz、转换与评测脚本
├── convert_bag.sh            # ROS 1 .bag → ROS 2 bag，只保留雷达和 IMU
├── run_m2dgr.sh              # 一键编译、回放、建图、评测
├── gt/                       # TUM 格式真值；仅自带合成验证真值，官方真值需自行下载（不入库）
├── bags/                     # 转换后的 ROS 2 bag，不入库
├── maps/                     # 地图归档目录，不入库
└── results/                  # 轨迹与评测输出，默认不入库（仅保留少量示例基线图/指标）
```

**仓库不包含**：M2DGR 原始 bag、转换后的 bag、官方真值 `gt/*.txt`、PCD 地图归档、`build/`、`install/`、`log/`。数据集使用请遵循 [M2DGR 官方仓库](https://github.com/SJTU-ViSYS/M2DGR) 的许可与引用要求。

---

## 环境

- Ubuntu 22.04 + ROS 2 Humble
- 系统与 ROS 依赖：

```bash
sudo apt install \
  ros-humble-nav2-costmap-2d ros-humble-nav2-util \
  ros-humble-pcl-conversions ros-humble-tf2-eigen \
  ros-humble-pluginlib ros-humble-rviz2 ros-humble-rosbag2 \
  libpcl-dev libeigen3-dev libusb-1.0-0-dev
```

- Python 转换工具：`pip install --user rosbags`
- 可选离线评测工具：`pip install --user evo`

`small_gicp v1.0.0` 由 CMake FetchContent 在首次编译时下载，前端保持 Release 优化构建。

---

## 快速开始：内置合成验证包

不需要下载数据集，先跑通完整链路：

```bash
git clone https://github.com/hxfhxy/m2dgr-lio-mapping.git
cd m2dgr-lio-mapping

source /opt/ros/humble/setup.bash
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash

./run_m2dgr.sh
```

`run_m2dgr.sh` 在无位置参数时会优先检查本地是否已有 `bags/door_02_ros2`；若不存在，则自动生成合成验证包 `bags/m2dgr_smoke_test` 和配套真值，然后启动回放、RViz 和精度评测。

无界面运行：

```bash
./run_m2dgr.sh rviz:=false
```

---

## 使用真实 M2DGR 序列

### 1. 下载数据与真值

到 [SJTU-ViSYS/M2DGR](https://github.com/SJTU-ViSYS/M2DGR) 下载 `.bag` 和对应 `gt/*.txt`，把官方真值放到本仓库 `gt/`（已被 `.gitignore` 忽略，不会被提交）。

常用 M2DGR 测试序列：

- `door_02.bag`：室外进楼，本工程实测序列
- `gate_01.bag`：室外校门环路
- `walk_01.bag`：室外园区往返
- `hall_01.bag` / `hall_02.bag`：室内大厅，含真实行人

### 2. 转换 ROS 1 bag

脚本会删掉相机等无关 topic，只保留 `/velodyne_points` 和 `/handsfree/imu`：

```bash
./convert_bag.sh /path/to/door_02.bag bags/door_02_ros2

# 只截取前 120 秒
./convert_bag.sh /path/to/gate_01.bag bags/gate_01_120s --duration 120
```

### 3. 回放与评测

```bash
# 室外，完整 6-DoF
./run_m2dgr.sh bags/door_02_ros2 gt/door_02.txt

# 室内平地，启用 SE(2) 约束
./run_m2dgr.sh bags/hall_01_ros2 gt/hall_01.txt planar:=true

# 加速回放
./run_m2dgr.sh bags/gate_01_ros2 gt/gate_01.txt rate:=1.5

# 消融实验：关 IMU / 关去畸变 / 关动静分离
./run_m2dgr.sh bags/door_02_ros2 gt/door_02.txt use_imu:=false deskew:=false dynamic_filter:=false
```

### 4. 常用参数

`run_m2dgr.sh` 的前两个位置参数是 bag 路径和真值路径，后续用 `key:=value`：

| 参数 | 默认 | 说明 |
|---|---:|---|
| `rate` | `1.0` | bag 回放倍速 |
| `planar` | `false` | `true` 强制平面 SE(2) 位姿 |
| `use_imu` | `true` | 使用 IMU 旋转预测 |
| `deskew` | `true` | Velodyne 逐点 IMU 去畸变 |
| `dynamic_filter` | `true` | 源头动静点云分离 |
| `rviz` | `true` | 是否启动 RViz |
| `points_topic` | `/velodyne_points` | 点云话题 |
| `imu_topic` | `/handsfree/imu` | IMU 话题 |

完整 launch 参数见 `src/my_m2dgr_bringup/launch/m2dgr_replay.launch.py`。

---

## 输出

- 轨迹：`results/<session>_traj_est.txt`（默认 `<bag_name>`，同名已存在时附加时间戳），标准 TUM 格式
- 三维地图归档：`maps/<session>/`
- RViz（`m2dgr_3d.rviz`）默认显示：`/mapping/map`（全局三维地图）、`/mapping/trajectory`（估计轨迹）、`/m2dgr/gt_path`（官方真值轨迹）、`/dynamic_points` 与 `/dynamic_markers`（动态障碍点与跟踪框），另可按需勾选 `/static_points`
- 保存 PCD 快照：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 service call /mapping/save_map my_nav2_interfaces/srv/MapFile \
  "{path: 'maps/door_02_snapshot'}"
```

离线评测：

```bash
evo_ape tum gt/door_02.txt results/door_02_ros2_traj_est.txt -a -p
```

---

## 示例结果：door_02

127 秒实车序列 `door_02`（1,271 帧 Velodyne VLP-32C 点云、18,271 条 IMU）：

- **当前版本实测**（`0.05 m` 体素 + 保留地面点参与 6-DoF 配准 + 垂向 Z 跳变门控 + 6-DoF 动态过滤与可见性去重影）：
  - GICP 未收敛由早期基线的 13 帧降至 **1 帧**
  - 单帧最大垂向跳变由 43.5 cm 降至 **6.4 cm**，关键帧无 >8 cm 错层
  - 估计轨迹总长 **56.88 m**（GT 55.90 m），累积 145 个关键帧、约 124 万稠密体素
  - 在校正 Leica 棱镜杆臂与坐标系朝向口径后，3D 位置 ATE RMSE 为 **6.73 cm**（XY 6.05 cm / Z 2.95 cm）
- **基线留档预览**：仓库内 `results/door_02_cloud.png`、`results/door_02_trajectory.png`、`results/door_02_metrics.json` 和 `results/door_02_position_errors.csv` 为早期 `0.15 m` 体素基线留档（91 关键帧 / 30.5 万点 / 13 帧未收敛，原始 Leica 坐标直接 SE(3) 对齐下 3D ATE RMSE 30.6 cm、P95 51.0 cm）。

注：上述均为轨迹误差，不等同于地图几何误差。

---

## 已知限制

- 这是 **rosbag 离线回放**，不是实车实时闭环控制
- 前端为**陀螺仪辅助松耦合**（旋转预测与逐点去畸变），不做加速度积分 / 紧耦合预积分
- 没有回环检测和位姿图后端，长距离大环路运行会累积漂移
- 在线去重影（源头动静分离 + 球面可见性动态体素清理 + `min_voxel_points` 飞点过滤）针对常见移动目标；长时间静止后移走的大物体或无回环漂移造成的重影，若用于高精度先验定位地图仍需离线清理或后端优化
- 外参、地面过滤和动态分离参数针对 M2DGR 平台与园区 / 大厅场景，换平台需重新标定与调参

---

## 许可

本仓库代码使用 MIT License，详见 `LICENSE`。M2DGR 原始数据与官方真值均不包含在本仓库中，使用时请遵循官方仓库的许可与引用要求。

## 来源

- 数据集：[SJTU-ViSYS/M2DGR](https://github.com/SJTU-ViSYS/M2DGR)
- 前端 GICP：[small_gicp](https://github.com/koide3/small_gicp)
- 源头动静分离思路参考：[Dynablox](https://github.com/ethz-asl/dynablox)
