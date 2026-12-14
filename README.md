# m2dgr-lio-mapping

把 `personal_nav2_robot` 里的感知 / 定位 / 建图模块移植到 **SJTU-ViSYS M2DGR** 实车数据集上，用 ROS 2 bag 回放真实 Velodyne VLP-32C 点云、Handsfree A9 IMU 和官方 TUM 真值，验证 3D LiDAR-IMU 前端、帧到局部子地图配准、动态点云处理、三维建图和轨迹精度。

这是**数据集回放工程**，不是 Gazebo 仿真仓库，也不包含 M2DGR 原始数据。数据集请从官方仓库自行下载。

---

## 主要功能

- **GICP 帧到局部子地图里程计**：关键帧管理、局部子图配准、恒速预测初值
- **IMU 实用化处理**：静止段陀螺仪零偏标定、帧间旋转预测、Velodyne 逐点运动去畸变
- **6-DoF / 平面模式切换**：室外用完整 SE(3)，室内平地可切 SE(2)
- **源头动静点云分离**：在点云进入建图与代价地图前过滤动态物体
- **三维稀疏体素建图**：关键帧点云归档、PCD 快照、地图保存 / 加载服务
- **TUM 格式轨迹输出**：配合官方真值实时计算 SE(3) 对齐后的位置 ATE RMSE，也可用 `evo` 离线评测

---

## 仓库结构

```text
.
├── src/
│   ├── my_nav2_interfaces/   # MappingKeyframe 消息、MapFile 服务
│   ├── my_nav2_frontend/     # GICP 前端、IMU 去畸变、关键帧子图、6-DoF/平面位姿
│   ├── my_nav2_mapping/      # 三维体素建图、PCD/快照保存与加载
│   ├── my_nav2_costmap/      # StaticDynamicFilter 与 TemporalVoxelLayer
│   └── my_m2dgr_bringup/     # M2DGR 回放 launch、配置、RViz、转换与评测脚本
├── convert_bag.sh            # ROS 1 .bag → ROS 2 bag，只保留雷达和 IMU
├── run_m2dgr.sh              # 一键编译、回放、建图、评测
├── gt/                       # TUM 格式真值；官方真值需自行下载
├── bags/                     # 转换后的 ROS 2 bag，不入库
├── maps/                     # 地图归档目录，不入库
└── results/                  # 轨迹与评测输出，默认不入库
```

**仓库不包含**：M2DGR 原始 bag、转换后的 bag、PCD 地图归档、`build/`、`install/`、`log/`。这些都由脚本在本地生成。数据集使用请遵循 [M2DGR 官方仓库](https://github.com/SJTU-ViSYS/M2DGR) 的许可与引用要求。

---

## 环境

- Ubuntu 22.04
- ROS 2 Humble
- PCL、Eigen、OpenCV、tf2、`rosbag2`
- Python 包：`pip install --user rosbags`
- 可选评测工具：`pip install evo`

`small_gicp v1.0.0` 由 CMake FetchContent 在首次编译时下载，前端保持 Release 优化构建。

---

## 快速开始：内置合成验证包

不需要下载数据集，先跑通链路：

```bash
git clone https://github.com/hxfhxy/m2dgr-lio-mapping.git
cd m2dgr-lio-mapping

source /opt/ros/humble/setup.bash
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash

./run_m2dgr.sh
```

`run_m2dgr.sh` 在发现没有 ROS 2 bag 时会自动生成 `bags/m2dgr_smoke_test` 和对应的 TUM 真值，然后启动回放、RViz 和精度评测。

无界面运行：

```bash
./run_m2dgr.sh rviz:=false
```

---

## 使用真实 M2DGR 序列

### 1. 下载数据与真值

到 [SJTU-ViSYS/M2DGR](https://github.com/SJTU-ViSYS/M2DGR) 下载 `.bag` 和对应 `gt/*.txt`，把真值放到本仓库 `gt/`。

仓库 README 里提到的推荐序列：

- `gate_01.bag`：室外校门环路
- `walk_01.bag`：室外园区往返
- `hall_01.bag`：室内大厅，含真实行人
- `door_02.bag`：室外进楼，本工程已做过一次实测

### 2. 转换 ROS 1 bag

脚本会删掉相机等无关 topic，只保留 `/velodyne_points` 和 `/handsfree/imu`：

```bash
./convert_bag.sh /path/to/gate_01.bag bags/gate_01_ros2

# 只截取前 120 秒
./convert_bag.sh /path/to/gate_01.bag bags/gate_01_120s --duration 120
```

### 3. 回放与评测

```bash
# 室外，完整 6-DoF
./run_m2dgr.sh bags/gate_01_ros2 gt/gate_01.txt

# 室内平地，启用 SE(2) 约束
./run_m2dgr.sh bags/hall_01_ros2 gt/hall_01.txt planar:=true

# 加速回放
./run_m2dgr.sh bags/gate_01_ros2 gt/gate_01.txt rate:=1.5

# 消融实验：关 IMU / 关去畸变 / 关动静分离
./run_m2dgr.sh bags/gate_01_ros2 gt/gate_01.txt use_imu:=false deskew:=false dynamic_filter:=false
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

- 轨迹：`results/<bag_name>_traj_est.txt`，标准 TUM 格式
- 三维地图归档：`maps/<bag_name>_<timestamp>/`
- RViz 可看：`/odom`、`/frontend/local_submap`、`/mapping/map`、`/mapping/trajectory`
- 保存 PCD 快照：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 service call /mapping/save_map my_nav2_interfaces/srv/MapFile \
  "{path: 'maps/gate_01_snapshot'}"
```

离线评测：

```bash
evo_ape tum gt/gate_01.txt results/gate_01_ros2_traj_est.txt -a -p
```

---

## 示例结果：door_02

一次约 127 秒的 `door_02` 回放，使用 6-DoF 帧到局部子地图配准、IMU 旋转预测、逐点去畸变和动态体素清理：

- 接收 1,271 帧雷达、18,271 条 IMU
- SE(3) 对齐后三维位置 ATE RMSE：**30.6 cm**
- 95% 分位：**51.0 cm**
- 途中 13 帧 GICP 未收敛，其余 1,258 个位姿参与真值匹配

预览图见 `results/door_02_cloud.png` 和 `results/door_02_trajectory.png`。这是轨迹误差，不等同于地图几何误差。

---

## 已知限制

- 这是 **rosbag 离线回放**，不是实车实时闭环控制
- 前端使用 IMU 做旋转预测与去畸变，不做加速度积分
- 没有回环检测和位姿图后端，长时间运行会累积误差
- 地图中的动态残影没有在线删除机制；若要做先验定位地图，需要额外离线清理
- 地面过滤和动态分离参数针对 M2DGR 室外 / 室内平地场景，换平台需重新调参

---

## 许可

本仓库代码使用 MIT License，详见 `LICENSE`。M2DGR 数据集不包含在本仓库中，使用时请遵循官方仓库的许可与引用要求。

## 来源

- 数据集：[SJTU-ViSYS/M2DGR](https://github.com/SJTU-ViSYS/M2DGR)
- 前端 GICP：[small_gicp](https://github.com/koide3/small_gicp)
- 动态清理思路参考：[FreeDOM](https://github.com/LC-Robotics/FreeDOM)
