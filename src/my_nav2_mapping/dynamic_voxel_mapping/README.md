# Dynamic Voxel Mapping

A standalone C++17 voxel mapping and dynamic ghost-removal library extracted from the back end of the dynamic-lio-slam project. The library accepts sensor-frame XYZ clouds and their world poses. A deterministic ray-cast 3D scene demonstrates the effect of clearing dynamic returns while preserving static structure in regions with missing returns.

这是从原有 LiDAR-IMU SLAM 后端提取的三维体素建图和动态残影清理模块。库接口可以接收带位姿的 XYZ 点云序列，包括调用方读入的 PCD，也可以通过内置场景直接演示算法。独立演示使用已知位姿，便于单独衡量清障效果。

![三维点云清障对比演示](demo/preview.png)

## Run the demo / 运行演示

Dependencies on Ubuntu include a C++17 compiler, CMake, PCL, Eigen, pkg-config and Python 3. The interactive viewer uses a current Chromium or Firefox browser and works offline.

```bash
sudo apt install build-essential cmake libpcl-dev libeigen3-dev pkg-config python3
./run.sh
```

The script builds the library and demo, runs its regression test, generates the 72-keyframe courtyard scene, and writes an HTML replay and PCD files to a fresh directory under `output/`. Open the printed `index.html` directly in a browser. No internet connection or local web server is required.

- 播放、暂停和拖动时间滑块，观察行人及推车移动留下的点云残影。
- 拖动任一面板旋转三维点云，滚轮缩放，三个对照组共享相机。
- 点击标牌特写，观察静态标牌在传感器缺测后的保留效果。
- 通过 PCD 查看器打开三组最终地图和静态参考地图。

## Algorithm / 算法

1. Project each sensor scan into the global frame using its known pose and accumulate voxel centroids.
2. Rasterize the current scan into a 360 × 24 spherical depth image. Each cell stores the nearest measured range.
3. In a 0.45–10 m radial interval, compare candidate historical voxels against the current scan. Protect the sensor-relative ground estimate and recently matched voxels.
4. Accumulate free-space evidence when a finite measured return lies more than 0.25 m behind a historical voxel. Remove a voxel after at least two such observations and more clearance observations than keyframe hits. Voxels seen in four or more keyframes leave the transient candidate set.
5. Preserve unobserved directions. An empty depth cell contains no physical measurement and supplies no free-space evidence.

The spatially indexed candidates avoid a full global-map sweep for each observation. The three clearing modes support controlled comparison.

| Mode | Treatment of missing returns |
|---|---|
| Disabled | No temporal clearance |
| LegacyOpenSky | Historical mode allowing empty high-elevation cells to count as clearance |
| FiniteReturns (default) | Requires a finite measured return behind the historical voxel |

使用 `include/dynamic_voxel_mapping/voxel_map.hpp` 中的 `VoxelMap` 可直接把算法接入已有位姿和点云管线。它支持预检、增量融合和点云输出。原 SLAM 工程使用相同实现，开启清障时固定采用 `FiniteReturns`。

```cpp
#include "dynamic_voxel_mapping/voxel_map.hpp"

using namespace dynamic_voxel_mapping;
VoxelMap mapper({0.05, 2000000, ClearingMode::FiniteReturns});
mapper.addScan(sensor_cloud, world_from_sensor);
auto map_cloud = mapper.centroids(2);
```

The `world_from_sensor` pose is an Eigen::Isometry3d, and `sensor_cloud` is a PCL XYZ cloud. Keep a single leaf size and mode per instance. Integrate scans in time order. For a corrected trajectory, construct a fresh instance and replay the archived clouds at their corrected poses.

## Demo scene and results / 场景说明

The courtyard has walls, pillars, two pedestrians, a moving cart, a driveway and an elevated static sign. Each keyframe uses 32 vertical channels and a 0.5° horizontal angular step. Ray-box and ground intersections determine the nearest visible return, so objects occlude geometry behind them. Sensor poses are known, and the scene contains a controlled loss of returns around the sign after the first two frames. The scene is synthetic and deterministic, with no proprietary game or map assets.

The reference map uses the same ray directions and dropout pattern with dynamic objects removed. A map point farther than 9 cm from known static geometry is classified as residual. Static and sign coverage are the fractions of reference voxel centroids within 15 cm of the evaluated map. A partially observed reference sign can therefore have less than 100% baseline coverage.

| Final map (72 keyframes) | Residual moving-object points | Static coverage | Sign coverage |
|---|---:|---:|---:|
| No clearance | 6,213 | 99.08% | 69.69% |
| Historical rule | 327 | 98.34% | 0.00% |
| Finite returns | 327 | 99.08% | 69.69% |

有限回波方式在此场景保留了原有清障效果（疑似动态残留减少约 94.7%），同时保留了缺测的静态标牌。该方法仍有已知限制，例如被多个关键帧确认的临时静止物体可能被当作稳定体素，以及粗角度分箱引入的判断误差。

Real-world validation was also performed in the parent SLAM project with M2DGR door_02. The two-stage dynamic filter reduced free-space conflict locations, while the measured-return rule recovered much of the repeated-observation coverage lost by the earlier empty-bin rule. The synthetic demonstration can be independently reproduced without downloading the real dataset.

## Layout

```
include/dynamic_voxel_mapping/voxel_map.hpp   Public mapping API
src/voxel_map.cpp                            Voxel fusion and clearing
demo/main.cpp                                Ray-cast scene and quantitative evaluation
demo/voxel_map_test.cpp                      Missing-return regression
demo/viewer.html                             Interactive 3D viewer template
demo/render.py                               Self-contained viewer generator
run.sh                                       Build, test, run and render
```

MIT license. See [LICENSE](LICENSE).
