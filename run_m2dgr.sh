#!/usr/bin/env bash
# 一键启动 M2DGR 实车 3D LiDAR-IMU SLAM + 源头动静分离 + 3D 建图 + TUM 精度评测
# 用法：
#   ./run_m2dgr.sh                                          # 优先回放 gate_01_ros2 和配套 RTK/INS 真值
#   ./run_m2dgr.sh bags/gate_01_ros2                        # 回放你转换好的 M2DGR ROS 2 bag
#   ./run_m2dgr.sh bags/gate_01_ros2 gt/gate_01.txt         # 同时叠加官方 TUM 真值并实时输出 ATE RMSE
#   ./run_m2dgr.sh bags/hall_01_ros2 gt/hall_01.txt planar:=true rate:=1.5
#   ./run_m2dgr.sh bags/gate_01_ros2 load_path:=maps/gate_01_ros2 frontend:=ieskf
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if [[ ! -f "${ROOT_DIR}/install/setup.bash" ]]; then
  echo "[M2DGR] 首次运行，正在编译 Release 版本..."
  set +u
  source /opt/ros/humble/setup.bash
  set -u
  (cd "${ROOT_DIR}" && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release)
fi

set +u
source /opt/ros/humble/setup.bash
source "${ROOT_DIR}/install/setup.bash"
set -u

BAG_PATH="${ROOT_DIR}/bags/m2dgr_smoke_test"
if [[ -f "${ROOT_DIR}/bags/gate_01_ros2/metadata.yaml" ]]; then
  BAG_PATH="${ROOT_DIR}/bags/gate_01_ros2"
elif [[ -f "${ROOT_DIR}/bags/door_02_ros2/metadata.yaml" ]]; then
  BAG_PATH="${ROOT_DIR}/bags/door_02_ros2"
fi
GT_PATH=""
if [[ $# -gt 0 && "$1" != *":="* ]]; then
  if [[ -n "$1" ]]; then
    BAG_PATH="$1"
  fi
  shift
fi
if [[ $# -gt 0 && "$1" != *":="* ]]; then
  GT_PATH="$1"
  shift
fi

# 如果默认烟雾测试包还不存在，自动生成一份
if [[ "${BAG_PATH}" == "${ROOT_DIR}/bags/m2dgr_smoke_test" && ! -d "${BAG_PATH}" ]]; then
  echo "[M2DGR] 自动生成 M2DGR 格式验证数据包..."
  ros2 run my_m2dgr_bringup generate_m2dgr_smoke_bag.py \
    --bag-out "${ROOT_DIR}/bags/m2dgr_smoke_test" \
    --gt-out "${ROOT_DIR}/gt/m2dgr_smoke_test_gt.txt"
  if [[ -z "${GT_PATH}" ]]; then
    GT_PATH="${ROOT_DIR}/gt/m2dgr_smoke_test_gt.txt"
  fi
fi

if [[ "${BAG_PATH}" == "${ROOT_DIR}/bags/m2dgr_smoke_test" && -z "${GT_PATH}" && -f "${ROOT_DIR}/gt/m2dgr_smoke_test_gt.txt" ]]; then
  GT_PATH="${ROOT_DIR}/gt/m2dgr_smoke_test_gt.txt"
fi

if [[ ! -f "${BAG_PATH}/metadata.yaml" ]]; then
  echo "[M2DGR] 找不到 ROS 2 包的 metadata.yaml，请先用 ./convert_bag.sh 转换原始 .bag" >&2
  exit 1
fi
BAG_NAME="$(basename "${BAG_PATH}")"
if [[ -z "${GT_PATH}" && -f "${ROOT_DIR}/gt/${BAG_NAME%_ros2}.txt" ]]; then
  GT_PATH="${ROOT_DIR}/gt/${BAG_NAME%_ros2}.txt"
fi
if [[ -n "${GT_PATH}" && ! -r "${GT_PATH}" ]]; then
  echo "[M2DGR] 找不到真值文件 ${GT_PATH}" >&2
  exit 1
fi
SESSION="${BAG_NAME}"
if [[ -e "${ROOT_DIR}/maps/${SESSION}" || -e "${ROOT_DIR}/results/${SESSION}_traj_est.txt" ]]; then
  SESSION="${BAG_NAME}_$(date +%Y%m%d_%H%M%S_%N)"
fi
OUT_TRAJ="${ROOT_DIR}/results/${SESSION}_traj_est.txt"
ARCHIVE_DIR="${ROOT_DIR}/maps/${SESSION}"

DATASET_ARG=()
if [[ "${BAG_NAME}" == kitti* ]]; then
  HAS_DATASET=0
  for arg in "$@"; do
    [[ "${arg}" == dataset:=* ]] && HAS_DATASET=1
  done
  if [[ "${HAS_DATASET}" -eq 0 ]]; then
    DATASET_ARG=("dataset:=kitti")
  fi
fi

echo "[M2DGR] Bag       : ${BAG_PATH}"
echo "[M2DGR] TUM GT    : ${GT_PATH:-<未指定>}"
echo "[M2DGR] Out Traj  : ${OUT_TRAJ}"
echo "[M2DGR] Archive (mapping only): ${ARCHIVE_DIR}"

exec ros2 launch my_m2dgr_bringup m2dgr_replay.launch.py \
  "${DATASET_ARG[@]}" \
  "bag:=${BAG_PATH}" \
  "config_dir:=${ROOT_DIR}/src/my_m2dgr_bringup/config" \
  ${GT_PATH:+"gt_file:=${GT_PATH}"} \
  "output_traj:=${OUT_TRAJ}" \
  "archive_dir:=${ARCHIVE_DIR}" \
  "$@"
