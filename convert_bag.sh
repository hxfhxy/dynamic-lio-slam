#!/usr/bin/env bash
# 将 M2DGR 原始 ROS 1 .bag（16~75 GB，含 6 路无压缩相机）瘦身转换为 ROS 2 雷达+IMU 数据包（~300~600 MB）
# 用法：
#   ./convert_bag.sh /path/to/gate_01.bag bags/gate_01_ros2
#   ./convert_bag.sh /path/to/hall_01.bag bags/hall_01_ros2 --duration 120
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
set +u
source /opt/ros/humble/setup.bash
if [[ -f "${ROOT_DIR}/install/setup.bash" ]]; then
  source "${ROOT_DIR}/install/setup.bash"
fi
set -u

if [[ $# -lt 2 ]]; then
  echo "用法: $0 <原始M2DGR.bag> <输出ROS2目录> [--duration 秒数] [--overwrite]"
  exit 1
fi

exec python3 "${ROOT_DIR}/src/my_m2dgr_bringup/scripts/convert_m2dgr_bag.py" "$@"
