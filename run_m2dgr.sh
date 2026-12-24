#!/usr/bin/env bash
# 一键启动实车 3D IESKF LiDAR-IMU SLAM + 源头动静分离 + 3D 建图 + TUM 精度评测
# 默认读取仓库根目录的 config/launch.json；命令行位置参数与 key:=value 可单次覆盖配置。
# 用法：
#   ./run_m2dgr.sh                                                # 按 config/launch.json 启动
#   ./run_m2dgr.sh --dry-run                                      # 仅打印解析后的启动参数，不实际运行
#   ./run_m2dgr.sh --config config/custom.json                    # 指定其他 JSON 启动配置
#   ./run_m2dgr.sh bags/gate_01_ros2                              # 临时覆盖 bag 路径
#   ./run_m2dgr.sh bags/exp14_basement_2_ros2 rviz:=false         # Hilti 退化场景无头评测
#   ./run_m2dgr.sh bags/shield_tunnel3_gamma_ros2 rviz:=false     # GEODE 盾构隧道场景评测
#   ./run_m2dgr.sh bags/gate_01_ros2 load_path:=maps/gate_01_ros2 # 历史地图只读重定位
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
RESOLVER="${ROOT_DIR}/src/my_m2dgr_bringup/scripts/resolve_launch_config.py"
CONFIG_FILE="${LAUNCH_CONFIG:-${ROOT_DIR}/config/launch.json}"
DRY_RUN=0

PASS_ARGS=()
while [[ $# -gt 0 ]]; do
  case "$1" in
    --config)
      if [[ $# -lt 2 ]]; then
        echo "[M2DGR] --config 需要指定 JSON 配置文件路径" >&2
        exit 1
      fi
      CONFIG_FILE="$2"
      shift 2
      ;;
    --dry-run)
      DRY_RUN=1
      shift
      ;;
    --)
      shift
      PASS_ARGS+=("$@")
      break
      ;;
    *)
      PASS_ARGS+=("$1")
      shift
      ;;
  esac
done

if [[ ! -f "${RESOLVER}" ]]; then
  echo "[M2DGR] 找不到启动配置解析器：${RESOLVER}" >&2
  exit 1
fi
if [[ ! -r "${CONFIG_FILE}" ]]; then
  echo "[M2DGR] 找不到启动配置文件：${CONFIG_FILE}" >&2
  exit 1
fi

PARSED_ENV="$(python3 "${RESOLVER}" --root "${ROOT_DIR}" --config "${CONFIG_FILE}" -- "${PASS_ARGS[@]}")"
eval "${PARSED_ENV}"

if [[ "${DRY_RUN}" -eq 1 ]]; then
  echo "[M2DGR] Config    : ${RESOLVED_CONFIG}"
  echo "[M2DGR] Dataset   : ${DATASET_NAME}"
  echo "[M2DGR] Frontend  : IESKF (15-DoF LIO)"
  echo "[M2DGR] Bag       : ${BAG_PATH}"
  echo "[M2DGR] TUM GT    : ${GT_PATH:-<未指定>}"
  echo "[M2DGR] Load Path : ${LOAD_PATH:-<建图模式>}"
  echo "[M2DGR] Out Traj  : ${OUT_TRAJ}"
  echo "[M2DGR] Archive   : ${ARCHIVE_DIR}"
  printf '[M2DGR] Launch Cmd: ros2 launch my_m2dgr_bringup m2dgr_replay.launch.py'
  printf ' %q' "${LAUNCH_ARGS[@]}"
  printf '\n'
  exit 0
fi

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

# 如果默认烟雾测试包还不存在，自动生成一份
if [[ "${NEED_SMOKE_GEN}" -eq 1 ]]; then
  echo "[M2DGR] 自动生成 M2DGR 格式验证数据包..."
  ros2 run my_m2dgr_bringup generate_m2dgr_smoke_bag.py \
    --extrinsics "${ROOT_DIR}/src/my_m2dgr_bringup/config/extrinsics.yaml" \
    --bag-out "${ROOT_DIR}/bags/m2dgr_smoke_test" \
    --gt-out "${ROOT_DIR}/gt/m2dgr_smoke_test_gt.txt"
fi

if [[ ! -f "${BAG_PATH}/metadata.yaml" ]]; then
  echo "[M2DGR] 找不到 ROS 2 包的 metadata.yaml：${BAG_PATH}（请检查 config/launch.json 或先用 ./convert_bag.sh 转换）" >&2
  exit 1
fi
if [[ -n "${GT_PATH}" && ! -r "${GT_PATH}" ]]; then
  echo "[M2DGR] 找不到真值文件 ${GT_PATH}" >&2
  exit 1
fi

echo "[M2DGR] Config    : ${RESOLVED_CONFIG}"
echo "[M2DGR] Dataset   : ${DATASET_NAME} | Frontend: IESKF"
echo "[M2DGR] Bag       : ${BAG_PATH}"
echo "[M2DGR] TUM GT    : ${GT_PATH:-<未指定>}"
echo "[M2DGR] Load Path : ${LOAD_PATH:-<建图模式>}"
echo "[M2DGR] Out Traj  : ${OUT_TRAJ}"
echo "[M2DGR] Archive (mapping only): ${ARCHIVE_DIR}"

exec ros2 launch my_m2dgr_bringup m2dgr_replay.launch.py "${LAUNCH_ARGS[@]}"
