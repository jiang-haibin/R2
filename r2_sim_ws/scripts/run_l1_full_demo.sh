#!/usr/bin/env bash
# 一键运行 R2 3D 全流程演示：红方启动区 -> 西坡底 -> 9.73° 西坡 -> 传递区横移入 L1 -> 切图降速 -> 红方 L1 全域转一圈（不上 L2）。
#
# 用法（上位机3 任意新终端直接运行，无需先手动 source）：
#   bash ~/r2_sim_ws/scripts/run_l1_full_demo.sh             # 桌面模式：开 Gazebo + RViz2，自动跑完全程
#   bash ~/r2_sim_ws/scripts/run_l1_full_demo.sh --no-rviz   # 仅开 Gazebo 窗口，不开 RViz2
#   bash ~/r2_sim_ws/scripts/run_l1_full_demo.sh --headless  # SSH 无窗口自动验收并输出 JSON
#   bash ~/r2_sim_ws/scripts/run_l1_full_demo.sh --mid-hold 2.0  # 爬坡中段切 STOP 驻停 2 秒演示不溜坡

set -euo pipefail

HEADLESS="false"
WITH_RVIZ="true"
MID_HOLD="0.0"
KEEP_OPEN="false"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --headless)
      HEADLESS="true"
      WITH_RVIZ="false"
      shift
      ;;
    --no-rviz)
      WITH_RVIZ="false"
      shift
      ;;
    --mid-hold)
      MID_HOLD="${2:-2.0}"
      shift 2
      ;;
    --keep-open)
      KEEP_OPEN="true"
      shift
      ;;
    -h|--help)
      sed -n '2,9p' "$0"
      exit 0
      ;;
    *)
      echo "未知参数：$1（使用 --help 查看用法）" >&2
      exit 2
      ;;
  esac
done

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SIM_WS="$(cd "${SCRIPT_DIR}/.." && pwd)"

# 按项目规范统一经 activate_ros.sh 加载仿真域 87 与全部工作空间
source "${SIM_WS}/scripts/activate_ros.sh"

LOG_DIR="/tmp/r2_l1_full_demo"
mkdir -p "${LOG_DIR}"
FIELD_LOG="${LOG_DIR}/field.log"
NAV2_LOG="${LOG_DIR}/nav2.log"
RVIZ_LOG="${LOG_DIR}/rviz.log"

FPID=""
NPID=""
RPID=""

cleanup() {
  local pids=()
  [[ -n "${RPID}" ]] && pids+=("-${RPID}")
  [[ -n "${NPID}" ]] && pids+=("-${NPID}")
  [[ -n "${FPID}" ]] && pids+=("-${FPID}")
  if [[ ${#pids[@]} -gt 0 ]]; then
    kill -INT -- "${pids[@]}" 2>/dev/null || true
    sleep 2
    kill -TERM -- "${pids[@]}" 2>/dev/null || true
    sleep 1
    kill -KILL -- "${pids[@]}" 2>/dev/null || true
  fi
}
trap cleanup EXIT INT TERM

echo "[1/4] 启动 Gazebo 场地与 3D 带重力真车 r2_real_3d（红方启动区 -4.35, -5.15，干净面朝北）..."
setsid ros2 launch "${SIM_WS}/launch/field.launch.py" \
  "headless:=${HEADLESS}" \
  robot_model:=r2_real_3d mcu:=true lio:=false ideal_odom:=true \
  caster_collision:=true \
  spawn_x:=-4.35 spawn_y:=-5.15 surface_z:=0.0 spawn_yaw:=1.5707963 \
  > "${FIELD_LOG}" 2>&1 < /dev/null &
FPID=$!

sleep 7

echo "[2/4] 启动全向裁剪版 Nav2（初始加载 entry_map.yaml，台下 0.80 m/s 档）..."
setsid ros2 launch r2_nav nav2.launch.py \
  "map:=${SIM_WS}/maps/entry_map.yaml" \
  use_stvl:=false speed_profile:=auto \
  > "${NAV2_LOG}" 2>&1 < /dev/null &
NPID=$!

NAV_READY="false"
for i in $(seq 1 35); do
  if grep -q "Managed nodes are active" "${NAV2_LOG}" 2>/dev/null; then
    echo "      Nav2 已激活（耗时 ${i}s）"
    NAV_READY="true"
    break
  fi
  sleep 1
done
if [[ "${NAV_READY}" != "true" ]]; then
  echo "错误：等待 Nav2 激活超时，请查看 ${NAV2_LOG}" >&2
  tail -n 25 "${NAV2_LOG}" >&2 || true
  exit 1
fi

if [[ "${WITH_RVIZ}" == "true" ]]; then
  echo "[3/4] 打开预配 RViz2 视图（切图时地图将自动由 entry_map 刷新为封口 l1_map）..."
  RVIZ_CFG="$(ros2 pkg prefix --share r2_nav)/config/nav2.rviz"
  setsid rviz2 -d "${RVIZ_CFG}" --ros-args -p use_sim_time:=true \
    > "${RVIZ_LOG}" 2>&1 < /dev/null &
  RPID=$!
  sleep 3
else
  echo "[3/4] 无 RViz 模式，缓冲 2 秒后发车..."
  sleep 2
fi

echo "[4/4] 开始执行全流程：启动区 -> 绕行西走廊 -> 爬 9.73° 西坡 -> 传递区横移入 L1 -> 切 l1_map 降速 0.50 m/s -> 红方 L1 全域转一圈..."
python3 "${SIM_WS}/tools/ramp_entry_smoke.py" \
  --stage full --with-nav2 --l1-tour \
  --climb-speed 0.35 --shift-speed 0.25 \
  --mid-ramp-hold-sec "${MID_HOLD}" --timeout-sec 60

echo "=== 全流程完成！日志目录：${LOG_DIR} ==="
if [[ "${KEEP_OPEN}" == "true" && "${HEADLESS}" == "false" ]]; then
  read -r -p "按回车键关闭 Gazebo 与 RViz2 窗口..." _
fi
