#!/usr/bin/env bash
# 一键运行 R2 3D 仿真统一 YAML 任务（默认：FAST-LIO2 + 先验 field.pcd 闭环重定位全流程）：
# 支持从 --mission <yaml> 自动加载车型、出生点、雷达外参、定位模式、地图与任意步骤序列。
#
# 用法（上位机3 任意新终端直接运行，无需先手动 source）：
#   bash ~/r2_sim_ws/scripts/run_mission.sh                                                # 默认全流程（demo.yaml）
#   bash ~/r2_sim_ws/scripts/run_mission.sh --keep-open                                    # 跑完保留 Gazebo/RViz2 窗口
#   bash ~/r2_sim_ws/scripts/run_mission.sh --mission ~/r2_sim_ws/config/missions/quick.yaml --keep-open
#   bash ~/r2_sim_ws/scripts/run_mission.sh --mission ~/r2_sim_ws/config/missions/build.yaml --keep-open
#   bash ~/r2_sim_ws/scripts/run_mission.sh --mission ~/r2_sim_ws/config/missions/stress.yaml --headless
#   bash ~/r2_sim_ws/scripts/run_mission.sh --no-rviz                                      # 仅开 Gazebo 窗口，不开 RViz2
#   bash ~/r2_sim_ws/scripts/run_mission.sh --headless                                     # SSH 无窗口自动验收并输出 JSON
#   bash ~/r2_sim_ws/scripts/run_mission.sh --mid-hold 2.0                                 # 临时覆写爬坡中段驻停 2 秒测溜坡
#   bash ~/r2_sim_ws/scripts/run_mission.sh --prior-fastlio                                # 临时覆写为冻结先验图 Prior-Map FAST-LIO2（新默认）
#   bash ~/r2_sim_ws/scripts/run_mission.sh --legacy-reloc                                 # 临时切回旧双层 FAST-LIO2 + pcd_localizer 对照
#   bash ~/r2_sim_ws/scripts/run_mission.sh --open-loop-lio                                # 临时覆写为开环纯 FAST-LIO2 对照
#   bash ~/r2_sim_ws/scripts/run_mission.sh --ideal-odom                                   # 临时覆写为理想定位对照
#   bash ~/r2_sim_ws/scripts/run_mission.sh --front-climb                                  # 临时覆写为干净边正爬 (yaw=-90°) 对照
#   bash ~/r2_sim_ws/scripts/run_mission.sh --center-lidar                                 # 临时切回旧居中雷达 (44cm/10°) 对照
#   bash ~/r2_sim_ws/scripts/run_mission.sh --front-lidar                                  # 临时切回旧前装雷达 (40cm/15°) 对照
#   bash ~/r2_sim_ws/scripts/run_mission.sh --lidar-mount mid_front|mid_front_53|center|front|front_45 # 临时覆写雷达位姿预设

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SIM_WS="$(cd "${SCRIPT_DIR}/.." && pwd)"

MISSION_FILE="${SIM_WS}/config/missions/demo.yaml"
HEADLESS="false"
WITH_RVIZ="true"
KEEP_OPEN="false"
OVERRIDE_LOC=""
OVERRIDE_MID_HOLD=""
OVERRIDE_RAMP_YAW=""
OVERRIDE_LIDAR_MOUNT=""

while [[ $# -gt 0 ]]; do
  case "$1" in
    --mission|-m)
      MISSION_FILE="${2:-}"
      shift 2
      ;;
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
      OVERRIDE_MID_HOLD="${2:-2.0}"
      shift 2
      ;;
    --keep-open)
      KEEP_OPEN="true"
      shift
      ;;
    --prior-fastlio)
      OVERRIDE_LOC="prior_fastlio"
      shift
      ;;
    --legacy-reloc)
      OVERRIDE_LOC="prior_pcd_reloc"
      shift
      ;;
    --ideal-odom)
      OVERRIDE_LOC="ideal_odom"
      shift
      ;;
    --open-loop-lio)
      OVERRIDE_LOC="open_loop_lio"
      shift
      ;;
    --front-climb)
      OVERRIDE_RAMP_YAW="-90.0"
      shift
      ;;
    --center-lidar)
      OVERRIDE_LIDAR_MOUNT="center"
      shift
      ;;
    --front-lidar)
      OVERRIDE_LIDAR_MOUNT="front"
      shift
      ;;
    --lidar-mount)
      OVERRIDE_LIDAR_MOUNT="${2:-}"
      shift 2
      ;;
    -h|--help)
      sed -n '2,18p' "$0"
      exit 0
      ;;
    *)
      echo "未知参数：$1（使用 --help 查看用法）" >&2
      exit 2
      ;;
  esac
done

if [[ ! -f "${MISSION_FILE}" ]]; then
  echo "错误：找不到仿真任务 YAML 文件：${MISSION_FILE}" >&2
  exit 2
fi

# 按项目规范统一经 activate_ros.sh 加载仿真域 87 与全部工作空间
source "${SIM_WS}/scripts/activate_ros.sh"

# 解析并校验 YAML，导出 MISSION_* 启动参数（支持命令行覆写）
RUNNER_ARGS=(--mission "${MISSION_FILE}" --sim-ws "${SIM_WS}")
[[ -n "${OVERRIDE_LOC}" ]] && RUNNER_ARGS+=(--override-localization "${OVERRIDE_LOC}")
[[ -n "${OVERRIDE_MID_HOLD}" ]] && RUNNER_ARGS+=(--override-mid-hold-sec "${OVERRIDE_MID_HOLD}")
[[ -n "${OVERRIDE_RAMP_YAW}" ]] && RUNNER_ARGS+=(--override-ramp-yaw-deg "${OVERRIDE_RAMP_YAW}")
[[ -n "${OVERRIDE_LIDAR_MOUNT}" ]] && RUNNER_ARGS+=(--override-lidar-mount "${OVERRIDE_LIDAR_MOUNT}")

MISSION_ENV_OUT="$(python3 "${SIM_WS}/tools/mission_runner.py" "${RUNNER_ARGS[@]}" --dump-launch-env)"
eval "${MISSION_ENV_OUT}"

LOG_DIR="/tmp/r2_sim_mission"
mkdir -p "${LOG_DIR}"
FIELD_LOG="${LOG_DIR}/field.log"
NAV2_LOG="${LOG_DIR}/nav2.log"
RVIZ_LOG="${LOG_DIR}/rviz.log"
SMOKE_LOG="${LOG_DIR}/smoke.log"
SMOKE_ERR_LOG="${LOG_DIR}/smoke_progress.log"

FPID=""
NPID=""
RPID=""
CLEANUP_DONE="false"

kill_stale_sim_nodes() {
  # 清理上一次异常关窗或连按 Ctrl+C 遗留的仿真/Nav2 僵尸进程，防止旧 active 节点抢答卡死 [2/4]
  local stale_pat="r2_sim_ws/tools/(mission_runner|ramp_entry_smoke|lio_odom_bridge|pcd_localizer|sim_swerve_drive|sim_ideal_odom|sim_manipulator|sim_climber)\.py|r2_nav/config/nav2_l1\.yaml|ros2 launch r2_nav nav2\.launch\.py|r2_sim_ws/worlds/nvwa_v3\.sdf|r2_sim_ws/config/sim_lio_nav\.rviz"
  if pgrep -f "${stale_pat}" >/dev/null 2>&1; then
    echo "[0/4] 检测到上次遗留的仿真/Nav2 残留进程，正在自动清理..."
    pkill -INT -f "${stale_pat}" 2>/dev/null || true
    sleep 1
    pkill -KILL -f "${stale_pat}" 2>/dev/null || true
    sleep 1
  fi
}

cleanup() {
  trap '' INT TERM HUP
  [[ "${CLEANUP_DONE}" == "true" ]] && return 0
  CLEANUP_DONE="true"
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
trap cleanup EXIT INT TERM HUP

kill_stale_sim_nodes

if [[ "${MISSION_LOCALIZATION}" == "prior_fastlio" ]]; then
  LOC_ARGS=(lio:=true lio_odom_bridge:=true prior_fastlio:=true prior_pcd_reloc:=false "prior_pcd:=${MISSION_PRIOR_PCD}" ideal_odom:=false)
  ODOM_TOPIC="/localization/odom"
  RVIZ_CFG="${SIM_WS}/config/sim_lio_nav.rviz"
  LOC_DESC="冻结先验图 Prior-Map FAST-LIO2 单系统闭环（sq_dist=0.64，零外挂后端）"
elif [[ "${MISSION_LOCALIZATION}" == "prior_pcd_reloc" ]]; then
  LOC_ARGS=(lio:=true lio_odom_bridge:=true prior_fastlio:=false prior_pcd_reloc:=true "prior_pcd:=${MISSION_PRIOR_PCD}" ideal_odom:=false)
  ODOM_TOPIC="/localization/odom"
  RVIZ_CFG="${SIM_WS}/config/sim_lio_nav.rviz"
  LOC_DESC="旧双层方案：FAST-LIO2 + 外挂 pcd_localizer 重定位对照"
elif [[ "${MISSION_LOCALIZATION}" == "open_loop_lio" ]]; then
  LOC_ARGS=(lio:=true lio_odom_bridge:=true prior_fastlio:=false prior_pcd_reloc:=false ideal_odom:=false)
  ODOM_TOPIC="/odom"
  RVIZ_CFG="${SIM_WS}/config/sim_lio_nav.rviz"
  LOC_DESC="开环纯 FAST-LIO2 点云定位对照模式（无先验 PCD 纠偏）"
else
  LOC_ARGS=(lio:=false lio_odom_bridge:=false prior_fastlio:=false prior_pcd_reloc:=false ideal_odom:=true)
  ODOM_TOPIC="/sim/chassis/odom"
  RVIZ_CFG="$(ros2 pkg prefix --share r2_nav)/config/nav2.rviz"
  LOC_DESC="3D 理想定位对照模式"
fi

echo "=== 加载仿真任务：${MISSION_NAME}（${MISSION_STEP_COUNT} 步）==="
echo "    YAML：${MISSION_FILE}"
echo "[1/4] 启动 Gazebo 场地与车型 ${MISSION_ROBOT_MODEL}（${LOC_DESC}）..."
setsid ros2 launch "${SIM_WS}/launch/field.launch.py" \
  "headless:=${HEADLESS}" \
  "robot_model:=${MISSION_ROBOT_MODEL}" mcu:=true "${LOC_ARGS[@]}" \
  "lidar_x:=${MISSION_LIDAR_X}" "lidar_y:=${MISSION_LIDAR_Y}" \
  "lidar_height:=${MISSION_LIDAR_HEIGHT}" "lidar_pitch_deg:=${MISSION_LIDAR_PITCH_DEG}" \
  "arm_folded:=${MISSION_ARM_FOLDED}" "with_block:=${MISSION_WITH_BLOCK}" \
  "caster_collision:=${MISSION_CASTER_COLLISION}" \
  "blocks_json:=${MISSION_BLOCKS_JSON}" \
  "spawn_x:=${MISSION_SPAWN_X}" "spawn_y:=${MISSION_SPAWN_Y}" \
  "surface_z:=${MISSION_SURFACE_Z}" "spawn_yaw:=${MISSION_SPAWN_YAW_RAD}" \
  > "${FIELD_LOG}" 2>&1 < /dev/null &
FPID=$!

if [[ "${MISSION_LOCALIZATION}" != "ideal_odom" ]]; then
  LIO_READY="false"
  for i in $(seq 1 30); do
    if grep -q "Initialize the map kdtree" "${FIELD_LOG}" 2>/dev/null; then
      echo "      FAST-LIO2 IMU 与初始点云地图已就绪（耗时 ${i}s）"
      LIO_READY="true"
      break
    fi
    sleep 1
  done
  if [[ "${LIO_READY}" != "true" ]]; then
    echo "错误：等待 FAST-LIO2 初始化超时，请查看 ${FIELD_LOG}" >&2
    tail -n 25 "${FIELD_LOG}" >&2 || true
    exit 1
  fi
  if [[ "${MISSION_LOCALIZATION}" == "prior_pcd_reloc" ]]; then
    RELOC_READY="false"
    for i in $(seq 1 15); do
      if grep -q "先验 PCD 重定位已就绪" "${FIELD_LOG}" 2>/dev/null; then
        echo "      先验 PCD 地图索引与重定位节点已就绪"
        RELOC_READY="true"
        break
      fi
      sleep 1
    done
    if [[ "${RELOC_READY}" != "true" ]]; then
      echo "错误：等待先验 PCD 重定位就绪超时，请查看 ${FIELD_LOG}" >&2
      tail -n 25 "${FIELD_LOG}" >&2 || true
      exit 1
    fi
  fi
  sleep 2
else
  sleep 7
fi

if [[ "${MISSION_NEEDS_NAV2}" == "true" ]]; then
  echo "[2/4] 启动全向裁剪版 Nav2（初始加载 $(basename "${MISSION_INITIAL_MAP}")，use_stvl=${MISSION_USE_STVL}）..."
  NAV_READY="false"
  for attempt in 1 2; do
    setsid ros2 launch r2_nav nav2.launch.py \
      "map:=${MISSION_INITIAL_MAP}" \
      "use_stvl:=${MISSION_USE_STVL}" speed_profile:=auto \
      > "${NAV2_LOG}" 2>&1 < /dev/null &
    NPID=$!

    for i in $(seq 1 25); do
      if grep -q "Managed nodes are active" "${NAV2_LOG}" 2>/dev/null; then
        echo "      Nav2 已激活（第 ${attempt} 次尝试，耗时 ${i}s）"
        NAV_READY="true"
        break
      fi
      if grep -q "failed to send response to .*change_state" "${NAV2_LOG}" 2>/dev/null; then
        echo "      检测到 FastDDS 生命周期响应丢包，自动重试启动 Nav2..."
        break
      fi
      sleep 1
    done
    if [[ "${NAV_READY}" == "true" ]]; then
      break
    fi
    kill -INT -- "-${NPID}" 2>/dev/null || true
    sleep 2
    kill -KILL -- "-${NPID}" 2>/dev/null || true
    wait "${NPID}" 2>/dev/null || true
    NPID=""
    sleep 1
  done
  if [[ "${NAV_READY}" != "true" ]]; then
    echo "错误：等待 Nav2 激活超时，请查看 ${NAV2_LOG}" >&2
    tail -n 25 "${NAV2_LOG}" >&2 || true
    exit 1
  fi
else
  echo "[2/4] 当前任务不含 Nav2 航点步骤，跳过启动 Nav2。"
fi

if [[ "${WITH_RVIZ}" == "true" ]]; then
  echo "[3/4] 打开预配 RViz2 视图（$(basename "${RVIZ_CFG}")）..."
  setsid rviz2 -d "${RVIZ_CFG}" --ros-args -p use_sim_time:=true \
    > "${RVIZ_LOG}" 2>&1 < /dev/null &
  RPID=$!
  sleep 3
else
  echo "[3/4] 无 RViz 模式，缓冲 2 秒后发车..."
  sleep 2
fi

echo "[4/4] 按任务 YAML 顺序执行 ${MISSION_STEP_COUNT} 个步骤..."
set +e
python3 "${SIM_WS}/tools/mission_runner.py" \
  "${RUNNER_ARGS[@]}" --odom-topic "${ODOM_TOPIC}" \
  2> >(tee "${SMOKE_ERR_LOG}" >&2) | tee "${SMOKE_LOG}"
SMOKE_RC=${PIPESTATUS[0]}
set -e
if [[ "${SMOKE_RC}" -ne 0 ]]; then
  echo "错误：仿真任务异常中止（退出码 ${SMOKE_RC}），详细日志见 ${LOG_DIR}" >&2
  exit "${SMOKE_RC}"
fi

echo "=== 仿真任务完成！日志目录：${LOG_DIR} ==="
if [[ "${KEEP_OPEN}" == "true" && "${HEADLESS}" == "false" ]]; then
  read -r -p "按回车键关闭 Gazebo 与 RViz2 窗口..." _
fi
