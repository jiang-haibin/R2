#!/usr/bin/env bash
# 一键运行 R2 实车/仿真 10 秒点云活动包络盒标定脚本（无需提前手动 source）。
#
# 常用示例（上位机3 任意新终端直接运行）：
#   bash ~/r2_ws/tool/run_measure_envelope.sh                                    # 实机：录 10 秒自动拆车体/右夹爪/左臂三区
#   bash ~/r2_ws/tool/run_measure_envelope.sh --mode diff --name claw            # 实机：3 秒静底 + 10 秒单测夹爪活动包络（最准）
#   bash ~/r2_ws/tool/run_measure_envelope.sh --mode diff --name arm             # 实机：3 秒静底 + 10 秒单测机械臂活动包络
#   bash ~/r2_ws/tool/run_measure_envelope.sh --duration 15 --lidar-mount front  # 自定义 15 秒 + 前装 40cm/15° 外参
#   bash ~/r2_ws/tool/run_measure_envelope.sh --sim                              # 仿真域 87 联调（自动加 --use-sim-time）
#   bash ~/r2_ws/tool/run_measure_envelope.sh --demo                             # 离线演示自测（不连雷达）

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"
R2_WS="$(cd "${SCRIPT_DIR}/.." && pwd -P)"
RC_HOME="$(cd "${R2_WS}/.." && pwd -P)"

USE_SIM="false"
IS_OFFLINE="false"
PASS_ARGS=()

for arg in "$@"; do
  case "$arg" in
    --sim)
      USE_SIM="true"
      PASS_ARGS+=(--use-sim-time)
      ;;
    --demo|--from-pcd|-h|--help)
      IS_OFFLINE="true"
      PASS_ARGS+=("$arg")
      ;;
    *)
      PASS_ARGS+=("$arg")
      ;;
  esac
done

if [[ "${IS_OFFLINE}" != "true" ]]; then
  if [[ "${USE_SIM}" == "true" ]]; then
    source "${RC_HOME}/scripts/ros_env.sh" --profile sim \
      --opt-ws "${RC_HOME}/livox_ws" --ws "${RC_HOME}/r2_sim_ws" --ws "${R2_WS}"
  else
    source "${RC_HOME}/scripts/ros_env.sh" --profile real \
      --opt-ws "${RC_HOME}/livox_ws" --ws "${R2_WS}"
  fi
fi

exec python3 "${SCRIPT_DIR}/measure_envelope.py" "${PASS_ARGS[@]}"
