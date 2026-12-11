#!/usr/bin/env bash
# 一键打开 R2 仿真任务可视化工作台（按需启动 127.0.0.1:8788 本机回环服务并打开浏览器，
# 支持原生文件/目录弹窗联动、指定目录一键导出与最近打开/导出记录）
#
# 用法：
#   bash ~/r2_sim_ws/scripts/edit_mission.sh              # 按需启动服务并自动打开浏览器
#   bash ~/r2_sim_ws/scripts/edit_mission.sh --port 8788  # 指定本机端口
#   bash ~/r2_sim_ws/scripts/edit_mission.sh --no-open    # 仅启动服务，不打开浏览器
#   bash ~/r2_sim_ws/scripts/edit_mission.sh --restart    # 重启工作台服务并打开浏览器

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SIM_WS="$(cd "${SCRIPT_DIR}/.." && pwd)"
PORT="8788"
NO_OPEN="0"
FORCE_RESTART="0"
REQUIRED_VERSION="2"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --port|-p)
      PORT="${2:-8788}"
      shift 2
      ;;
    --no-open)
      NO_OPEN="1"
      shift
      ;;
    --restart)
      FORCE_RESTART="1"
      shift
      ;;
    -h|--help)
      sed -n '2,9p' "$0"
      exit 0
      ;;
    *)
      echo "未知参数：$1" >&2
      exit 2
      ;;
  esac
done

# 桌面双击启动或精简环境时，补齐本机 X11/DBus 会话变量以便弹出浏览器与 zenity 对话框
if [[ -z "${DISPLAY:-}" && -z "${WAYLAND_DISPLAY:-}" && -S /tmp/.X11-unix/X0 ]]; then
  export DISPLAY=":0"
fi
if [[ -n "${DISPLAY:-}" && -z "${XAUTHORITY:-}" ]]; then
  UID_NUM="$(id -u)"
  if [[ -f "/run/user/${UID_NUM}/gdm/Xauthority" ]]; then
    export XAUTHORITY="/run/user/${UID_NUM}/gdm/Xauthority"
  elif [[ -f "${HOME}/.Xauthority" ]]; then
    export XAUTHORITY="${HOME}/.Xauthority"
  fi
fi
if [[ -z "${DBUS_SESSION_BUS_ADDRESS:-}" ]]; then
  UID_NUM="$(id -u)"
  if [[ -S "/run/user/${UID_NUM}/bus" ]]; then
    export DBUS_SESSION_BUS_ADDRESS="unix:path=/run/user/${UID_NUM}/bus"
  fi
fi

URL="http://127.0.0.1:${PORT}/"
LOG_FILE="/tmp/r2_mission_editor.log"

check_server_state() {
  python3 - "${URL}api/info" "${REQUIRED_VERSION}" <<'PY'
import json, sys, urllib.request
url, req_ver = sys.argv[1], int(sys.argv[2])
try:
    with urllib.request.urlopen(url, timeout=1.0) as resp:
        data = json.loads(resp.read().decode('utf-8'))
    if not data.get('ok') or data.get('mode') != 'local_server':
        sys.exit(2)
    ver = int(data.get('server_version', 1))
    sys.exit(0 if ver >= req_ver else 3)
except Exception:
    sys.exit(1)
PY
}

stop_old_server() {
  pkill -f "mission_editor_server\\.py.*--port ${PORT}" >/dev/null 2>&1 || true
  if [[ "${PORT}" == "8788" ]]; then
    pkill -f "mission_editor_server\\.py$" >/dev/null 2>&1 || true
  fi
  sleep 0.3
}

STATE=0
check_server_state || STATE=$?

if [[ "${FORCE_RESTART}" == "1" || "${STATE}" == "3" ]]; then
  stop_old_server
  STATE=1
fi

if [[ "${STATE}" != "0" ]]; then
  nohup python3 "${SIM_WS}/tools/mission_editor_server.py" --port "${PORT}" --no-open > "${LOG_FILE}" 2>&1 < /dev/null &
  READY=0
  for _ in $(seq 1 20); do
    if check_server_state; then
      READY=1
      break
    fi
    sleep 0.2
  done
  if [[ "${READY}" != "1" ]]; then
    ERR_MSG="R2 任务工作台服务启动失败（端口 ${PORT}），请查看日志：${LOG_FILE}"
    echo "${ERR_MSG}" >&2
    if command -v zenity >/dev/null 2>&1 && [[ -n "${DISPLAY:-}" || -n "${WAYLAND_DISPLAY:-}" ]]; then
      zenity --error --title="R2任务工作台启动失败" --text="${ERR_MSG}" >/dev/null 2>&1 || true
    fi
    exit 1
  fi
fi

echo "R2 仿真任务工作台已就绪：${URL}"
echo "默认导出目录：${SIM_WS}/config/missions（日志：${LOG_FILE}）"
if [[ "${NO_OPEN}" != "1" ]] && command -v xdg-open >/dev/null 2>&1 && [[ -n "${DISPLAY:-}" || -n "${WAYLAND_DISPLAY:-}" ]]; then
  nohup xdg-open "${URL}" >/dev/null 2>&1 < /dev/null &
fi
