#!/usr/bin/env bash
# 一键打开 R2 仿真任务可视化工作台（自动启动 127.0.0.1:8788 本机回环服务并打开浏览器，支持指定目录一键导出与最近记录）
#
# 用法：
#   bash ~/r2_sim_ws/scripts/open_mission_editor.sh             # 启动服务并自动打开浏览器
#   bash ~/r2_sim_ws/scripts/open_mission_editor.sh --port 8788 # 指定端口

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SIM_WS="$(cd "${SCRIPT_DIR}/.." && pwd)"
PORT="8788"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --port|-p)
      PORT="${2:-8788}"
      shift 2
      ;;
    -h|--help)
      sed -n '2,6p' "$0"
      exit 0
      ;;
    *)
      echo "未知参数：$1" >&2
      exit 2
      ;;
  esac
done

URL="http://127.0.0.1:${PORT}/"
LOG_FILE="/tmp/r2_mission_editor.log"

if ! python3 -c "import urllib.request; urllib.request.urlopen('${URL}api/info', timeout=1)" >/dev/null 2>&1; then
  nohup python3 "${SIM_WS}/tools/mission_editor_server.py" --port "${PORT}" --no-open > "${LOG_FILE}" 2>&1 < /dev/null &
  for _ in $(seq 1 15); do
    if python3 -c "import urllib.request; urllib.request.urlopen('${URL}api/info', timeout=1)" >/dev/null 2>&1; then
      break
    fi
    sleep 0.2
  done
fi

echo "R2 仿真任务工作台已就绪：${URL}"
echo "默认导出目录：${SIM_WS}/config/missions（日志：${LOG_FILE}）"
if command -v xdg-open >/dev/null 2>&1 && [[ -n "${DISPLAY:-}" ]]; then
  xdg-open "${URL}" >/dev/null 2>&1 &
fi
