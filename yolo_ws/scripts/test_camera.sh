#!/usr/bin/env bash
# 在上位机桌面终端手动运行，加载现有 NCNN 环境后启动外接摄像头检测。
set -e
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$script_dir/activate_ncnn.sh"
exec python "$script_dir/realtime_ncnn.py" "$@"
