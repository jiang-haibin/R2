#!/usr/bin/env bash
# 使用冻结清单创建独立 GPU 推理环境；已有环境时停止，避免覆盖。
set -euo pipefail
work_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
env_dir="$HOME/.venvs/yolo11-ncnn"
bootstrap="$work_dir/deployment/bootstrap/virtualenv.pyz"
lock="$work_dir/deployment/requirements-lock.txt"
if [[ -e "$env_dir" ]]; then
  echo "环境已存在，停止覆盖：$env_dir" >&2
  exit 1
fi
[[ -f "$bootstrap" && -f "$lock" ]] || { echo '缺少创建工具或完整冻结清单' >&2; exit 1; }
unset PYTHONPATH PYTHONHOME
export PYTHONNOUSERSITE=1
mkdir -p "$HOME/.venvs"
/usr/bin/python3 "$bootstrap" --no-download "$env_dir"
py="$env_dir/bin/python"
"$py" -m pip install --no-input --disable-pip-version-check \
  'torch==2.10.0+cpu' 'torchvision==0.25.0+cpu' --index-url https://download.pytorch.org/whl/cpu
"$py" -m pip install --no-input --disable-pip-version-check \
  -r "$lock" --index-url https://pypi.org/simple
"$py" -m pip check
echo '依赖创建完成；请构建 ROS 包并运行 check_environment.sh 核验 GPU。'
