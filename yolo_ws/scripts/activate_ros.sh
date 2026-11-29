#!/usr/bin/env bash
# 在系统 Python 环境加载 ROS 及本工作空间，推理虚拟环境由节点自行调用。
if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
  echo '请使用 source ~/yolo_ws/scripts/activate_ros.sh' >&2
  exit 1
fi
if [[ -n "${VIRTUAL_ENV:-}" ]] && declare -F deactivate >/dev/null; then
  deactivate
fi
unset PYTHONHOME
export PYTHONNOUSERSITE=1
source /opt/ros/humble/setup.bash
source "$HOME/yolo_ws/install/local_setup.bash"
