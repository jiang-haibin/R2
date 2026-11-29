#!/usr/bin/env bash
# 加载定位算法工作空间环境（Humble + livox_ws + lio_ws）。
if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
  echo '请使用 source ~/lio_ws/scripts/activate_ros.sh' >&2
  exit 1
fi
if [[ -n "${VIRTUAL_ENV:-}${CONDA_PREFIX:-}" ]]; then
  echo '请先退出 venv/Conda，再加载 lio_ws ROS 环境。' >&2
  return 1
fi
unset PYTHONHOME
export PYTHONNOUSERSITE=1
source /opt/ros/humble/setup.bash || return 1
source "$HOME/livox_ws/install/local_setup.bash" || return 1
source "$HOME/lio_ws/install/local_setup.bash" || return 1
