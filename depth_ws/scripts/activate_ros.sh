#!/usr/bin/env bash
# 在调用者终端中加载系统ROS和深度相机功能包；不激活推理虚拟环境。
if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
  printf '请执行 source ~/depth_ws/scripts/activate_ros.sh。\n' >&2
  exit 2
fi
depth_workspace="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ ! -f "$depth_workspace/install/local_setup.bash" ]]; then
  printf '工作空间尚未构建：%s\n' "$depth_workspace" >&2
  return 2
fi
export PYTHONNOUSERSITE=1
source /opt/ros/humble/setup.bash
source "$depth_workspace/install/local_setup.bash"
unset depth_workspace
