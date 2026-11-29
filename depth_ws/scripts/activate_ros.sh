#!/usr/bin/env bash
# 加载深度相机 ROS 2 环境（实机默认域 81：Humble + depth_ws）。
if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
  echo '请使用 source ~/depth_ws/scripts/activate_ros.sh' >&2
  exit 2
fi
_r2_root="$(CDPATH= cd -- "$(/usr/bin/dirname -- "${BASH_SOURCE[0]}")/../.." && pwd -P)" || return 2
if ! source "$_r2_root/scripts/ros_env.sh" --profile real --ws "$_r2_root/depth_ws" "$@"; then
  unset _r2_root
  return 2
fi
unset _r2_root
