#!/usr/bin/env bash
# 加载 YOLO ROS 2 检测包环境（实机默认域 81；GPU 推理虚拟环境由节点内部子进程调用）。
if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
  echo '请使用 source ~/yolo_ws/scripts/activate_ros.sh' >&2
  exit 1
fi
_r2_root="$(CDPATH= cd -- "$(/usr/bin/dirname -- "${BASH_SOURCE[0]}")/../.." && pwd -P)" || return 1
if ! source "$_r2_root/scripts/ros_env.sh" --profile real --ws "$_r2_root/yolo_ws" "$@"; then
  unset _r2_root
  return 1
fi
unset _r2_root
