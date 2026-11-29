#!/usr/bin/env bash
# 加载 Odin1 驱动环境（实机默认域 81：Humble + manifold_ws）。
if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
  echo '请使用 source ~/manifold_ws/scripts/activate_ros.sh' >&2
  exit 1
fi
_r2_root="$(CDPATH= cd -- "$(/usr/bin/dirname -- "${BASH_SOURCE[0]}")/../.." && pwd -P)" || return 1
source "$_r2_root/scripts/ros_env.sh" --profile real --ws "$_r2_root/manifold_ws"
_r2_rc=$?
unset _r2_root
return "$_r2_rc"
