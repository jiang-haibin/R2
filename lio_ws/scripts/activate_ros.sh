#!/usr/bin/env bash
# 加载三维定位环境（实机默认域 81：Humble + livox_ws + lio_ws）。
if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
  echo '请使用 source ~/lio_ws/scripts/activate_ros.sh' >&2
  exit 1
fi
_r2_root="$(CDPATH= cd -- "$(/usr/bin/dirname -- "${BASH_SOURCE[0]}")/../.." && pwd -P)" || return 1
source "$_r2_root/scripts/ros_env.sh" --profile real \
  --ws "$_r2_root/livox_ws" --ws "$_r2_root/lio_ws"
_r2_rc=$?
unset _r2_root
return "$_r2_rc"
