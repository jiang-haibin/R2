#!/usr/bin/env bash
# 加载 R2 仿真环境（独立仿真域 87 + IGN_PARTITION：Humble + livox_ws + 可选 lio_ws + r2_sim_ws）。
if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
  echo '请使用 source ~/r2_sim_ws/scripts/activate_ros.sh' >&2
  exit 1
fi
_r2_root="$(CDPATH= cd -- "$(/usr/bin/dirname -- "${BASH_SOURCE[0]}")/../.." && pwd -P)" || return 1
if ! source "$_r2_root/scripts/ros_env.sh" --profile sim \
  --ws "$_r2_root/livox_ws" --opt-ws "$_r2_root/lio_ws" --ws "$_r2_root/r2_sim_ws" "$@"; then
  unset _r2_root
  return 1
fi
unset _r2_root
