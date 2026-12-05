#!/usr/bin/env bash
# 加载仿真域与 Gazebo 分区，同时提供已安装的定位和 R2 业务包。
if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
  echo '请使用 source ~/r2_sim_ws/scripts/activate_ros.sh' >&2
  exit 1
fi
_r2_root="$(CDPATH= cd -- "$(/usr/bin/dirname -- "${BASH_SOURCE[0]}")/../.." && pwd -P)" || return 1
if ! source "$_r2_root/scripts/ros_env.sh" --profile sim \
  --ws "$_r2_root/livox_ws" --opt-ws "$_r2_root/lio_ws" --opt-ws "$_r2_root/r2_ws" \
  --ws "$_r2_root/r2_sim_ws"; then
  unset _r2_root
  return 1
fi
# 仿真域改走纯本机 UDPv4，避开 Humble FastDDS SHM 残留导致的 Nav2 生命周期回执超时。
if [[ -z "${FASTRTPS_DEFAULT_PROFILES_FILE:-}" && -f "$_r2_root/r2_sim_ws/config/fastdds_udp_only.xml" ]]; then
  export FASTRTPS_DEFAULT_PROFILES_FILE="$_r2_root/r2_sim_ws/config/fastdds_udp_only.xml"
fi
unset _r2_root
