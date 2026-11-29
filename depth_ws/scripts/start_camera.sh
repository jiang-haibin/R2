#!/usr/bin/env bash
# 前台启动本台DaBai的彩色和原始深度流；Ctrl+C由ROS正常关闭本次进程。
set -euo pipefail
workspace="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
serial="${DEPTH_CAMERA_SERIAL:-AU1472200CR}"
exec env -i HOME="$HOME" USER="${USER:-rc}" LOGNAME="${LOGNAME:-rc}" \
  PATH=/usr/sbin:/usr/bin:/sbin:/bin LANG=C.UTF-8 PYTHONNOUSERSITE=1 \
  ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-81}" ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}" \
  /usr/bin/bash --noprofile --norc -c '
    set -eo pipefail
    source /opt/ros/humble/setup.bash
    source "$1/install/local_setup.bash"
    shift
    exec ros2 launch orbbec_camera dabai.launch.py \
      serial_number:="$1" enable_ir:=false enable_point_cloud:=false "${@:2}"
  ' _ "$workspace" "$serial" "$@"
