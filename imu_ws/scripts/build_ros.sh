#!/usr/bin/env bash
# 用干净系统 ROS 2 Humble 环境构建 imu_ros2_device。
if [[ "${BASH_SOURCE[0]}" != "$0" ]]; then
  echo '请使用 bash ~/imu_ws/scripts/build_ros.sh 执行构建。' >&2
  return 1
fi
set -e
workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
build_user="$(id -un)"

exec /usr/bin/env -i HOME="$HOME" USER="$build_user" LOGNAME="$build_user" \
  PATH=/usr/bin:/bin LANG=C.UTF-8 PYTHONNOUSERSITE=1 \
  /bin/bash --noprofile --norc -s -- "$workspace" "$@" <<'BUILD'
set -e
workspace="$1"
shift
source /opt/ros/humble/setup.bash
cd -- "$workspace"
exec /usr/bin/python3 /usr/bin/colcon build --symlink-install \
  --packages-select imu_ros2_device "$@"
BUILD
