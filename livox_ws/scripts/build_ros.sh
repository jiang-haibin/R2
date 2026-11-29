#!/usr/bin/env bash
# 用干净系统 ROS 2 Humble 环境构建 livox_ros_driver2。
if [[ "${BASH_SOURCE[0]}" != "$0" ]]; then
  echo '请使用 bash ~/livox_ws/scripts/build_ros.sh 执行构建。' >&2
  return 1
fi
set -e
workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
build_user="$(id -un)"

exec /usr/bin/env -i HOME="$HOME" USER="$build_user" LOGNAME="$build_user" \
  PATH=/usr/bin:/bin:/usr/local/bin LANG=C.UTF-8 PYTHONNOUSERSITE=1 \
  /bin/bash --noprofile --norc -s -- "$workspace" "$@" <<'BUILD'
set -e
workspace="$1"
shift
source /opt/ros/humble/setup.bash
cp -f "$workspace/src/livox_ros_driver2/package_ROS2.xml" "$workspace/src/livox_ros_driver2/package.xml"
cd -- "$workspace"
exec /usr/bin/python3 /usr/bin/colcon build --symlink-install \
  --cmake-args -DROS_EDITION=ROS2 -DHUMBLE_ROS=humble -DCMAKE_BUILD_TYPE=Release "$@"
BUILD
