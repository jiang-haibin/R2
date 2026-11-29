#!/usr/bin/env bash
# 用干净系统 ROS 2 Humble 环境构建 odin_ros_driver。
if [[ "${BASH_SOURCE[0]}" != "$0" ]]; then
  echo '请使用 bash ~/manifold_ws/scripts/build_ros.sh 执行构建。' >&2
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
cp -f "$workspace/src/odin_ros_driver/package_ros2.xml" "$workspace/src/odin_ros_driver/package.xml"
cd -- "$workspace"
exec /usr/bin/python3 /usr/bin/colcon build --symlink-install \
  --packages-select odin_ros_driver --cmake-args -DCMAKE_BUILD_TYPE=Release "$@"
BUILD
