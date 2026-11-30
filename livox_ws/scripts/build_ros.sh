#!/usr/bin/env bash
# 在干净的 Humble 环境中构建 Livox 驱动和组件专用的 PIC 静态 SDK。
if [[ "${BASH_SOURCE[0]}" != "$0" ]]; then
  echo '请使用 bash ~/livox_ws/scripts/build_ros.sh 执行构建。' >&2
  return 1
fi
set -e

livox_workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
livox_build_user="$(id -un)"

exec /usr/bin/env -i HOME="$HOME" USER="$livox_build_user" LOGNAME="$livox_build_user" \
  PATH=/usr/bin:/bin LANG=C.UTF-8 PYTHONNOUSERSITE=1 \
  MAKEFLAGS='-j3 -l6' CMAKE_BUILD_PARALLEL_LEVEL=3 \
  /bin/bash --noprofile --norc -s -- "$livox_workspace" <<'BUILD'
set -e
livox_workspace="$1"
livox_sdk_source="$HOME/third_party/Livox-SDK2"
livox_sdk_build="$livox_workspace/build/livox_sdk"

source /opt/ros/humble/setup.bash
cmake -S "$livox_sdk_source" -B "$livox_sdk_build" \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_POSITION_INDEPENDENT_CODE=ON
cmake --build "$livox_sdk_build" --target livox_lidar_sdk_static

cd -- "$livox_workspace"
exec /usr/bin/python3 /usr/bin/colcon build --packages-select livox_ros_driver2 \
  --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
  -DROS_EDITION=ROS2 -DDISTRO_ROS=humble \
  "-DLIVOX_LIDAR_SDK_LIBRARY:FILEPATH=$livox_sdk_build/sdk_core/liblivox_lidar_sdk_static.a" \
  "-DLIVOX_LIDAR_SDK_INCLUDE_DIR:PATH=$livox_sdk_source/include"
BUILD
