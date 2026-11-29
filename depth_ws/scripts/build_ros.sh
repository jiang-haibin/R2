#!/usr/bin/env bash
# 在系统ROS环境中构建深度相机，隔离已激活的Conda、venv及其他工作空间。
set -euo pipefail
if [[ "${BASH_SOURCE[0]}" != "$0" ]]; then
  printf '请用 bash 执行本脚本，不要 source。\n' >&2
  return 2
fi
workspace="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
exec env -i HOME="$HOME" USER="${USER:-rc}" LOGNAME="${LOGNAME:-rc}" \
  PATH=/usr/sbin:/usr/bin:/sbin:/bin LANG=C.UTF-8 PYTHONNOUSERSITE=1 \
  CMAKE_BUILD_PARALLEL_LEVEL=4 MAKEFLAGS=-j4 \
  /usr/bin/bash --noprofile --norc -c '
    set -eo pipefail
    source /opt/ros/humble/setup.bash
    cd "$1"
    exec /usr/bin/python3 /usr/bin/colcon build --symlink-install \
      --executor sequential --packages-select orbbec_camera_msgs orbbec_description orbbec_camera \
      --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
  ' _ "$workspace"
