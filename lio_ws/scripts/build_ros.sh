#!/usr/bin/env bash
# 用 Humble 和既有 Livox 消息编译定位包，限制并行数以控制内存占用。
if [[ "${BASH_SOURCE[0]}" != "$0" ]]; then
  echo '请使用 bash ~/lio_ws/scripts/build_ros.sh 执行构建。' >&2
  return 1
fi
set -e
workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
build_user="$(id -un)"

exec /usr/bin/env -i HOME="$HOME" USER="$build_user" LOGNAME="$build_user" \
  PATH=/usr/bin:/bin LANG=C.UTF-8 PYTHONNOUSERSITE=1 \
  MAKEFLAGS='-j2 -l4' CMAKE_BUILD_PARALLEL_LEVEL=2 \
  /bin/bash --noprofile --norc -s -- "$workspace" "$@" <<'BUILD'
set -e
workspace="$1"
shift
source /opt/ros/humble/setup.bash
source "$HOME/livox_ws/install/local_setup.bash"
cd -- "$workspace"
exec /usr/bin/python3 /usr/bin/colcon build --symlink-install --executor sequential \
  --cmake-args -DCMAKE_BUILD_TYPE=Release "$@"
BUILD
