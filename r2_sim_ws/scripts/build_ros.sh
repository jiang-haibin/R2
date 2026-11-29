#!/usr/bin/env bash
# 清除终端污染，仅用系统 Python 与 Livox 消息依赖构建 r2_sim_ws。
if [[ "${BASH_SOURCE[0]}" != "$0" ]]; then
  echo '请使用 bash ~/r2_sim_ws/scripts/build_ros.sh，不要 source 本脚本。' >&2
  return 1
fi
set -e
workspace="$(CDPATH= cd -- "$(/usr/bin/dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
build_user="$(/usr/bin/id -un)"

exec /usr/bin/env -i \
  HOME="$HOME" USER="$build_user" LOGNAME="$build_user" \
  PATH=/usr/bin:/bin LANG=C.UTF-8 PYTHONNOUSERSITE=1 \
  MAKEFLAGS="${MAKEFLAGS:--j4 -l4}" \
  CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-4}" \
  /bin/bash --noprofile --norc -s -- "$workspace" "$@" <<'BUILD_SCRIPT'
set -e
workspace="$1"
shift
if [[ ! -r /opt/ros/humble/setup.bash || ! -r "$HOME/livox_ws/install/local_setup.bash" ]]; then
  echo '缺少 Humble 或 ~/livox_ws/install/local_setup.bash，无法构建仿真插件。' >&2
  exit 1
fi
source /opt/ros/humble/setup.bash
source "$HOME/livox_ws/install/local_setup.bash"
cd -- "$workspace"
exec /usr/bin/python3 /usr/bin/colcon build --symlink-install --executor sequential \
  --cmake-args -DCMAKE_BUILD_TYPE=Release "$@"
BUILD_SCRIPT
