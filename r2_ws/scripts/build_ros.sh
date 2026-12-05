#!/usr/bin/env bash
# 清除终端污染，只用系统 Python 构建一期三个包。
if [[ "${BASH_SOURCE[0]}" != "$0" ]]; then
  echo '请使用 bash ~/r2_ws/scripts/build_ros.sh，不要 source 本脚本。' >&2
  return 1
fi
set -e
workspace="$(CDPATH= cd -- "$(/usr/bin/dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
build_user="$(/usr/bin/id -un)"

# 当前一期只需系统 ROS；未来额外依赖显式填 R2_UNDERLAYS，冒号分隔 install 路径。
exec /usr/bin/env -i \
  HOME="$HOME" USER="$build_user" LOGNAME="$build_user" \
  PATH=/usr/bin:/bin LANG=C.UTF-8 PYTHONNOUSERSITE=1 \
  R2_UNDERLAYS="${R2_UNDERLAYS:-}" \
  /bin/bash --noprofile --norc -s -- "$workspace" "$@" <<'BUILD_SCRIPT'
set -e
workspace="$1"
shift
source /opt/ros/humble/setup.bash
IFS=: read -r -a underlays <<< "${R2_UNDERLAYS:-}"
for underlay in "${underlays[@]}"; do
  [[ -z "$underlay" ]] && continue
  if [[ ! -r "$underlay/local_setup.bash" ]]; then
    echo "依赖安装区不可读：$underlay" >&2
    exit 1
  fi
  if [[ "$(/usr/bin/realpath -- "$underlay")" == "$workspace/install" ]]; then
    echo '不能把 r2_ws 自身旧 install 当作构建依赖。' >&2
    exit 1
  fi
  source "$underlay/local_setup.bash"
done
cd -- "$workspace"
packages=(r2_msgs r2_mcu r2_start)
if [[ -d "$workspace/src/r2_nav" ]]; then
  packages+=(r2_nav)
fi
exec /usr/bin/python3 /usr/bin/colcon build --symlink-install \
  --packages-select "${packages[@]}" "$@"
BUILD_SCRIPT
