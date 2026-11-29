#!/usr/bin/env bash
# 在干净环境中用系统 Python 构建，不继承终端已加载的工作空间或推理 venv。
if [[ "${BASH_SOURCE[0]}" != "$0" ]]; then
  echo '请使用 bash ~/yolo_ws/scripts/build_ros.sh，不要 source 本脚本。' >&2
  return 1
fi
set -e
work_dir="$(CDPATH= cd -- "$(/usr/bin/dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
build_user="$(/usr/bin/id -un)"

# 仅保留基本用户信息；env -i 清除 ROS、Conda、venv 和自定义库路径等继承变量。
# 新 Bash 不读取启动配置，避免 .bashrc 再次加载本工作空间。
exec /usr/bin/env -i \
  HOME="$HOME" USER="$build_user" LOGNAME="$build_user" \
  PATH=/usr/bin:/bin LANG=C.UTF-8 PYTHONNOUSERSITE=1 \
  /bin/bash --noprofile --norc -s -- "$work_dir" <<'BUILD_SCRIPT'
set -e
# 当前包仅依赖系统 ROS；未来增加自建包依赖时，在这里显式加载对应工作空间。
source /opt/ros/humble/setup.bash
cd -- "$1"
exec /usr/bin/python3 /usr/bin/colcon build --symlink-install --packages-select yolo_ws
BUILD_SCRIPT
