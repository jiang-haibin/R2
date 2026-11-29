#!/usr/bin/env bash
# 加载 R2 业务工作空间环境（实机默认域 81；支持 --domain <N> 及 R2_UNDERLAYS 冒号分隔指定）。
if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
  echo '请使用 source ~/r2_ws/scripts/activate_ros.sh' >&2
  exit 1
fi
_r2_root="$(CDPATH= cd -- "$(/usr/bin/dirname -- "${BASH_SOURCE[0]}")/../.." && pwd -P)" || return 1
if ! source "$_r2_root/scripts/ros_env.sh" --profile real \
  --extra-underlays "${R2_UNDERLAYS:-}" --ws "$_r2_root/r2_ws" "$@"; then
  unset _r2_root
  return 1
fi
unset _r2_root
