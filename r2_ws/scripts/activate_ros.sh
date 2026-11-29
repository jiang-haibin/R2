#!/usr/bin/env bash
# 加载一期所需环境；后续额外依赖用 R2_UNDERLAYS 指定 install 路径，冒号分隔。
if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
  echo '请使用 source ~/r2_ws/scripts/activate_ros.sh' >&2
  exit 1
fi

_r2_activate() {
  if [[ -n "${VIRTUAL_ENV:-}${CONDA_PREFIX:-}" ]]; then
    echo '请先退出 venv/Conda，再加载 R2 系统 ROS 环境。' >&2
    return 1
  fi
  local workspace underlay caller_domain caller_localhost
  local -a underlays
  caller_domain="${ROS_DOMAIN_ID:-81}"
  caller_localhost="${ROS_LOCALHOST_ONLY:-1}"
  workspace="$(CDPATH= cd -- "$(/usr/bin/dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)" || return 1
  if [[ ! -r /opt/ros/humble/setup.bash || ! -r "$workspace/install/local_setup.bash" ]]; then
    echo '缺少 Humble 或 R2 安装区，请先安装基础环境并构建 r2_ws。' >&2
    return 1
  fi
  IFS=: read -r -a underlays <<< "${R2_UNDERLAYS:-}"
  for underlay in "${underlays[@]}"; do
    [[ -z "$underlay" ]] && continue
    if [[ ! -r "$underlay/local_setup.bash" ]]; then
      echo "依赖安装区不可读：$underlay" >&2
      return 1
    fi
  done
  unset PYTHONHOME
  export PYTHONNOUSERSITE=1
  source /opt/ros/humble/setup.bash || return 1
  for underlay in "${underlays[@]}"; do
    [[ -z "$underlay" ]] && continue
    source "$underlay/local_setup.bash" || return 1
  done
  source "$workspace/install/local_setup.bash" || return 1
  export ROS_DOMAIN_ID="$caller_domain"
  export ROS_LOCALHOST_ONLY="$caller_localhost"
}
_r2_activate
_r2_status=$?
unset -f _r2_activate
if [[ "$_r2_status" -ne 0 ]]; then
  unset _r2_status
  return 1
fi
unset _r2_status
