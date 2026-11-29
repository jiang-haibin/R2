#!/usr/bin/env bash
# 加载 R2 仿真环境（Humble + Livox 消息 + 可选 FAST-LIO2 + r2_sim_ws）及隔离域变量。
if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
  echo '请使用 source ~/r2_sim_ws/scripts/activate_ros.sh' >&2
  exit 1
fi

_r2_sim_activate() {
  if [[ -n "${VIRTUAL_ENV:-}${CONDA_PREFIX:-}" ]]; then
    echo '请先退出 venv/Conda，再加载 R2 仿真 ROS 环境。' >&2
    return 1
  fi
  local workspace caller_domain caller_localhost
  caller_domain="${ROS_DOMAIN_ID:-87}"
  caller_localhost="${ROS_LOCALHOST_ONLY:-1}"
  workspace="$(CDPATH= cd -- "$(/usr/bin/dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)" || return 1
  if [[ ! -r /opt/ros/humble/setup.bash ]]; then
    echo '缺少 /opt/ros/humble/setup.bash，请先安装 ROS 2 Humble。' >&2
    return 1
  fi
  if [[ ! -r "$HOME/livox_ws/install/local_setup.bash" ]]; then
    echo "缺少 Livox 消息安装区：$HOME/livox_ws/install/local_setup.bash" >&2
    return 1
  fi
  if [[ ! -r "$workspace/install/local_setup.bash" ]]; then
    echo "缺少仿真安装区：$workspace/install/local_setup.bash，请先运行 build_ros.sh。" >&2
    return 1
  fi

  unset PYTHONHOME
  export PYTHONNOUSERSITE=1
  source /opt/ros/humble/setup.bash || return 1
  source "$HOME/livox_ws/install/local_setup.bash" || return 1
  if [[ -r "$HOME/lio_ws/install/local_setup.bash" ]]; then
    source "$HOME/lio_ws/install/local_setup.bash" || return 1
  else
    echo "提示：未检测到 $HOME/lio_ws/install/local_setup.bash，当前仅支持 lio:=false 模式。" >&2
  fi
  source "$workspace/install/local_setup.bash" || return 1

  export ROS_DOMAIN_ID="$caller_domain"
  export ROS_LOCALHOST_ONLY="$caller_localhost"
  export IGN_PARTITION="${IGN_PARTITION:-r2_sim_${ROS_DOMAIN_ID}}"
}

_r2_sim_activate
_r2_sim_status=$?
unset -f _r2_sim_activate
if [[ "$_r2_sim_status" -ne 0 ]]; then
  unset _r2_sim_status
  return 1
fi
unset _r2_sim_status
