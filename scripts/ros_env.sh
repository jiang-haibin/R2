#!/usr/bin/env bash
# R2 公共 ROS 2 环境加载器：统一处理虚拟环境拦截、模式互斥、通信域对齐与工作空间幂等叠加。
# 供各工作空间 scripts/activate_ros.sh 内部 source 调用，请勿直接作为子进程执行。
if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
  echo '请通过 source <工作空间>/scripts/activate_ros.sh 加载环境，不要直接执行 ros_env.sh。' >&2
  exit 1
fi

_r2_ros_env_apply() {
  local profile="" extra_underlays=""
  local -a req_ws=() opt_ws=() install_queue=() raw_underlays=()
  local ws inst_dir default_domain target_domain target_localhost caller_had_custom_domain=0

  while [[ $# -gt 0 ]]; do
    case "$1" in
      --profile)
        profile="${2:-}"
        shift 2 || return 1
        ;;
      --ws)
        req_ws+=("${2:-}")
        shift 2 || return 1
        ;;
      --opt-ws)
        opt_ws+=("${2:-}")
        shift 2 || return 1
        ;;
      --extra-underlays)
        extra_underlays="${2:-}"
        shift 2 || return 1
        ;;
      *)
        echo "ros_env.sh 未知参数：$1" >&2
        return 1
        ;;
    esac
  done

  case "$profile" in
    real) default_domain=81 ;;
    sim)  default_domain=87 ;;
    *)
      echo "ros_env.sh 必须指定有效的 --profile (real 或 sim)，当前值：${profile:-空}" >&2
      return 1
      ;;
  esac

  # 1. 拦截激活中的 Python venv 或 Conda，防止污染系统 ROS Python ABI。
  if [[ -n "${VIRTUAL_ENV:-}${CONDA_PREFIX:-}" ]]; then
    echo '错误：检测到已激活 Python venv 或 Conda 环境，请先退出（deactivate）或新开终端再加载 ROS 环境。' >&2
    return 1
  fi

  # 若此前曾激活 ncnn 但用户已手动 deactivate 退出虚拟环境，清除旧标记。
  if [[ "${R2_ENV_PROFILE:-}" == "ncnn" && -z "${VIRTUAL_ENV:-}" ]]; then
    unset R2_ENV_PROFILE
  fi

  # 2. 拦截跨模式混叠（例如在同一终端混用 real 实机域 81 与 sim 仿真域 87）。
  if [[ -n "${R2_ENV_PROFILE:-}" && "${R2_ENV_PROFILE}" != "$profile" ]]; then
    echo "错误：当前终端已激活 [${R2_ENV_PROFILE}] 环境（ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-未设置}），禁止在同一终端混叠 [$profile] 环境；请新开终端。" >&2
    return 1
  fi

  # 同模式二次叠加时，禁止中途篡改 ROS_DOMAIN_ID 导致同终端前后进程域分裂。
  if [[ -n "${R2_ENV_PROFILE:-}" && -n "${R2_ACTIVE_DOMAIN:-}" && "${ROS_DOMAIN_ID:-}" != "$R2_ACTIVE_DOMAIN" ]]; then
    echo "错误：当前终端已锁定 ROS_DOMAIN_ID=${R2_ACTIVE_DOMAIN}，检测到外部将其改为了 '${ROS_DOMAIN_ID:-空}'；如需切换通信域请新开终端。" >&2
    return 1
  fi

  # 3. 确定并校验通信域：须为 0..232 的纯十进制整数且不含前导零（避免 rcl 按八进制解析分叉）。
  if [[ -z "${R2_ENV_PROFILE:-}" && -n "${ROS_DOMAIN_ID:-}" && "${ROS_DOMAIN_ID}" != "$default_domain" ]]; then
    caller_had_custom_domain=1
  fi
  target_domain="${ROS_DOMAIN_ID:-$default_domain}"
  if [[ ! "$target_domain" =~ ^(0|[1-9][0-9]*)$ ]] || (( target_domain > 232 )); then
    echo "错误：无效的 ROS_DOMAIN_ID='$target_domain'（须为 0..232 的十进制整数且不含前导零，如使用 10 而非 010）。" >&2
    return 1
  fi
  target_localhost="${ROS_LOCALHOST_ONLY:-1}"

  # 4. 预检基础 ROS 与所有目标工作空间的安装区，任一缺失立即中止，不半途污染当前 Shell。
  if [[ ! -r /opt/ros/humble/setup.bash ]]; then
    echo '错误：缺少 /opt/ros/humble/setup.bash，请先安装 ROS 2 Humble。' >&2
    return 1
  fi

  if [[ -n "$extra_underlays" ]]; then
    IFS=: read -r -a raw_underlays <<< "$extra_underlays"
    for inst_dir in "${raw_underlays[@]}"; do
      [[ -z "$inst_dir" ]] && continue
      if [[ ! -r "$inst_dir/local_setup.bash" ]]; then
        echo "错误：R2_UNDERLAYS 指定的安装区不可读：$inst_dir/local_setup.bash" >&2
        return 1
      fi
      install_queue+=("$(/usr/bin/realpath -- "$inst_dir")") || return 1
    done
  fi

  for ws in "${req_ws[@]}"; do
    if [[ -z "$ws" || ! -r "$ws/install/local_setup.bash" ]]; then
      echo "错误：缺少工作空间安装区：$ws/install/local_setup.bash，请先运行对应 build_ros.sh。" >&2
      return 1
    fi
    install_queue+=("$(/usr/bin/realpath -- "$ws/install")") || return 1
  done

  for ws in "${opt_ws[@]}"; do
    [[ -z "$ws" ]] && continue
    if [[ -r "$ws/install/local_setup.bash" ]]; then
      install_queue+=("$(/usr/bin/realpath -- "$ws/install")") || return 1
    else
      echo "提示：未检测到可选安装区 $ws/install/local_setup.bash，已跳过。" >&2
    fi
  done

  # 5. 幂等加载：Humble 基础环境与各工作空间 local_setup.bash 均只加载一次。
  unset PYTHONHOME
  export PYTHONNOUSERSITE=1

  if [[ ":${AMENT_PREFIX_PATH:-}:" != *":/opt/ros/humble:"* ]]; then
    source /opt/ros/humble/setup.bash || return 1
  fi

  for inst_dir in "${install_queue[@]}"; do
    if [[ ":${COLCON_PREFIX_PATH:-}:" == *":$inst_dir:"* && ":${R2_LOADED_PREFIXES:-}:" == *":$inst_dir:"* ]]; then
      continue
    fi
    source "$inst_dir/local_setup.bash" || return 1
    export R2_LOADED_PREFIXES="${R2_LOADED_PREFIXES:+${R2_LOADED_PREFIXES}:}$inst_dir"
  done

  export R2_ENV_PROFILE="$profile"
  export R2_ACTIVE_DOMAIN="$target_domain"
  export ROS_DOMAIN_ID="$target_domain"
  export ROS_LOCALHOST_ONLY="$target_localhost"
  if [[ "$profile" == "sim" ]]; then
    export IGN_PARTITION="${IGN_PARTITION:-r2_sim_${ROS_DOMAIN_ID}}"
  fi

  if (( caller_had_custom_domain )); then
    echo "提示：[$profile] 环境已继承当前终端预设 ROS_DOMAIN_ID=${ROS_DOMAIN_ID}（默认 ${default_domain}）；请确保其他调试/观察终端使用相同域号。" >&2
  fi
}

_r2_ros_env_apply "$@"
_r2_env_rc=$?
unset -f _r2_ros_env_apply
if [[ "$_r2_env_rc" -ne 0 ]]; then
  unset _r2_env_rc
  return 1
fi
unset _r2_env_rc
