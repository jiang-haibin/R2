#!/usr/bin/env bash
# R2 公共 ROS 2 环境加载器：统一处理虚拟环境拦截、模式互斥、通信域对齐与工作空间幂等叠加。
# 供各工作空间 scripts/activate_ros.sh 内部 source 调用，请勿直接作为子进程执行。
if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
  echo '请通过 source <工作空间>/scripts/activate_ros.sh 加载环境，不要直接执行 ros_env.sh。' >&2
  exit 1
fi

# 临时关闭 nounset（ROS 2 Humble 官方 setup.bash 引用了未绑定的 AMENT_TRACE_SETUP_FILES），退出前原样恢复。
_r2_had_nounset=0
[[ $- == *u* ]] && _r2_had_nounset=1
set +u

_r2_ros_env_apply() {
  local profile="" extra_underlays=""
  local -a req_ws=() opt_ws=() install_queue=() raw_underlays=()
  local ws inst_dir default_domain real_reserved_domain=81
  local target_domain target_localhost target_part caller_had_custom_domain=0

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
    real) default_domain="$real_reserved_domain" ;;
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

  # 确定候选域与回环设置，并在二次叠加时拦截中途篡改。
  target_domain="${ROS_DOMAIN_ID:-$default_domain}"
  target_localhost="${ROS_LOCALHOST_ONLY:-1}"

  if [[ -n "${R2_ENV_PROFILE:-}" ]]; then
    if [[ -n "${R2_ACTIVE_DOMAIN:-}" && "$target_domain" != "$R2_ACTIVE_DOMAIN" ]]; then
      echo "错误：当前终端已锁定 ROS_DOMAIN_ID=${R2_ACTIVE_DOMAIN}，禁止中途改为 '${target_domain}'；如需切换通信域请新开终端。" >&2
      return 1
    fi
    if [[ -n "${R2_ACTIVE_LOCALHOST:-}" && "$target_localhost" != "$R2_ACTIVE_LOCALHOST" ]]; then
      echo "错误：当前终端已锁定 ROS_LOCALHOST_ONLY=${R2_ACTIVE_LOCALHOST}，禁止中途改为 '${target_localhost}'；请新开终端。" >&2
      return 1
    fi
  elif [[ "$target_domain" != "$default_domain" ]]; then
    caller_had_custom_domain=1
  fi

  # 3. 严格校验通信域（0..232 最多三位十进制整数，防溢出、无空格、无前导零）与实机域保护。
  if [[ ! "$target_domain" =~ ^(0|[1-9][0-9]{0,2})$ ]] || (( target_domain > 232 )); then
    echo "错误：无效的 ROS_DOMAIN_ID='$target_domain'（须为 0..232 的十进制整数，不含空格与前导零，如使用 10 而非 010）。" >&2
    return 1
  fi
  if [[ "$profile" == "sim" && "$target_domain" == "$real_reserved_domain" ]]; then
    echo "错误：ROS_DOMAIN_ID=${real_reserved_domain} 为实机保留域，禁止仿真环境进入以免虚拟雷达/IMU 污染真车话题；如需将 r2_ws 接入仿真，请在业务终端使用 ROS_DOMAIN_ID=87。" >&2
    return 1
  fi
  if [[ "$target_localhost" != "0" && "$target_localhost" != "1" ]]; then
    echo "错误：无效的 ROS_LOCALHOST_ONLY='$target_localhost'（ROS 2 底层仅识别 '0' 或 '1'，请勿填写 true/false）。" >&2
    return 1
  fi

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

  # 6. 分区计算与 launch 保持一致：未设置或原值为默认格式 r2_sim_<旧域> 时随 target_domain 重算；自定义分区名保留。
  if [[ -z "${IGN_PARTITION:-}" || "${IGN_PARTITION}" =~ ^r2_sim_[0-9]+$ ]]; then
    target_part="r2_sim_${target_domain}"
  else
    target_part="${IGN_PARTITION}"
  fi

  # 使用 unset + declare -gx 持久化导出，确保 'ROS_DOMAIN_ID=90 source ...' 行内前缀写法返回后不被 Bash 临时栈清空。
  unset R2_ENV_PROFILE R2_ACTIVE_DOMAIN R2_ACTIVE_LOCALHOST ROS_DOMAIN_ID ROS_LOCALHOST_ONLY
  declare -gx R2_ENV_PROFILE="$profile"
  declare -gx R2_ACTIVE_DOMAIN="$target_domain"
  declare -gx R2_ACTIVE_LOCALHOST="$target_localhost"
  declare -gx ROS_DOMAIN_ID="$target_domain"
  declare -gx ROS_LOCALHOST_ONLY="$target_localhost"
  if [[ "$profile" == "sim" ]]; then
    unset IGN_PARTITION
    declare -gx IGN_PARTITION="$target_part"
  fi

  if (( caller_had_custom_domain )); then
    echo "提示：[$profile] 环境已启用自定义 ROS_DOMAIN_ID=${ROS_DOMAIN_ID}（默认 ${default_domain}）；请确保其他调试/观察终端使用相同域号。" >&2
  fi
}

_r2_ros_env_apply "$@"
_r2_env_rc=$?
unset -f _r2_ros_env_apply
(( _r2_had_nounset )) && set -u
unset _r2_had_nounset
if [[ "$_r2_env_rc" -ne 0 ]]; then
  unset _r2_env_rc
  return 1
fi
unset _r2_env_rc
