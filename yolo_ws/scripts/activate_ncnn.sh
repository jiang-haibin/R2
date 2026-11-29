#!/usr/bin/env bash
# 在独立终端加载 GPU 验证环境，禁止与 ROS Python 环境在同一终端混叠。
if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
  echo '请使用 source ~/yolo_ws/scripts/activate_ncnn.sh' >&2
  exit 1
fi
if [[ -n "${R2_ENV_PROFILE:-}" && "${R2_ENV_PROFILE}" != "ncnn" ]] || [[ -n "${ROS_DISTRO:-}" ]]; then
  echo '错误：当前终端已加载 ROS 环境，请勿在同一终端混用 activate_ncnn.sh（会清空 ROS PYTHONPATH）；请新开终端。' >&2
  return 1
fi
_ncnn_had_u=0
[[ $- == *u* ]] && _ncnn_had_u=1
set +u
unset PYTHONPATH PYTHONHOME
export PYTHONNOUSERSITE=1
export YOLO_CONFIG_DIR="$HOME/yolo_ws/config"
export YOLO_AUTOINSTALL=false
export OMP_NUM_THREADS=4
export MKL_NUM_THREADS=4
# 本机已核实此 ICD 对应 780M，排除 CPU 软件 Vulkan 设备。
export VK_ICD_FILENAMES=/usr/share/vulkan/icd.d/radeon_icd.x86_64.json
if ! source "$HOME/.venvs/yolo11-ncnn/bin/activate"; then
  (( _ncnn_had_u )) && set -u
  unset _ncnn_had_u
  return 1
fi
unset R2_ENV_PROFILE
declare -gx R2_ENV_PROFILE="ncnn"
(( _ncnn_had_u )) && set -u
unset _ncnn_had_u
