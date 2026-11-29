#!/usr/bin/env bash
# 在独立终端加载 GPU 验证环境，不继承 ROS Python 路径。
if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
  echo '请使用 source ~/yolo_ws/scripts/activate_ncnn.sh' >&2
  exit 1
fi
unset PYTHONPATH PYTHONHOME
export PYTHONNOUSERSITE=1
export YOLO_CONFIG_DIR="$HOME/yolo_ws/config"
export YOLO_AUTOINSTALL=false
export OMP_NUM_THREADS=4
export MKL_NUM_THREADS=4
# 本机已核实此 ICD 对应 780M，排除 CPU 软件 Vulkan 设备。
export VK_ICD_FILENAMES=/usr/share/vulkan/icd.d/radeon_icd.x86_64.json
source "$HOME/.venvs/yolo11-ncnn/bin/activate"
