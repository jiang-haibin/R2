#!/usr/bin/env bash
# 复核 ROS 系统环境和独立 GPU 环境，不修改系统或安装依赖。
set -e
work_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source "$work_dir/scripts/activate_ncnn.sh"
python -m pip check
PYTHONPATH="$work_dir/src/yolo_ws" python - <<'PY'
from pathlib import Path
from yolo_ws.gpu_backend import load_gpu_model
model, backend = load_gpu_model(Path.home() / 'yolo_ws/models/yolo11n_ncnn_model')
result = model.predict(str(Path.home() / 'yolo_ws/samples/bus.jpg'),
                       device='vulkan:0', imgsz=640, rect=False,
                       verbose=False, save=False)[0]
names = [result.names[int(i)] for i in result.boxes.cls.tolist()]
assert 'bus' in names and 'person' in names, names
print('GPU FP16:', backend)
print('样例类别:', names)
PY
deactivate
unset PYTHONPATH PYTHONHOME R2_ENV_PROFILE
source /opt/ros/humble/setup.bash
/usr/bin/python3 - <<'PY'
import rclpy
import cv_bridge
import numpy
import cv2
from vision_msgs.msg import Detection2DArray
print('ROS 消息与 cv_bridge 导入通过:', numpy.__version__, cv2.__version__)
PY
