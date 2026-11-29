# GPU FP16 公共加载入口；ROS 系统 Python 不导入本文件中的推理依赖。
import os
from pathlib import Path


def load_gpu_model(model_path, work_dir=None):
    model_path = Path(model_path).expanduser().resolve()
    work_dir = Path(work_dir or Path.home() / 'yolo_ws')
    if not model_path.is_dir() or not list(model_path.glob('*.param')):
        raise RuntimeError(f'NCNN 模型目录缺失：{model_path}')
    os.environ['YOLO_AUTOINSTALL'] = 'false'
    os.environ.setdefault('YOLO_CONFIG_DIR', str(work_dir / 'config'))
    icd = Path('/usr/share/vulkan/icd.d/radeon_icd.x86_64.json')
    if not icd.is_file():
        raise RuntimeError('缺少已验证的 Radeon Vulkan ICD')
    os.environ['VK_ICD_FILENAMES'] = str(icd)

    import cv2
    import ncnn
    import numpy as np
    import torch
    from ultralytics import YOLO

    if ncnn.get_gpu_count() < 1:
        raise RuntimeError('未找到 Vulkan GPU，不回退 CPU')
    info = ncnn.get_gpu_device(0).info
    info = info() if callable(info) else info
    vendor = info.vendor_id() if callable(info.vendor_id) else info.vendor_id
    device = info.device_id() if callable(info.device_id) else info.device_id
    if (vendor, device) != (0x1002, 0x1900):
        raise RuntimeError('Vulkan 0 不是已验证的 Radeon 780M')

    torch.set_num_threads(4)
    torch.set_num_interop_threads(1)
    cv2.setNumThreads(1)
    factory, nets = ncnn.Net, []

    def configured_net():
        # 加载权重之前设置精度，导出模型的 half 参数不替代这些运行设置。
        net = factory()
        net.opt.num_threads = 4
        net.opt.use_fp16_packed = True
        net.opt.use_fp16_storage = True
        net.opt.use_fp16_arithmetic = True
        net.opt.use_bf16_storage = False
        nets.append(net)
        return net

    ncnn.Net = configured_net
    try:
        model = YOLO(str(model_path), task='detect')
        model.predict(np.zeros((640, 640, 3), dtype=np.uint8), device='vulkan:0',
                      imgsz=640, rect=False, verbose=False, save=False)
    finally:
        ncnn.Net = factory
    torch.set_num_threads(4)
    if not nets or not nets[0].opt.use_vulkan_compute:
        raise RuntimeError('NCNN 未实际启用 Vulkan，不回退 CPU')
    opts = nets[0].opt
    if not all((opts.use_fp16_packed, opts.use_fp16_storage, opts.use_fp16_arithmetic)):
        raise RuntimeError('NCNN FP16 设置未生效')
    return model, {'device': 'vulkan:0', 'precision': 'fp16', 'gpu': 'Radeon 780M',
                   'ncnn_threads': opts.num_threads, 'torch_threads': torch.get_num_threads(),
                   'fp16_packed': True, 'fp16_storage': True, 'fp16_arithmetic': True}
