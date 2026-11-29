#!/usr/bin/env python3
# 在推理虚拟环境中把训练好的 .pt 导出为 NCNN；现有输出目录不覆盖。
import argparse
from pathlib import Path
import os


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--weights', type=Path, required=True, help='训练生成的 best.pt 路径')
    args = parser.parse_args()
    weights = args.weights.expanduser().resolve()
    if not weights.is_file() or weights.suffix != '.pt':
        parser.error('weights 必须为已有 .pt 文件')
    target = weights.with_name(weights.stem + '_ncnn_model')
    if target.exists():
        parser.error(f'导出目录已存在，先使用独立模型版本目录：{target}')
    os.environ['YOLO_AUTOINSTALL'] = 'false'
    from ultralytics import YOLO
    # CPU 负责离线格式转换；实际推理入口仍显式启用 Vulkan FP16。
    result = YOLO(str(weights)).export(format='ncnn', imgsz=640, batch=1,
                                       half=False, device='cpu')
    print('NCNN 模型目录:', result)


if __name__ == '__main__':
    main()
