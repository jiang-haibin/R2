# GPU FP16 人工推理入口，复用摄像头入口的设备和精度核验。
import argparse
from pathlib import Path


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--source", required=True, help="图像、视频路径或相机编号")
    parser.add_argument("--model", default=str(Path.home() / "yolo_ws/models/yolo11n_ncnn_model"))
    parser.add_argument("--device", choices=["vulkan:0"], default="vulkan:0")
    parser.add_argument("--precision", choices=["fp16"], default="fp16")
    args = parser.parse_args()
    from realtime_ncnn import load_gpu_model

    model = load_gpu_model(Path(args.model).expanduser().resolve())
    params = dict(device=args.device, imgsz=640, rect=False, conf=0.25,
                  iou=0.7, max_det=300)
    source = int(args.source) if args.source.isdecimal() else args.source
    print(f"device={args.device}, precision={args.precision}, ncnn_threads=4")
    for _ in model.predict(source, stream=True, save=True,
                           project=str(Path.home() / "yolo_ws/runs"),
                           name="manual_ncnn", **params):
        pass


if __name__ == "__main__":
    main()
