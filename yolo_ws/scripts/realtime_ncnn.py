#!/usr/bin/env python3
# 外接摄像头实时检测；沿用上位机3已验证的 NCNN Vulkan FP16 配置。
import argparse
import math
import os
from pathlib import Path
import re
import sys
import time


def camera_source(value):
    # Ultralytics 的摄像头入口要求数字编号，将 Linux 设备路径还原为编号。
    if value.isdecimal():
        return int(value)
    path = Path(value).expanduser().resolve()
    match = re.fullmatch(r"video(\d+)", path.name)
    if str(path).startswith("/dev/") and match:
        return int(match.group(1))
    raise ValueError("--camera 请填写 0、1 等编号，或 /dev/video0、/dev/v4l/by-id/... 路径")


def load_gpu_model(model_path):
    # 与 ROS 工作进程共用 GPU FP16 核验，只有推理环境导入该模块。
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src/yolo_ws"))
    from yolo_ws.gpu_backend import load_gpu_model as load
    return load(model_path)[0]


def main():
    parser = argparse.ArgumentParser(description="上位机3外接摄像头检测：780M Vulkan FP16")
    source_args = parser.add_mutually_exclusive_group()
    source_args.add_argument("--camera", default="0", help="摄像头编号或 /dev/video* 路径，默认 0")
    source_args.add_argument("--video", type=Path, help="使用本地视频回放，供无摄像头时验证")
    parser.add_argument("--model", type=Path,
                        default=Path.home() / "yolo_ws/models/yolo11n_ncnn_model")
    parser.add_argument("--fps", type=float, default=0, help="检测频率上限，单位 Hz；0 表示不限频，默认 0")
    parser.add_argument("--conf", type=float, default=0.25, help="置信度阈值，默认 0.25")
    parser.add_argument("--no-show", action="store_true", help="不显示窗口，供 SSH 测试使用")
    parser.add_argument("--max-frames", type=int, default=0, help="处理指定帧数后退出，0 表示不限")
    args = parser.parse_args()
    if not math.isfinite(args.fps) or args.fps < 0 or not 0 < args.conf <= 1 or args.max_frames < 0:
        parser.error("fps 须为有限非负数（0 表示不限频），conf 须在 (0, 1]，max-frames 须非负")
    if sys.platform.startswith("linux") and not args.no_show and not os.environ.get("DISPLAY"):
        parser.error("显示窗口请在上位机桌面终端运行；SSH 测试请加 --no-show")
    if args.video:
        source = str(args.video.expanduser().resolve())
        if not Path(source).is_file():
            parser.error(f"视频文件不存在：{source}")
    else:
        source = camera_source(args.camera)

    import cv2

    model = load_gpu_model(args.model.expanduser().resolve())
    # 摄像头后台持续取流，只保留最新帧，限频时不逐帧积压；不会保存图片或视频。
    stream = model.predict(source=source, stream=True, stream_buffer=False,
                           device="vulkan:0", imgsz=640, rect=False,
                           conf=args.conf, iou=0.7, max_det=300,
                           save=False, show=False, verbose=False)
    window = "YOLO11 | Radeon 780M FP16 | Q / ESC to quit"
    count = 0
    first = previous = time.perf_counter()
    period = 1.0 / args.fps if args.fps > 0 else None
    rate_label = f"{args.fps:g} Hz" if period is not None else "不限频"
    print(f"GPU=780M, FP16, imgsz=640, source={source}, rate_limit={rate_label}", flush=True)
    print("COCO 通用类别测试；窗口按 Q / Esc 退出，终端可按 Ctrl+C。", flush=True)
    iteration_started = time.perf_counter()
    try:
        for result in stream:
            now = time.perf_counter()
            current_fps = 1.0 / max(now - previous, 1e-6)
            previous = now
            count += 1
            if not args.no_show:
                frame = result.plot(line_width=2)
                predict_ms = sum(result.speed.values())
                cv2.putText(frame, f"FP16  {current_fps:.1f} FPS  predict {predict_ms:.1f} ms",
                            (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 0), 2)
                cv2.imshow(window, frame)
                key = cv2.waitKey(1) & 0xFF
                if key in (27, ord("q"), ord("Q")):
                    break
                if cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1:
                    break
            if count == 1 or now - first >= 2:
                print(f"frame={count}, detections={len(result.boxes)}, detect_fps={current_fps:.1f}",
                      flush=True)
                first = now
            if args.max_frames and count >= args.max_frames:
                break
            # 仅显式限频时等待；默认按相机取流和推理能力连续处理最新帧。
            if period is not None:
                remaining = period - (time.perf_counter() - iteration_started)
                if remaining > 0:
                    time.sleep(remaining)
            iteration_started = time.perf_counter()
    except KeyboardInterrupt:
        pass
    finally:
        stream.close()
        dataset = getattr(model.predictor, "dataset", None)
        if hasattr(dataset, "close"):
            dataset.close()
        elif getattr(dataset, "cap", None) is not None:
            dataset.cap.release()
        if not args.no_show:
            cv2.destroyAllWindows()
        print(f"已退出，处理 {count} 帧。", flush=True)


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:
        print(f"启动或运行失败：{exc}", file=sys.stderr)
        sys.exit(1)
