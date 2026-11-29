# 在独立虚拟环境运行 GPU 推理，通过本机 socket 接收 BGR8 图像。
import argparse
import socket
import time
import traceback
from ipc import receive_packet, send_packet


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--fd', type=int, required=True)
    parser.add_argument('--model', required=True)
    parser.add_argument('--workspace', required=True)
    parser.add_argument('--conf', type=float, required=True)
    args = parser.parse_args()
    sock = socket.socket(fileno=args.fd)
    try:
        import cv2
        import numpy as np
        from gpu_backend import load_gpu_model
        model, backend = load_gpu_model(args.model, args.workspace)
        send_packet(sock, {'kind': 'ready', 'backend': backend,
                           'classes': {str(k): v for k, v in model.names.items()}})
        while True:
            header, raw = receive_packet(sock)
            if header.get('kind') == 'stop':
                return
            height, width = int(header['height']), int(header['width'])
            if height <= 0 or width <= 0 or len(raw) != height * width * 3:
                raise ValueError('BGR8 图像尺寸和字节数不符')
            frame = np.frombuffer(raw, dtype=np.uint8).reshape(height, width, 3)
            started = time.perf_counter()
            result = model.predict(frame, device='vulkan:0', imgsz=640, rect=False,
                                   conf=args.conf, iou=0.7, max_det=300,
                                   verbose=False, save=False)[0]
            elapsed = (time.perf_counter() - started) * 1000
            boxes = result.boxes
            detections = [
                {'class_id': result.names[int(cls)], 'score': float(score), 'xyxy': xyxy}
                for xyxy, cls, score in zip(boxes.xyxy.cpu().tolist(),
                                           boxes.cls.cpu().tolist(), boxes.conf.cpu().tolist())
            ]
            image = b''
            if header.get('annotate'):
                ok, encoded = cv2.imencode('.jpg', result.plot(line_width=2),
                                           [cv2.IMWRITE_JPEG_QUALITY, 85])
                if not ok:
                    raise RuntimeError('标注图 JPEG 编码失败')
                image = encoded.tobytes()
            send_packet(sock, {'kind': 'result', 'sequence': header['sequence'],
                               'detections': detections, 'predict_ms': elapsed}, image)
    except KeyboardInterrupt:
        pass
    except (EOFError, BrokenPipeError, ConnectionResetError):
        pass
    except Exception as exc:
        try:
            send_packet(sock, {'kind': 'error', 'error': str(exc)})
        except OSError:
            pass
        traceback.print_exc()
        raise
    finally:
        sock.close()


if __name__ == '__main__':
    main()
