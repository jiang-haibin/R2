# 系统 Python 运行 ROS；独立 GPU 进程运行 NCNN，避免两套 OpenCV/NumPy 混用。
import copy
import json
import math
import os
from pathlib import Path
import socket
import subprocess
import threading
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import Header, String
from std_srvs.srv import SetBool
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

from .ipc import receive_packet, send_packet


class DetectorNode(Node):
    def __init__(self):
        super().__init__('detector')
        workspace = str(Path.home() / 'yolo_ws')
        defaults = {
            'input_mode': 'camera', 'camera': '0', 'video': '',
            'image_topic': '/camera/image_raw', 'frame_id': 'camera_optical_frame',
            'model': workspace + '/models/yolo11n_ncnn_model',
            'workspace': workspace,
            'inference_python': str(Path.home() / '.venvs/yolo11-ncnn/bin/python'),
            'conf': 0.25, 'fps': 0.0, 'max_frame_age_ms': 500.0,
            'capture_width': 640, 'capture_height': 480, 'capture_fps': 30.0,
            'publish_annotated': False, 'show': False, 'max_frames': 0,
        }
        # 这些参数在启动时生效；运行中用 SetBool 服务暂停或恢复检测。
        for name, value in defaults.items():
            self.declare_parameter(name, value, ParameterDescriptor(read_only=True))
        self.config = {name: self.get_parameter(name).value for name in defaults}
        cfg = self.config
        if cfg['input_mode'] not in ('camera', 'topic', 'video'):
            raise ValueError('input_mode 必须为 camera、topic 或 video')
        if not math.isfinite(cfg['conf']) or not 0 < cfg['conf'] <= 1:
            raise ValueError('conf 必须在 (0, 1]')
        for name in ('fps', 'max_frame_age_ms'):
            if not math.isfinite(cfg[name]) or cfg[name] < 0:
                raise ValueError(f'{name} 必须为有限非负数')
        if cfg['capture_width'] <= 0 or cfg['capture_height'] <= 0 or cfg['max_frames'] < 0:
            raise ValueError('图像尺寸须为正数，max_frames 须非负')
        if not math.isfinite(cfg['capture_fps']) or cfg['capture_fps'] <= 0:
            raise ValueError('capture_fps 须为有限正数')
        if cfg['show'] and not os.environ.get('DISPLAY'):
            raise ValueError('show=true 需要桌面显示环境；SSH 使用 show=false')
        if not Path(cfg['inference_python']).is_file():
            raise ValueError('推理解释器不存在：' + cfg['inference_python'])

        cv2.setNumThreads(1)
        self.bridge = CvBridge()
        self.condition = threading.Condition()
        self.stop_event = threading.Event()
        self.latest = None
        self.sequence = 0
        self.last_sequence = 0
        self.epoch = 0
        self.enabled = True
        self.done = False
        self.error = ''
        self.source_ended = False
        self.processed = 0
        self.dropped_stale = 0
        self.replaced = 0
        self.last_result_time = None
        self.last_predict_ms = 0.0
        self.started = time.monotonic()
        self.cap = None
        self.worker = None
        self.sock = None
        self.capture_thread = None
        self.inference_thread = None

        sensor_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        # 检测结果可靠传送，深度 1；下游仍需检查原始图像时间戳。
        self.detection_pub = self.create_publisher(Detection2DArray, 'detections', 1)
        self.preview_pub = self.create_publisher(CompressedImage, 'annotated/compressed', sensor_qos)
        status_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(String, 'status', status_qos)
        self.control = self.create_service(SetBool, 'set_enabled', self.set_enabled)
        self.backend = {}
        self.classes = {}
        try:
            self._start_worker()
            if cfg['input_mode'] == 'topic':
                self.subscription = self.create_subscription(Image, cfg['image_topic'],
                                                             self.on_image, sensor_qos)
            else:
                source = cfg['camera'] if cfg['input_mode'] == 'camera' else cfg['video']
                if cfg['input_mode'] == 'video' and not Path(source).expanduser().is_file():
                    raise ValueError('video 文件不存在')
                source = int(source) if cfg['input_mode'] == 'camera' and source.isdecimal() else source
                self.cap = cv2.VideoCapture(source)
                if not self.cap.isOpened():
                    raise RuntimeError(f'无法打开图像源：{source}')
                if cfg['input_mode'] == 'camera':
                    self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, cfg['capture_width'])
                    self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, cfg['capture_height'])
                    self.cap.set(cv2.CAP_PROP_FPS, cfg['capture_fps'])
                    self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
                self.raw_pub = self.create_publisher(Image, 'image_raw', sensor_qos)
                self.capture_thread = threading.Thread(target=self._capture, daemon=True)
                self.capture_thread.start()
            self.inference_thread = threading.Thread(target=self._infer, daemon=True)
            self.inference_thread.start()
            self.timer = self.create_timer(1.0, self._tick)
            self._publish_status()
            self.get_logger().info('GPU FP16 就绪；input_mode=' + cfg['input_mode'])
        except Exception:
            self.close()
            self.destroy_node()
            raise

    def _start_worker(self):
        self.sock, child = socket.socketpair()
        self.sock.settimeout(30.0)
        env = os.environ.copy()
        # 子进程不继承 ROS 库路径；模块路径由 worker.py 所在目录提供。
        for key in ('PYTHONPATH', 'PYTHONHOME', 'LD_LIBRARY_PATH',
                    'AMENT_PREFIX_PATH', 'COLCON_PREFIX_PATH'):
            env.pop(key, None)
        env.update(PYTHONNOUSERSITE='1', YOLO_AUTOINSTALL='false',
                   YOLO_CONFIG_DIR=self.config['workspace'] + '/config',
                   OMP_NUM_THREADS='4', MKL_NUM_THREADS='4')
        command = [self.config['inference_python'], '-u', str(Path(__file__).with_name('worker.py')),
                   '--fd', str(child.fileno()), '--model', self.config['model'],
                   '--workspace', self.config['workspace'], '--conf', str(self.config['conf'])]
        try:
            self.worker = subprocess.Popen(command, pass_fds=(child.fileno(),), env=env)
        finally:
            child.close()
        reply, _ = receive_packet(self.sock)
        if reply.get('kind') != 'ready':
            raise RuntimeError(reply.get('error', 'GPU 初始化失败'))
        self.backend, self.classes = reply['backend'], reply['classes']
        self.sock.settimeout(10.0)

    def _offer(self, frame, header):
        # 单槽位只保留最新图像，推理较慢时覆盖等待图像，不累积队列。
        with self.condition:
            if self.stop_event.is_set() or not self.enabled:
                return
            self.sequence += 1
            if self.latest is not None:
                self.replaced += 1
            self.latest = (self.sequence, frame, copy.deepcopy(header), self.epoch)
            self.condition.notify()

    def on_image(self, message):
        if not self.enabled:
            return
        try:
            frame = self.bridge.imgmsg_to_cv2(message, desired_encoding='bgr8')
            self._offer(np.ascontiguousarray(frame), message.header)
        except Exception as exc:
            self.get_logger().warning('跳过无法转换的图像：' + str(exc))

    def _capture(self):
        try:
            video = self.config['input_mode'] == 'video'
            rate = self.cap.get(cv2.CAP_PROP_FPS) if video else 0.0
            rate = rate if math.isfinite(rate) and rate > 0 else self.config['capture_fps']
            while not self.stop_event.is_set():
                started = time.monotonic()
                ok, frame = self.cap.read()
                if not ok:
                    if video:
                        with self.condition:
                            self.source_ended = True
                            self.condition.notify()
                        return
                    raise RuntimeError('摄像头取流失败')
                header = Header(stamp=self.get_clock().now().to_msg(),
                                frame_id=self.config['frame_id'])
                if self.raw_pub.get_subscription_count():
                    message = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
                    message.header = header
                    self.raw_pub.publish(message)
                self._offer(frame, header)
                if video:
                    self.stop_event.wait(max(0, 1.0 / rate - (time.monotonic() - started)))
        except Exception as exc:
            self._fail(str(exc))

    def _is_stale(self, header):
        budget = self.config['max_frame_age_ms']
        stamp = header.stamp.sec * 1_000_000_000 + header.stamp.nanosec
        if budget == 0 or stamp == 0:
            return False
        age_ms = (self.get_clock().now().nanoseconds - stamp) / 1e6
        return age_ms > budget or age_ms < -budget

    def _infer(self):
        next_run = 0.0
        try:
            while not self.stop_event.is_set():
                with self.condition:
                    self.condition.wait_for(lambda: self.stop_event.is_set()
                                            or self.source_ended
                                            or (self.enabled and self.latest is not None))
                    if self.stop_event.is_set():
                        return
                    if self.source_ended and self.latest is None:
                        self.done = True
                        return
                    remaining = next_run - time.monotonic()
                    if remaining > 0:
                        self.condition.wait(timeout=remaining)
                        continue
                    item, self.latest = self.latest, None
                if item is None:
                    continue
                sequence, frame, header, epoch = item
                if self._is_stale(header):
                    self.dropped_stale += 1
                    continue
                started = time.monotonic()
                payload = np.ascontiguousarray(frame).tobytes()
                send_packet(self.sock, {'kind': 'image', 'sequence': sequence,
                                       'height': frame.shape[0], 'width': frame.shape[1],
                                       'annotate': self.config['publish_annotated'] or self.config['show']},
                            payload)
                result, jpeg = receive_packet(self.sock)
                if result.get('kind') != 'result' or result.get('sequence') != sequence:
                    raise RuntimeError(result.get('error', '推理响应无效'))
                with self.condition:
                    if not self.enabled or epoch != self.epoch:
                        continue
                    if self._is_stale(header):
                        self.dropped_stale += 1
                        continue
                    self._publish_detections(result, header)
                    if jpeg and self.config['publish_annotated']:
                        message = CompressedImage(header=header, format='jpeg', data=jpeg)
                        self.preview_pub.publish(message)
                    self.processed += 1
                    self.last_sequence = sequence
                    self.last_predict_ms = result['predict_ms']
                    self.last_result_time = time.monotonic()
                if jpeg and self.config['show']:
                    image = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
                    cv2.imshow('YOLO | Radeon 780M FP16', image)
                    if cv2.waitKey(1) & 0xff in (27, ord('q'), ord('Q')):
                        self.done = True
                        return
                if self.config['max_frames'] and self.processed >= self.config['max_frames']:
                    self.done = True
                    return
                fps = self.config['fps']
                next_run = started + 1.0 / fps if fps > 0 else 0.0
        except Exception as exc:
            if not self.stop_event.is_set():
                self._fail(str(exc))

    def _publish_detections(self, result, header):
        array = Detection2DArray(header=header)
        for item in result['detections']:
            detection = Detection2D(header=header)
            x1, y1, x2, y2 = item['xyxy']
            # 坐标以原始图像左上角为原点，单位像素；此接口没有估计 3D 位姿。
            detection.bbox.center.position.x = (x1 + x2) / 2
            detection.bbox.center.position.y = (y1 + y2) / 2
            detection.bbox.size_x = x2 - x1
            detection.bbox.size_y = y2 - y1
            hypothesis = ObjectHypothesisWithPose()
            hypothesis.hypothesis.class_id = item['class_id']
            hypothesis.hypothesis.score = item['score']
            detection.results = [hypothesis]
            array.detections.append(detection)
        self.detection_pub.publish(array)

    def set_enabled(self, request, response):
        with self.condition:
            self.enabled = bool(request.data)
            self.epoch += 1
            self.latest = None
            self.condition.notify()
        response.success = not bool(self.error)
        response.message = '检测已恢复' if self.enabled else '检测已暂停'
        self._publish_status()
        return response

    def _fail(self, error):
        self.error = error
        self.get_logger().error(error)
        with self.condition:
            self.done = True
            self.condition.notify()

    def _publish_status(self):
        state = ('error' if self.error else 'stopped' if self.done else 'paused' if not self.enabled else
                 'running' if self.last_result_time is not None else 'waiting_for_image')
        data = {'state': state, 'available': not bool(self.error) and not self.done, 'enabled': self.enabled,
                'backend': self.backend, 'input_mode': self.config['input_mode'],
                'processed_frames': self.processed, 'last_sequence': self.last_sequence,
                'last_result_age_ms': None if self.last_result_time is None else
                (time.monotonic() - self.last_result_time) * 1000,
                'predict_ms': self.last_predict_ms, 'dropped_stale': self.dropped_stale,
                'replaced_pending': self.replaced, 'error': self.error, 'classes': self.classes}
        self.status_pub.publish(String(data=json.dumps(data, ensure_ascii=False)))

    def _tick(self):
        if self.worker and self.worker.poll() is not None and not self.done:
            self._fail('GPU 推理进程退出')
        self._publish_status()

    def close(self):
        self.stop_event.set()
        with self.condition:
            self.condition.notify_all()
        if self.sock:
            try:
                self.sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            self.sock.close()
        for thread in (self.inference_thread, self.capture_thread):
            if thread:
                thread.join(timeout=2.0)
        if self.cap:
            self.cap.release()
        if self.worker:
            try:
                self.worker.wait(timeout=3.0)
            except subprocess.TimeoutExpired:
                self.worker.terminate()
                try:
                    self.worker.wait(timeout=2.0)
                except subprocess.TimeoutExpired:
                    self.worker.kill()
                    self.worker.wait(timeout=2.0)
        if self.config['show']:
            cv2.destroyAllWindows()


def main(args=None):
    rclpy.init(args=args)
    node = None
    failed = False
    try:
        node = DetectorNode()
        # 在主线程退出执行器，再关闭 context；回调中 shutdown 会等待自身而卡住。
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.2)
        if rclpy.ok():
            node._publish_status()
        failed = bool(node.error)
    except KeyboardInterrupt:
        pass
    except rclpy.executors.ExternalShutdownException:
        failed = bool(node and node.error)
    finally:
        if node:
            node.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if failed:
        raise SystemExit(1)
