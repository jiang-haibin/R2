# 在上位机3核验真实 GPU、ROS 消息、服务和摄像头；不用模拟推理结果。
from pathlib import Path
import copy
import json
import os
import signal
import subprocess
import time

import cv2
from cv_bridge import CvBridge
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import String
from std_srvs.srv import SetBool
from vision_msgs.msg import Detection2DArray

ROOT = Path.home() / 'yolo_ws'
QA = Path.home() / 'robot_data/deployment/yolo-ros2-staging-20261001/verification'
QA.mkdir(parents=True, exist_ok=True)


class Probe(Node):
    def __init__(self):
        super().__init__('yolo_interface_test')
        sensor = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        retained = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.results, self.previews, self.status = [], [], {}
        self.subs = [
            self.create_subscription(Detection2DArray, '/yolo/detections', self.results.append, 1),
            self.create_subscription(CompressedImage, '/yolo/annotated/compressed', self.previews.append, sensor),
            self.create_subscription(String, '/yolo/status', self.on_status, retained),
        ]
        self.publisher = self.create_publisher(Image, '/camera/image_raw', sensor)
        self.client = self.create_client(SetBool, '/yolo/set_enabled')

    def on_status(self, message):
        self.status = json.loads(message.data)

    def wait_for(self, condition, timeout=15):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if condition():
                return
        raise AssertionError('等待接口状态超时：' + str(self.status))

    def spin_for(self, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.02)

    def publish(self, image, age_seconds=0):
        message = CvBridge().cv2_to_imgmsg(image, encoding='bgr8')
        stamp = self.get_clock().now().nanoseconds - int(age_seconds * 1e9)
        message.header.stamp.sec, message.header.stamp.nanosec = divmod(stamp, 1_000_000_000)
        message.header.frame_id = 'qa_camera_optical_frame'
        self.publisher.publish(message)
        return (message.header.stamp.sec, message.header.stamp.nanosec)

    def enable(self, enabled):
        assert self.client.wait_for_service(timeout_sec=3)
        future = self.client.call_async(SetBool.Request(data=enabled))
        self.wait_for(future.done, 5)
        assert future.result().success

    def publish_until(self, image, condition, timeout=10, age_seconds=0):
        # 传感器使用 best effort，测试发送图像流，不要求首次单帧必达。
        stamps = set()
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            stamps.add(self.publish(image, age_seconds))
            self.spin_for(0.15)
            if condition():
                return stamps
        raise AssertionError('连续发送图像后仍未收到检测结果')


def start(command, name):
    log = (QA / (name + '.log')).open('w')
    proc = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                            start_new_session=True)
    return proc, log


def stop(proc, log):
    if proc.poll() is None:
        os.killpg(proc.pid, signal.SIGINT)
        try:
            proc.wait(timeout=10)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGTERM)
            proc.wait(timeout=5)
    log.close()


def main():
    rclpy.init()
    probe = Probe()
    report = {}
    proc = log = None
    try:
        image = cv2.imread(str(ROOT / 'samples/bus.jpg'))
        assert image is not None
        proc, log = start(['ros2', 'run', 'yolo_ws', 'detector', '--ros-args',
                           '-r', '__ns:=/yolo', '-p', 'input_mode:=topic',
                           '-p', 'publish_annotated:=true'], 'topic_node')
        probe.wait_for(lambda: probe.status.get('available') and
                       probe.publisher.get_subscription_count() > 0, 30)
        backend = probe.status['backend']
        assert backend['device'] == 'vulkan:0' and backend['precision'] == 'fp16'
        assert backend['fp16_storage'] and backend['fp16_arithmetic']
        assert not subprocess.run(['fuser', '/dev/video0'], capture_output=True, text=True).stdout.strip()
        stamps = probe.publish_until(image, lambda: bool(probe.results) and bool(probe.previews))
        result = probe.results[-1]
        assert (result.header.stamp.sec, result.header.stamp.nanosec) in stamps
        assert result.header.frame_id == 'qa_camera_optical_frame'
        names = [d.results[0].hypothesis.class_id for d in result.detections]
        assert names.count('bus') == 1 and names.count('person') == 4, names
        for detection in result.detections:
            assert detection.header == result.header
            box = detection.bbox
            assert 0 <= box.center.position.x <= image.shape[1]
            assert 0 <= box.center.position.y <= image.shape[0]
            assert box.size_x > 0 and box.size_y > 0
        preview = probe.previews[-1]
        decoded = CvBridge().compressed_imgmsg_to_cv2(preview, desired_encoding='bgr8')
        assert decoded.shape[:2] == image.shape[:2]
        assert preview.header == result.header
        report['topic_input'] = {'classes': names, 'stamp_preserved': True,
                                 'frame_id_preserved': True, 'preview_shape': list(decoded.shape)}

        probe.enable(False)
        probe.spin_for(0.3)
        baseline = len(probe.results)
        for _ in range(4):
            probe.publish(image)
            probe.spin_for(0.15)
        assert len(probe.results) == baseline
        assert probe.status['state'] == 'paused'
        probe.enable(True)
        probe.publish_until(image, lambda: len(probe.results) > baseline)
        report['pause_resume'] = True

        probe.spin_for(0.2)
        stale_before = probe.status.get('dropped_stale', 0)
        baseline = len(probe.results)
        probe.publish_until(image, lambda: probe.status.get('dropped_stale', 0) > stale_before,
                            timeout=5, age_seconds=2)
        assert len(probe.results) == baseline
        report['stale_image_rejected'] = True
        stop(proc, log)
        proc = log = None

        probe.status = {}
        baseline = len(probe.results)
        proc, log = start(['ros2', 'launch', 'yolo_ws', 'yolo.launch.py',
                           'max_frames:=20', 'show:=false'], 'camera_launch')
        probe.wait_for(lambda: proc.poll() is not None, 45)
        assert proc.returncode == 0
        assert len(probe.results) > baseline
        assert probe.status.get('processed_frames') == 20, probe.status
        assert not subprocess.run(['fuser', '/dev/video0'], capture_output=True, text=True).stdout.strip()
        report['camera_launch'] = {'processed_frames': 20,
                                   'received_arrays': len(probe.results) - baseline,
                                   'camera_released': True}
        stop(proc, log)
        proc = log = None

        bad = subprocess.run(['ros2', 'run', 'yolo_ws', 'detector', '--ros-args',
                              '-r', '__ns:=/yolo', '-p', 'input_mode:=topic',
                              '-p', 'model:=/nonexistent/ncnn_model'],
                             capture_output=True, text=True, timeout=20)
        (QA / 'missing_model.log').write_text(bad.stdout + bad.stderr)
        assert bad.returncode != 0
        report['missing_model_exits_with_error'] = bad.returncode
        report['backend'] = backend
        (QA / 'interface-report.json').write_text(json.dumps(report, indent=2) + '\n')
        print(json.dumps(report, indent=2), flush=True)
    finally:
        if proc:
            stop(proc, log)
        probe.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
