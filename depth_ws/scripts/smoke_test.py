#!/usr/bin/env python3
"""对已运行的相机做限时取流验收，记录图像、内参和有效深度，不宣称测距精度。"""
import argparse
import json
import time
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, PointCloud2


class CameraCheck(Node):
    def __init__(self, name):
        super().__init__('depth_camera_smoke_test')
        self.streams = {}
        self.intrinsics = {}
        self.depth_samples = []
        self.depth_valid_fraction = []
        self.errors = []
        self.points = 0
        for stream in ('depth', 'color'):
            self.create_subscription(
                Image, f'/{name}/{stream}/image_raw',
                lambda msg, key=stream: self.on_image(key, msg), qos_profile_sensor_data)
            self.create_subscription(
                CameraInfo, f'/{name}/{stream}/camera_info',
                lambda msg, key=stream: self.on_info(key, msg), qos_profile_sensor_data)
        self.create_subscription(
            PointCloud2, f'/{name}/depth/points', self.on_points, qos_profile_sensor_data)

    def on_info(self, key, msg):
        self.intrinsics[key] = {'width': msg.width, 'height': msg.height,
                                'frame_id': msg.header.frame_id, 'k': list(msg.k),
                                'd': list(msg.d), 'distortion_model': msg.distortion_model}

    def on_points(self, msg):
        if msg.width * msg.height and msg.data:
            self.points += 1

    def on_image(self, key, msg):
        now = time.monotonic()
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        entry = self.streams.setdefault(key, {'frames': 0, 'first': now, 'last': now,
                                              'previous_stamp_ns': 0, 'backwards_stamps': 0})
        if entry['previous_stamp_ns'] and stamp < entry['previous_stamp_ns']:
            entry['backwards_stamps'] += 1
        entry.update(last=now, previous_stamp_ns=stamp, width=msg.width, height=msg.height,
                     encoding=msg.encoding, frame_id=msg.header.frame_id, step=msg.step)
        entry['frames'] += 1
        if key != 'depth':
            return
        if msg.encoding != '16UC1' or msg.step % 2 or len(msg.data) < msg.step * msg.height:
            self.errors.append('深度图编码或数据长度不符合16UC1要求')
            return
        dtype = '>u2' if msg.is_bigendian else '<u2'
        image = np.frombuffer(msg.data, dtype=dtype, count=msg.step // 2 * msg.height)
        image = image.reshape(msg.height, msg.step // 2)[:, :msg.width]
        self.depth_valid_fraction.append(float(np.count_nonzero(image) / image.size))
        cx, cy = msg.width // 2, msg.height // 2
        patch = image[max(0, cy-10):cy+11, max(0, cx-10):cx+11]
        values = patch[patch > 0]
        if values.size:
            self.depth_samples.append(float(np.median(values)))

    def summary(self):
        streams = {}
        for key, value in self.streams.items():
            value = dict(value)
            elapsed = value.pop('last') - value.pop('first')
            value['observed_fps'] = round((value['frames'] - 1) / elapsed, 2) if elapsed > 0 else 0
            streams[key] = value
        result = {'streams': streams, 'camera_info': self.intrinsics,
                  'pointcloud_frames': self.points, 'errors': sorted(set(self.errors)),
                  'depth_unit': 'mm', 'depth_observation_is_range_accuracy_test': False}
        if self.depth_samples:
            result['center_roi_median_mm'] = {'min': min(self.depth_samples),
                                              'max': max(self.depth_samples),
                                              'median': float(np.median(self.depth_samples))}
        if self.depth_valid_fraction:
            result['mean_depth_valid_fraction'] = float(np.mean(self.depth_valid_fraction))
        result['passed'] = (not self.errors
                            and all(streams.get(key, {}).get('frames', 0) >= 10 for key in ('depth', 'color'))
                            and all(key in self.intrinsics for key in ('depth', 'color'))
                            and bool(self.depth_valid_fraction)
                            and max(self.depth_valid_fraction) > 0)
        return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--duration', type=float, default=20)
    parser.add_argument('--camera-name', default='camera')
    parser.add_argument('--expect-points', action='store_true')
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    rclpy.init()
    node = CameraCheck(args.camera_name)
    try:
        deadline = time.monotonic() + args.duration
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        result = node.summary()
        if args.expect_points and not result['pointcloud_frames']:
            result['passed'] = False
        Path(args.output).write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding='utf-8')
        print(json.dumps(result, ensure_ascii=False, indent=2))
        return 0 if result['passed'] else 2
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
