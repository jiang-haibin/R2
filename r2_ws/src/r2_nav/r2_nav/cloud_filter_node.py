"""ROS 2 点云预处理节点：将 MID-360 PointCloud2 过滤为 STVL 局部障碍层输入。

功能：
1. 订阅 /livox/lidar/points（PointCloud2，Best Effort 兼容传感器 QoS）；
2. 通过 tf2 查询目标水平车体系（默认 base_footprint）← 源雷达系变换；
3. 调用 pointcloud_filter 完成 NaN/近远距剔除、z_rel ∈ [0.08, 1.20] m 高度切片及 Self-CropBox；
4. 发布 /r2/lidar_points_filtered（header.frame_id = target_frame，保留原始采集时间戳）。
"""

from __future__ import annotations

import numpy as np
import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2 as pc2
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformException, TransformListener

from .pointcloud_filter import CloudFilterConfig, box3d_from_bounds, filter_points_for_costmap


class CloudFilterNode(Node):
    def __init__(self):
        super().__init__('cloud_filter')
        defaults = CloudFilterConfig()
        self.declare_parameter('input_topic', '/livox/lidar/points')
        self.declare_parameter('output_topic', '/r2/lidar_points_filtered')
        self.declare_parameter('target_frame', 'base_footprint')
        self.declare_parameter('z_min', defaults.z_min)
        self.declare_parameter('z_max', defaults.z_max)
        self.declare_parameter('min_range', defaults.min_range)
        self.declare_parameter('max_range', defaults.max_range)
        self.declare_parameter('carrying_block', False)
        self.declare_parameter('body_box', defaults.body_box.as_list())
        self.declare_parameter('block_box', defaults.block_box.as_list())

        self._target_frame = str(self.get_parameter('target_frame').value)
        self._carrying_block = bool(self.get_parameter('carrying_block').value)
        self._config = CloudFilterConfig(
            z_min=float(self.get_parameter('z_min').value),
            z_max=float(self.get_parameter('z_max').value),
            min_range=float(self.get_parameter('min_range').value),
            max_range=float(self.get_parameter('max_range').value),
            body_box=box3d_from_bounds(self.get_parameter('body_box').value, 'body_box'),
            block_box=box3d_from_bounds(self.get_parameter('block_box').value, 'block_box'),
        )
        self.add_on_set_parameters_callback(self._on_param_update)

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._pub = self.create_publisher(
            PointCloud2, str(self.get_parameter('output_topic').value), 10
        )
        self._sub = self.create_subscription(
            PointCloud2,
            str(self.get_parameter('input_topic').value),
            self._on_cloud,
            qos_profile_sensor_data,
        )
        self.get_logger().info(
            f'点云障碍滤波节点已启动：{self.get_parameter("input_topic").value} -> '
            f'{self.get_parameter("output_topic").value} (frame={self._target_frame}, '
            f'z=[{self._config.z_min}, {self._config.z_max}] m, '
            f'carrying_block={self._carrying_block}, '
            f'body_box={self._config.body_box.as_list()}, '
            f'block_box={self._config.block_box.as_list()})'
        )

    def _on_param_update(self, params):
        new_carrying = self._carrying_block
        new_body = self._config.body_box
        new_block = self._config.block_box
        try:
            for param in params:
                if param.name == 'carrying_block':
                    new_carrying = bool(param.value)
                elif param.name == 'body_box':
                    new_body = box3d_from_bounds(param.value, 'body_box')
                elif param.name == 'block_box':
                    new_block = box3d_from_bounds(param.value, 'block_box')
        except (TypeError, ValueError) as exc:
            return SetParametersResult(successful=False, reason=str(exc))

        self._carrying_block = new_carrying
        self._config = CloudFilterConfig(
            z_min=self._config.z_min,
            z_max=self._config.z_max,
            min_range=self._config.min_range,
            max_range=self._config.max_range,
            body_box=new_body,
            block_box=new_block,
        )
        return SetParametersResult(successful=True)

    def _on_cloud(self, msg: PointCloud2) -> None:
        if not msg.header.frame_id:
            return
        try:
            tf = self._tf_buffer.lookup_transform(
                self._target_frame,
                msg.header.frame_id,
                Time.from_msg(msg.header.stamp),
                timeout=Duration(seconds=0.05),
            )
        except TransformException:
            # 刚启动或仿真时间未同步时退回最新静态/动态变换，避免静默丢光首帧
            try:
                tf = self._tf_buffer.lookup_transform(
                    self._target_frame, msg.header.frame_id, Time()
                )
            except TransformException as exc:
                self.get_logger().warning(
                    f'等待 TF {self._target_frame} ← {msg.header.frame_id}：{exc}',
                    throttle_duration_sec=2.0,
                )
                return

        raw = pc2.read_points_numpy(msg, field_names=('x', 'y', 'z'), skip_nans=False)
        pts = np.asarray(raw, dtype=np.float64)
        if pts.ndim == 1 and pts.dtype.names:
            pts = np.column_stack((pts['x'], pts['y'], pts['z']))

        t = tf.transform.translation
        q = tf.transform.rotation
        filtered = filter_points_for_costmap(
            pts,
            translation=(t.x, t.y, t.z),
            quaternion_xyzw=(q.x, q.y, q.z, q.w),
            config=self._config,
            carrying_block=self._carrying_block,
        )

        header = Header()
        header.stamp = msg.header.stamp
        header.frame_id = self._target_frame
        out_msg = pc2.create_cloud_xyz32(header, filtered.tolist())
        self._pub.publish(out_msg)


def main(args=None) -> None:
    # 保留 rclpy 默认信号唤醒机制，确保无点云输入时 SIGINT/SIGTERM 也能立即退出。
    rclpy.init(args=args)
    node = None
    try:
        node = CloudFilterNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
