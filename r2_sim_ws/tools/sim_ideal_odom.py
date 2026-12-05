"""仿真阶段 1 专用：将 Gazebo 理想底盘里程计适配为标准 Nav2 TF 与 /odom。

职责边界：
- 仅用于“理想定位基线”阶段（验证 Nav2 规划、控制、停稳与绕障）；
- 切换到 FAST-LIO2 + 旧图匹配时必须整体关闭本节点，严守每条 TF 单发布者原则；
- 不消费也不篡改 /sim/ground_truth/odometry，真值话题继续留给独立误差评估工具。

坐标链：
  map --(静态出生位姿)--> odom --(动态连续位姿)--> base_link --(静态外参)--> mid360_link
                                                     └--(静态零偏)--> base_footprint
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import sys


def wrap_angle(rad: float) -> float:
    """将弧度角折叠到 (-pi, pi]。"""
    return math.atan2(math.sin(rad), math.cos(rad))


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    """从四元数提取绕 Z 轴偏航角 yaw（弧度）。"""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def quaternion_from_rpy(roll: float, pitch: float, yaw: float) -> tuple[float, float, float, float]:
    """将外旋 XYZ（RPY，弧度）转为四元数 (x, y, z, w)。"""
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


@dataclass(frozen=True)
class PlanarPose:
    """平面位姿 (x, y, yaw)，单位 m 与 rad。"""

    x: float
    y: float
    yaw: float


@dataclass(frozen=True)
class PlanarTwist:
    """车体系平面速度 (vx, vy, wz)，单位 m/s 与 rad/s。"""

    vx: float
    vy: float
    wz: float


def compose_se2(a: PlanarPose, b: PlanarPose) -> PlanarPose:
    """计算 SE(2) 位姿合成 T_a * T_b。"""
    c, s = math.cos(a.yaw), math.sin(a.yaw)
    return PlanarPose(
        x=a.x + c * b.x - s * b.y,
        y=a.y + s * b.x + c * b.y,
        yaw=wrap_angle(a.yaw + b.yaw),
    )


def inverse_compose_se2(origin: PlanarPose, target: PlanarPose) -> PlanarPose:
    """计算相对位姿 T_origin^{-1} * T_target。"""
    dx = target.x - origin.x
    dy = target.y - origin.y
    c, s = math.cos(origin.yaw), math.sin(origin.yaw)
    return PlanarPose(
        x=c * dx + s * dy,
        y=-s * dx + c * dy,
        yaw=wrap_angle(target.yaw - origin.yaw),
    )


class IdealOdomAdapter:
    """无 ROS 依赖的纯数学适配器，便于在本机直接运行单元测试。"""

    # 36 维行主序对角协方差模板（理想仿真下给较小非零值，避免下游求逆奇异）
    POSE_COV = tuple(
        v if i in (0, 7, 14, 21, 28, 35) else 0.0
        for i in range(36)
        for v in (1e-4 if i in (0, 7, 35) else 1e-6,)
    )
    TWIST_COV = tuple(
        v if i in (0, 7, 14, 21, 28, 35) else 0.0
        for i in range(36)
        for v in (1e-4 if i in (0, 7, 35) else 1e-6,)
    )

    def __init__(
        self,
        spawn_x: float,
        spawn_y: float,
        spawn_yaw: float = 0.0,
        odom_pose_is_world: bool = True,
    ):
        for name, val in (('spawn_x', spawn_x), ('spawn_y', spawn_y), ('spawn_yaw', spawn_yaw)):
            if not math.isfinite(val):
                raise ValueError(f'{name} 必须为有限数')
        self.map_to_odom = PlanarPose(float(spawn_x), float(spawn_y), wrap_angle(float(spawn_yaw)))
        self.odom_pose_is_world = bool(odom_pose_is_world)
        self._last_stamp_ns: int | None = None

    def convert(
        self,
        stamp_ns: int,
        raw_pose: PlanarPose,
        raw_twist: PlanarTwist,
    ) -> tuple[PlanarPose, PlanarTwist] | None:
        """将 /sim/chassis/odom 转为 odom → base_link 位姿与车体系平面速度。

        返回 None 表示输入含非有限值或时间戳倒退（已过滤）。
        """
        values = (raw_pose.x, raw_pose.y, raw_pose.yaw, raw_twist.vx, raw_twist.vy, raw_twist.wz)
        if not all(math.isfinite(v) for v in values):
            return None
        if self._last_stamp_ns is not None and stamp_ns < self._last_stamp_ns:
            return None
        self._last_stamp_ns = stamp_ns

        if self.odom_pose_is_world:
            odom_to_base = inverse_compose_se2(self.map_to_odom, raw_pose)
        else:
            odom_to_base = PlanarPose(raw_pose.x, raw_pose.y, wrap_angle(raw_pose.yaw))
        clean_twist = PlanarTwist(raw_twist.vx, raw_twist.vy, raw_twist.wz)
        return odom_to_base, clean_twist


def _run_ros_node() -> None:
    import rclpy
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import Odometry
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

    class SimIdealOdomNode(Node):
        def __init__(self):
            super().__init__('sim_ideal_odom')
            self.declare_parameter('input_topic', '/sim/chassis/odom')
            self.declare_parameter('output_topic', '/odom')
            self.declare_parameter('map_frame', 'map')
            self.declare_parameter('odom_frame', 'odom')
            self.declare_parameter('base_frame', 'base_link')
            self.declare_parameter('footprint_frame', 'base_footprint')
            self.declare_parameter('lidar_frame', 'mid360_link')
            self.declare_parameter('spawn_x', -2.2)
            self.declare_parameter('spawn_y', 0.5)
            self.declare_parameter('spawn_yaw', 0.0)
            self.declare_parameter('lidar_x', 0.0)
            self.declare_parameter('lidar_y', 0.0)
            self.declare_parameter('lidar_height', 0.60)
            self.declare_parameter('lidar_pitch', 0.0)
            self.declare_parameter('odom_pose_is_world', True)

            self._map_frame = str(self.get_parameter('map_frame').value)
            self._odom_frame = str(self.get_parameter('odom_frame').value)
            self._base_frame = str(self.get_parameter('base_frame').value)
            self._footprint_frame = str(self.get_parameter('footprint_frame').value)
            self._lidar_frame = str(self.get_parameter('lidar_frame').value)

            spawn_x = float(self.get_parameter('spawn_x').value)
            spawn_y = float(self.get_parameter('spawn_y').value)
            spawn_yaw = float(self.get_parameter('spawn_yaw').value)
            odom_pose_is_world = bool(self.get_parameter('odom_pose_is_world').value)

            self._adapter = IdealOdomAdapter(
                spawn_x=spawn_x,
                spawn_y=spawn_y,
                spawn_yaw=spawn_yaw,
                odom_pose_is_world=odom_pose_is_world,
            )
            self._static_broadcaster = StaticTransformBroadcaster(self)
            self._tf_broadcaster = TransformBroadcaster(self)
            self._odom_pub = self.create_publisher(
                Odometry, str(self.get_parameter('output_topic').value), 20
            )
            self._sub = self.create_subscription(
                Odometry, str(self.get_parameter('input_topic').value), self._on_chassis_odom, 20
            )
            self._first_warn_checked = False
            self._publish_static_transforms()
            self.get_logger().info(
                f'仿真理想定位适配已启动：map→odom=({spawn_x:.2f}, {spawn_y:.2f}, yaw={spawn_yaw:.3f}), '
                f'odom_pose_is_world={odom_pose_is_world}'
            )

        def _make_tf(self, stamp, parent: str, child: str, xyz: tuple[float, float, float], rpy: tuple[float, float, float]) -> TransformStamped:
            tf = TransformStamped()
            tf.header.stamp = stamp
            tf.header.frame_id = parent
            tf.child_frame_id = child
            tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = xyz
            qx, qy, qz, qw = quaternion_from_rpy(*rpy)
            tf.transform.rotation.x = qx
            tf.transform.rotation.y = qy
            tf.transform.rotation.z = qz
            tf.transform.rotation.w = qw
            return tf

        def _publish_static_transforms(self) -> None:
            stamp = self.get_clock().now().to_msg()
            m2o = self._adapter.map_to_odom
            lidar_xyz = (
                float(self.get_parameter('lidar_x').value),
                float(self.get_parameter('lidar_y').value),
                float(self.get_parameter('lidar_height').value),
            )
            lidar_rpy = (0.0, float(self.get_parameter('lidar_pitch').value), 0.0)
            self._static_broadcaster.sendTransform([
                self._make_tf(stamp, self._map_frame, self._odom_frame, (m2o.x, m2o.y, 0.0), (0.0, 0.0, m2o.yaw)),
                self._make_tf(stamp, self._base_frame, self._footprint_frame, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)),
                self._make_tf(stamp, self._base_frame, self._lidar_frame, lidar_xyz, lidar_rpy),
            ])

        def _on_chassis_odom(self, msg: Odometry) -> None:
            stamp = msg.header.stamp
            stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
            if stamp_ns == 0:
                stamp = self.get_clock().now().to_msg()
                stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec

            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            tw = msg.twist.twist
            raw_pose = PlanarPose(p.x, p.y, yaw_from_quaternion(q.x, q.y, q.z, q.w))
            raw_twist = PlanarTwist(tw.linear.x, tw.linear.y, tw.angular.z)

            if not self._first_warn_checked:
                self._first_warn_checked = True
                m2o = self._adapter.map_to_odom
                if (self._adapter.odom_pose_is_world
                        and math.hypot(m2o.x, m2o.y) > 0.5
                        and math.hypot(raw_pose.x, raw_pose.y) < 0.05):
                    self.get_logger().warning(
                        '首帧 /sim/chassis/odom 接近 (0, 0) 而 spawn 远离原点；'
                        '若插件输出的是相对位移，请设置 odom_pose_is_world:=false。'
                    )

            converted = self._adapter.convert(stamp_ns, raw_pose, raw_twist)
            if converted is None:
                return
            odom_pose, odom_twist = converted
            qx, qy, qz, qw = quaternion_from_rpy(0.0, 0.0, odom_pose.yaw)

            # 1. 发布动态 TF: odom -> base_link
            tf = TransformStamped()
            tf.header.stamp = stamp
            tf.header.frame_id = self._odom_frame
            tf.child_frame_id = self._base_frame
            tf.transform.translation.x = odom_pose.x
            tf.transform.translation.y = odom_pose.y
            tf.transform.translation.z = 0.0
            tf.transform.rotation.x = qx
            tf.transform.rotation.y = qy
            tf.transform.rotation.z = qz
            tf.transform.rotation.w = qw
            self._tf_broadcaster.sendTransform(tf)

            # 2. 发布标准 /odom（含有效车体系 twist，供全向 DWB 使用）
            out = Odometry()
            out.header.stamp = stamp
            out.header.frame_id = self._odom_frame
            out.child_frame_id = self._base_frame
            out.pose.pose.position.x = odom_pose.x
            out.pose.pose.position.y = odom_pose.y
            out.pose.pose.position.z = 0.0
            out.pose.pose.orientation.x = qx
            out.pose.pose.orientation.y = qy
            out.pose.pose.orientation.z = qz
            out.pose.pose.orientation.w = qw
            out.pose.covariance = list(IdealOdomAdapter.POSE_COV)
            out.twist.twist.linear.x = odom_twist.vx
            out.twist.twist.linear.y = odom_twist.vy
            out.twist.twist.linear.z = 0.0
            out.twist.twist.angular.x = 0.0
            out.twist.twist.angular.y = 0.0
            out.twist.twist.angular.z = odom_twist.wz
            out.twist.covariance = list(IdealOdomAdapter.TWIST_COV)
            self._odom_pub.publish(out)

    # 保留 rclpy 默认信号唤醒机制，确保上游无消息时 SIGINT/SIGTERM 也能立即唤醒 rcl_wait 优雅退出。
    rclpy.init(args=sys.argv)
    node = None
    try:
        node = SimIdealOdomNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    _run_ros_node()
