"""仿真阶段 1 专用：将 Gazebo 理想/3D 物理底盘里程计适配为标准 Nav2 TF 与 /odom。

职责边界：
- 仅用于“理想定位基线”阶段（验证 Nav2 规划、控制、停稳、绕障与 3D 爬坡）；
- 切换到 FAST-LIO2 + 旧图匹配时必须整体关闭本节点，严守每条 TF 单发布者原则；
- 不消费也不篡改 /sim/ground_truth/odometry，真值话题继续留给独立误差评估工具。

坐标链：
  map --(静态出生位姿)--> odom --(动态连续位姿)--> base_link --(静态外参)--> mid360_link
                                                     └--(2D 静态零偏 / 3D 动态调平)--> base_footprint
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import sys


def wrap_angle(rad: float) -> float:
    """将弧度角折叠到 (-pi, pi]。"""
    return math.atan2(math.sin(rad), math.cos(rad))


def normalize_quat(x: float, y: float, z: float, w: float) -> tuple[float, float, float, float]:
    """归一化四元数 (x, y, z, w)。"""
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm <= 1e-12:
        return 0.0, 0.0, 0.0, 1.0
    inv = 1.0 / norm
    return x * inv, y * inv, z * inv, w * inv


def quat_mul(
    a: tuple[float, float, float, float],
    b: tuple[float, float, float, float],
) -> tuple[float, float, float, float]:
    """四元数乘法 a * b，格式均为 (x, y, z, w)。"""
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def quat_conj(q: tuple[float, float, float, float]) -> tuple[float, float, float, float]:
    """单位四元数共轭/逆。"""
    return -q[0], -q[1], -q[2], q[3]


def quat_rotate_vec(
    q: tuple[float, float, float, float],
    v: tuple[float, float, float],
) -> tuple[float, float, float]:
    """用单位四元数旋转三维向量。"""
    qx, qy, qz, qw = normalize_quat(*q)
    vx, vy, vz = v
    tx = 2.0 * (qy * vz - qz * vy)
    ty = 2.0 * (qz * vx - qx * vz)
    tz = 2.0 * (qx * vy - qy * vx)
    return (
        vx + qw * tx + (qy * tz - qz * ty),
        vy + qw * ty + (qz * tx - qx * tz),
        vz + qw * tz + (qx * ty - qy * tx),
    )


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    """从四元数提取绕 Z 轴偏航角 yaw（弧度）。"""
    x, y, z, w = normalize_quat(x, y, z, w)
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def rpy_from_quaternion(x: float, y: float, z: float, w: float) -> tuple[float, float, float]:
    """从四元数 (x, y, z, w) 提取外旋 XYZ（roll, pitch, yaw，弧度）。"""
    x, y, z, w = normalize_quat(x, y, z, w)
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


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


@dataclass(frozen=True)
class Pose3D:
    """三维刚体位姿，平移单位 m，四元数顺序 (x, y, z, w)。"""

    x: float
    y: float
    z: float
    qx: float
    qy: float
    qz: float
    qw: float

    @property
    def quat(self) -> tuple[float, float, float, float]:
        return self.qx, self.qy, self.qz, self.qw


@dataclass(frozen=True)
class Twist3D:
    """三维速度 (vx, vy, vz, wx, wy, wz)，单位 m/s 与 rad/s。"""

    vx: float
    vy: float
    vz: float
    wx: float
    wy: float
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


def compose_se3(a: Pose3D, b: Pose3D) -> Pose3D:
    """计算 SE(3) 位姿合成 T_a * T_b。"""
    qa = normalize_quat(*a.quat)
    qb = normalize_quat(*b.quat)
    rx, ry, rz = quat_rotate_vec(qa, (b.x, b.y, b.z))
    qx, qy, qz, qw = normalize_quat(*quat_mul(qa, qb))
    return Pose3D(a.x + rx, a.y + ry, a.z + rz, qx, qy, qz, qw)


def inverse_compose_se3(origin: Pose3D, target: Pose3D) -> Pose3D:
    """计算三维相对位姿 T_origin^{-1} * T_target。"""
    q_inv = quat_conj(normalize_quat(*origin.quat))
    q_t = normalize_quat(*target.quat)
    dx = target.x - origin.x
    dy = target.y - origin.y
    dz = target.z - origin.z
    rx, ry, rz = quat_rotate_vec(q_inv, (dx, dy, dz))
    qx, qy, qz, qw = normalize_quat(*quat_mul(q_inv, q_t))
    return Pose3D(rx, ry, rz, qx, qy, qz, qw)


def level_footprint_quat(q_odom_base: tuple[float, float, float, float]) -> tuple[float, float, float, float]:
    """计算 base_link → base_footprint 调平四元数，使 odom → base_footprint 仅保留 yaw 而去除 roll/pitch。"""
    q_norm = normalize_quat(*q_odom_base)
    yaw = yaw_from_quaternion(*q_norm)
    q_level = quaternion_from_rpy(0.0, 0.0, yaw)
    return normalize_quat(*quat_mul(quat_conj(q_norm), q_level))


class IdealOdomAdapter:
    """无 ROS 依赖的纯数学适配器，支持 2D 平面与 3D 斜坡两种模式。"""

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
        spawn_z: float = 0.0,
    ):
        for name, val in (
            ('spawn_x', spawn_x),
            ('spawn_y', spawn_y),
            ('spawn_z', spawn_z),
            ('spawn_yaw', spawn_yaw),
        ):
            if not math.isfinite(val):
                raise ValueError(f'{name} 必须为有限数')
        yaw = wrap_angle(float(spawn_yaw))
        self.map_to_odom = PlanarPose(float(spawn_x), float(spawn_y), yaw)
        qx, qy, qz, qw = quaternion_from_rpy(0.0, 0.0, yaw)
        self.map_to_odom_3d = Pose3D(float(spawn_x), float(spawn_y), float(spawn_z), qx, qy, qz, qw)
        self.odom_pose_is_world = bool(odom_pose_is_world)
        self._last_stamp_ns: int | None = None

    def convert(
        self,
        stamp_ns: int,
        raw_pose: PlanarPose,
        raw_twist: PlanarTwist,
    ) -> tuple[PlanarPose, PlanarTwist] | None:
        """将 /sim/chassis/odom 转为 2D 平面 odom → base_link 位姿与车体系平面速度。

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

    def convert_3d(
        self,
        stamp_ns: int,
        raw_pose: Pose3D,
        raw_twist: Twist3D,
    ) -> tuple[Pose3D, Twist3D, tuple[float, float, float, float]] | None:
        """将 3D /sim/chassis/odom 转为 odom → base_link 三维位姿、三维速度与水平 base_footprint 调平四元数。"""
        values = (
            raw_pose.x, raw_pose.y, raw_pose.z,
            raw_pose.qx, raw_pose.qy, raw_pose.qz, raw_pose.qw,
            raw_twist.vx, raw_twist.vy, raw_twist.vz,
            raw_twist.wx, raw_twist.wy, raw_twist.wz,
        )
        if not all(math.isfinite(v) for v in values):
            return None
        if self._last_stamp_ns is not None and stamp_ns < self._last_stamp_ns:
            return None
        self._last_stamp_ns = stamp_ns

        qx, qy, qz, qw = normalize_quat(*raw_pose.quat)
        norm_pose = Pose3D(raw_pose.x, raw_pose.y, raw_pose.z, qx, qy, qz, qw)
        if self.odom_pose_is_world:
            odom_to_base = inverse_compose_se3(self.map_to_odom_3d, norm_pose)
        else:
            odom_to_base = norm_pose
        q_base_to_footprint = level_footprint_quat(odom_to_base.quat)
        return odom_to_base, raw_twist, q_base_to_footprint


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
            self.declare_parameter('spawn_z', 0.0)
            self.declare_parameter('spawn_yaw', 0.0)
            self.declare_parameter('use_3d_pose', False)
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
            self._use_3d_pose = bool(self.get_parameter('use_3d_pose').value)

            spawn_x = float(self.get_parameter('spawn_x').value)
            spawn_y = float(self.get_parameter('spawn_y').value)
            spawn_z = float(self.get_parameter('spawn_z').value)
            spawn_yaw = float(self.get_parameter('spawn_yaw').value)
            odom_pose_is_world = bool(self.get_parameter('odom_pose_is_world').value)

            self._adapter = IdealOdomAdapter(
                spawn_x=spawn_x,
                spawn_y=spawn_y,
                spawn_z=spawn_z,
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
                f'仿真理想定位适配已启动：mode={"3D" if self._use_3d_pose else "2D"}, '
                f'map→odom=({spawn_x:.2f}, {spawn_y:.2f}, {spawn_z:.2f}, yaw={spawn_yaw:.3f}), '
                f'odom_pose_is_world={odom_pose_is_world}'
            )

        def _make_tf_quat(
            self,
            stamp,
            parent: str,
            child: str,
            xyz: tuple[float, float, float],
            quat: tuple[float, float, float, float],
        ) -> TransformStamped:
            tf = TransformStamped()
            tf.header.stamp = stamp
            tf.header.frame_id = parent
            tf.child_frame_id = child
            tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = xyz
            tf.transform.rotation.x, tf.transform.rotation.y, tf.transform.rotation.z, tf.transform.rotation.w = quat
            return tf

        def _make_tf(
            self,
            stamp,
            parent: str,
            child: str,
            xyz: tuple[float, float, float],
            rpy: tuple[float, float, float],
        ) -> TransformStamped:
            return self._make_tf_quat(stamp, parent, child, xyz, quaternion_from_rpy(*rpy))

        def _publish_static_transforms(self) -> None:
            stamp = self.get_clock().now().to_msg()
            m2o = self._adapter.map_to_odom_3d
            lidar_xyz = (
                float(self.get_parameter('lidar_x').value),
                float(self.get_parameter('lidar_y').value),
                float(self.get_parameter('lidar_height').value),
            )
            lidar_rpy = (0.0, float(self.get_parameter('lidar_pitch').value), 0.0)
            transforms = [
                self._make_tf_quat(
                    stamp,
                    self._map_frame,
                    self._odom_frame,
                    (m2o.x, m2o.y, m2o.z if self._use_3d_pose else 0.0),
                    m2o.quat,
                ),
                self._make_tf(stamp, self._base_frame, self._lidar_frame, lidar_xyz, lidar_rpy),
            ]
            # 2D 模式下 base_link 与 base_footprint 静态重合；3D 模式改为每次回调动态调平，严守单发布者。
            if not self._use_3d_pose:
                transforms.append(
                    self._make_tf(stamp, self._base_frame, self._footprint_frame, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
                )
            self._static_broadcaster.sendTransform(transforms)

        def _on_chassis_odom(self, msg: Odometry) -> None:
            stamp = msg.header.stamp
            stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
            if stamp_ns == 0:
                stamp = self.get_clock().now().to_msg()
                stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec

            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            tw = msg.twist.twist

            if not self._first_warn_checked:
                self._first_warn_checked = True
                m2o = self._adapter.map_to_odom
                if (self._adapter.odom_pose_is_world
                        and math.hypot(m2o.x, m2o.y) > 0.5
                        and math.hypot(p.x, p.y) < 0.05):
                    self.get_logger().warning(
                        '首帧 /sim/chassis/odom 接近 (0, 0) 而 spawn 远离原点；'
                        '若插件输出的是相对位移，请设置 odom_pose_is_world:=false。'
                    )

            if self._use_3d_pose:
                converted_3d = self._adapter.convert_3d(
                    stamp_ns,
                    Pose3D(p.x, p.y, p.z, q.x, q.y, q.z, q.w),
                    Twist3D(tw.linear.x, tw.linear.y, tw.linear.z, tw.angular.x, tw.angular.y, tw.angular.z),
                )
                if converted_3d is None:
                    return
                odom_pose, odom_twist, q_b2f = converted_3d
                self._tf_broadcaster.sendTransform([
                    self._make_tf_quat(
                        stamp,
                        self._odom_frame,
                        self._base_frame,
                        (odom_pose.x, odom_pose.y, odom_pose.z),
                        odom_pose.quat,
                    ),
                    self._make_tf_quat(
                        stamp,
                        self._base_frame,
                        self._footprint_frame,
                        (0.0, 0.0, 0.0),
                        q_b2f,
                    ),
                ])

                out = Odometry()
                out.header.stamp = stamp
                out.header.frame_id = self._odom_frame
                out.child_frame_id = self._base_frame
                out.pose.pose.position.x = odom_pose.x
                out.pose.pose.position.y = odom_pose.y
                out.pose.pose.position.z = odom_pose.z
                out.pose.pose.orientation.x = odom_pose.qx
                out.pose.pose.orientation.y = odom_pose.qy
                out.pose.pose.orientation.z = odom_pose.qz
                out.pose.pose.orientation.w = odom_pose.qw
                out.pose.covariance = list(IdealOdomAdapter.POSE_COV)
                out.twist.twist.linear.x = odom_twist.vx
                out.twist.twist.linear.y = odom_twist.vy
                out.twist.twist.linear.z = odom_twist.vz
                out.twist.twist.angular.x = odom_twist.wx
                out.twist.twist.angular.y = odom_twist.wy
                out.twist.twist.angular.z = odom_twist.wz
                out.twist.covariance = list(IdealOdomAdapter.TWIST_COV)
                self._odom_pub.publish(out)
                return

            raw_pose = PlanarPose(p.x, p.y, yaw_from_quaternion(q.x, q.y, q.z, q.w))
            raw_twist = PlanarTwist(tw.linear.x, tw.linear.y, tw.angular.z)
            converted = self._adapter.convert(stamp_ns, raw_pose, raw_twist)
            if converted is None:
                return
            odom_pose, odom_twist = converted
            qx, qy, qz, qw = quaternion_from_rpy(0.0, 0.0, odom_pose.yaw)

            # 1. 发布动态 TF: odom -> base_link
            tf = self._make_tf_quat(
                stamp, self._odom_frame, self._base_frame, (odom_pose.x, odom_pose.y, 0.0), (qx, qy, qz, qw)
            )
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
