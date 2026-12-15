"""FAST-LIO2 3D 点云定位闭环桥接节点（替代理想定位，不订阅 Gazebo 真值）。

职责：
1. 发布静态 TF：
   - map -> odom（初始单位阵，后续可无缝替换为基于先验 .pcd 的重定位节点）
   - map -> camera_init（等于 T_map_base0 * T_base_lidar，使 FAST-LIO2 输出的
     /Laser_map 与 /cloud_registered 在 RViz2 Fixed Frame=map 下自动水平对齐并精确重合）
   - base_link -> mid360_link（雷达安装刚性外参）
2. 仅订阅 FAST-LIO2 发布的 /Odometry（camera_init -> mid360_link）：
   - 按 T_map_base(t) = T_map_camera_init * T_cam_lidar(t) * inv(T_base_lidar)
     实时反推车体 6-DoF 位姿，发布动态 TF odom -> base_link 与动态水平调平 TF
     base_link -> base_footprint（供 Nav2 代价地图与点云切片使用）。
   - 由于 FAST-LIO2 输出的 /Odometry.twist 恒为零，使用相邻有效帧差分并在
     base_link 局部系下做轻度低通滤波，补齐 /odom.twist 供 Nav2 DWB 控制器闭环。
   - 在 FAST-LIO2 静止初始化完成前（收到首帧 /Odometry 前），按已知起点发布静态待机
     位姿与 TF，保证 Nav2 启动等待 TF 时不超时。
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from sim_ideal_odom import (
    Pose3D,
    level_footprint_quat,
    normalize_quat,
    quat_conj,
    quat_mul,
    quat_rotate_vec,
    quaternion_from_rpy,
)


@dataclass(frozen=True)
class RigidTransform3D:
    """SE(3) 刚体变换，平移单位 m，旋转四元数格式 (x, y, z, w)。"""

    pos: tuple[float, float, float]
    quat: tuple[float, float, float, float]

    def inverse(self) -> RigidTransform3D:
        q_inv = quat_conj(normalize_quat(*self.quat))
        p_inv = quat_rotate_vec(q_inv, (-self.pos[0], -self.pos[1], -self.pos[2]))
        return RigidTransform3D(pos=p_inv, quat=q_inv)

    def compose(self, other: RigidTransform3D) -> RigidTransform3D:
        q = normalize_quat(*quat_mul(self.quat, other.quat))
        rot_p = quat_rotate_vec(self.quat, other.pos)
        return RigidTransform3D(
            pos=(self.pos[0] + rot_p[0], self.pos[1] + rot_p[1], self.pos[2] + rot_p[2]),
            quat=q,
        )


def rotation_vector_from_quat(q: tuple[float, float, float, float]) -> tuple[float, float, float]:
    """将单位四元数 (x, y, z, w) 转为等效旋转矢量 axis * angle（弧度，走最短弧）。"""
    x, y, z, w = normalize_quat(*q)
    if w < 0.0:
        x, y, z, w = -x, -y, -z, -w
    sin_half = math.sqrt(x * x + y * y + z * z)
    if sin_half < 1e-9:
        return 2.0 * x, 2.0 * y, 2.0 * z
    angle = 2.0 * math.atan2(sin_half, w)
    scale = angle / sin_half
    return x * scale, y * scale, z * scale


class LioPoseConverter:
    """无 ROS 依赖的 FAST-LIO2 -> base_link 6-DoF 坐标转换与局部速度估算器。"""

    def __init__(
        self,
        spawn_x: float,
        spawn_y: float,
        spawn_z: float,
        spawn_yaw: float,
        lidar_x: float,
        lidar_y: float,
        lidar_z: float,
        lidar_pitch: float,
        vel_alpha: float = 0.80,
    ) -> None:
        self.t_map_base0 = RigidTransform3D(
            pos=(float(spawn_x), float(spawn_y), float(spawn_z)),
            quat=quaternion_from_rpy(0.0, 0.0, float(spawn_yaw)),
        )
        self.t_base_lidar = RigidTransform3D(
            pos=(float(lidar_x), float(lidar_y), float(lidar_z)),
            quat=quaternion_from_rpy(0.0, float(lidar_pitch), 0.0),
        )
        self.t_lidar_base = self.t_base_lidar.inverse()
        # camera_init 原点为初始时刻雷达光心位姿
        self.t_map_camera_init = self.t_map_base0.compose(self.t_base_lidar)
        self.vel_alpha = max(0.05, min(1.0, float(vel_alpha)))

        self._prev_stamp: float | None = None
        self._prev_base: RigidTransform3D | None = None
        self._filt_v: tuple[float, float, float] = (0.0, 0.0, 0.0)
        self._filt_w: tuple[float, float, float] = (0.0, 0.0, 0.0)

    def initial_base_pose(self) -> Pose3D:
        """返回静止初始化阶段底盘在 map 系下的初始位姿。"""
        p = self.t_map_base0.pos
        q = self.t_map_base0.quat
        return Pose3D(p[0], p[1], p[2], q[0], q[1], q[2], q[3])

    def convert_lio_pose(
        self,
        lio_pos: tuple[float, float, float],
        lio_quat: tuple[float, float, float, float],
        stamp_sec: float,
    ) -> tuple[Pose3D, tuple[float, float, float], tuple[float, float, float]]:
        """将 FAST-LIO2 输出的雷达位姿转为 map 系 base_link 位姿及车体局部系 (v, w)。"""
        t_cam_lidar = RigidTransform3D(
            pos=(float(lio_pos[0]), float(lio_pos[1]), float(lio_pos[2])),
            quat=normalize_quat(*lio_quat),
        )
        t_map_base = self.t_map_camera_init.compose(t_cam_lidar).compose(self.t_lidar_base)

        if self._prev_stamp is not None and self._prev_base is not None:
            dt = float(stamp_sec) - self._prev_stamp
            if 0.01 <= dt <= 0.5:
                dp_world = (
                    t_map_base.pos[0] - self._prev_base.pos[0],
                    t_map_base.pos[1] - self._prev_base.pos[1],
                    t_map_base.pos[2] - self._prev_base.pos[2],
                )
                v_world = (dp_world[0] / dt, dp_world[1] / dt, dp_world[2] / dt)
                # 旋回当前车体 base_link 局部系，符合 ROS Odometry.twist 语义
                v_body = quat_rotate_vec(quat_conj(t_map_base.quat), v_world)
                q_delta = quat_mul(quat_conj(self._prev_base.quat), t_map_base.quat)
                rot_vec = rotation_vector_from_quat(q_delta)
                w_body = (rot_vec[0] / dt, rot_vec[1] / dt, rot_vec[2] / dt)

                # 极端跳变限幅保护（防止单帧时间异常或点云跳变冲坏 DWB）
                v_body = tuple(max(-3.0, min(3.0, val)) for val in v_body)
                w_body = tuple(max(-5.0, min(5.0, val)) for val in w_body)

                a = self.vel_alpha
                self._filt_v = tuple(a * cur + (1.0 - a) * old for cur, old in zip(v_body, self._filt_v))
                self._filt_w = tuple(a * cur + (1.0 - a) * old for cur, old in zip(w_body, self._filt_w))
            elif dt > 0.5 or dt < 0.0:
                self._filt_v = (0.0, 0.0, 0.0)
                self._filt_w = (0.0, 0.0, 0.0)

        self._prev_stamp = float(stamp_sec)
        self._prev_base = t_map_base

        p = t_map_base.pos
        q = t_map_base.quat
        pose = Pose3D(p[0], p[1], p[2], q[0], q[1], q[2], q[3])
        return pose, self._filt_v, self._filt_w


def main() -> None:
    import rclpy
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

    class LioOdomBridgeNode(Node):
        def __init__(self) -> None:
            super().__init__('lio_odom_bridge')
            self.declare_parameter('lio_topic', '/Odometry')
            self.declare_parameter('odom_topic', '/odom')
            self.declare_parameter('localized_odom_topic', '/localization/odom')
            self.declare_parameter('publish_localized_odom', False)
            self.declare_parameter('prior_pcd_viz_path', '')
            self.declare_parameter('prior_map_topic', '/prior_pcd_map')
            self.declare_parameter('map_frame', 'map')
            self.declare_parameter('odom_frame', 'odom')
            self.declare_parameter('camera_init_frame', 'camera_init')
            self.declare_parameter('base_frame', 'base_link')
            self.declare_parameter('footprint_frame', 'base_footprint')
            self.declare_parameter('lidar_frame', 'mid360_link')
            self.declare_parameter('spawn_x', -4.35)
            self.declare_parameter('spawn_y', -5.15)
            self.declare_parameter('spawn_z', 0.0)
            self.declare_parameter('spawn_yaw', 1.57079632679)
            self.declare_parameter('lidar_x', 0.16)
            self.declare_parameter('lidar_y', 0.0)
            self.declare_parameter('lidar_height', 0.50)
            self.declare_parameter('lidar_pitch', 0.1745329252)
            # 启用外部先验 .pcd 重定位节点（pcd_localizer.py）时设为 false，避免多发布者争抢 map -> odom TF
            self.declare_parameter('publish_map_odom_tf', True)

            self._map_frame = str(self.get_parameter('map_frame').value)
            self._odom_frame = str(self.get_parameter('odom_frame').value)
            self._cam_frame = str(self.get_parameter('camera_init_frame').value)
            self._base_frame = str(self.get_parameter('base_frame').value)
            self._footprint_frame = str(self.get_parameter('footprint_frame').value)
            self._lidar_frame = str(self.get_parameter('lidar_frame').value)
            self._publish_map_odom_tf = bool(self.get_parameter('publish_map_odom_tf').value)
            self._publish_localized_odom = bool(self.get_parameter('publish_localized_odom').value)
            self._prior_pcd_viz_path = str(self.get_parameter('prior_pcd_viz_path').value).strip()

            self._converter = LioPoseConverter(
                spawn_x=float(self.get_parameter('spawn_x').value),
                spawn_y=float(self.get_parameter('spawn_y').value),
                spawn_z=float(self.get_parameter('spawn_z').value),
                spawn_yaw=float(self.get_parameter('spawn_yaw').value),
                lidar_x=float(self.get_parameter('lidar_x').value),
                lidar_y=float(self.get_parameter('lidar_y').value),
                lidar_z=float(self.get_parameter('lidar_height').value),
                lidar_pitch=float(self.get_parameter('lidar_pitch').value),
            )

            self._static_tf = StaticTransformBroadcaster(self)
            self._tf = TransformBroadcaster(self)
            self._odom_pub = self.create_publisher(Odometry, str(self.get_parameter('odom_topic').value), 20)
            self._loc_odom_pub = (
                self.create_publisher(Odometry, str(self.get_parameter('localized_odom_topic').value), 20)
                if self._publish_localized_odom else None
            )
            self._prior_map_pub = None
            self._got_lio = False
            self._publish_static_tfs()
            if self._prior_pcd_viz_path:
                self._publish_prior_pcd_viz()

            lio_topic = str(self.get_parameter('lio_topic').value)
            self.create_subscription(Odometry, lio_topic, self._on_lio, 50)
            # 在 FAST-LIO2 初始化完成前，按 20 Hz 补发静态初始 TF/odom，防止 Nav2 激活阶段 TF 超时
            self._init_timer = self.create_timer(0.05, self._on_init_timer)

            p0 = self._converter.t_map_base0.pos
            tf_desc = '已发布静态 map->odom 与 odom->camera_init' if self._publish_map_odom_tf else 'map->odom 交由外部重定位节点发布，已发布 odom->camera_init'
            self.get_logger().info(
                f'FAST-LIO2 定位闭环桥接已启动：{lio_topic} -> {self.get_parameter("odom_topic").value} '
                f'(初始 base_link=({p0[0]:.2f}, {p0[1]:.2f}, {p0[2]:.2f}), {tf_desc})'
            )

        def _publish_static_tfs(self) -> None:
            now = self.get_clock().now().to_msg()
            tfs = []

            # 1. map -> odom（仅在未启用外部先验 .pcd 重定位时发布静态单位阵）
            if self._publish_map_odom_tf:
                tf_mo = TransformStamped()
                tf_mo.header.stamp = now
                tf_mo.header.frame_id = self._map_frame
                tf_mo.child_frame_id = self._odom_frame
                tf_mo.transform.rotation.w = 1.0
                tfs.append(tf_mo)

            # 2. odom -> camera_init（挂在 odom 下，使 map->odom 动态纠偏同时拉正 /Laser_map 与 /cloud_registered）
            t_mc = self._converter.t_map_camera_init
            tf_mc = TransformStamped()
            tf_mc.header.stamp = now
            tf_mc.header.frame_id = self._odom_frame
            tf_mc.child_frame_id = self._cam_frame
            tf_mc.transform.translation.x = t_mc.pos[0]
            tf_mc.transform.translation.y = t_mc.pos[1]
            tf_mc.transform.translation.z = t_mc.pos[2]
            tf_mc.transform.rotation.x = t_mc.quat[0]
            tf_mc.transform.rotation.y = t_mc.quat[1]
            tf_mc.transform.rotation.z = t_mc.quat[2]
            tf_mc.transform.rotation.w = t_mc.quat[3]
            tfs.append(tf_mc)

            # 3. base_link -> mid360_link（雷达安装刚性外参）
            t_bl = self._converter.t_base_lidar
            tf_bl = TransformStamped()
            tf_bl.header.stamp = now
            tf_bl.header.frame_id = self._base_frame
            tf_bl.child_frame_id = self._lidar_frame
            tf_bl.transform.translation.x = t_bl.pos[0]
            tf_bl.transform.translation.y = t_bl.pos[1]
            tf_bl.transform.translation.z = t_bl.pos[2]
            tf_bl.transform.rotation.x = t_bl.quat[0]
            tf_bl.transform.rotation.y = t_bl.quat[1]
            tf_bl.transform.rotation.z = t_bl.quat[2]
            tf_bl.transform.rotation.w = t_bl.quat[3]
            tfs.append(tf_bl)

            self._static_tf.sendTransform(tfs)

        def _publish_prior_pcd_viz(self) -> None:
            """冻结先验图模式下仅在启动时向 RViz2 发布一次静态先验点云 /prior_pcd_map（之后零开销）。"""
            try:
                from pathlib import Path
                import numpy as np
                from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
                from sensor_msgs.msg import PointCloud2, PointField
                from pcd_localizer import load_pcd_xyz, voxel_downsample

                pcd_file = Path(self._prior_pcd_viz_path).expanduser()
                if not pcd_file.is_file():
                    self.get_logger().warning(f'先验可视化地图不存在，跳过发布：{pcd_file}')
                    return
                pts = voxel_downsample(load_pcd_xyz(pcd_file), 0.08).astype(np.float32)
                qos = QoSProfile(
                    depth=1,
                    reliability=ReliabilityPolicy.RELIABLE,
                    durability=DurabilityPolicy.TRANSIENT_LOCAL,
                )
                self._prior_map_pub = self.create_publisher(
                    PointCloud2, str(self.get_parameter('prior_map_topic').value), qos,
                )
                msg = PointCloud2()
                msg.header.stamp = self.get_clock().now().to_msg()
                msg.header.frame_id = self._map_frame
                msg.height = 1
                msg.width = int(len(pts))
                msg.is_bigendian = False
                msg.is_dense = True
                msg.point_step = 12
                msg.row_step = 12 * int(len(pts))
                msg.fields = [
                    PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
                    PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
                    PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
                ]
                msg.data = pts.tobytes()
                self._prior_map_pub.publish(msg)
                self.get_logger().info(f'已发布冻结先验可视化点云：{len(pts)} 点 -> {self.get_parameter("prior_map_topic").value}')
            except Exception as exc:
                self.get_logger().warning(f'发布先验可视化点云失败（不影响定位）：{exc}')

        def _publish_dynamic(
            self,
            stamp_msg,
            pose: Pose3D,
            vel_body: tuple[float, float, float],
            ang_body: tuple[float, float, float],
        ) -> None:
            odom = Odometry()
            odom.header.stamp = stamp_msg
            odom.header.frame_id = self._odom_frame
            odom.child_frame_id = self._base_frame
            odom.pose.pose.position.x = pose.x
            odom.pose.pose.position.y = pose.y
            odom.pose.pose.position.z = pose.z
            odom.pose.pose.orientation.x = pose.qx
            odom.pose.pose.orientation.y = pose.qy
            odom.pose.pose.orientation.z = pose.qz
            odom.pose.pose.orientation.w = pose.qw
            odom.twist.twist.linear.x = vel_body[0]
            odom.twist.twist.linear.y = vel_body[1]
            odom.twist.twist.linear.z = vel_body[2]
            odom.twist.twist.angular.x = ang_body[0]
            odom.twist.twist.angular.y = ang_body[1]
            odom.twist.twist.angular.z = ang_body[2]
            self._odom_pub.publish(odom)
            if self._loc_odom_pub is not None:
                loc = Odometry()
                loc.header.stamp = stamp_msg
                loc.header.frame_id = self._map_frame
                loc.child_frame_id = self._base_frame
                loc.pose = odom.pose
                loc.twist = odom.twist
                self._loc_odom_pub.publish(loc)

            tf_ob = TransformStamped()
            tf_ob.header.stamp = stamp_msg
            tf_ob.header.frame_id = self._odom_frame
            tf_ob.child_frame_id = self._base_frame
            tf_ob.transform.translation.x = pose.x
            tf_ob.transform.translation.y = pose.y
            tf_ob.transform.translation.z = pose.z
            tf_ob.transform.rotation.x = pose.qx
            tf_ob.transform.rotation.y = pose.qy
            tf_ob.transform.rotation.z = pose.qz
            tf_ob.transform.rotation.w = pose.qw

            # 动态反旋掉底盘 roll/pitch，使 base_footprint 始终保持水平供 Nav2 与点云切片使用
            fqx, fqy, fqz, fqw = level_footprint_quat((pose.qx, pose.qy, pose.qz, pose.qw))
            tf_bf = TransformStamped()
            tf_bf.header.stamp = stamp_msg
            tf_bf.header.frame_id = self._base_frame
            tf_bf.child_frame_id = self._footprint_frame
            tf_bf.transform.rotation.x = fqx
            tf_bf.transform.rotation.y = fqy
            tf_bf.transform.rotation.z = fqz
            tf_bf.transform.rotation.w = fqw
            self._tf.sendTransform([tf_ob, tf_bf])

        def _on_init_timer(self) -> None:
            if self._got_lio:
                return
            now = self.get_clock().now()
            if now.nanoseconds <= 0:
                return
            self._publish_dynamic(
                now.to_msg(),
                self._converter.initial_base_pose(),
                (0.0, 0.0, 0.0),
                (0.0, 0.0, 0.0),
            )

        def _on_lio(self, msg: Odometry) -> None:
            if not self._got_lio:
                self._got_lio = True
                self.get_logger().info('已收到 FAST-LIO2 /Odometry，切换至真雷达实时闭环。')
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            stamp_sec = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
            pose, v_body, w_body = self._converter.convert_lio_pose(
                (p.x, p.y, p.z),
                (q.x, q.y, q.z, q.w),
                stamp_sec,
            )
            self._publish_dynamic(msg.header.stamp, pose, v_body, w_body)

    from rclpy.executors import ExternalShutdownException
    try:
        from rclpy._rclpy_pybind11 import RCLError
    except ImportError:  # pragma: no cover
        RCLError = RuntimeError  # type: ignore[misc,assignment]

    rclpy.init()
    node = LioOdomBridgeNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RCLError:
        if rclpy.ok():
            raise
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        try:
            rclpy.try_shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
