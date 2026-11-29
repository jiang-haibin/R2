#!/usr/bin/env python3
# encoding: utf-8
"""纯 IMU 里程计节点（IMU-only odometry）。

订阅原始 IMU 话题（默认 imu/data_raw，即 ybimu_driver 发的 sensor_msgs/Imu），
积分出 odom -> base_link 位姿，发布 nav_msgs/Odometry + TF + Path。

两种模式：
  * mode = yaw   （默认）只积分/读取航向角，x、y 恒为 0
                  —— “把 IMU 当航向里程计用”，长时间稳定，因为九轴融合的
                     yaw 有磁力计约束，不会随时间发散。
  * mode = accel 用线加速度二次积分推 x/y（扣重力 + 零偏自学习 + ZUPT 零速修正）
                  —— 只在短时间/静止-起步片段可信，长时间必然漂移（这是物理限制，
                     不是代码问题：加速度计二次积分误差按 t² 增长）。
                  静止判据是“世界系重力残差 < zupt_lin_tol 且旋转 < zupt_gyro_tol”，
                  不能用 |‖a‖-1g|：1 m/s² 横向加速时该量仅变 0.005g，会把运动
                  误判成静止，导致 x/y 永远不动。

位置单位：
    xy_scale = 100.0 → x/y 按厘米输出（Odometry、Path、TF 三者同步换算，保持一致）
    xy_scale = 1.0   → x/y 按米输出（ROS 标准 REP-105，默认）
    注意 twist 里的线速度仍为 m/s，不随 xy_scale 变化。
    Odometry 里的 x/y 保留 4 位有效数字（TF 保持全精度，避免大位移时量化抖动）。

易读日志话题：
    话题 imu/odom_log（std_msgs/String），按 log_rate 频率发布一行带单位的文本，例如：
        t=12.345 s  x=13.45 cm  y=-2.100 cm  yaw=45.23 deg
    t 为相对首帧 IMU 的秒数（从 0 开始计时）；x/y 恒为厘米（不随 xy_scale 变化）、
    4 位有效数字；yaw 为度（相对启动方向）；无协方差。

用法：
    ros2 run imu_ros2_device ybimu_driver
    ros2 run imu_ros2_device imu_odom
    ros2 run imu_ros2_device imu_odom --ros-args -p mode:=accel -p imu_topic:=imu/raw_data
    ros2 run imu_ros2_device imu_odom --ros-args -p xy_scale:=100.0   # x/y 用厘米
    ros2 topic echo /imu/odom_log                                     # 易读日志
"""

import math
import threading

import rclpy
from rclpy.node import Node
from rclpy.time import Time

from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped, TransformStamped, TwistStamped
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster


def round_sig(v, digits=4):
    """把浮点数四舍五入到 digits 位有效数字（返回 float，用于数值输出）。"""
    if not math.isfinite(v) or v == 0.0:
        return 0.0
    d = digits - 1 - math.floor(math.log10(abs(v)))
    if d >= 0:
        return round(v, d)
    q = 10.0 ** (-d)
    return round(v / q) * q


def fmt_sig(v, digits=4):
    """把浮点数格式化为 digits 位有效数字的字符串（0 显示 "0"）。"""
    if not math.isfinite(v) or v == 0.0:
        return "0"
    if abs(v) < 10.0 ** (-digits):    # 数值噪声(如 1e-16 cm)直接归 0，避免一长串小数
        return "0"
    d = digits - 1 - math.floor(math.log10(abs(v)))
    if d >= 0:
        return f"{v:.{d}f}"
    q = 10 ** (-d)
    return str(int(round(v / q)) * q)


def wrap_angle(a):
    """归一化到 (-pi, pi]。"""
    return math.atan2(math.sin(a), math.cos(a))


def quat_to_yaw(w, x, y, z):
    """四元数 (w,x,y,z) → yaw（航向角，弧度）。"""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def quat_rotate(q, v):
    """用四元数 q=(w,x,y,z) 把机体坐标系向量 v 旋转到世界系。"""
    w, x, y, z = q
    vx, vy, vz = v
    # t = 2 * cross(q_vec, v)
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    # v' = v + w*t + cross(q_vec, t)
    return (
        vx + w * tx + (y * tz - z * ty),
        vy + w * ty + (z * tx - x * tz),
        vz + w * tz + (x * ty - y * tx),
    )


class ImuOdom(Node):
    def __init__(self):
        super().__init__("imu_odom")

        # ── 参数 ────────────────────────────────────────────────────────────
        self.declare_parameter("imu_topic", "imu/data_raw")
        self.declare_parameter("odom_topic", "imu/odom")
        self.declare_parameter("path_topic", "imu/path")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("publish_tf", True)
        self.declare_parameter("publish_rate", 50.0)      # 发布频率 Hz
        self.declare_parameter("mode", "yaw")             # yaw | accel
        self.declare_parameter("yaw_source", "orientation")  # orientation | gyro
        self.declare_parameter("accel_in_g", True)        # driver 发的是 g，不是 m/s²
        self.declare_parameter("zupt_enable", True)       # 零速修正
        self.declare_parameter("zupt_lin_tol", 0.30)      # 世界系残差加速度阈值 (m/s²)
        self.declare_parameter("zupt_gyro_tol", 0.05)     # 陀螺阈值 (rad/s)
        self.declare_parameter("zupt_frames", 10)         # 连续静止多少帧才清零速
        self.declare_parameter("bias_tau", 2.0)           # 重力残差零偏学习时间常数 (s), <=0 关闭
        self.declare_parameter("velocity_decay_tau", 0.0)  # 速度阻尼 (s), <=0 关闭
        self.declare_parameter("zero_on_start", True)     # 启动时把当前朝向当 0 度
        self.declare_parameter("path_stride", 5)          # 每 N 次发布记一个 path 点
        self.declare_parameter("xy_scale", 1.0)           # x/y 单位换算：100=厘米, 1=米
        self.declare_parameter("xy_digits", 4)            # x/y 有效数字位数
        self.declare_parameter("log_topic", "imu/odom_log")   # 易读文本日志话题
        self.declare_parameter("log_enable", True)        # 是否发布易读日志
        self.declare_parameter("log_rate", 10.0)          # 易读日志频率 Hz

        p = lambda n: self.get_parameter(n).value
        self.odom_frame = p("odom_frame")
        self.base_frame = p("base_frame")
        self.mode = str(p("mode")).lower()
        self.yaw_source = str(p("yaw_source")).lower()
        self.accel_in_g = bool(p("accel_in_g"))
        self.zupt_enable = bool(p("zupt_enable"))
        self.zupt_lin_tol = float(p("zupt_lin_tol"))
        self.zupt_gyro_tol = float(p("zupt_gyro_tol"))
        self.zupt_frames = max(1, int(p("zupt_frames")))
        self.bias_tau = float(p("bias_tau"))
        self.decay_tau = float(p("velocity_decay_tau"))
        self.zero_on_start = bool(p("zero_on_start"))
        self.path_stride = max(1, int(p("path_stride")))
        self.xy_scale = float(p("xy_scale"))
        self.xy_digits = max(1, int(p("xy_digits")))
        self.log_enable = bool(p("log_enable"))
        self.log_interval = 1.0 / max(0.1, float(p("log_rate")))

        if self.mode not in ("yaw", "accel"):
            self.get_logger().warn(f"未知 mode='{self.mode}'，回退为 yaw")
            self.mode = "yaw"

        # ── 状态 ────────────────────────────────────────────────────────────
        self._lock = threading.Lock()
        self._last_stamp = None
        self._yaw0 = 0.0            # 启动时的绝对 yaw
        self._yaw = 0.0             # 里程计航向
        self._x = 0.0
        self._y = 0.0
        self._vx = 0.0
        self._vy = 0.0
        self._wz = 0.0
        self._have_data = False
        self._stationary_streak = 0
        self._count = 0
        self._bias = [0.0, 0.0, 0.0]   # 世界系重力残差零偏 (m/s²)，静止时学习
        self._t0 = None                # 第一帧 IMU 时间，日志相对计时起点
        self._prev_q = None            # 上一帧四元数，用于估计旋转角速度

        # ── IO ──────────────────────────────────────────────────────────────
        self._tf_broadcaster = TransformBroadcaster(self) if p("publish_tf") else None
        self._odom_pub = self.create_publisher(Odometry, p("odom_topic"), 50)
        self._path_pub = self.create_publisher(Path, p("path_topic"), 10)
        self._log_pub = (
            self.create_publisher(String, p("log_topic"), 10) if self.log_enable else None
        )
        self._imu_sub = self.create_subscription(Imu, p("imu_topic"), self._on_imu, 100)
        self._path = Path()
        self._path.header.frame_id = self.odom_frame
        self._last_log_time = None

        rate = float(p("publish_rate"))
        self._timer = self.create_timer(1.0 / max(1.0, rate), self._publish)

        self.create_service(Trigger, "reset_odom", self._on_reset)

        self.get_logger().info(
            f"IMU 里程计就绪: mode={self.mode}, yaw_source={self.yaw_source}, "
            f"xy_scale={self.xy_scale}({'厘米' if self.xy_scale == 100.0 else '单位/米'}), "
            f"订阅 {p('imu_topic')} -> 发布 {p('odom_topic')}"
            + (f", 日志 {p('log_topic')}@{p('log_rate')}Hz" if self.log_enable else "")
        )

    # ── IMU 回调：更新状态 ────────────────────────────────────────────────
    def _on_imu(self, msg: Imu):
        stamp = Time.from_msg(msg.header.stamp)
        q = (msg.orientation.w, msg.orientation.x, msg.orientation.y, msg.orientation.z)
        quat_valid = any(abs(c) > 1e-6 for c in q)
        wz = float(msg.angular_velocity.z)

        with self._lock:
            # 第一帧：只记录基准，不做积分
            if self._last_stamp is None:
                self._last_stamp = stamp
                self._yaw0 = quat_to_yaw(*q) if quat_valid else 0.0
                self._yaw = 0.0
                self._t0 = stamp.nanoseconds * 1e-9
                self._prev_q = q if quat_valid else None
                self._have_data = True
                return

            dt = (stamp - self._last_stamp).nanoseconds * 1e-9
            self._last_stamp = stamp
            if dt <= 0.0 or dt > 1.0:      # 时间跳变/丢包，跳过这一帧
                return

            # ── 航向 ──
            if self.yaw_source == "orientation" and quat_valid:
                # 模块固件的九轴融合结果（有磁力计约束），减去启动基准
                self._yaw = wrap_angle(quat_to_yaw(*q) - self._yaw0)
            else:
                # 纯陀螺积分（6 轴模式/四元数无效时的退化方案），会慢漂
                self._yaw = wrap_angle(self._yaw + wz * dt)
            self._wz = wz

            # ── 平面位置 ──
            if self.mode == "accel":
                self._integrate_accel(msg, q, quat_valid, dt)

            self._prev_q = q if quat_valid else None
            self._have_data = True
            self._count += 1

    def _integrate_accel(self, msg: Imu, q, quat_valid, dt):
        ax = float(msg.linear_acceleration.x)
        ay = float(msg.linear_acceleration.y)
        az = float(msg.linear_acceleration.z)
        scale = 9.80665 if self.accel_in_g else 1.0
        ax, ay, az = ax * scale, ay * scale, az * scale

        # 机体加速度 → 世界系，再扣掉重力，得到“线性加速度”残差
        if quat_valid:
            wx, wy, wz_a = quat_rotate(q, (ax, ay, az))
        else:
            wx, wy, wz_a = ax, ay, az          # 姿态未知时退化（误差会很大）
        rx, ry, rz = wx, wy, wz_a - 9.80665    # 世界系 z 轴向上

        # 旋转角速度估计：本模块陀螺输出恒为 0，用四元数差分更可信
        omega_est = self._estimate_omega(q, quat_valid, dt, msg)

        # 静止判据：扣除零偏后的世界系残差小 + 几乎没有旋转
        # （旧判据 |‖a‖-1g| 在 1 m/s² 横向加速下仅 0.005g，永远判静止 → x/y 冻结）
        bx, by, bz = self._bias
        cx, cy, cz = rx - bx, ry - by, rz - bz
        resid = math.sqrt(cx * cx + cy * cy + cz * cz)
        still = resid < self.zupt_lin_tol and omega_est < self.zupt_gyro_tol

        # 静止时慢速学习零偏，让残差趋 0；运动时不学，避免吞掉真实加速度
        if still and self.bias_tau > 0.0:
            alpha = 1.0 - math.exp(-dt / self.bias_tau)
            self._bias[0] += alpha * (rx - self._bias[0])
            self._bias[1] += alpha * (ry - self._bias[1])
            self._bias[2] += alpha * (rz - self._bias[2])
            bx, by, bz = self._bias
            cx, cy, cz = rx - bx, ry - by, rz - bz

        self._stationary_streak = self._stationary_streak + 1 if still else 0

        # ZUPT：连续 zupt_frames 帧静止才强制零速（默认 10 帧 = 1 s，避免误杀运动）
        if self.zupt_enable and self._stationary_streak >= self.zupt_frames:
            self._vx = 0.0
            self._vy = 0.0
            return

        self._vx += cx * dt
        self._vy += cy * dt

        # 速度阻尼：把长期必发散的二次积分摁住（代价是位移被低估），默认关闭
        if self.decay_tau > 0.0:
            k = math.exp(-dt / self.decay_tau)
            self._vx *= k
            self._vy *= k

        self._x += self._vx * dt
        self._y += self._vy * dt

    @staticmethod
    def _norm_quat(q):
        n = math.sqrt(sum(c * c for c in q))
        if n < 1e-9:
            return None
        return tuple(c / n for c in q)

    def _estimate_omega(self, q, quat_valid, dt, msg):
        """旋转角速度 (rad/s)：取陀螺读数与四元数差分的较大者。

        注意固件四元数模长≈0.998（非单位四元数），必须先归一化再做点积，
        否则 dot 恒 <1 会算出约 1.6 rad/s 的假旋转，导致 ZUPT 永不触发。
        """
        gmax = max(
            abs(float(msg.angular_velocity.x)),
            abs(float(msg.angular_velocity.y)),
            abs(float(msg.angular_velocity.z)),
        )
        if quat_valid and self._prev_q is not None and dt > 0.0:
            nq = self._norm_quat(q)
            npq = self._norm_quat(self._prev_q)
            if nq is not None and npq is not None:
                # q ⊗ conj(prev) 的 w 分量 = cos(Δθ/2)
                rw = abs(sum(a * b for a, b in zip(nq, npq)))
                rw = max(-1.0, min(1.0, rw))
                return max(gmax, 2.0 * math.acos(rw) / dt)
        return gmax

    # ── 发布 ──────────────────────────────────────────────────────────────
    def _publish(self):
        with self._lock:
            if not self._have_data:
                return
            now = self.get_clock().now().to_msg()
            x, y, yaw = self._x, self._y, self._yaw
            vx, vy, wz = self._vx, self._vy, self._wz
            count = self._count

        # 位姿协方差：yaw 模式下 x/y 视为未知（单位随 xy_scale 平方换算）
        pos_var = (0.25 if self.mode == "accel" else 1.0e6) * self.xy_scale ** 2
        yaw_var = 0.02 if self.yaw_source == "orientation" else 0.5

        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        # x/y 按 xy_scale 换算单位后，保留 xy_digits 位有效数字
        odom.pose.pose.position.x = round_sig(float(x) * self.xy_scale, self.xy_digits)
        odom.pose.pose.position.y = round_sig(float(y) * self.xy_scale, self.xy_digits)
        odom.pose.pose.orientation.z = math.sin(yaw / 2.0)
        odom.pose.pose.orientation.w = math.cos(yaw / 2.0)
        odom.pose.covariance[0] = pos_var
        odom.pose.covariance[7] = pos_var
        odom.pose.covariance[35] = yaw_var
        odom.twist.twist.linear.x = float(vx)
        odom.twist.twist.linear.y = float(vy)
        odom.twist.twist.angular.z = float(wz)
        odom.twist.covariance[0] = 0.1 if self.mode == "accel" else 1.0e6
        odom.twist.covariance[7] = 0.1 if self.mode == "accel" else 1.0e6
        odom.twist.covariance[35] = 0.02
        self._odom_pub.publish(odom)

        if self._tf_broadcaster is not None:
            t = TransformStamped()
            t.header.stamp = now
            t.header.frame_id = self.odom_frame
            t.child_frame_id = self.base_frame
            t.transform.translation.x = float(x) * self.xy_scale
            t.transform.translation.y = float(y) * self.xy_scale
            t.transform.rotation = odom.pose.pose.orientation
            self._tf_broadcaster.sendTransform(t)

        if count % self.path_stride == 0:
            ps = PoseStamped()
            ps.header.stamp = now
            ps.header.frame_id = self.odom_frame
            ps.pose = odom.pose.pose
            self._path.header.stamp = now
            self._path.poses.append(ps)
            if len(self._path.poses) > 5000:
                self._path.poses.pop(0)
            self._path_pub.publish(self._path)

        if self._log_pub is not None:
            self._publish_log(now, x, y, yaw)

    # ── 易读文本日志（imu/odom_log） ───────────────────────────────────────
    def _publish_log(self, now, x, y, yaw):
        t_abs = now.sec + now.nanosec * 1e-9
        if self._last_log_time is not None and (t_abs - self._last_log_time) < self.log_interval:
            return
        self._last_log_time = t_abs

        # 相对时间：从第一帧 IMU 起从 0 开始计时（上电/启动基准）
        t_sec = 0.0 if self._t0 is None else max(0.0, t_abs - self._t0)

        # x/y 恒以厘米输出、4 位有效数字；yaw 换算为度；不带协方差
        x_cm = fmt_sig(x * 100.0, self.xy_digits)
        y_cm = fmt_sig(y * 100.0, self.xy_digits)
        yaw_deg = math.degrees(yaw)
        yaw_str = f"{yaw_deg:.2f}"

        msg = String()
        msg.data = (
            f"t={t_sec:.3f} s  "
            f"x={x_cm} cm  "
            f"y={y_cm} cm  "
            f"yaw={yaw_str} deg"
        )
        self._log_pub.publish(msg)

    # ── 重置服务 ──────────────────────────────────────────────────────────
    def _on_reset(self, request, response):
        with self._lock:
            self._x = 0.0
            self._y = 0.0
            self._vx = 0.0
            self._vy = 0.0
            self._yaw = 0.0
            self._yaw0 = 0.0
            self._stationary_streak = 0
        self._path.poses = []
        response.success = True
        response.message = "odometry reset to origin"
        self.get_logger().info("里程计已复位到原点")
        return response


def main(args=None):
    rclpy.init(args=args)
    node = ImuOdom()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()
