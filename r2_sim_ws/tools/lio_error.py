"""按仿真时间配对 FAST-LIO2 和雷达真值，做 SE(3) 起点对齐并分解世界水平系误差。"""

from __future__ import annotations

import argparse
from collections import deque
from dataclasses import dataclass
import math
import sys


def _normalize_quat(x: float, y: float, z: float, w: float) -> tuple[float, float, float, float]:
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


def quat_from_pitch(pitch_rad: float) -> tuple[float, float, float, float]:
    """绕 +Y 轴俯倾 pitch_rad 对应的四元数 (x, y, z, w)。"""
    half = 0.5 * pitch_rad
    return 0.0, math.sin(half), 0.0, math.cos(half)


def quat_rotate_vec(
    q: tuple[float, float, float, float],
    v: tuple[float, float, float],
) -> tuple[float, float, float]:
    """用单位四元数旋转三维向量。"""
    qx, qy, qz, qw = _normalize_quat(*q)
    vx, vy, vz = v
    tx = 2.0 * (qy * vz - qz * vy)
    ty = 2.0 * (qz * vx - qx * vz)
    tz = 2.0 * (qx * vy - qy * vx)
    return (
        vx + qw * tx + (qy * tz - qz * ty),
        vy + qw * ty + (qz * tx - qx * tz),
        vz + qw * tz + (qx * ty - qy * tx),
    )


def quat_slerp(
    a: tuple[float, float, float, float],
    b: tuple[float, float, float, float],
    t: float,
) -> tuple[float, float, float, float]:
    """单位四元数球面线性插值（自动走最短弧）。"""
    ax, ay, az, aw = _normalize_quat(*a)
    bx, by, bz, bw = _normalize_quat(*b)
    dot = ax * bx + ay * by + az * bz + aw * bw
    if dot < 0.0:
        bx, by, bz, bw = -bx, -by, -bz, -bw
        dot = -dot
    if dot > 0.9995:
        return _normalize_quat(
            ax + t * (bx - ax),
            ay + t * (by - ay),
            az + t * (bz - az),
            aw + t * (bw - aw),
        )
    theta_0 = math.acos(max(-1.0, min(1.0, dot)))
    sin_theta_0 = math.sin(theta_0)
    theta = theta_0 * t
    sin_theta = math.sin(theta)
    s0 = math.cos(theta) - dot * sin_theta / sin_theta_0
    s1 = sin_theta / sin_theta_0
    return _normalize_quat(
        s0 * ax + s1 * bx,
        s0 * ay + s1 * by,
        s0 * az + s1 * bz,
        s0 * aw + s1 * bw,
    )


def yaw_from_quat(q: tuple[float, float, float, float]) -> float:
    """从四元数 (x, y, z, w) 提取绕 Z 轴偏航角 yaw（rad）。"""
    x, y, z, w = _normalize_quat(*q)
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def geodesic_angle_deg(
    a: tuple[float, float, float, float],
    b: tuple[float, float, float, float],
) -> float:
    """计算两姿态间的 3D 测地旋转角（度）。"""
    q_err = _normalize_quat(*quat_mul(quat_conj(_normalize_quat(*a)), _normalize_quat(*b)))
    w_clamped = max(-1.0, min(1.0, abs(q_err[3])))
    return math.degrees(2.0 * math.acos(w_clamped))


@dataclass(frozen=True)
class Pose3D:
    """三维刚体位姿，平移单位 m，四元数顺序 (x, y, z, w)。"""

    pos: tuple[float, float, float]
    quat: tuple[float, float, float, float]

    def is_finite(self) -> bool:
        return all(math.isfinite(v) for v in (*self.pos, *self.quat))

    def inverse(self) -> Pose3D:
        q_inv = quat_conj(_normalize_quat(*self.quat))
        p_neg = (-self.pos[0], -self.pos[1], -self.pos[2])
        return Pose3D(pos=quat_rotate_vec(q_inv, p_neg), quat=q_inv)

    def compose(self, other: Pose3D) -> Pose3D:
        q = _normalize_quat(*quat_mul(self.quat, other.quat))
        rotated = quat_rotate_vec(self.quat, other.pos)
        return Pose3D(
            pos=(self.pos[0] + rotated[0], self.pos[1] + rotated[1], self.pos[2] + rotated[2]),
            quat=q,
        )


def interpolate_pose(a: Pose3D, b: Pose3D, fraction: float) -> Pose3D:
    """对两帧 Pose3D 做位置线性插值 + 姿态 SLERP。"""
    pos = (
        a.pos[0] + fraction * (b.pos[0] - a.pos[0]),
        a.pos[1] + fraction * (b.pos[1] - a.pos[1]),
        a.pos[2] + fraction * (b.pos[2] - a.pos[2]),
    )
    quat = quat_slerp(a.quat, b.quat, fraction)
    return Pose3D(pos=pos, quat=quat)


@dataclass(frozen=True)
class ErrorSample:
    """单帧在世界水平坐标系下分解后的误差样本。"""

    stamp: float
    xy_m: float
    z_m: float
    err_3d_m: float
    yaw_err_deg: float
    rot_3d_deg: float
    rmse_3d_m: float
    count: int
    gt_world_xyz: tuple[float, float, float]
    gt_world_yaw: float
    est_world_xyz: tuple[float, float, float]
    est_world_yaw: float


class LioErrorEvaluator:
    """无 ROS 依赖的 SE(3) 轨迹对齐与误差统计器。"""

    def __init__(self, pitch_deg: float = 0.0, max_interp_dt: float = 0.15):
        if not math.isfinite(pitch_deg):
            raise ValueError('pitch_deg 必须为有限数')
        self.pitch_deg = float(pitch_deg)
        self.pitch_rad = math.radians(self.pitch_deg)
        self.max_interp_dt = float(max_interp_dt)
        # 初始雷达系（sim_mid360_start）相对世界水平系的固定旋转为 R_y(pitch_rad)。
        # 用该固定旋转将初始雷达系误差及底盘姿态旋回水平参考系，使 XY/Z/Yaw 保持世界水平语义。
        self._q_world_from_init = quat_from_pitch(self.pitch_rad)
        self._q_init_from_world = quat_conj(self._q_world_from_init)
        self.truth: deque[tuple[float, Pose3D]] = deque(maxlen=80)
        self.pending: deque[tuple[float, Pose3D]] = deque(maxlen=80)
        self.align_pose: Pose3D | None = None
        self.samples: list[ErrorSample] = []
        self.square_total = 0.0

    def reset(self) -> None:
        self.truth.clear()
        self.pending.clear()
        self.align_pose = None
        self.samples.clear()
        self.square_total = 0.0

    def push_estimate(self, stamp: float, pose: Pose3D) -> list[ErrorSample]:
        if not math.isfinite(stamp) or not pose.is_finite():
            return []
        self.pending.append((stamp, pose))
        return self._drain_ready()

    def push_truth(self, stamp: float, pose: Pose3D) -> list[ErrorSample]:
        if not math.isfinite(stamp) or not pose.is_finite():
            return []
        if self.truth and stamp < self.truth[-1][0]:
            self.reset()
        if not self.truth or stamp > self.truth[-1][0]:
            self.truth.append((stamp, pose))
        return self._drain_ready()

    def _drain_ready(self) -> list[ErrorSample]:
        if len(self.truth) < 2:
            return []
        emitted: list[ErrorSample] = []
        truth_list = list(self.truth)
        while self.pending and self.pending[0][0] <= truth_list[-1][0]:
            stamp, estimated = self.pending.popleft()
            for (t_a, p_a), (t_b, p_b) in zip(truth_list, truth_list[1:]):
                dt = t_b - t_a
                if t_a <= stamp <= t_b and 0.0 < dt <= self.max_interp_dt:
                    fraction = (stamp - t_a) / dt
                    gt_interp = interpolate_pose(p_a, p_b, fraction)
                    sample = self._evaluate(stamp, estimated, gt_interp)
                    if sample is not None:
                        emitted.append(sample)
                    break
        return emitted

    def _evaluate(self, stamp: float, estimated: Pose3D, reference: Pose3D) -> ErrorSample | None:
        if self.align_pose is None:
            # T_align = T_gt,0 * T_est,0^{-1}，后续估计均映射为 T_hat_gt = T_align * T_est。
            self.align_pose = reference.compose(estimated.inverse())
            return None

        aligned_est = self.align_pose.compose(estimated)
        err_init = (
            aligned_est.pos[0] - reference.pos[0],
            aligned_est.pos[1] - reference.pos[1],
            aligned_est.pos[2] - reference.pos[2],
        )
        # 旋回世界水平系分解水平 XY 与高程 Z。
        err_world = quat_rotate_vec(self._q_world_from_init, err_init)
        horizontal = math.hypot(err_world[0], err_world[1])
        vertical = err_world[2]
        err_3d = math.sqrt(horizontal * horizontal + vertical * vertical)

        # 分别恢复真值与对齐估计对应的世界系水平底盘姿态：R_world_chassis = R_y(pitch) * R_init * R_y(-pitch)。
        gt_world_pos = quat_rotate_vec(self._q_world_from_init, reference.pos)
        est_world_pos = quat_rotate_vec(self._q_world_from_init, aligned_est.pos)
        gt_chassis_rot = quat_mul(quat_mul(self._q_world_from_init, reference.quat), self._q_init_from_world)
        est_chassis_rot = quat_mul(quat_mul(self._q_world_from_init, aligned_est.quat), self._q_init_from_world)
        gt_yaw = yaw_from_quat(gt_chassis_rot)
        est_yaw = yaw_from_quat(est_chassis_rot)
        yaw_diff = math.atan2(math.sin(est_yaw - gt_yaw), math.cos(est_yaw - gt_yaw))
        yaw_err_deg = abs(math.degrees(yaw_diff))
        rot_3d_deg = geodesic_angle_deg(reference.quat, aligned_est.quat)

        count = len(self.samples) + 1
        self.square_total += err_3d * err_3d
        rmse = math.sqrt(self.square_total / count)
        sample = ErrorSample(
            stamp=stamp,
            xy_m=horizontal,
            z_m=vertical,
            err_3d_m=err_3d,
            yaw_err_deg=yaw_err_deg,
            rot_3d_deg=rot_3d_deg,
            rmse_3d_m=rmse,
            count=count,
            gt_world_xyz=gt_world_pos,
            gt_world_yaw=gt_yaw,
            est_world_xyz=est_world_pos,
            est_world_yaw=est_yaw,
        )
        self.samples.append(sample)
        return sample


def pose_from_odometry_msg(message) -> tuple[float, Pose3D]:
    """从 nav_msgs/Odometry 提取时间戳与 Pose3D。"""
    stamp = message.header.stamp
    stamp_s = stamp.sec + stamp.nanosec * 1e-9
    p = message.pose.pose.position
    q = message.pose.pose.orientation
    return stamp_s, Pose3D(
        pos=(float(p.x), float(p.y), float(p.z)),
        quat=_normalize_quat(float(q.x), float(q.y), float(q.z), float(q.w)),
    )


def main(argv: list[str] | None = None):
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.utilities import remove_ros_args

    raw_argv = sys.argv if argv is None else argv
    clean_args = remove_ros_args(args=raw_argv)
    parser = argparse.ArgumentParser(description='SE(3) 对齐比较 FAST-LIO2 与仿真真值误差')
    parser.add_argument('--pitch-deg', type=float, default=None, help='雷达前倾角（度），正值为向车头俯倾')
    parsed = parser.parse_args(clean_args[1:])

    class LioErrorNode(Node):
        def __init__(self, cli_pitch_deg: float | None):
            super().__init__('sim_lio_error')
            default_pitch = 0.0 if cli_pitch_deg is None else float(cli_pitch_deg)
            self.declare_parameter('pitch_deg', default_pitch)
            pitch_deg = float(self.get_parameter('pitch_deg').value) if cli_pitch_deg is None else float(cli_pitch_deg)
            self.evaluator = LioErrorEvaluator(pitch_deg=pitch_deg)
            self.next_report = 0.0
            self.create_subscription(Odometry, '/Odometry', self.on_estimate, 20)
            self.create_subscription(Odometry, '/sim/ground_truth/odometry', self.on_truth, 20)
            self.get_logger().info(f'等待 FAST-LIO2 和真值的同时间位姿（pitch_deg={pitch_deg:.2f}°）。')

        def on_estimate(self, msg):
            stamp, pose = pose_from_odometry_msg(msg)
            self._handle_samples(self.evaluator.push_estimate(stamp, pose))

        def on_truth(self, msg):
            stamp, pose = pose_from_odometry_msg(msg)
            if self.evaluator.truth and stamp < self.evaluator.truth[-1][0]:
                self.next_report = 0.0
            self._handle_samples(self.evaluator.push_truth(stamp, pose))

        def _handle_samples(self, samples: list[ErrorSample]) -> None:
            for s in samples:
                if s.stamp >= self.next_report:
                    print(
                        f't={s.stamp:.2f}s  XY={s.xy_m:.4f} m  Z={s.z_m:+.4f} m  '
                        f'Yaw={s.yaw_err_deg:.3f} deg  Rot3D={s.rot_3d_deg:.3f} deg  '
                        f'3D RMSE={s.rmse_3d_m:.4f} m  N={s.count}',
                        flush=True,
                    )
                    self.next_report = s.stamp + 1.0

    rclpy.init(args=raw_argv)
    node = None
    try:
        node = LioErrorNode(parsed.pitch_deg)
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
