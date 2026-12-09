"""MID-360 仿真前倾角建图对照工具：确定性轨迹驱动（drive）与 PCD 几何评估（eval-pcd）。"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path
import struct
import sys
import time
import xml.etree.ElementTree as ET

import numpy as np

TOOLS_DIR = Path(__file__).resolve().parent
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

from lio_error import ErrorSample, LioErrorEvaluator, pose_from_odometry_msg  # noqa: E402


@dataclass(frozen=True)
class RouteSpec:
    """标准对照路线参数与分段速度序列（按仿真时间执行）。"""

    name: str
    description: str
    spawn_x: float
    spawn_y: float
    surface_z: float
    lidar_height: float
    segments: tuple[tuple[str, float, float, float, float], ...]

    @property
    def lidar_z(self) -> float:
        return self.surface_z + self.lidar_height


# 路线设计严格保证全车位于台面安全区域内，避免触碰边缘或柱基。
ROUTES: dict[str, RouteSpec] = {
    'l1_patrol': RouteSpec(
        name='l1_patrol',
        description='红方 L1 巡航路线：原地初始化后转北、东、西退、南行闭合扫图',
        spawn_x=-2.2,
        spawn_y=0.5,
        surface_z=0.60,
        lidar_height=0.60,
        segments=(
            ('init_wait', 2.500, 0.0, 0.0, 0.0),
            ('turn_north', math.pi / 2.0 / 0.40, 0.0, 0.0, 0.40),
            ('go_north', 1.60 / 0.35, 0.35, 0.0, 0.0),
            ('turn_east', math.pi / 2.0 / 0.40, 0.0, 0.0, -0.40),
            ('go_east', 1.60 / 0.35, 0.35, 0.0, 0.0),
            ('back_west', 1.60 / 0.40, -0.40, 0.0, 0.0),
            ('turn_south', math.pi / 2.0 / 0.40, 0.0, 0.0, -0.40),
            ('go_south', 2.80 / 0.40, 0.40, 0.0, 0.0),
            ('turn_east_end', math.pi / 2.0 / 0.40, 0.0, 0.0, 0.40),
            ('settle_stop', 2.000, 0.0, 0.0, 0.0),
        ),
    ),
    'l2_orbit': RouteSpec(
        name='l2_orbit',
        description='红蓝共享 L2 台面绕中央圆柱方框巡航路线',
        spawn_x=-0.85,
        spawn_y=-0.85,
        surface_z=0.90,
        lidar_height=0.60,
        segments=(
            ('init_wait', 2.500, 0.0, 0.0, 0.0),
            ('leg_east', 1.70 / 0.35, 0.35, 0.0, 0.0),
            ('turn_1', math.pi / 2.0 / 0.40, 0.0, 0.0, 0.40),
            ('leg_north', 1.70 / 0.35, 0.35, 0.0, 0.0),
            ('turn_2', math.pi / 2.0 / 0.40, 0.0, 0.0, 0.40),
            ('leg_west', 1.70 / 0.35, 0.35, 0.0, 0.0),
            ('turn_3', math.pi / 2.0 / 0.40, 0.0, 0.0, 0.40),
            ('leg_south', 1.70 / 0.35, 0.35, 0.0, 0.0),
            ('turn_4', math.pi / 2.0 / 0.40, 0.0, 0.0, 0.40),
            ('settle_stop', 2.000, 0.0, 0.0, 0.0),
        ),
    ),
    'l1_patrol_2min': RouteSpec(
        name='l1_patrol_2min',
        description='红方 L1 两分钟多轮折返压测路线（反复经过西/北/南通道并回原点）',
        spawn_x=-2.2,
        spawn_y=0.5,
        surface_z=0.60,
        lidar_height=0.60,
        segments=(
            ('init_wait', 2.500, 0.0, 0.0, 0.0),
            ('turn_north', math.pi / 2.0 / 0.40, 0.0, 0.0, 0.40),
            ('go_north1', 1.70 / 0.35, 0.35, 0.0, 0.0),
            ('turn_east1', math.pi / 2.0 / 0.40, 0.0, 0.0, -0.40),
            ('go_east1', 1.60 / 0.35, 0.35, 0.0, 0.0),
            ('turn_180_n1', math.pi / 0.40, 0.0, 0.0, 0.40),
            ('go_west1', 1.60 / 0.35, 0.35, 0.0, 0.0),
            ('turn_south1', math.pi / 2.0 / 0.40, 0.0, 0.0, 0.40),
            ('go_south1', 4.40 / 0.40, 0.40, 0.0, 0.0),
            ('turn_east2', math.pi / 2.0 / 0.40, 0.0, 0.0, 0.40),
            ('go_east2', 1.60 / 0.35, 0.35, 0.0, 0.0),
            ('back_west2', 1.60 / 0.40, -0.40, 0.0, 0.0),
            ('turn_north2', math.pi / 2.0 / 0.40, 0.0, 0.0, 0.40),
            ('go_north2', 4.40 / 0.40, 0.40, 0.0, 0.0),
            ('turn_east3', math.pi / 2.0 / 0.40, 0.0, 0.0, -0.40),
            ('go_east3', 1.60 / 0.35, 0.35, 0.0, 0.0),
            ('back_west3', 1.60 / 0.40, -0.40, 0.0, 0.0),
            ('turn_south2', math.pi / 2.0 / 0.40, 0.0, 0.0, -0.40),
            ('go_south2', 4.40 / 0.40, 0.40, 0.0, 0.0),
            ('turn_east4', math.pi / 2.0 / 0.40, 0.0, 0.0, 0.40),
            ('go_east4', 1.60 / 0.35, 0.35, 0.0, 0.0),
            ('turn_180_s2', math.pi / 0.40, 0.0, 0.0, 0.40),
            ('go_west4', 1.60 / 0.35, 0.35, 0.0, 0.0),
            ('turn_north3', math.pi / 2.0 / 0.40, 0.0, 0.0, -0.40),
            ('go_north3', 2.70 / 0.40, 0.40, 0.0, 0.0),
            ('turn_end', math.pi / 2.0 / 0.40, 0.0, 0.0, -0.40),
            ('settle_stop', 2.500, 0.0, 0.0, 0.0),
        ),
    ),
}


@dataclass(frozen=True)
class SdfBox:
    """SDF 静态碰撞盒的位姿与半尺寸。"""

    name: str
    center: np.ndarray  # (3,)
    rot: np.ndarray  # (3, 3), world_from_local
    half_size: np.ndarray  # (3,)


def _rot_from_rpy(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """SDF 外旋 XYZ (RPY) 转 3x3 旋转矩阵。"""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ], dtype=np.float64)


def _pose_from_sdf_text(text: str | None) -> tuple[np.ndarray, np.ndarray]:
    if not text or not text.strip():
        return np.zeros(3, dtype=np.float64), np.eye(3, dtype=np.float64)
    vals = [float(x) for x in text.strip().split()]
    if len(vals) != 6:
        raise ValueError(f'无效 SDF pose: {text}')
    return np.array(vals[:3], dtype=np.float64), _rot_from_rpy(vals[3], vals[4], vals[5])


def load_sdf_collision_boxes(sdf_path: Path) -> list[SdfBox]:
    """解析 SDF 世界中的全部静态 box 碰撞体。"""
    root = ET.parse(sdf_path).getroot()
    boxes: list[SdfBox] = []
    for model in root.findall('.//model'):
        m_pos, m_rot = _pose_from_sdf_text(model.findtext('pose'))
        for link in model.findall('link'):
            link_name = link.get('name', 'link')
            l_pos, l_rot = _pose_from_sdf_text(link.findtext('pose'))
            link_world_pos = m_pos + m_rot @ l_pos
            link_world_rot = m_rot @ l_rot
            for idx, col in enumerate(link.findall('collision')):
                box_el = col.find('./geometry/box/size')
                if box_el is None or not box_el.text:
                    continue
                size = np.array([float(v) for v in box_el.text.strip().split()], dtype=np.float64)
                c_pos, c_rot = _pose_from_sdf_text(col.findtext('pose'))
                col_name = col.get('name', f'col_{idx}')
                boxes.append(SdfBox(
                    name=f'{link_name}/{col_name}',
                    center=link_world_pos + link_world_rot @ c_pos,
                    rot=link_world_rot @ c_rot,
                    half_size=0.5 * size,
                ))
    if not boxes:
        raise ValueError(f'未在 {sdf_path} 中解析到任何 box 碰撞体')
    return boxes


def load_pcd_xyz(pcd_path: Path) -> np.ndarray:
    """读取 ASCII 或 Binary 格式 PCD 的前三维 (x, y, z) 有限点。"""
    raw = pcd_path.read_bytes()
    header_lines: list[str] = []
    offset = 0
    data_mode = None
    while offset < len(raw):
        newline_idx = raw.find(b'\n', offset)
        if newline_idx < 0:
            line = raw[offset:].decode('ascii', errors='replace').strip()
            offset = len(raw)
        else:
            line = raw[offset:newline_idx].decode('ascii', errors='replace').strip()
            offset = newline_idx + 1
        header_lines.append(line)
        if line.startswith('DATA '):
            data_mode = line.split(maxsplit=1)[1].strip().lower()
            break

    if data_mode not in ('ascii', 'binary'):
        raise ValueError(f'不支持的 PCD DATA 格式: {data_mode}（仅支持 ascii / binary）')

    meta: dict[str, list[str]] = {}
    for line in header_lines:
        if not line or line.startswith('#'):
            continue
        parts = line.split()
        meta[parts[0].upper()] = parts[1:]

    fields = meta['FIELDS']
    sizes = [int(v) for v in meta['SIZE']]
    types = meta['TYPE']
    counts = [int(v) for v in meta.get('COUNT', ['1'] * len(fields))]
    points_declared = int(meta['POINTS'][0])

    if data_mode == 'ascii':
        ix, iy, iz = fields.index('x'), fields.index('y'), fields.index('z')
        rows = []
        text = raw[offset:].decode('ascii', errors='replace')
        for line in text.splitlines():
            s = line.strip()
            if not s:
                continue
            vals = s.split()
            if len(vals) <= max(ix, iy, iz):
                continue
            rows.append((float(vals[ix]), float(vals[iy]), float(vals[iz])))
        pts = np.asarray(rows, dtype=np.float64) if rows else np.empty((0, 3), dtype=np.float64)
    else:
        type_map = {('F', 4): '<f4', ('F', 8): '<f8', ('I', 1): '<i1', ('I', 2): '<i2', ('I', 4): '<i4',
                    ('U', 1): '<u1', ('U', 2): '<u2', ('U', 4): '<u4'}
        dtype_fields = []
        for fname, sz, tp, cnt in zip(fields, sizes, types, counts):
            np_t = type_map[(tp.upper(), sz)]
            if cnt == 1:
                dtype_fields.append((fname, np_t))
            else:
                dtype_fields.append((fname, np_t, (cnt,)))
        dt = np.dtype(dtype_fields)
        payload = raw[offset:]
        actual_count = min(points_declared, len(payload) // dt.itemsize)
        arr = np.frombuffer(payload, dtype=dt, count=actual_count)
        pts = np.column_stack((arr['x'], arr['y'], arr['z'])).astype(np.float64)

    if pts.size == 0:
        return pts
    finite_mask = np.all(np.isfinite(pts), axis=1)
    return pts[finite_mask]


def point_to_boxes_surface_distance(points_world: np.ndarray, boxes: list[SdfBox], chunk_size: int = 20000) -> np.ndarray:
    """计算每个世界系点到全部静态 OBB 碰撞盒表面的最短欧氏距离（内部点记为盒面/内部符号距离绝对值）。"""
    if points_world.shape[0] == 0:
        return np.empty(0, dtype=np.float64)

    min_dists = np.full(points_world.shape[0], np.inf, dtype=np.float64)
    for start in range(0, points_world.shape[0], chunk_size):
        chunk = points_world[start:start + chunk_size]
        best = np.full(chunk.shape[0], np.inf, dtype=np.float64)
        for box in boxes:
            # 变换至碰撞盒局部坐标系
            local = (chunk - box.center) @ box.rot
            q = np.abs(local) - box.half_size
            outside = np.linalg.norm(np.maximum(q, 0.0), axis=1)
            # 若点落入实体盒内部，则取到最近外表面的深度（绝对值）。
            inside_depth = -np.max(q, axis=1)
            dist = np.where(np.all(q <= 0.0, axis=1), inside_depth, outside)
            best = np.minimum(best, dist)
        min_dists[start:start + chunk_size] = best
    return min_dists


def evaluate_pcd_geometry(
    pcd_path: Path,
    sdf_path: Path,
    spawn_x: float,
    spawn_y: float,
    lidar_z: float,
    pitch_deg: float,
    sample_cap: int = 4000,
) -> dict:
    """将 FAST-LIO2 输出的 camera_init PCD 变换到世界系并与 SDF 碰撞体做几何精度对比。"""
    pts_init = load_pcd_xyz(pcd_path)
    boxes = load_sdf_collision_boxes(sdf_path)
    if pts_init.shape[0] == 0:
        return {
            'pcd_path': str(pcd_path),
            'pcd_points': 0,
            'voxel_5cm_count': 0,
            'feature_voxel_5cm_count': 0,
            'surface_dist_median_m': None,
            'surface_dist_mean_m': None,
            'surface_dist_p90_m': None,
            'surface_dist_rmse_m': None,
            'outlier_gt10cm_pct': None,
            'sampled_world_xyz': [],
        }

    # FAST-LIO2 的 camera_init 原点为初始雷达光学中心，方向随雷达一起前倾 pitch_deg。
    rot_world_from_init = _rot_from_rpy(0.0, math.radians(pitch_deg), 0.0)
    origin_world = np.array([spawn_x, spawn_y, lidar_z], dtype=np.float64)
    pts_world = pts_init @ rot_world_from_init.T + origin_world

    # 过滤原点附近异常零点
    non_origin = np.linalg.norm(pts_init, axis=1) > 0.05
    pts_world = pts_world[non_origin]

    dists = point_to_boxes_surface_distance(pts_world, boxes)
    voxels_5cm = np.unique(np.floor(pts_world / 0.05).astype(np.int64), axis=0)

    # 统计非主要水平支撑面（排除地面 z<=0.04、L1 顶面 0.56..0.64、L2 顶面 0.86..0.94）的高立面/边框体素。
    z = pts_world[:, 2]
    non_floor_mask = (
        ~((z >= -0.04) & (z <= 0.04))
        & ~((z >= 0.56) & (z <= 0.64))
        & ~((z >= 0.86) & (z <= 0.94))
    )
    feature_pts = pts_world[non_floor_mask]
    feature_voxels = (
        np.unique(np.floor(feature_pts / 0.05).astype(np.int64), axis=0).shape[0]
        if feature_pts.shape[0] > 0
        else 0
    )

    if pts_world.shape[0] > sample_cap:
        idx = np.linspace(0, pts_world.shape[0] - 1, sample_cap, dtype=int)
        sampled = pts_world[idx]
    else:
        sampled = pts_world

    # 中央台柱与 L2 侧壁重影评估
    ped = pts_world[z > 0.98]
    ped_summary: dict = {'count': int(len(ped))}
    if len(ped) > 0:
        r_ped = np.hypot(ped[:, 0], ped[:, 1])
        ped_summary.update({
            'r_p50_m': round(float(np.percentile(r_ped, 50)), 4),
            'r_p90_m': round(float(np.percentile(r_ped, 90)), 4),
            'pct_r_le_20cm': round(float(np.mean(r_ped <= 0.20) * 100.0), 2),
            'pct_r_gt_25cm': round(float(np.mean(r_ped > 0.25) * 100.0), 2),
        })

    w2 = pts_world[(z > 0.70) & (z < 0.85)]
    l2_wall_spans: dict[str, dict] = {}
    for side, mask, axis in (
        ('west', (w2[:, 0] < -0.8) & (np.abs(w2[:, 1]) < 1.2), 0),
        ('north', (w2[:, 1] > 0.8) & (np.abs(w2[:, 0]) < 1.2), 1),
        ('south', (w2[:, 1] < -0.8) & (np.abs(w2[:, 0]) < 1.2), 1),
    ):
        sub = w2[mask]
        if len(sub) > 10:
            l2_wall_spans[side] = {
                'n': int(len(sub)),
                'p50_m': round(float(np.percentile(sub[:, axis], 50)), 4),
                'span_p5_p95_m': round(float(np.percentile(sub[:, axis], 95) - np.percentile(sub[:, axis], 5)), 4),
            }

    return {
        'pcd_path': str(pcd_path),
        'pcd_points': int(pts_world.shape[0]),
        'voxel_5cm_count': int(voxels_5cm.shape[0]),
        'feature_voxel_5cm_count': int(feature_voxels),
        'surface_dist_median_m': round(float(np.median(dists)), 5),
        'surface_dist_mean_m': round(float(np.mean(dists)), 5),
        'surface_dist_p90_m': round(float(np.percentile(dists, 90)), 5),
        'surface_dist_rmse_m': round(float(np.sqrt(np.mean(dists * dists))), 5),
        'outlier_gt10cm_pct': round(float(np.mean(dists > 0.10) * 100.0), 3),
        'pedestal_metrics': ped_summary,
        'l2_wall_spans': l2_wall_spans,
        'sampled_world_xyz': [[round(float(v), 3) for v in row] for row in sampled],
    }


def _summarize_samples(samples: list[ErrorSample]) -> dict:
    if not samples:
        return {'sample_count': 0}
    xy = np.array([s.xy_m for s in samples], dtype=np.float64)
    z = np.array([abs(s.z_m) for s in samples], dtype=np.float64)
    e3d = np.array([s.err_3d_m for s in samples], dtype=np.float64)
    yaw = np.array([s.yaw_err_deg for s in samples], dtype=np.float64)
    rot3d = np.array([s.rot_3d_deg for s in samples], dtype=np.float64)
    return {
        'sample_count': len(samples),
        'xy_mean_m': round(float(np.mean(xy)), 5),
        'xy_rmse_m': round(float(np.sqrt(np.mean(xy * xy))), 5),
        'xy_p95_m': round(float(np.percentile(xy, 95)), 5),
        'xy_max_m': round(float(np.max(xy)), 5),
        'xy_final_m': round(float(xy[-1]), 5),
        'abs_z_mean_m': round(float(np.mean(z)), 5),
        'abs_z_max_m': round(float(np.max(z)), 5),
        'z_final_signed_m': round(float(samples[-1].z_m), 5),
        'rmse_3d_m': round(float(samples[-1].rmse_3d_m), 5),
        'err_3d_max_m': round(float(np.max(e3d)), 5),
        'yaw_mean_deg': round(float(np.mean(yaw)), 4),
        'yaw_max_deg': round(float(np.max(yaw)), 4),
        'yaw_final_deg': round(float(yaw[-1]), 4),
        'rot_3d_mean_deg': round(float(np.mean(rot3d)), 4),
        'rot_3d_max_deg': round(float(np.max(rot3d)), 4),
    }


def _cmd_drive(args: argparse.Namespace) -> int:
    import rclpy
    from geometry_msgs.msg import Twist
    from livox_ros_driver2.msg import CustomMsg
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import Imu
    from std_srvs.srv import Trigger

    route = ROUTES[args.route]

    class BenchDriver(Node):
        def __init__(self):
            super().__init__('lio_pitch_bench_driver')
            self.cmd_pub = self.create_publisher(Twist, '/sim/mid360/cmd_vel', 10)
            self.map_client = self.create_client(Trigger, '/map_save')
            self.evaluator = LioErrorEvaluator(pitch_deg=args.pitch_deg)
            self.sim_time: float | None = None
            self.lidar_valid_counts: list[int] = []
            self.imu_init_acc: list[tuple[float, float, float]] = []
            self.chassis_z_samples: list[float] = []
            self.chassis_xy: list[tuple[float, float]] = []
            self.trajectory: list[dict] = []
            self._last_traj_t = -1e9
            self.init_collect_until: float | None = None

            self.create_subscription(Clock, '/clock', self.on_clock, 50)
            self.create_subscription(CustomMsg, '/livox/lidar', self.on_lidar, qos_profile_sensor_data)
            self.create_subscription(Imu, '/livox/imu', self.on_imu, qos_profile_sensor_data)
            self.create_subscription(Odometry, '/Odometry', self.on_lio, 50)
            self.create_subscription(Odometry, '/sim/ground_truth/odometry', self.on_gt, 50)
            self.create_subscription(Odometry, '/sim/chassis/odom', self.on_chassis, 50)

        def on_clock(self, msg: Clock) -> None:
            self.sim_time = msg.clock.sec + msg.clock.nanosec * 1e-9

        def on_lidar(self, msg: CustomMsg) -> None:
            valid = sum(1 for pt in msg.points if (pt.x * pt.x + pt.y * pt.y + pt.z * pt.z) > 1e-4)
            self.lidar_valid_counts.append(valid)

        def on_imu(self, msg: Imu) -> None:
            if self.sim_time is not None and self.init_collect_until is not None:
                if self.sim_time <= self.init_collect_until:
                    a = msg.linear_acceleration
                    self.imu_init_acc.append((float(a.x), float(a.y), float(a.z)))

        def on_chassis(self, msg: Odometry) -> None:
            p = msg.pose.pose.position
            self.chassis_z_samples.append(float(p.z))
            self.chassis_xy.append((float(p.x), float(p.y)))

        def on_lio(self, msg: Odometry) -> None:
            stamp, pose = pose_from_odometry_msg(msg)
            self._record_samples(self.evaluator.push_estimate(stamp, pose))

        def on_gt(self, msg: Odometry) -> None:
            stamp, pose = pose_from_odometry_msg(msg)
            self._record_samples(self.evaluator.push_truth(stamp, pose))

        def _record_samples(self, samples: list[ErrorSample]) -> None:
            for s in samples:
                if s.stamp - self._last_traj_t >= 0.18:
                    self._last_traj_t = s.stamp
                    self.trajectory.append({
                        't': round(s.stamp, 3),
                        'gt_x': round(s.gt_world_xyz[0] + route.spawn_x, 4),
                        'gt_y': round(s.gt_world_xyz[1] + route.spawn_y, 4),
                        'gt_z': round(s.gt_world_xyz[2] + route.lidar_z, 4),
                        'est_x': round(s.est_world_xyz[0] + route.spawn_x, 4),
                        'est_y': round(s.est_world_xyz[1] + route.spawn_y, 4),
                        'est_z': round(s.est_world_xyz[2] + route.lidar_z, 4),
                        'xy_err_m': round(s.xy_m, 4),
                        'z_err_m': round(s.z_m, 4),
                        'err_3d_m': round(s.err_3d_m, 4),
                        'yaw_err_deg': round(s.yaw_err_deg, 3),
                        'rot_3d_deg': round(s.rot_3d_deg, 3),
                    })

        def publish_twist(self, vx: float, vy: float, wz: float) -> None:
            msg = Twist()
            msg.linear.x = float(vx)
            msg.linear.y = float(vy)
            msg.angular.z = float(wz)
            self.cmd_pub.publish(msg)

    rclpy.init()
    node = BenchDriver()
    try:
        # 1. 等待 /clock、/Odometry、/sim/ground_truth/odometry 与 /map_save 就绪
        deadline = time.monotonic() + 30.0
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            if (
                node.sim_time is not None
                and node.evaluator.truth
                and node.lidar_valid_counts
                and node.map_client.wait_for_service(timeout_sec=0.05)
            ):
                break
        else:
            raise RuntimeError('等待仿真时钟、真值或 /map_save 超时（30 s）')

        start_sim_t = node.sim_time
        start_wall_t = time.monotonic()
        node.init_collect_until = start_sim_t + 2.0
        print(
            f'[lio_pitch_bench] 开始路线={route.name}, pitch_deg={args.pitch_deg:.1f}°, '
            f'smooth_ramp={args.smooth_ramp}, t_start={start_sim_t:.2f}s',
            flush=True,
        )

        # 2. 按仿真时间顺序执行各段速度指令（可选加速度斜坡平滑）
        def _ramp(cur: float, tgt: float, max_step: float) -> float:
            diff = tgt - cur
            if abs(diff) <= max_step:
                return tgt
            return cur + math.copysign(max_step, diff)

        cur_vx, cur_vy, cur_wz = 0.0, 0.0, 0.0
        last_ramp_sim_t = start_sim_t
        seg_start = start_sim_t
        for seg_name, dur, vx, vy, wz in route.segments:
            seg_end = seg_start + dur
            last_wall_pub = 0.0
            while node.sim_time < seg_end:
                rclpy.spin_once(node, timeout_sec=0.02)
                now_wall = time.monotonic()
                if now_wall - last_wall_pub >= 0.04:
                    if args.smooth_ramp:
                        dt_sim = max(0.0, min(0.2, node.sim_time - last_ramp_sim_t))
                        last_ramp_sim_t = node.sim_time
                        cur_vx = _ramp(cur_vx, vx, 0.8 * dt_sim)
                        cur_vy = _ramp(cur_vy, vy, 0.8 * dt_sim)
                        cur_wz = _ramp(cur_wz, wz, 1.5 * dt_sim)
                        node.publish_twist(cur_vx, cur_vy, cur_wz)
                    else:
                        node.publish_twist(vx, vy, wz)
                    last_wall_pub = now_wall
            seg_start = seg_end

        for _ in range(5):
            node.publish_twist(0.0, 0.0, 0.0)
            rclpy.spin_once(node, timeout_sec=0.03)
        end_sim_t = node.sim_time
        end_wall_t = time.monotonic()

        # 3. 触发 /map_save 写盘
        req = Trigger.Request()
        fut = node.map_client.call_async(req)
        save_deadline = time.monotonic() + 20.0
        while time.monotonic() < save_deadline and not fut.done():
            rclpy.spin_once(node, timeout_sec=0.05)
        if not fut.done():
            raise RuntimeError('/map_save 调用超时')
        save_resp = fut.result()
        if not save_resp.success:
            raise RuntimeError(f'/map_save 返回失败: {save_resp.message}')

        # 稍等末尾样本与磁盘写入落稳
        wait_end = time.monotonic() + 0.8
        while time.monotonic() < wait_end:
            rclpy.spin_once(node, timeout_sec=0.05)

        imu_mean = (
            [round(float(np.mean([row[i] for row in node.imu_init_acc])), 4) for i in range(3)]
            if node.imu_init_acc
            else None
        )
        chassis_z_drift = (
            round(float(max(node.chassis_z_samples) - min(node.chassis_z_samples)), 5)
            if node.chassis_z_samples
            else None
        )
        valid_pts_arr = np.array(node.lidar_valid_counts, dtype=np.float64)
        traj_summary = _summarize_samples(node.evaluator.samples)

        out_data = {
            'route': route.name,
            'description': route.description,
            'pitch_deg': float(args.pitch_deg),
            'spawn': {
                'x': route.spawn_x,
                'y': route.spawn_y,
                'surface_z': route.surface_z,
                'lidar_z': route.lidar_z,
            },
            'sim_duration_s': round(float(end_sim_t - start_sim_t), 3),
            'wall_duration_s': round(float(end_wall_t - start_wall_t), 3),
            'rtf': round(float((end_sim_t - start_sim_t) / max(1e-3, end_wall_t - start_wall_t)), 3),
            'smooth_ramp': bool(args.smooth_ramp),
            'imu_init_acc_mean_mps2': imu_mean,
            'chassis_z_range_m': chassis_z_drift,
            'lidar_valid_points_per_frame': {
                'frames': int(valid_pts_arr.size),
                'mean': round(float(np.mean(valid_pts_arr)), 2),
                'min': int(np.min(valid_pts_arr)),
                'max': int(np.max(valid_pts_arr)),
            },
            'map_save_message': save_resp.message,
            'trajectory_metrics': traj_summary,
            'trajectory': node.trajectory,
        }
        out_path = Path(args.output_json)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_text(json.dumps(out_data, ensure_ascii=False, indent=2), encoding='utf-8')
        print(
            f'[lio_pitch_bench] 完成 {route.name} @ {args.pitch_deg:.1f}°: '
            f"3D_RMSE={traj_summary.get('rmse_3d_m')} m, "
            f"XY_mean={traj_summary.get('xy_mean_m')} m, "
            f"Yaw_max={traj_summary.get('yaw_max_deg')} deg, "
            f"valid_pts={out_data['lidar_valid_points_per_frame']['mean']}/帧",
            flush=True,
        )
        return 0
    finally:
        node.publish_twist(0.0, 0.0, 0.0)
        node.destroy_node()
        rclpy.try_shutdown()


def _cmd_eval_pcd(args: argparse.Namespace) -> int:
    route = ROUTES[args.route]
    lidar_z = route.surface_z + args.lidar_height if args.lidar_height is not None else route.lidar_z
    result = evaluate_pcd_geometry(
        pcd_path=Path(args.pcd),
        sdf_path=Path(args.sdf),
        spawn_x=route.spawn_x + args.lidar_x,
        spawn_y=route.spawn_y,
        lidar_z=lidar_z,
        pitch_deg=args.pitch_deg,
    )
    if args.output_json:
        Path(args.output_json).write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding='utf-8')
    else:
        brief = {k: v for k, v in result.items() if k != 'sampled_world_xyz'}
        print(json.dumps(brief, ensure_ascii=False, indent=2))
    return 0


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description='MID-360 仿真前倾角建图对照工具')
    sub = parser.add_subparsers(dest='cmd', required=True)

    p_drive = sub.add_parser('drive', help='在运行中的仿真域执行确定性建图轨迹并保存 JSON')
    p_drive.add_argument('--route', choices=sorted(ROUTES), required=True)
    p_drive.add_argument('--pitch-deg', type=float, required=True)
    p_drive.add_argument('--output-json', required=True)
    p_drive.add_argument('--smooth-ramp', action='store_true', help='启用线性加减速斜坡，消除阶跃速度冲击')

    p_eval = sub.add_parser('eval-pcd', help='评估保存的 .pcd 相对 SDF 真实碰撞盒的几何误差')
    p_eval.add_argument('--route', choices=sorted(ROUTES), required=True)
    p_eval.add_argument('--pitch-deg', type=float, required=True)
    p_eval.add_argument('--pcd', required=True)
    p_eval.add_argument('--sdf', required=True)
    p_eval.add_argument('--lidar-x', type=float, default=0.0, help='雷达相对出生底盘中心 X 偏置（m），r2_real 为 0.275')
    p_eval.add_argument('--lidar-height', type=float, default=None, help='雷达光心离行驶面高度（m），留空用路线默认 0.60')
    p_eval.add_argument('--output-json', default='')
    return parser


def main() -> int:
    args = build_parser().parse_args()
    if args.cmd == 'drive':
        return _cmd_drive(args)
    return _cmd_eval_pcd(args)


if __name__ == '__main__':
    raise SystemExit(main())
