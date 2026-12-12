#!/usr/bin/env python3
"""实车/仿真 MID-360 机构活动包络盒自动标定工具。

用途：
  将车停在平地静止，在指定时长（默认 10 秒）内活动升降夹爪、左侧机械臂或抱持地石，
  本脚本实时订阅雷达点云（自动兼容 livox_ros_driver2/CustomMsg 与 sensor_msgs/PointCloud2），
  将点云刚体变换至车底水平坐标系 base_link（原点=底盘主框中心，轮底行驶面 Z=0，+X=车头，
  +Y=左机械臂，-Y=右夹爪），经地板剔除、工作半径截断和 3D 体素邻域密度去噪后，
  直接算出各机构精确活动包络盒 [x_min, x_max, y_min, y_max, z_min, z_max]（单位：m），
  并输出可直接复用的 r2_nav 参数命令、FAST-LIO2 preprocess.cpp 裁剪片段与 JSON 标定报告。

常用模式：
  1. --mode all（默认）：录 10 秒同时活动机构，一次输出整车总包络 + 车体/右侧夹爪/左侧机械臂三区盒。
  2. --mode diff（最推荐单测动机构）：前 3 秒静止录背景（车架/地板/实验室杂物），后 10 秒只动目标机构，
     通过体素差分精准抠出运动机构本身扫过的 3D 包络，完全不受静止车架和周边桌椅干扰。
  3. --mode single：不分区，直接对 10 秒内车周近场点云算一个整体包络盒。
  4. --demo / --from-pcd：离线无 ROS 演示或读取 .pcd 文件验证算法。
"""

from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass
from datetime import datetime
import json
import math
from pathlib import Path
import re
import struct
import sys
import time
from typing import Any

import numpy as np


# 雷达安装外参预设：(lidar_x, lidar_y, lidar_height, lidar_pitch_deg)，相对 base_link（轮底行驶面 Z=0）
LIDAR_MOUNT_PRESETS: dict[str, tuple[float, float, float, float]] = {
    'center': (0.0, 0.0, 0.44, 10.0),      # 2026-12-12 优选默认：正装居中 44 cm / 10° (M5)
    'front': (0.275, 0.0, 0.40, 15.0),     # 旧默认兜底并存：前横梁 40 cm / 15° (M1)
    'front_45': (0.275, 0.0, 0.45, 15.0),  # 高支架对照：前横梁 45 cm / 15°
}


@dataclass(frozen=True)
class EnvelopeResult:
    """单个区域或机构的 3D 包络盒计算结果（base_link 水平车底系，单位 m）。"""

    name: str
    point_count: int
    voxel_count: int
    raw_bounds: list[float]          # [x_min, x_max, y_min, y_max, z_min, z_max] 去噪后原始极值
    padded_bounds: list[float]       # 外扩 margin 且保护 z_min >= floor_cut 后的推荐裁剪盒
    size_xyz: list[float]            # 推荐裁剪盒 [长(X), 宽(Y), 高(Z)]

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


def rotation_matrix_rpy(roll_rad: float, pitch_rad: float, yaw_rad: float) -> np.ndarray:
    """返回 Z-Y-X 欧拉角 (roll, pitch, yaw) 对应的 3×3 旋转矩阵 R_base_lidar。"""
    cr, sr = math.cos(roll_rad), math.sin(roll_rad)
    cp, sp = math.cos(pitch_rad), math.sin(pitch_rad)
    cy, sy = math.cos(yaw_rad), math.sin(yaw_rad)
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]], dtype=np.float64)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]], dtype=np.float64)
    return rz @ ry @ rx


def transform_lidar_to_base(
    pts_lidar: np.ndarray,
    lidar_x: float,
    lidar_y: float,
    lidar_height: float,
    lidar_pitch_deg: float,
    lidar_roll_deg: float = 0.0,
    lidar_yaw_deg: float = 0.0,
) -> np.ndarray:
    """将 mid360_link 下的 (N, 3) 点云刚体变换至车底水平系 base_link（单位 m）。"""
    pts = np.asarray(pts_lidar, dtype=np.float64)
    if pts.size == 0:
        return np.empty((0, 3), dtype=np.float64)
    if pts.ndim != 2 or pts.shape[1] != 3:
        raise ValueError(f'输入点云形状须为 (N, 3)，实际收到 {pts.shape}')
    rot = rotation_matrix_rpy(
        math.radians(lidar_roll_deg),
        math.radians(lidar_pitch_deg),
        math.radians(lidar_yaw_deg),
    )
    t_vec = np.array([lidar_x, lidar_y, lidar_height], dtype=np.float64)
    return pts @ rot.T + t_vec


def prefilter_near_base_points(
    pts_lidar: np.ndarray,
    lidar_x: float,
    lidar_y: float,
    lidar_height: float,
    lidar_pitch_deg: float,
    lidar_roll_deg: float = 0.0,
    lidar_yaw_deg: float = 0.0,
    blind_min_m: float = 0.05,
    max_radius_m: float = 1.10,
    floor_cut_m: float = 0.03,
    max_z_m: float = 1.80,
) -> np.ndarray:
    """过滤无效零点、转换至 base_link 并裁剪地板与远场，仅保留车周待标定近场点。"""
    pts = np.asarray(pts_lidar, dtype=np.float64)
    if pts.size == 0:
        return np.empty((0, 3), dtype=np.float64)
    finite = np.all(np.isfinite(pts), axis=1)
    pts = pts[finite]
    if pts.shape[0] == 0:
        return np.empty((0, 3), dtype=np.float64)

    # 剔除传感器零回波与紧贴光窗杂点
    r2_sensor = np.sum(pts * pts, axis=1)
    pts = pts[r2_sensor >= blind_min_m * blind_min_m]
    if pts.shape[0] == 0:
        return np.empty((0, 3), dtype=np.float64)

    pts_base = transform_lidar_to_base(
        pts,
        lidar_x=lidar_x,
        lidar_y=lidar_y,
        lidar_height=lidar_height,
        lidar_pitch_deg=lidar_pitch_deg,
        lidar_roll_deg=lidar_roll_deg,
        lidar_yaw_deg=lidar_yaw_deg,
    )
    xy_r2 = pts_base[:, 0] ** 2 + pts_base[:, 1] ** 2
    keep = (
        (xy_r2 <= max_radius_m * max_radius_m)
        & (pts_base[:, 2] >= floor_cut_m)
        & (pts_base[:, 2] <= max_z_m)
    )
    return pts_base[keep]


def _quantize_voxels(pts: np.ndarray, voxel_size_m: float) -> np.ndarray:
    """将 3D 浮点坐标量化为整数体素索引 (N, 3)。"""
    return np.floor(pts / float(voxel_size_m)).astype(np.int64)


def denoise_by_voxel_neighborhood(
    pts_base: np.ndarray,
    voxel_size_m: float = 0.02,
    min_neighbor_hits: int = 3,
) -> tuple[np.ndarray, int]:
    """基于 3D 体素 26-邻域累计命中次数剔除孤立飞点，保留真实机构与运动扫掠轨迹。

    说明：
      对于快速挥动的细机械臂，单个 2 cm 体素可能仅被击中 1~2 次，但相邻 26 个体素内必然有
      连片机构点；而灰尘或偶发多径飞点在 26-邻域内通常仅 1 点。因此按 26-邻域总点数判门限，
      既能干净踢掉孤立噪点，又不会把快速移动的细臂尖误删。
    """
    if pts_base.shape[0] == 0:
        return np.empty((0, 3), dtype=np.float64), 0
    if min_neighbor_hits <= 1:
        vox = _quantize_voxels(pts_base, voxel_size_m)
        uniq = np.unique(vox, axis=0)
        return pts_base, int(uniq.shape[0])

    vox = _quantize_voxels(pts_base, voxel_size_m)
    uniq, inv, counts = np.unique(vox, axis=0, return_inverse=True, return_counts=True)
    voxel_counts: dict[tuple[int, int, int], int] = {
        (int(k[0]), int(k[1]), int(k[2])): int(c) for k, c in zip(uniq, counts)
    }

    offsets = [
        (dx, dy, dz)
        for dx in (-1, 0, 1)
        for dy in (-1, 0, 1)
        for dz in (-1, 0, 1)
    ]
    valid_voxel_mask = np.zeros(uniq.shape[0], dtype=bool)
    for idx, k in enumerate(uniq):
        kx, ky, kz = int(k[0]), int(k[1]), int(k[2])
        total = 0
        for dx, dy, dz in offsets:
            c = voxel_counts.get((kx + dx, ky + dy, kz + dz), 0)
            if c:
                total += c
                if total >= min_neighbor_hits:
                    valid_voxel_mask[idx] = True
                    break

    kept_pts = pts_base[valid_voxel_mask[inv]]
    kept_voxels = int(np.count_nonzero(valid_voxel_mask))
    return kept_pts, kept_voxels


def subtract_static_background(
    active_pts_base: np.ndarray,
    baseline_pts_base: np.ndarray,
    voxel_size_m: float = 0.02,
    dilate_voxels: int = 1,
) -> np.ndarray:
    """用静止背景体素（含膨胀防测距抖动）对活动期点云做减法，只保留运动机构的新增点。"""
    if active_pts_base.shape[0] == 0 or baseline_pts_base.shape[0] == 0:
        return active_pts_base

    bg_vox = np.unique(_quantize_voxels(baseline_pts_base, voxel_size_m), axis=0)
    bg_set: set[tuple[int, int, int]] = set()
    r = max(0, int(dilate_voxels))
    offsets = [
        (dx, dy, dz)
        for dx in range(-r, r + 1)
        for dy in range(-r, r + 1)
        for dz in range(-r, r + 1)
    ]
    for k in bg_vox:
        kx, ky, kz = int(k[0]), int(k[1]), int(k[2])
        for dx, dy, dz in offsets:
            bg_set.add((kx + dx, ky + dy, kz + dz))

    act_vox = _quantize_voxels(active_pts_base, voxel_size_m)
    keep = np.fromiter(
        ((int(k[0]), int(k[1]), int(k[2])) not in bg_set for k in act_vox),
        dtype=bool,
        count=act_vox.shape[0],
    )
    return active_pts_base[keep]


def compute_envelope_box(
    name: str,
    pts_base: np.ndarray,
    margin_m: float = 0.03,
    floor_cut_m: float = 0.03,
    voxel_size_m: float = 0.02,
    min_neighbor_hits: int = 3,
    trim_pct: float = 0.0,
) -> EnvelopeResult | None:
    """对一组 base_link 点云执行体素去噪并计算原始极值与外扩后的 3D 裁剪盒。"""
    cleaned, vox_cnt = denoise_by_voxel_neighborhood(
        pts_base, voxel_size_m=voxel_size_m, min_neighbor_hits=min_neighbor_hits
    )
    if cleaned.shape[0] == 0:
        return None

    if trim_pct > 0.0 and cleaned.shape[0] >= 20:
        lo_q = max(0.0, min(5.0, float(trim_pct))) / 100.0
        hi_q = 1.0 - lo_q
        mins = np.quantile(cleaned, lo_q, axis=0)
        maxs = np.quantile(cleaned, hi_q, axis=0)
    else:
        mins = cleaned.min(axis=0)
        maxs = cleaned.max(axis=0)

    raw = [
        round(float(mins[0]), 4), round(float(maxs[0]), 4),
        round(float(mins[1]), 4), round(float(maxs[1]), 4),
        round(float(mins[2]), 4), round(float(maxs[2]), 4),
    ]
    # 底面 z_min 强守 floor_cut_m（默认 3 cm），防止外扩吃进轮下地面或斜坡面
    pad_z_min = max(float(floor_cut_m), float(mins[2]) - float(margin_m))
    padded = [
        round(float(mins[0]) - float(margin_m), 3),
        round(float(maxs[0]) + float(margin_m), 3),
        round(float(mins[1]) - float(margin_m), 3),
        round(float(maxs[1]) + float(margin_m), 3),
        round(pad_z_min, 3),
        round(float(maxs[2]) + float(margin_m), 3),
    ]
    size_xyz = [
        round(padded[1] - padded[0], 3),
        round(padded[3] - padded[2], 3),
        round(padded[5] - padded[4], 3),
    ]
    return EnvelopeResult(
        name=name,
        point_count=int(cleaned.shape[0]),
        voxel_count=vox_cnt,
        raw_bounds=raw,
        padded_bounds=padded,
        size_xyz=size_xyz,
    )


def analyze_all_zones(
    pts_base: np.ndarray,
    margin_m: float = 0.03,
    floor_cut_m: float = 0.03,
    voxel_size_m: float = 0.02,
    min_neighbor_hits: int = 3,
    trim_pct: float = 0.0,
    body_y_range: tuple[float, float] = (-0.43, 0.31),
    claw_y_max: float = -0.28,
    arm_y_min: float = 0.29,
) -> dict[str, EnvelopeResult | None]:
    """将车周 10 秒点云拆分为整车总包络 + 车体/右侧夹爪抱石/左侧机械臂三区分别求盒。"""
    common = dict(
        margin_m=margin_m,
        floor_cut_m=floor_cut_m,
        voxel_size_m=voxel_size_m,
        min_neighbor_hits=min_neighbor_hits,
        trim_pct=trim_pct,
    )
    body_mask = (pts_base[:, 1] >= body_y_range[0]) & (pts_base[:, 1] <= body_y_range[1])
    claw_mask = pts_base[:, 1] <= claw_y_max
    arm_mask = pts_base[:, 1] >= arm_y_min
    return {
        'overall_box': compute_envelope_box('overall_box', pts_base, **common),
        'body_box': compute_envelope_box('body_box', pts_base[body_mask], **common),
        'claw_block_box': compute_envelope_box('claw_block_box', pts_base[claw_mask], **common),
        'arm_box': compute_envelope_box('arm_box', pts_base[arm_mask], **common),
    }


def load_pcd_xyz(pcd_path: Path) -> np.ndarray:
    """读取标准 ASCII 或 binary PCL v0.7 .pcd 文件，返回 (N, 3) float64 点云。"""
    raw = pcd_path.read_bytes()
    header_end = raw.find(b'\nDATA ')
    if header_end < 0:
        raise ValueError(f'无效的 PCD 文件（找不到 DATA 头）：{pcd_path}')
    line_end = raw.find(b'\n', header_end + 1)
    if line_end < 0:
        raise ValueError(f'无效的 PCD 头结束：{pcd_path}')
    header_lines = raw[:line_end].decode('ascii', errors='ignore').splitlines()
    data_bytes = raw[line_end + 1:]

    fields: list[str] = []
    sizes: list[int] = []
    types: list[str] = []
    counts: list[int] = []
    points_n = 0
    data_mode = ''
    for line in header_lines:
        parts = line.strip().split()
        if not parts:
            continue
        k = parts[0].upper()
        if k == 'FIELDS':
            fields = parts[1:]
        elif k == 'SIZE':
            sizes = [int(v) for v in parts[1:]]
        elif k == 'TYPE':
            types = parts[1:]
        elif k == 'COUNT':
            counts = [int(v) for v in parts[1:]]
        elif k == 'POINTS':
            points_n = int(parts[1])
        elif k == 'DATA':
            data_mode = parts[1].lower()

    if not counts:
        counts = [1] * len(fields)
    if not all(ax in fields for ax in ('x', 'y', 'z')):
        raise ValueError(f'PCD 缺少 x/y/z 字段：{fields}')
    ix, iy, iz = fields.index('x'), fields.index('y'), fields.index('z')

    if data_mode == 'ascii':
        rows = []
        for line in data_bytes.decode('ascii', errors='ignore').splitlines():
            parts = line.strip().split()
            if len(parts) > max(ix, iy, iz):
                rows.append((float(parts[ix]), float(parts[iy]), float(parts[iz])))
        return np.asarray(rows, dtype=np.float64)

    if data_mode == 'binary':
        type_map = {('F', 4): '<f4', ('F', 8): '<f8', ('I', 4): '<i4', ('U', 4): '<u4', ('U', 1): '<u1', ('U', 2): '<u2'}
        dtype_fields = []
        for f, s, t, c in zip(fields, sizes, types, counts):
            dt = type_map.get((t.upper(), s), f'<V{s}')
            dtype_fields.append((f, dt) if c == 1 else (f, dt, (c,)))
        dt_struct = np.dtype(dtype_fields)
        n_avail = min(points_n, len(data_bytes) // dt_struct.itemsize)
        arr = np.frombuffer(data_bytes, dtype=dt_struct, count=n_avail)
        return np.column_stack((arr['x'], arr['y'], arr['z'])).astype(np.float64)

    raise ValueError(f'暂不支持该 PCD DATA 格式：{data_mode}（仅支持 ascii / binary）')


def extract_xyz_from_pointcloud2(msg: Any) -> np.ndarray:
    """从 ROS 2 sensor_msgs/PointCloud2 高效提取 (N, 3) float64 XYZ 坐标。"""
    n_pts = int(msg.width) * int(msg.height)
    if n_pts <= 0 or not msg.data:
        return np.empty((0, 3), dtype=np.float64)
    offsets = {f.name: (int(f.offset), int(f.datatype)) for f in msg.fields}
    if not all(k in offsets for k in ('x', 'y', 'z')):
        return np.empty((0, 3), dtype=np.float64)

    # datatype 7 = FLOAT32, 8 = FLOAT64
    endian = '>' if bool(msg.is_bigendian) else '<'
    fmt_map = {7: f'{endian}f4', 8: f'{endian}f8'}
    dt_fields: dict[str, Any] = {'names': [], 'formats': [], 'offsets': [], 'itemsize': int(msg.point_step)}
    for k in ('x', 'y', 'z'):
        off, dtype_code = offsets[k]
        if dtype_code not in fmt_map:
            raise ValueError(f'PointCloud2 字段 {k} 数据类型不受支持：{dtype_code}')
        dt_fields['names'].append(k)
        dt_fields['formats'].append(fmt_map[dtype_code])
        dt_fields['offsets'].append(off)
    arr = np.frombuffer(bytes(msg.data), dtype=np.dtype(dt_fields), count=n_pts)
    return np.column_stack((arr['x'], arr['y'], arr['z'])).astype(np.float64)


def extract_xyz_from_custom_msg(msg: Any) -> np.ndarray:
    """从 livox_ros_driver2/CustomMsg 提取 (N, 3) float64 XYZ 坐标。"""
    pts = msg.points
    if not pts:
        return np.empty((0, 3), dtype=np.float64)
    return np.array([(p.x, p.y, p.z) for p in pts], dtype=np.float64)


def _generate_demo_pointclouds(
    lidar_x: float,
    lidar_y: float,
    lidar_height: float,
    lidar_pitch_deg: float,
) -> tuple[np.ndarray, np.ndarray]:
    """生成模拟 R2 静止车架 + 升降抱石夹爪 + 摆动左大臂 + 飞点噪声的两组雷达系点云（用于 --demo）。"""
    rng = np.random.default_rng(42)

    # 1. 静态车架 + 地板 + 远处墙面（base_link 系）
    floor = np.column_stack([
        rng.uniform(-1.5, 1.5, 2500),
        rng.uniform(-1.5, 1.5, 2500),
        rng.uniform(0.0, 0.015, 2500),
    ])
    chassis = np.column_stack([
        rng.uniform(-0.37, 0.30, 1200),
        rng.uniform(-0.35, 0.28, 1200),
        rng.uniform(0.16, 0.69, 1200),
    ])
    far_wall = np.column_stack([
        np.full(800, 1.60),
        rng.uniform(-1.5, 1.5, 800),
        rng.uniform(0.0, 1.2, 800),
    ])
    static_base = np.vstack([floor, chassis, far_wall])

    # 2. 活动期：右侧升降抱石夹爪（升降 Z ∈ [0.10, 0.90]）+ 左侧摆动大臂 + 12 个孤立飞点噪点
    claw_block = np.column_stack([
        rng.uniform(-0.18, 0.18, 1500),
        rng.uniform(-0.65, -0.30, 1500),
        rng.uniform(0.10, 0.90, 1500),
    ])
    arm_sweep = np.column_stack([
        rng.uniform(-0.03, 0.07, 900),
        rng.uniform(0.22, 0.56, 900),
        rng.uniform(0.28, 0.58, 900),
    ])
    outliers = np.column_stack([
        rng.uniform(-0.95, 0.95, 12),
        rng.uniform(-0.95, 0.95, 12),
        rng.uniform(0.30, 1.40, 12),
    ])
    active_base = np.vstack([static_base, claw_block, arm_sweep, outliers])

    # 逆变换回传感器系 mid360_link，端到端校验正逆变换
    rot = rotation_matrix_rpy(0.0, math.radians(lidar_pitch_deg), 0.0)
    t_vec = np.array([lidar_x, lidar_y, lidar_height], dtype=np.float64)
    static_lidar = (static_base - t_vec) @ rot
    active_lidar = (active_base - t_vec) @ rot
    return static_lidar, active_lidar


def _record_ros_cloud(
    topic: str,
    msg_type: str,
    duration_sec: float,
    use_sim_time: bool,
    lidar_params: dict[str, float],
    filter_params: dict[str, float],
    stage_label: str,
) -> tuple[np.ndarray, int]:
    """订阅 ROS 2 点云话题指定秒数，实时转换并累积车周近场 base_link 点云。"""
    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import QoSPresetProfiles
    from sensor_msgs.msg import PointCloud2

    custom_cls = None
    try:
        from livox_ros_driver2.msg import CustomMsg
        custom_cls = CustomMsg
    except ImportError:
        custom_cls = None

    own_init = not rclpy.ok()
    if own_init:
        rclpy.init()

    node = Node(
        'r2_envelope_measurer',
        parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, bool(use_sim_time))],
    )
    try:
        # 自动识别话题消息类型（最多等待 6 秒直到发布者出现）
        resolved_type = msg_type
        if resolved_type == 'auto':
            t_wait = time.monotonic()
            while time.monotonic() - t_wait < 6.0:
                topics = dict(node.get_topic_names_and_types())
                if topic in topics:
                    tnames = topics[topic]
                    if any('CustomMsg' in t for t in tnames):
                        resolved_type = 'custom'
                    elif any('PointCloud2' in t for t in tnames):
                        resolved_type = 'pointcloud2'
                    break
                rclpy.spin_once(node, timeout_sec=0.1)
            if resolved_type == 'auto':
                raise RuntimeError(
                    f'等待 6 秒未检测到话题 {topic} 的发布者；'
                    f'请确认雷达驱动或仿真已启动，且当前 ROS_DOMAIN_ID 正确（实机 81 / 仿真 87）。'
                )

        if resolved_type == 'custom':
            if custom_cls is None:
                raise RuntimeError(
                    '检测到话题为 livox_ros_driver2/msg/CustomMsg，但当前环境未加载 livox_ws；'
                    '请改用 bash ~/r2_ws/tool/run_measure_envelope.sh 或先加载 livox_ws。'
                )
            ros_cls = custom_cls
            extractor = extract_xyz_from_custom_msg
        else:
            ros_cls = PointCloud2
            extractor = extract_xyz_from_pointcloud2

        chunks: list[np.ndarray] = []
        frame_count = 0
        total_kept = 0

        def _cb(msg: Any) -> None:
            nonlocal frame_count, total_kept
            xyz = extractor(msg)
            kept = prefilter_near_base_points(
                xyz,
                lidar_x=lidar_params['x'],
                lidar_y=lidar_params['y'],
                lidar_height=lidar_params['height'],
                lidar_pitch_deg=lidar_params['pitch_deg'],
                lidar_roll_deg=lidar_params['roll_deg'],
                lidar_yaw_deg=lidar_params['yaw_deg'],
                blind_min_m=filter_params['blind_min'],
                max_radius_m=filter_params['max_radius'],
                floor_cut_m=filter_params['floor_cut'],
                max_z_m=filter_params['max_z'],
            )
            frame_count += 1
            if kept.shape[0] > 0:
                chunks.append(kept)
                total_kept += int(kept.shape[0])

        node.create_subscription(ros_cls, topic, _cb, QoSPresetProfiles.SENSOR_DATA.value)
        print(
            f'[{stage_label}] 正在录制 {topic} ({resolved_type})，时长 {duration_sec:.1f} s...',
            flush=True,
        )
        t_start = time.monotonic()
        last_print = -1.0
        while True:
            elapsed = time.monotonic() - t_start
            if elapsed >= duration_sec:
                break
            rclpy.spin_once(node, timeout_sec=0.05)
            if elapsed - last_print >= 1.0:
                last_print = elapsed
                rem = max(0.0, duration_sec - elapsed)
                print(
                    f'  [{stage_label}] 已录 {elapsed:4.1f}/{duration_sec:.1f}s '
                    f'| 剩余 {rem:4.1f}s | 帧数 {frame_count:4d} | 近场累计点数 {total_kept}',
                    flush=True,
                )

        merged = np.vstack(chunks) if chunks else np.empty((0, 3), dtype=np.float64)
        print(f'[{stage_label}] 录制结束：共 {frame_count} 帧，保留近场点 {merged.shape[0]} 个。', flush=True)
        return merged, frame_count
    finally:
        node.destroy_node()
        if own_init:
            rclpy.try_shutdown()


def format_cpp_snippet(boxes: dict[str, EnvelopeResult | None], lidar_params: dict[str, float]) -> str:
    """生成可直接粘贴进 FAST-LIO2 preprocess.cpp 的自车与机构裁剪 C++ 代码片段。"""
    pitch_rad = math.radians(lidar_params['pitch_deg'])
    lines = [
        f'// 雷达外参 (base_link <- mid360_link): xyz=({lidar_params["x"]:.3f}, {lidar_params["y"]:.3f}, '
        f'{lidar_params["height"]:.3f}) m, pitch={lidar_params["pitch_deg"]:.1f}°',
        f'const float cos_p = {math.cos(pitch_rad):.6f}f, sin_p = {math.sin(pitch_rad):.6f}f;',
        f'float bx =  cos_p * x + sin_p * z + {lidar_params["x"]:.4f}f;',
        f'float by =  y + {lidar_params["y"]:.4f}f;',
        f'float bz = -sin_p * x + cos_p * z + {lidar_params["height"]:.4f}f;',
    ]
    conds = []
    for key, res in boxes.items():
        if res is None or key == 'overall_box':
            continue
        b = res.padded_bounds
        safe_key = re.sub(r'[^A-Za-z0-9_]', '_', key).strip('_') or 'box'
        var = f'in_{safe_key}'
        lines.append(
            f'bool {var} = (bx >= {b[0]:.3f}f && bx <= {b[1]:.3f}f '
            f'&& by >= {b[2]:.3f}f && by <= {b[3]:.3f}f '
            f'&& bz >= {b[4]:.3f}f && bz <= {b[5]:.3f}f);'
        )
        conds.append(var)
    if not conds and boxes.get('overall_box') is not None:
        b = boxes['overall_box'].padded_bounds  # type: ignore[union-attr]
        lines.append(
            f'bool in_self = (bx >= {b[0]:.3f}f && bx <= {b[1]:.3f}f '
            f'&& by >= {b[2]:.3f}f && by <= {b[3]:.3f}f '
            f'&& bz >= {b[4]:.3f}f && bz <= {b[5]:.3f}f);'
        )
        conds.append('in_self')
    if conds:
        lines.append(f'if ({" || ".join(conds)}) continue;')
    return '\n'.join(lines)


def print_summary(
    mode: str,
    boxes: dict[str, EnvelopeResult | None],
    lidar_params: dict[str, float],
    margin_m: float,
) -> None:
    """在终端清晰打印标定结果、r2_nav 热调命令与 FAST-LIO2 C++ 裁剪片段。"""
    print('\n' + '=' * 76)
    print(
        f'R2 机构活动包络标定结果（模式={mode}，余量=±{margin_m*100:.1f} cm，'
        f'雷达=({lidar_params["x"]:.3f}, {lidar_params["y"]:.3f}, {lidar_params["height"]:.3f}) m '
        f'@ pitch {lidar_params["pitch_deg"]:.1f}°）'
    )
    print('=' * 76)
    any_found = False
    for key, res in boxes.items():
        if res is None:
            print(f'- {key:16s} : 无有效点云（该区域未检测到稳定结构或机构未进入该区）')
            continue
        any_found = True
        b = res.padded_bounds
        r = res.raw_bounds
        sz = res.size_xyz
        print(
            f'- {key:16s} : 推荐盒 [X: {b[0]:+.3f}..{b[1]:+.3f}, Y: {b[2]:+.3f}..{b[3]:+.3f}, Z: {b[4]:+.3f}..{b[5]:+.3f}]'
        )
        print(
            f'    尺寸 长×宽×高 = {sz[0]:.3f} × {sz[1]:.3f} × {sz[2]:.3f} m '
            f'| 原始极值 {r} | 有效点 {res.point_count} ({res.voxel_count} 体素)'
        )

    if not any_found:
        print('\n[提示] 未提取到任何有效包络，请检查雷达话题、外参或调小 --min-voxel-hits。')
        return

    print('\n--- 1. r2_nav /cloud_filter 推荐参数（可直接复制到终端热调） ---')
    if boxes.get('body_box') is not None:
        print(f'ros2 param set /cloud_filter body_box "{boxes["body_box"].padded_bounds}"')  # type: ignore[union-attr]
    if boxes.get('claw_block_box') is not None:
        print(f'ros2 param set /cloud_filter block_box "{boxes["claw_block_box"].padded_bounds}"')  # type: ignore[union-attr]
    elif len(boxes) == 1:
        only = next(iter(boxes.values()))
        if only is not None:
            print(f'ros2 param set /cloud_filter block_box "{only.padded_bounds}"')

    print('\n--- 2. FAST-LIO2 preprocess.cpp 自车/机构裁剪参考代码 ---')
    print(format_cpp_snippet(boxes, lidar_params))
    print('=' * 76)


def resolve_lidar_params(args: argparse.Namespace) -> dict[str, float]:
    """根据预设与显式命令行参数解析最终雷达外参。"""
    mx, my, mh, mp = LIDAR_MOUNT_PRESETS[args.lidar_mount]
    return {
        'x': mx if args.lidar_x is None else float(args.lidar_x),
        'y': my if args.lidar_y is None else float(args.lidar_y),
        'height': mh if args.lidar_height is None else float(args.lidar_height),
        'pitch_deg': mp if args.lidar_pitch_deg is None else float(args.lidar_pitch_deg),
        'roll_deg': float(args.lidar_roll_deg),
        'yaw_deg': float(args.lidar_yaw_deg),
    }


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description='录 10 秒点云自动计算 R2 车体与活动机构 3D 包络裁剪盒（base_link 水平车底系）'
    )
    parser.add_argument(
        '--mode', choices=['all', 'diff', 'single'], default='all',
        help='all=录10秒自动拆车体/右夹爪/左机械臂三区；diff=前3秒静底+后10秒差分抠单一动机构；single=整体单盒',
    )
    parser.add_argument('--name', default='mechanism', help='diff/single 模式下的机构名称（如 claw、arm、claw_block）')
    parser.add_argument('--duration', type=float, default=10.0, help='活动录制时长（秒，默认 10.0）')
    parser.add_argument('--baseline-sec', type=float, default=3.0, help='仅 diff 模式：录制静止背景基准的时长（秒，默认 3.0）')
    parser.add_argument('--topic', default='/livox/lidar', help='点云话题（默认 /livox/lidar，仿真也可用 /livox/lidar/points）')
    parser.add_argument('--msg-type', choices=['auto', 'custom', 'pointcloud2'], default='auto', help='消息类型（默认自动检测）')
    parser.add_argument('--use-sim-time', action='store_true', help='仿真模式下启用 /clock')

    parser.add_argument(
        '--lidar-mount', choices=sorted(LIDAR_MOUNT_PRESETS), default='center',
        help='雷达安装位姿预设：center=居中 44cm/10°(默认)、front=前装 40cm/15°、front_45=前装 45cm/15°',
    )
    parser.add_argument('--lidar-x', type=float, default=None, help='覆盖雷达 X 偏置 (m)')
    parser.add_argument('--lidar-y', type=float, default=None, help='覆盖雷达 Y 偏置 (m)')
    parser.add_argument('--lidar-height', type=float, default=None, help='覆盖雷达光心距轮底高度 (m)')
    parser.add_argument('--lidar-pitch-deg', type=float, default=None, help='覆盖雷达向车头俯倾角 (度)')
    parser.add_argument('--lidar-roll-deg', type=float, default=0.0, help='雷达横滚安装角 (度，默认 0)')
    parser.add_argument('--lidar-yaw-deg', type=float, default=0.0, help='雷达航向安装角 (度，默认 0)')

    parser.add_argument('--margin', type=float, default=0.03, help='包络盒六面外扩安全余量 (m，默认 0.03)')
    parser.add_argument('--floor-cut', type=float, default=0.03, help='地板保护截断高度 z_min 下限 (m，默认 0.03)')
    parser.add_argument('--max-radius', type=float, default=1.10, help='车周统计最大水平半径 (m，默认 1.10)')
    parser.add_argument('--max-z', type=float, default=1.80, help='车周统计最大高度 (m，默认 1.80)')
    parser.add_argument('--blind-min', type=float, default=0.05, help='传感器原点零点剔除半径 (m，默认 0.05)')
    parser.add_argument('--voxel-size', type=float, default=0.02, help='去噪体素边长 (m，默认 0.02)')
    parser.add_argument('--min-voxel-hits', type=int, default=3, help='26-邻域最少累计命中点数（去孤立飞点，默认 3）')
    parser.add_argument('--diff-dilate', type=int, default=1, help='仅 diff 模式：背景体素膨胀格数（防测距抖动，默认 1）')
    parser.add_argument('--trim-pct', type=float, default=0.0, help='可选双侧分位截断百分比（如 0.5 表示取 0.5%%~99.5%%，默认 0）')

    parser.add_argument('--demo', action='store_true', help='离线自测演示模式（生成合成 R2 点云，不连接 ROS 2）')
    parser.add_argument('--from-pcd', default='', help='离线读取单个 .pcd 点云文件计算包络（支持指定 --baseline-pcd 做差分）')
    parser.add_argument('--baseline-pcd', default='', help='配合 --from-pcd 与 --mode diff 使用的静止背景 .pcd')
    parser.add_argument('--output', default='', help='自定义 JSON 标定报告输出路径（留空默认存入 ~/robot_data/calibration/）')
    parser.add_argument('--no-save', action='store_true', help='仅终端打印结果，不写 JSON 文件')
    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    lidar_params = resolve_lidar_params(args)
    filter_params = {
        'blind_min': float(args.blind_min),
        'max_radius': float(args.max_radius),
        'floor_cut': float(args.floor_cut),
        'max_z': float(args.max_z),
    }

    baseline_base = np.empty((0, 3), dtype=np.float64)
    active_base = np.empty((0, 3), dtype=np.float64)
    frames_meta: dict[str, int] = {}

    if args.demo:
        print('[离线演示 --demo] 生成合成 R2 车体 + 升降抱石夹爪 + 挥动左臂 + 飞点点云...', flush=True)
        static_lidar, active_lidar = _generate_demo_pointclouds(
            lidar_params['x'], lidar_params['y'], lidar_params['height'], lidar_params['pitch_deg']
        )
        baseline_base = prefilter_near_base_points(
            static_lidar,
            lidar_x=lidar_params['x'], lidar_y=lidar_params['y'],
            lidar_height=lidar_params['height'], lidar_pitch_deg=lidar_params['pitch_deg'],
            lidar_roll_deg=lidar_params['roll_deg'], lidar_yaw_deg=lidar_params['yaw_deg'],
            blind_min_m=filter_params['blind_min'], max_radius_m=filter_params['max_radius'],
            floor_cut_m=filter_params['floor_cut'], max_z_m=filter_params['max_z'],
        )
        active_base = prefilter_near_base_points(
            active_lidar,
            lidar_x=lidar_params['x'], lidar_y=lidar_params['y'],
            lidar_height=lidar_params['height'], lidar_pitch_deg=lidar_params['pitch_deg'],
            lidar_roll_deg=lidar_params['roll_deg'], lidar_yaw_deg=lidar_params['yaw_deg'],
            blind_min_m=filter_params['blind_min'], max_radius_m=filter_params['max_radius'],
            floor_cut_m=filter_params['floor_cut'], max_z_m=filter_params['max_z'],
        )
        frames_meta = {'demo_static_pts': int(baseline_base.shape[0]), 'demo_active_pts': int(active_base.shape[0])}
    elif args.from_pcd:
        raw_act = load_pcd_xyz(Path(args.from_pcd).expanduser())
        active_base = prefilter_near_base_points(
            raw_act,
            lidar_x=lidar_params['x'], lidar_y=lidar_params['y'],
            lidar_height=lidar_params['height'], lidar_pitch_deg=lidar_params['pitch_deg'],
            lidar_roll_deg=lidar_params['roll_deg'], lidar_yaw_deg=lidar_params['yaw_deg'],
            blind_min_m=filter_params['blind_min'], max_radius_m=filter_params['max_radius'],
            floor_cut_m=filter_params['floor_cut'], max_z_m=filter_params['max_z'],
        )
        if args.baseline_pcd:
            raw_bg = load_pcd_xyz(Path(args.baseline_pcd).expanduser())
            baseline_base = prefilter_near_base_points(
                raw_bg,
                lidar_x=lidar_params['x'], lidar_y=lidar_params['y'],
                lidar_height=lidar_params['height'], lidar_pitch_deg=lidar_params['pitch_deg'],
                lidar_roll_deg=lidar_params['roll_deg'], lidar_yaw_deg=lidar_params['yaw_deg'],
                blind_min_m=filter_params['blind_min'], max_radius_m=filter_params['max_radius'],
                floor_cut_m=filter_params['floor_cut'], max_z_m=filter_params['max_z'],
            )
        frames_meta = {'pcd_active_pts': int(active_base.shape[0]), 'pcd_baseline_pts': int(baseline_base.shape[0])}
    else:
        if args.mode == 'diff':
            print(
                f'>>> [阶段 1/2] 请保持车体和所有机构静止 {args.baseline_sec:.1f} 秒，正在录制静态背景...',
                flush=True,
            )
            baseline_base, bg_frames = _record_ros_cloud(
                topic=args.topic, msg_type=args.msg_type, duration_sec=float(args.baseline_sec),
                use_sim_time=bool(args.use_sim_time), lidar_params=lidar_params,
                filter_params=filter_params, stage_label='静态背景',
            )
            print(
                f'\n>>> [阶段 2/2] 静止背景已记录！现在请完整活动【{args.name}】（上下极限/开合/摆动），'
                f'持续 {args.duration:.1f} 秒...\a',
                flush=True,
            )
            active_base, act_frames = _record_ros_cloud(
                topic=args.topic, msg_type=args.msg_type, duration_sec=float(args.duration),
                use_sim_time=bool(args.use_sim_time), lidar_params=lidar_params,
                filter_params=filter_params, stage_label=f'活动-{args.name}',
            )
            frames_meta = {'baseline_frames': bg_frames, 'active_frames': act_frames}
        else:
            print(
                f'>>> 请保持底盘静止，并在接下来 {args.duration:.1f} 秒内将夹爪/机械臂活动到全部极限位置...',
                flush=True,
            )
            active_base, act_frames = _record_ros_cloud(
                topic=args.topic, msg_type=args.msg_type, duration_sec=float(args.duration),
                use_sim_time=bool(args.use_sim_time), lidar_params=lidar_params,
                filter_params=filter_params, stage_label='全车活动录制',
            )
            frames_meta = {'active_frames': act_frames}

    # 按模式计算最终包络盒
    boxes: dict[str, EnvelopeResult | None]
    if args.mode == 'diff':
        moving_pts = subtract_static_background(
            active_base,
            baseline_base,
            voxel_size_m=float(args.voxel_size),
            dilate_voxels=int(args.diff_dilate),
        )
        boxes = {
            args.name: compute_envelope_box(
                args.name,
                moving_pts,
                margin_m=float(args.margin),
                floor_cut_m=float(args.floor_cut),
                voxel_size_m=float(args.voxel_size),
                min_neighbor_hits=int(args.min_voxel_hits),
                trim_pct=float(args.trim_pct),
            )
        }
    elif args.mode == 'single':
        boxes = {
            args.name: compute_envelope_box(
                args.name,
                active_base,
                margin_m=float(args.margin),
                floor_cut_m=float(args.floor_cut),
                voxel_size_m=float(args.voxel_size),
                min_neighbor_hits=int(args.min_voxel_hits),
                trim_pct=float(args.trim_pct),
            )
        }
    else:
        boxes = analyze_all_zones(
            active_base,
            margin_m=float(args.margin),
            floor_cut_m=float(args.floor_cut),
            voxel_size_m=float(args.voxel_size),
            min_neighbor_hits=int(args.min_voxel_hits),
            trim_pct=float(args.trim_pct),
        )

    print_summary(args.mode, boxes, lidar_params, float(args.margin))

    if not args.no_save and not args.demo:
        if args.output:
            out_path = Path(args.output).expanduser()
        else:
            cal_dir = Path.home() / 'robot_data/calibration'
            cal_dir.mkdir(parents=True, exist_ok=True)
            ts = datetime.now().strftime('%Y%m%d-%H%M%S')
            out_path = cal_dir / f'envelope_{args.mode}_{args.name}_{ts}.json'
        out_path.parent.mkdir(parents=True, exist_ok=True)
        payload = {
            'timestamp': datetime.now().isoformat(timespec='seconds'),
            'mode': args.mode,
            'name': args.name,
            'topic': args.topic,
            'lidar_params': lidar_params,
            'filter_params': {
                **filter_params,
                'margin_m': float(args.margin),
                'voxel_size_m': float(args.voxel_size),
                'min_voxel_hits': int(args.min_voxel_hits),
                'diff_dilate': int(args.diff_dilate),
                'trim_pct': float(args.trim_pct),
            },
            'frames_meta': frames_meta,
            'envelopes': {k: (v.to_dict() if v is not None else None) for k, v in boxes.items()},
            'cpp_snippet': format_cpp_snippet(boxes, lidar_params),
        }
        out_path.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding='utf-8')
        print(f'标定报告已保存：{out_path}', flush=True)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
