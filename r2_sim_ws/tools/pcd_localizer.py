"""基于标准先验 .pcd 地图的退化感知在线重定位节点（Scan-to-Prior-PCD）。

职责（严格遵循 architecture.md 中 R2 定位坐标链）：
1. 启动时一次性加载标准场地先验 .pcd（map 坐标系，T_map_pcd = I），完成体素下采样、
   局部平面法向量预计算与 cKDTree 构建，并以 Transient Local 发布 /prior_pcd_map 供 RViz2 显示；
2. 订阅 FAST-LIO2 去畸变局部点云（/cloud_registered_body）与连续里程计（/odom）：
   - 按精确扫描时间戳在 /odom 历史缓冲中线性/球面插值取 T_odom_base(t_k)；
   - 将最近 W 帧局部点云拼到最新帧 t_k 的雷达坐标系下形成致密局部子图，剔除车体盲区；
   - 以当前 T_map_odom * T_odom_lidar(t_k) 为初值，在 map 系下执行 4-DoF (x, y, z, yaw)
     退化感知 Point-to-Plane Gauss-Newton ICP（保持 IMU 重力水平，不扭歪 roll/pitch）；
   - 通过内点率、RMSE、单次纠偏跳变上限门控后，按 architecture.md 公式：
       T_map_base_match(t_k) = T_map_lidar_matched(t_k) * inv(T_base_lidar)
       T_map_odom_target     = T_map_base_match(t_k) * inv(T_odom_base(t_k))
     沿平滑阻尼限幅更新 T_map_odom；
3. 作为 map -> odom TF 的唯一发布者（20 Hz 稳定广播，避免抖动），同时输出纠偏后的
   /localization/odom（frame_id='map'）与诊断话题 /reloc/status（JSON）。
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import json
import math
from pathlib import Path
import struct
import threading
import time
from typing import Sequence

import numpy as np
from scipy.spatial import cKDTree

from lio_odom_bridge import RigidTransform3D
from sim_ideal_odom import normalize_quat, quat_conj, quat_mul, quat_rotate_vec, quaternion_from_rpy


def wrap_angle(rad: float) -> float:
    return math.atan2(math.sin(rad), math.cos(rad))


def rot_matrix_from_quat(q: tuple[float, float, float, float]) -> np.ndarray:
    """单位四元数 (x, y, z, w) -> 3x3 旋转矩阵。"""
    x, y, z, w = normalize_quat(*q)
    xx, yy, zz = x * x, y * y, z * z
    xy, xz, yz = x * y, x * z, y * z
    wx, wy, wz = w * x, w * y, w * z
    return np.array([
        [1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)],
        [2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)],
        [2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)],
    ], dtype=np.float64)


def rot_z(yaw: float) -> np.ndarray:
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)


def yaw_from_quat(q: tuple[float, float, float, float]) -> float:
    x, y, z, w = normalize_quat(*q)
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def slerp_quat(
    q0: tuple[float, float, float, float],
    q1: tuple[float, float, float, float],
    alpha: float,
) -> tuple[float, float, float, float]:
    """四元数最短弧球面插值。"""
    a = max(0.0, min(1.0, float(alpha)))
    x0, y0, z0, w0 = normalize_quat(*q0)
    x1, y1, z1, w1 = normalize_quat(*q1)
    dot = x0 * x1 + y0 * y1 + z0 * z1 + w0 * w1
    if dot < 0.0:
        x1, y1, z1, w1 = -x1, -y1, -z1, -w1
        dot = -dot
    if dot > 0.9995:
        return normalize_quat(
            x0 + a * (x1 - x0),
            y0 + a * (y1 - y0),
            z0 + a * (z1 - z0),
            w0 + a * (w1 - w0),
        )
    theta0 = math.acos(max(-1.0, min(1.0, dot)))
    sin0 = math.sin(theta0)
    s0 = math.sin((1.0 - a) * theta0) / sin0
    s1 = math.sin(a * theta0) / sin0
    return normalize_quat(
        s0 * x0 + s1 * x1,
        s0 * y0 + s1 * y1,
        s0 * z0 + s1 * z1,
        s0 * w0 + s1 * w1,
    )


def load_pcd_xyz(pcd_path: str | Path) -> np.ndarray:
    """读取 PCL v0.7 binary/ascii .pcd 文件并返回 (N, 3) float64 点坐标（单位 m）。"""
    path = Path(pcd_path).expanduser()
    if not path.is_file():
        raise FileNotFoundError(f'先验 PCD 地图不存在：{path}')

    fields: list[str] = []
    sizes: list[int] = []
    types: list[str] = []
    counts: list[int] = []
    points_n = 0
    data_mode = ''
    with path.open('rb') as f:
        while True:
            raw_line = f.readline()
            if not raw_line:
                raise ValueError(f'PCD 文件缺少 DATA 头：{path}')
            line = raw_line.decode('utf-8', errors='ignore').strip()
            if not line or line.startswith('#'):
                continue
            parts = line.split()
            key = parts[0].upper()
            if key == 'FIELDS':
                fields = parts[1:]
            elif key == 'SIZE':
                sizes = [int(v) for v in parts[1:]]
            elif key == 'TYPE':
                types = parts[1:]
            elif key == 'COUNT':
                counts = [int(v) for v in parts[1:]]
            elif key == 'POINTS':
                points_n = int(parts[1])
            elif key == 'DATA':
                data_mode = parts[1].lower()
                break

        if not counts:
            counts = [1] * len(fields)
        if 'x' not in fields or 'y' not in fields or 'z' not in fields:
            raise ValueError(f'PCD 缺少 x/y/z 字段：{fields}')

        ix, iy, iz = fields.index('x'), fields.index('y'), fields.index('z')
        if data_mode == 'ascii':
            arr = np.loadtxt(f, dtype=np.float64)
            if arr.ndim == 1:
                arr = arr.reshape(1, -1)
            xyz = arr[:, [ix, iy, iz]]
        elif data_mode == 'binary':
            offsets = []
            cur = 0
            for sz, cnt in zip(sizes, counts):
                offsets.append(cur)
                cur += sz * cnt
            stride = cur
            buf = f.read(points_n * stride)
            if len(buf) < points_n * stride:
                raise ValueError(f'PCD binary 数据截断：{path}')
            type_map = {('F', 4): '<f4', ('F', 8): '<f8'}
            dt = np.dtype({
                'names': ['x', 'y', 'z'],
                'formats': [
                    type_map[(types[ix], sizes[ix])],
                    type_map[(types[iy], sizes[iy])],
                    type_map[(types[iz], sizes[iz])],
                ],
                'offsets': [offsets[ix], offsets[iy], offsets[iz]],
                'itemsize': stride,
            })
            structured = np.frombuffer(buf, dtype=dt, count=points_n)
            xyz = np.column_stack([structured['x'], structured['y'], structured['z']]).astype(np.float64)
        else:
            raise ValueError(f'暂不支持的 PCD DATA 格式：{data_mode}（仅支持 binary / ascii）')

    finite = np.all(np.isfinite(xyz), axis=1)
    return np.ascontiguousarray(xyz[finite], dtype=np.float64)


def voxel_downsample(pts: np.ndarray, voxel_size: float) -> np.ndarray:
    """网格体素下采样（每个非空体素保留首个点，零循环向量化）。"""
    if len(pts) == 0 or voxel_size <= 0.0:
        return np.ascontiguousarray(pts, dtype=np.float64)
    keys = np.floor(pts / float(voxel_size)).astype(np.int64)
    _, idx = np.unique(keys, axis=0, return_index=True)
    return np.ascontiguousarray(pts[idx], dtype=np.float64)


@dataclass
class PriorMapIndex:
    """预处理后的先验点云地图及平面法向量索引。"""

    raw_count: int
    display_pts: np.ndarray  # (M, 3) float32，用于 RViz 显示
    planar_pts: np.ndarray   # (K, 3) float64，用于 Point-to-Plane 匹配
    normals: np.ndarray      # (K, 3) float64，单位法向量
    tree: cKDTree


def build_prior_map_index(
    pts_xyz: np.ndarray,
    map_voxel_m: float = 0.05,
    display_voxel_m: float = 0.08,
    normal_k: int = 10,
    max_planarity: float = 0.08,
) -> PriorMapIndex:
    """对原始先验点云做体素下采样、局部平面法向量估计并构建 cKDTree。"""
    raw_n = len(pts_xyz)
    if raw_n < normal_k:
        raise ValueError(f'先验点云点数不足：{raw_n} < {normal_k}')

    down = voxel_downsample(pts_xyz, map_voxel_m)
    disp = voxel_downsample(down, display_voxel_m).astype(np.float32)

    k = min(normal_k, len(down))
    full_tree = cKDTree(down)
    _, nn = full_tree.query(down, k=k, workers=-1)
    neigh = down[nn]
    mean = neigh.mean(axis=1, keepdims=True)
    diff = neigh - mean
    cov = np.einsum('nki,nkj->nij', diff, diff) / float(k)
    evals, evecs = np.linalg.eigh(cov)
    normals = evecs[:, :, 0]
    norm_len = np.linalg.norm(normals, axis=1, keepdims=True)
    normals = normals / np.maximum(norm_len, 1e-12)

    planarity = evals[:, 0] / (evals[:, 1] + 1e-9)
    valid = (evals[:, 1] > 1e-4) & (planarity < max_planarity)
    if int(valid.sum()) < max(50, len(down) // 5):
        # 若合成点云过稀疏，退回保留全部有效法向点
        valid = evals[:, 1] > 1e-6

    planar_pts = np.ascontiguousarray(down[valid], dtype=np.float64)
    planar_normals = np.ascontiguousarray(normals[valid], dtype=np.float64)
    tree = cKDTree(planar_pts)
    return PriorMapIndex(
        raw_count=raw_n,
        display_pts=disp,
        planar_pts=planar_pts,
        normals=planar_normals,
        tree=tree,
    )


@dataclass(frozen=True)
class MatchResult:
    """单次 Scan-to-Prior-PCD 配准结果与质量指标。"""

    accepted: bool
    reason: str
    delta_x: float
    delta_y: float
    delta_z: float
    delta_yaw: float
    inliers: int
    total_pts: int
    inlier_ratio: float
    rmse_m: float
    min_eig: float
    active_dofs: int
    iterations: int
    elapsed_ms: float


class PriorPcdMatcher:
    """无 ROS 依赖的 4-DoF (x, y, z, yaw) 退化感知 Point-to-Plane ICP 配准器与 map->odom 融合器。"""

    def __init__(
        self,
        map_index: PriorMapIndex,
        lidar_to_base: RigidTransform3D,
        scan_voxel_m: float = 0.08,
        min_range_m: float = 0.45,
        max_range_m: float = 14.0,
        max_scan_pts: int = 1200,
        coarse_dist_m: float = 0.65,
        fine_dist_m: float = 0.25,
        huber_delta_m: float = 0.08,
        vertical_weight: float = 2.5,
        degeneracy_eig_thresh: float = 18.0,
        min_inliers: int = 60,
        min_inlier_ratio: float = 0.45,
        max_rmse_m: float = 0.08,
        max_delta_xy_m: float = 0.80,
        max_delta_z_m: float = 0.25,
        max_delta_yaw_rad: float = math.radians(15.0),
        smooth_alpha: float = 0.55,
        max_step_xy_m: float = 0.12,
        max_step_z_m: float = 0.04,
        max_step_yaw_rad: float = math.radians(4.0),
    ) -> None:
        self.map_index = map_index
        self.t_lidar_base = lidar_to_base
        self.t_base_lidar = lidar_to_base.inverse()
        self.scan_voxel_m = float(scan_voxel_m)
        self.min_range_m = float(min_range_m)
        self.max_range_m = float(max_range_m)
        self.max_scan_pts = int(max_scan_pts)
        self.coarse_dist_m = float(coarse_dist_m)
        self.fine_dist_m = float(fine_dist_m)
        self.huber_delta_m = float(huber_delta_m)
        self.vertical_weight = float(vertical_weight)
        self.degeneracy_eig_thresh = float(degeneracy_eig_thresh)
        self.min_inliers = int(min_inliers)
        self.min_inlier_ratio = float(min_inlier_ratio)
        self.max_rmse_m = float(max_rmse_m)
        self.max_delta_xy_m = float(max_delta_xy_m)
        self.max_delta_z_m = float(max_delta_z_m)
        self.max_delta_yaw_rad = float(max_delta_yaw_rad)
        self.smooth_alpha = max(0.05, min(1.0, float(smooth_alpha)))
        self.max_step_xy_m = float(max_step_xy_m)
        self.max_step_z_m = float(max_step_z_m)
        self.max_step_yaw_rad = float(max_step_yaw_rad)

        # 当前生效的 4-DoF 纠偏变换 map -> odom（初始单位阵）
        self.corr_x = 0.0
        self.corr_y = 0.0
        self.corr_z = 0.0
        self.corr_yaw = 0.0
        self.match_count = 0
        self.accept_count = 0

    def map_to_odom_transform(self) -> RigidTransform3D:
        return RigidTransform3D(
            pos=(self.corr_x, self.corr_y, self.corr_z),
            quat=quaternion_from_rpy(0.0, 0.0, self.corr_yaw),
        )

    def preprocess_scan(self, pts_lidar: np.ndarray) -> np.ndarray:
        """剔除车体周边盲区与过远点，并做均匀体素下采样与点数上限裁剪。"""
        if len(pts_lidar) == 0:
            return np.empty((0, 3), dtype=np.float64)
        finite = np.all(np.isfinite(pts_lidar), axis=1)
        pts = pts_lidar[finite]
        r2 = np.sum(pts * pts, axis=1)
        mask = (r2 >= self.min_range_m ** 2) & (r2 <= self.max_range_m ** 2)
        pts = pts[mask]
        if len(pts) == 0:
            return np.empty((0, 3), dtype=np.float64)
        pts = voxel_downsample(pts, self.scan_voxel_m)
        if len(pts) > self.max_scan_pts:
            step = max(1, len(pts) // self.max_scan_pts)
            pts = pts[::step][:self.max_scan_pts]
        return np.ascontiguousarray(pts, dtype=np.float64)

    def align_map_points_4dof(
        self,
        pts_map_init: np.ndarray,
        max_iters: int = 12,
    ) -> MatchResult:
        """对初值已变换到 map 系的点云执行 4-DoF (dyaw, dx, dy, dz) 退化感知 Point-to-Plane ICP。

        返回叠加在 pts_map_init 左侧的增量修正 (delta_x, delta_y, delta_z, delta_yaw)：
        q_aligned = Rz(delta_yaw) @ q_init + [delta_x, delta_y, delta_z]^T。
        """
        t0 = time.perf_counter()
        n_total = len(pts_map_init)
        if n_total < self.min_inliers:
            return MatchResult(
                False, f'输入点不足({n_total})', 0.0, 0.0, 0.0, 0.0,
                0, n_total, 0.0, 9.99, 0.0, 0, 0, (time.perf_counter() - t0) * 1e3,
            )

        tree = self.map_index.tree
        map_pts = self.map_index.planar_pts
        map_normals = self.map_index.normals
        n_map = len(map_pts)

        # 围绕初始点云重心参数化（避免远离原点时平移与偏航强耦合导致病态）
        pivot = pts_map_init.mean(axis=0)
        p_rel = pts_map_init - pivot

        yaw = 0.0
        tx = 0.0
        ty = 0.0
        tz = 0.0

        last_inliers = 0
        last_rmse = 9.99
        last_min_eig = 0.0
        last_active_dofs = 0
        iters_done = 0

        for it in range(max_iters):
            iters_done = it + 1
            max_dist = self.coarse_dist_m if it < 4 else self.fine_dist_m
            rz = rot_z(yaw)
            q = (p_rel @ rz.T) + pivot + np.array([tx, ty, tz])

            _, ids = tree.query(q, k=1, distance_upper_bound=max_dist, workers=2)
            valid = ids < n_map
            n_in = int(valid.sum())
            if n_in < self.min_inliers:
                last_inliers = n_in
                return MatchResult(
                    False, f'有效匹配点不足({n_in})', 0.0, 0.0, 0.0, 0.0,
                    n_in, n_total, n_in / max(1, n_total), 9.99, 0.0, 0, iters_done,
                    (time.perf_counter() - t0) * 1e3,
                )

            qm = q[valid]
            mm = map_pts[ids[valid]]
            nm = map_normals[ids[valid]]

            res = np.sum(nm * (qm - mm), axis=1)
            abs_r = np.abs(res)
            w_huber = np.where(abs_r <= self.huber_delta_m, 1.0, self.huber_delta_m / np.maximum(abs_r, 1e-9))
            # 竖直墙面/立柱/斜坡侧壁对 X/Y/Yaw 定位最关键，赋予更高权重避免被大量地面点淹没
            w_geom = np.where(np.abs(nm[:, 2]) < 0.70, self.vertical_weight, 1.0)
            w = w_huber * w_geom

            # 相对当前重心 qc 的 4-DoF 雅可比：[d(r)/d(dyaw), nx, ny, nz]
            # 对绕重心竖轴微转 dyaw：dq = [-qc_y * dyaw, +qc_x * dyaw, 0]
            # 因此 n^T dq = (qc_x * ny - qc_y * nx) * dyaw
            cen = qm.mean(axis=0)
            qc = qm - cen
            j_yaw = qc[:, 0] * nm[:, 1] - qc[:, 1] * nm[:, 0]
            # 缩放到等效长度尺度（按质心平均半径归一化），让 4x4 特征值量纲一致
            r_scale = max(1.0, float(np.sqrt(np.mean(qc[:, 0] ** 2 + qc[:, 1] ** 2))))
            J = np.column_stack([j_yaw / r_scale, nm[:, 0], nm[:, 1], nm[:, 2]])
            Jw = J * w[:, None]
            H = Jw.T @ J
            g = -(Jw.T @ res)

            # 退化感知特征值投影（Zhang & Singh 2016）：冻结弱约束特征方向，防止单向走廊/斜坡乱拉
            evals, evecs = np.linalg.eigh(H)
            active = evals >= self.degeneracy_eig_thresh
            last_min_eig = float(evals[0])
            last_active_dofs = int(active.sum())
            if last_active_dofs == 0:
                return MatchResult(
                    False, f'全部自由度退化(max_eig={evals[-1]:.1f})', 0.0, 0.0, 0.0, 0.0,
                    n_in, n_total, n_in / max(1, n_total), float(np.sqrt(np.mean(res * res))),
                    last_min_eig, 0, iters_done, (time.perf_counter() - t0) * 1e3,
                )

            proj_g = evecs.T @ g
            step_eig = np.where(active, proj_g / (evals + 1e-3), 0.0)
            dx_scaled = evecs @ step_eig

            dyaw = float(dx_scaled[0] / r_scale)
            dv = dx_scaled[1:4]

            # 限制单次牛顿步长防振荡
            dyaw = max(-0.15, min(0.15, dyaw))
            dv_norm = float(np.linalg.norm(dv))
            if dv_norm > 0.25:
                dv = dv * (0.25 / dv_norm)

            # 将绕 cen 的微转 dyaw 折算回绕 pivot 的增量表达
            cur_pivot = pivot + np.array([tx, ty, tz])
            offset_cp = cur_pivot - cen
            c_d, s_d = math.cos(dyaw), math.sin(dyaw)
            rot_cp = np.array([
                c_d * offset_cp[0] - s_d * offset_cp[1],
                s_d * offset_cp[0] + c_d * offset_cp[1],
                offset_cp[2],
            ])
            new_pivot = cen + rot_cp + dv
            yaw = wrap_angle(yaw + dyaw)
            tx, ty, tz = float(new_pivot[0] - pivot[0]), float(new_pivot[1] - pivot[1]), float(new_pivot[2] - pivot[2])

            last_inliers = n_in
            last_rmse = float(np.sqrt(np.mean(res * res)))
            if abs(dyaw) < 2e-4 and float(np.linalg.norm(dv)) < 5e-4 and it >= 4:
                break

        # 最终在精修门限下再评估一次真实内点率与 RMSE
        rz = rot_z(yaw)
        q_fin = (p_rel @ rz.T) + pivot + np.array([tx, ty, tz])
        _, ids_fin = tree.query(q_fin, k=1, distance_upper_bound=self.fine_dist_m, workers=2)
        valid_fin = ids_fin < n_map
        n_fin = int(valid_fin.sum())
        ratio_fin = n_fin / max(1, n_total)
        if n_fin >= self.min_inliers:
            res_fin = np.sum(map_normals[ids_fin[valid_fin]] * (q_fin[valid_fin] - map_pts[ids_fin[valid_fin]]), axis=1)
            rmse_fin = float(np.sqrt(np.mean(res_fin * res_fin)))
        else:
            rmse_fin = 9.99

        # 将 q_fin = Rz(yaw) @ (q_init - pivot) + pivot + [tx, ty, tz]
        # 改写为以原点为基准的左乘增量：q_fin = Rz(yaw) @ q_init + [dx_0, dy_0, dz_0]
        # 这样直接等价于刚体左乘 T_delta * T_init。
        t_world = pivot + np.array([tx, ty, tz]) - (rz @ pivot)
        # 同时计算点云质心处的实际位移量（用于合理性跳变门控，避免原点旋转杠杆误杀）
        center_shift_xy = math.hypot(tx, ty)
        center_shift_z = abs(tz)
        elapsed_ms = (time.perf_counter() - t0) * 1e3

        if n_fin < self.min_inliers or ratio_fin < self.min_inlier_ratio:
            return MatchResult(
                False, f'内点率过低({n_fin}/{n_total}={ratio_fin:.2f})',
                float(t_world[0]), float(t_world[1]), float(t_world[2]), yaw,
                n_fin, n_total, ratio_fin, rmse_fin, last_min_eig, last_active_dofs, iters_done, elapsed_ms,
            )
        if rmse_fin > self.max_rmse_m:
            return MatchResult(
                False, f'点到面RMSE超限({rmse_fin:.4f}m)',
                float(t_world[0]), float(t_world[1]), float(t_world[2]), yaw,
                n_fin, n_total, ratio_fin, rmse_fin, last_min_eig, last_active_dofs, iters_done, elapsed_ms,
            )
        if (
            center_shift_xy > self.max_delta_xy_m
            or center_shift_z > self.max_delta_z_m
            or abs(yaw) > self.max_delta_yaw_rad
        ):
            return MatchResult(
                False,
                f'纠偏跳变超限(xy={center_shift_xy:.3f}m, z={center_shift_z:.3f}m, yaw={math.degrees(yaw):.2f}°)',
                float(t_world[0]), float(t_world[1]), float(t_world[2]), yaw,
                n_fin, n_total, ratio_fin, rmse_fin, last_min_eig, last_active_dofs, iters_done, elapsed_ms,
            )

        return MatchResult(
            True, 'ok',
            float(t_world[0]), float(t_world[1]), float(t_world[2]), yaw,
            n_fin, n_total, ratio_fin, rmse_fin, last_min_eig, last_active_dofs, iters_done, elapsed_ms,
        )

    def align_scan_with_init(
        self,
        pts_lidar: np.ndarray,
        t_odom_base: RigidTransform3D,
        t_map_odom_init: RigidTransform3D,
    ) -> MatchResult:
        """无状态纯计算：使用给定初值对局部雷达点云执行 4-DoF 退化感知配准（可在锁外并发执行）。"""
        pts_clean = self.preprocess_scan(pts_lidar)
        if len(pts_clean) < self.min_inliers:
            return MatchResult(
                False, f'预处理后点数不足({len(pts_clean)})', 0.0, 0.0, 0.0, 0.0,
                0, len(pts_clean), 0.0, 9.99, 0.0, 0, 0, 0.0,
            )

        t_odom_lidar = t_odom_base.compose(self.t_base_lidar)
        t_map_lidar_init = t_map_odom_init.compose(t_odom_lidar)

        rot_init = rot_matrix_from_quat(t_map_lidar_init.quat)
        pos_init = np.array(t_map_lidar_init.pos, dtype=np.float64)
        pts_map_init = (pts_clean @ rot_init.T) + pos_init
        return self.align_map_points_4dof(pts_map_init)

    def apply_match_result(
        self,
        res: MatchResult,
        t_odom_base: RigidTransform3D,
        t_map_odom_base: RigidTransform3D,
    ) -> None:
        """将已通过门控的配准增量按平滑阻尼与单步限幅融合至当前 4-DoF map -> odom 状态。"""
        self.match_count += 1
        if not res.accepted:
            return

        # T_map_odom_target = T_delta * T_map_odom_base（均保持 4-DoF 水平变换，严丝合缝）
        # 验证：T_map_base_match = T_delta * T_map_odom_base * T_odom_base
        # => T_map_base_match * inv(T_odom_base) = T_delta * T_map_odom_base！
        t_delta = RigidTransform3D(
            pos=(res.delta_x, res.delta_y, res.delta_z),
            quat=quaternion_from_rpy(0.0, 0.0, res.delta_yaw),
        )
        t_target = t_delta.compose(t_map_odom_base)
        target_yaw = yaw_from_quat(t_target.quat)

        t_map_odom_cur = self.map_to_odom_transform()
        # 按底盘当前位置衡量单步平滑限幅，避免 map->odom 原点旋转产生过大跳变
        base_cur = t_map_odom_cur.compose(t_odom_base).pos
        base_tgt = t_target.compose(t_odom_base).pos
        d_base_x = base_tgt[0] - base_cur[0]
        d_base_y = base_tgt[1] - base_cur[1]
        d_base_z = base_tgt[2] - base_cur[2]
        d_yaw_total = wrap_angle(target_yaw - self.corr_yaw)

        scale = self.smooth_alpha
        step_xy = math.hypot(d_base_x * scale, d_base_y * scale)
        if step_xy > self.max_step_xy_m and step_xy > 1e-9:
            scale = min(scale, self.max_step_xy_m / math.hypot(d_base_x, d_base_y))
        if abs(d_base_z * scale) > self.max_step_z_m and abs(d_base_z) > 1e-9:
            scale = min(scale, self.max_step_z_m / abs(d_base_z))
        if abs(d_yaw_total * scale) > self.max_step_yaw_rad and abs(d_yaw_total) > 1e-9:
            scale = min(scale, self.max_step_yaw_rad / abs(d_yaw_total))

        # 沿当前车体位置平滑插值，再反算唯一对应的 4-DoF T_map_odom
        new_yaw = wrap_angle(self.corr_yaw + d_yaw_total * scale)
        new_base_pos = (
            base_cur[0] + d_base_x * scale,
            base_cur[1] + d_base_y * scale,
            base_cur[2] + d_base_z * scale,
        )
        q_new = quaternion_from_rpy(0.0, 0.0, new_yaw)
        rot_odom_pos = quat_rotate_vec(q_new, t_odom_base.pos)
        self.corr_x = new_base_pos[0] - rot_odom_pos[0]
        self.corr_y = new_base_pos[1] - rot_odom_pos[1]
        self.corr_z = new_base_pos[2] - rot_odom_pos[2]
        self.corr_yaw = new_yaw
        self.accept_count += 1

    def update_from_scan(
        self,
        pts_lidar: np.ndarray,
        t_odom_base: RigidTransform3D,
    ) -> MatchResult:
        """单线程便捷入口：用当前 map -> odom 作初值执行配准并更新状态。"""
        t_init = self.map_to_odom_transform()
        res = self.align_scan_with_init(pts_lidar, t_odom_base, t_init)
        self.apply_match_result(res, t_odom_base, t_init)
        return res


def extract_xyz_from_pointcloud2(msg) -> np.ndarray:
    """零循环从 sensor_msgs/PointCloud2 字节流提取 (N, 3) float64 XYZ 坐标。"""
    n_pts = int(msg.width) * int(msg.height)
    if n_pts <= 0 or not msg.data:
        return np.empty((0, 3), dtype=np.float64)
    offsets = {}
    dtypes = {}
    # sensor_msgs/PointField: FLOAT32=7, FLOAT64=8
    fmt_map = {7: '<f4', 8: '<f8'}
    for field in msg.fields:
        if field.name in ('x', 'y', 'z') and field.datatype in fmt_map:
            offsets[field.name] = int(field.offset)
            dtypes[field.name] = fmt_map[field.datatype]
    if len(offsets) < 3:
        return np.empty((0, 3), dtype=np.float64)
    dt = np.dtype({
        'names': ['x', 'y', 'z'],
        'formats': [dtypes['x'], dtypes['y'], dtypes['z']],
        'offsets': [offsets['x'], offsets['y'], offsets['z']],
        'itemsize': int(msg.point_step),
    })
    arr = np.frombuffer(msg.data, dtype=dt, count=n_pts)
    return np.column_stack([arr['x'], arr['y'], arr['z']]).astype(np.float64)


def make_xyz_pointcloud2(pts_xyz: np.ndarray, frame_id: str, stamp_msg):
    """构造仅含 x/y/z float32 的 PointCloud2 消息（供 RViz2 展示先验 .pcd 地图）。"""
    from sensor_msgs.msg import PointCloud2, PointField

    arr = np.ascontiguousarray(pts_xyz, dtype=np.float32)
    msg = PointCloud2()
    msg.header.stamp = stamp_msg
    msg.header.frame_id = frame_id
    msg.height = 1
    msg.width = int(len(arr))
    msg.fields = [
        PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
    ]
    msg.is_bigendian = False
    msg.point_step = 12
    msg.row_step = 12 * int(len(arr))
    msg.is_dense = True
    msg.data = arr.tobytes()
    return msg


def main() -> None:
    import rclpy
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import Odometry
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import PointCloud2
    from std_msgs.msg import String
    from tf2_ros import TransformBroadcaster

    try:
        from rclpy._rclpy_pybind11 import RCLError
    except ImportError:  # pragma: no cover
        RCLError = RuntimeError  # type: ignore[misc,assignment]

    class PriorPcdLocalizerNode(Node):
        def __init__(self) -> None:
            super().__init__('pcd_localizer')
            default_pcd = str(Path(__file__).resolve().parents[1] / 'maps/nvwa_v3_field.pcd')
            self.declare_parameter('prior_pcd', default_pcd)
            self.declare_parameter('cloud_topic', '/cloud_registered_body')
            self.declare_parameter('odom_topic', '/odom')
            self.declare_parameter('localized_odom_topic', '/localization/odom')
            self.declare_parameter('prior_map_topic', '/prior_pcd_map')
            self.declare_parameter('status_topic', '/reloc/status')
            self.declare_parameter('map_frame', 'map')
            self.declare_parameter('odom_frame', 'odom')
            self.declare_parameter('base_frame', 'base_link')
            self.declare_parameter('lidar_x', 0.275)
            self.declare_parameter('lidar_y', 0.0)
            self.declare_parameter('lidar_height', 0.40)
            self.declare_parameter('lidar_pitch', 0.2617993878)
            self.declare_parameter('match_rate_hz', 3.0)
            self.declare_parameter('submap_frames', 3)
            self.declare_parameter('map_voxel_m', 0.05)

            pcd_path = str(self.get_parameter('prior_pcd').value)
            t0 = time.perf_counter()
            raw_pts = load_pcd_xyz(pcd_path)
            self._map_index = build_prior_map_index(
                raw_pts,
                map_voxel_m=float(self.get_parameter('map_voxel_m').value),
            )
            init_ms = (time.perf_counter() - t0) * 1e3

            t_base_lidar = RigidTransform3D(
                pos=(
                    float(self.get_parameter('lidar_x').value),
                    float(self.get_parameter('lidar_y').value),
                    float(self.get_parameter('lidar_height').value),
                ),
                quat=quaternion_from_rpy(0.0, float(self.get_parameter('lidar_pitch').value), 0.0),
            )
            self._matcher = PriorPcdMatcher(
                map_index=self._map_index,
                lidar_to_base=t_base_lidar.inverse(),
            )
            self._t_base_lidar = t_base_lidar

            self._map_frame = str(self.get_parameter('map_frame').value)
            self._odom_frame = str(self.get_parameter('odom_frame').value)
            self._base_frame = str(self.get_parameter('base_frame').value)
            self._submap_frames = max(1, int(self.get_parameter('submap_frames').value))
            self._min_match_period = 1.0 / max(0.5, float(self.get_parameter('match_rate_hz').value))

            self._lock = threading.Lock()
            self._odom_buf: deque[tuple[float, RigidTransform3D]] = deque(maxlen=80)
            self._scan_buf: deque[tuple[float, np.ndarray, RigidTransform3D]] = deque(maxlen=self._submap_frames)
            self._latest_scan_ready = False
            self._last_match_wall = 0.0
            self._last_odom_stamp_msg = None
            self._worker_busy = False
            self._last_status: dict = {'valid': False, 'reason': 'waiting_for_scan'}

            self._tf = TransformBroadcaster(self)
            self._loc_odom_pub = self.create_publisher(
                Odometry, str(self.get_parameter('localized_odom_topic').value), 20
            )
            self._status_pub = self.create_publisher(
                String, str(self.get_parameter('status_topic').value), 10
            )
            latched_qos = QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
                history=HistoryPolicy.KEEP_LAST,
            )
            self._prior_map_pub = self.create_publisher(
                PointCloud2, str(self.get_parameter('prior_map_topic').value), latched_qos
            )
            self._published_prior_map = False

            self.create_subscription(Odometry, str(self.get_parameter('odom_topic').value), self._on_odom, 50)
            self.create_subscription(PointCloud2, str(self.get_parameter('cloud_topic').value), self._on_cloud, 10)
            self.create_timer(0.05, self._on_tf_timer)  # 20 Hz 稳定广播 map -> odom

            self.get_logger().info(
                f'先验 PCD 重定位已就绪：{pcd_path}（原始 {self._map_index.raw_count} 点 -> '
                f'平面索引 {len(self._map_index.planar_pts)} 点，初始化 {init_ms:.1f} ms）'
            )

        def _publish_prior_map_once(self, stamp_msg) -> None:
            if self._published_prior_map:
                return
            msg = make_xyz_pointcloud2(self._map_index.display_pts, self._map_frame, stamp_msg)
            self._prior_map_pub.publish(msg)
            self._published_prior_map = True

        def _lookup_odom_at(self, stamp_sec: float) -> RigidTransform3D | None:
            """在 odom 历史缓冲中按精确时间戳插值/近邻查找 T_odom_base(stamp_sec)。"""
            if not self._odom_buf:
                return None
            # 若扫描早于最旧缓冲或晚于最新缓冲但间隔 <= 0.15 s，取端点
            if stamp_sec <= self._odom_buf[0][0]:
                if self._odom_buf[0][0] - stamp_sec <= 0.15:
                    return self._odom_buf[0][1]
                return None
            if stamp_sec >= self._odom_buf[-1][0]:
                if stamp_sec - self._odom_buf[-1][0] <= 0.15:
                    return self._odom_buf[-1][1]
                return None
            # 线性 + 球面插值
            prev_t, prev_pose = self._odom_buf[0]
            for cur_t, cur_pose in self._odom_buf:
                if cur_t >= stamp_sec:
                    span = cur_t - prev_t
                    if span <= 1e-6:
                        return cur_pose
                    a = (stamp_sec - prev_t) / span
                    pos = (
                        prev_pose.pos[0] + a * (cur_pose.pos[0] - prev_pose.pos[0]),
                        prev_pose.pos[1] + a * (cur_pose.pos[1] - prev_pose.pos[1]),
                        prev_pose.pos[2] + a * (cur_pose.pos[2] - prev_pose.pos[2]),
                    )
                    quat = slerp_quat(prev_pose.quat, cur_pose.quat, a)
                    return RigidTransform3D(pos=pos, quat=quat)
                prev_t, prev_pose = cur_t, cur_pose
            return self._odom_buf[-1][1]

        def _on_odom(self, msg: Odometry) -> None:
            stamp_sec = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            t_ob = RigidTransform3D(pos=(p.x, p.y, p.z), quat=normalize_quat(q.x, q.y, q.z, q.w))
            with self._lock:
                self._odom_buf.append((stamp_sec, t_ob))
                self._last_odom_stamp_msg = msg.header.stamp
                t_mo = self._matcher.map_to_odom_transform()

            self._publish_prior_map_once(msg.header.stamp)
            # 同步发布纠偏后的 map 坐标系 Odometry（保留原始局部速度 twist）
            t_mb = t_mo.compose(t_ob)
            out = Odometry()
            out.header.stamp = msg.header.stamp
            out.header.frame_id = self._map_frame
            out.child_frame_id = self._base_frame
            out.pose.pose.position.x = t_mb.pos[0]
            out.pose.pose.position.y = t_mb.pos[1]
            out.pose.pose.position.z = t_mb.pos[2]
            out.pose.pose.orientation.x = t_mb.quat[0]
            out.pose.pose.orientation.y = t_mb.quat[1]
            out.pose.pose.orientation.z = t_mb.quat[2]
            out.pose.pose.orientation.w = t_mb.quat[3]
            out.twist = msg.twist
            self._loc_odom_pub.publish(out)

        def _on_cloud(self, msg: PointCloud2) -> None:
            stamp_sec = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
            pts = extract_xyz_from_pointcloud2(msg)
            if len(pts) < 30:
                return

            now_wall = time.monotonic()
            launch_job = None
            with self._lock:
                t_ob = self._lookup_odom_at(stamp_sec)
                if t_ob is None:
                    return
                self._scan_buf.append((stamp_sec, pts, t_ob))
                if (not self._worker_busy) and (now_wall - self._last_match_wall >= self._min_match_period):
                    self._worker_busy = True
                    self._last_match_wall = now_wall
                    launch_job = list(self._scan_buf)

            if launch_job is not None:
                threading.Thread(target=self._run_match_worker, args=(launch_job,), daemon=True).start()

        def _run_match_worker(self, frames: list[tuple[float, np.ndarray, RigidTransform3D]]) -> None:
            try:
                ref_stamp, _, ref_t_ob = frames[-1]
                ref_t_ol = ref_t_ob.compose(self._t_base_lidar)
                ref_t_lo = ref_t_ol.inverse()

                merged_chunks = []
                for _, pts_i, t_ob_i in frames:
                    if t_ob_i is ref_t_ob:
                        merged_chunks.append(pts_i)
                    else:
                        t_rel = ref_t_lo.compose(t_ob_i.compose(self._t_base_lidar))
                        rot_rel = rot_matrix_from_quat(t_rel.quat)
                        pos_rel = np.array(t_rel.pos, dtype=np.float64)
                        merged_chunks.append((pts_i @ rot_rel.T) + pos_rel)
                merged_pts = np.vstack(merged_chunks) if len(merged_chunks) > 1 else merged_chunks[0]

                with self._lock:
                    t_init = self._matcher.map_to_odom_transform()

                # ICP 匹配完全在锁外执行，避免阻塞高频 /odom 与 20 Hz TF 广播
                res = self._matcher.align_scan_with_init(merged_pts, ref_t_ob, t_init)

                with self._lock:
                    self._matcher.apply_match_result(res, ref_t_ob, t_init)
                    corr = (
                        self._matcher.corr_x,
                        self._matcher.corr_y,
                        self._matcher.corr_z,
                        math.degrees(self._matcher.corr_yaw),
                    )
                    m_cnt = self._matcher.match_count
                    a_cnt = self._matcher.accept_count
                    self._last_status = {
                        'valid': res.accepted,
                        'reason': res.reason,
                        'stamp_sec': round(ref_stamp, 3),
                        'inliers': res.inliers,
                        'total_pts': res.total_pts,
                        'inlier_ratio': round(res.inlier_ratio, 3),
                        'rmse_m': round(res.rmse_m, 4),
                        'min_eig': round(res.min_eig, 2),
                        'active_dofs': res.active_dofs,
                        'iters': res.iterations,
                        'elapsed_ms': round(res.elapsed_ms, 2),
                        'map_odom_corr': {
                            'x': round(corr[0], 4),
                            'y': round(corr[1], 4),
                            'z': round(corr[2], 4),
                            'yaw_deg': round(corr[3], 3),
                        },
                        'match_count': m_cnt,
                        'accept_count': a_cnt,
                    }
                    payload = json.dumps(self._last_status, ensure_ascii=False)

                s_msg = String()
                s_msg.data = payload
                self._status_pub.publish(s_msg)
            except Exception as exc:
                self.get_logger().warn(f'先验 PCD 配准工作线程异常：{exc}')
            finally:
                with self._lock:
                    self._worker_busy = False

        def _on_tf_timer(self) -> None:
            now = self.get_clock().now()
            if now.nanoseconds <= 0:
                return
            stamp = now.to_msg()
            self._publish_prior_map_once(stamp)
            with self._lock:
                t_mo = self._matcher.map_to_odom_transform()
            tf_msg = TransformStamped()
            tf_msg.header.stamp = stamp
            tf_msg.header.frame_id = self._map_frame
            tf_msg.child_frame_id = self._odom_frame
            tf_msg.transform.translation.x = t_mo.pos[0]
            tf_msg.transform.translation.y = t_mo.pos[1]
            tf_msg.transform.translation.z = t_mo.pos[2]
            tf_msg.transform.rotation.x = t_mo.quat[0]
            tf_msg.transform.rotation.y = t_mo.quat[1]
            tf_msg.transform.rotation.z = t_mo.quat[2]
            tf_msg.transform.rotation.w = t_mo.quat[3]
            self._tf.sendTransform(tf_msg)

    rclpy.init()
    node = PriorPcdLocalizerNode()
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
