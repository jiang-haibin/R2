"""无 ROS 依赖的三维点云坐标变换、Self-CropBox 自裁与台面高度切片核心。

用于 r2_nav/cloud_filter_node.py，同时支持在 Windows 本机直接运行离线单元测试。
坐标约定（REP-103）：车体 +X 向前、+Y 向左、+Z 向上，单位 m。
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import numpy as np


@dataclass(frozen=True)
class Box3D:
    """轴对齐三维裁切盒（单位 m，目标水平车体系 base_footprint 下定义）。"""

    x_min: float
    x_max: float
    y_min: float
    y_max: float
    z_min: float
    z_max: float

    def contains(self, pts: np.ndarray) -> np.ndarray:
        """返回布尔掩码：哪些 N×3 点落在盒子内部（含边界）。"""
        return (
            (pts[:, 0] >= self.x_min) & (pts[:, 0] <= self.x_max)
            & (pts[:, 1] >= self.y_min) & (pts[:, 1] <= self.y_max)
            & (pts[:, 2] >= self.z_min) & (pts[:, 2] <= self.z_max)
        )


@dataclass(frozen=True)
class CloudFilterConfig:
    """点云障碍预处理参数，全部使用米制单位。"""

    # 水平车体系下的障碍高度切片：滤掉台面 (<= 0.08 m) 与台下地面 (< 0 m) 及过高吊顶/横梁
    z_min: float = 0.08
    z_max: float = 1.20
    # 雷达有效水平测距范围（过近多为光窗/支架杂波，过远为场外动态人墙）
    min_range: float = 0.15
    max_range: float = 5.50
    # 默认空爪车体自裁盒（暂按 65×65×65 cm 居中外廓外扩 3 cm，机械出图后按实测标定替换）
    body_box: Box3D = Box3D(-0.355, 0.355, -0.355, 0.355, 0.02, 0.72)
    # 巡航抱持前方 350×350×350 mm 地石时的扩展自裁盒（仅在 carrying_block=True 时启用）
    block_box: Box3D = Box3D(0.18, 0.62, -0.22, 0.22, 0.03, 0.48)


def rotation_matrix_from_quaternion(qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
    """将单位四元数 (x, y, z, w) 转为 3×3 旋转矩阵。"""
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm < 1e-12:
        return np.eye(3, dtype=np.float64)
    x, y, z, w = qx / norm, qy / norm, qz / norm, qw / norm
    return np.array([
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
        [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
        [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
    ], dtype=np.float64)


def filter_points_for_costmap(
    points_src: np.ndarray,
    translation: tuple[float, float, float],
    quaternion_xyzw: tuple[float, float, float, float],
    config: CloudFilterConfig = CloudFilterConfig(),
    carrying_block: bool = False,
) -> np.ndarray:
    """将源坐标系（如 mid360_link）点云转到目标水平车体系，并完成切片与自裁。

    参数：
    - points_src: 形状 (N, 3) 的浮点数组，源传感器系下的点云；
    - translation: 目标系 ← 源系平移 (tx, ty, tz)；
    - quaternion_xyzw: 目标系 ← 源系四元数 (qx, qy, qz, qw)；
    - config: 高度切片、距离范围与 Self-CropBox 参数；
    - carrying_block: 当前是否抱持地石（True 时额外剔除前方抱石自裁盒）。

    返回：
    - 形状 (M, 3) 的 float32 数组，位于目标水平车体系中，可直接打包喂给 STVL。
    """
    pts = np.asarray(points_src, dtype=np.float64)
    if pts.size == 0:
        return np.empty((0, 3), dtype=np.float32)
    if pts.ndim != 2 or pts.shape[1] != 3:
        raise ValueError(f'期望输入形状为 (N, 3)，实际得到 {pts.shape}')

    # 1. 过滤 NaN / Inf 与传感器原点零回波（MID-360 无回波槽位常为 0,0,0）
    finite_mask = np.all(np.isfinite(pts), axis=1)
    pts = pts[finite_mask]
    if pts.shape[0] == 0:
        return np.empty((0, 3), dtype=np.float32)

    src_range2 = np.sum(pts * pts, axis=1)
    range_mask = (src_range2 >= config.min_range ** 2) & (src_range2 <= config.max_range ** 2)
    pts = pts[range_mask]
    if pts.shape[0] == 0:
        return np.empty((0, 3), dtype=np.float32)

    # 2. 刚体变换到目标水平车体系（base_footprint）
    rot = rotation_matrix_from_quaternion(*quaternion_xyzw)
    t_vec = np.asarray(translation, dtype=np.float64)
    pts_base = pts @ rot.T + t_vec

    # 3. 水平高度切片：剔除本层地板 (<= 0.08 m)、台下地面与过高结构
    z_mask = (pts_base[:, 2] >= config.z_min) & (pts_base[:, 2] <= config.z_max)
    pts_base = pts_base[z_mask]
    if pts_base.shape[0] == 0:
        return np.empty((0, 3), dtype=np.float32)

    # 4. Self-CropBox：剔除车体及可选前方抱石自体点
    self_mask = config.body_box.contains(pts_base)
    if carrying_block:
        self_mask = self_mask | config.block_box.contains(pts_base)
    kept = pts_base[~self_mask]
    return kept.astype(np.float32, copy=False)
