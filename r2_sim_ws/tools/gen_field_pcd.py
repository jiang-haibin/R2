"""从 nvwa_v3.sdf 场地模型自动生成标准 .pcd 先验点云地图。

设计说明：
1. 默认以场地最中心 (0, 0, 0) 为原点（z=0 为地面上表面），yaw=0°（+X 东、+Y 北、+Z 上），
   与 nvwa_v3.sdf、maps/*.yaml 及 pcd_viewer.rviz 的 map 坐标系完全对齐。
2. 仅解析 <model name="competition_field"> 下包含 <collision> 的静态实体，忽略纯视觉地面贴纸。
   默认 --pedestal-mode cylinder 对两座圆柱按精确光滑圆柱体采样（避免 6 盒交叉碰撞体的内部重影），
   同时对含 <visual><geometry><polyline> 的实体（如东西实心斜坡）按精确多边形挤出棱柱采样与遮挡剔除。
3. 使用法向外推可见性剔除地下、底面与实体贴合内表面，按 PCL v0.7 标准 DATA binary 写出 XYZI/XYZ。
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import math
from pathlib import Path
from typing import Sequence
import xml.etree.ElementTree as ET

import numpy as np


@dataclass(frozen=True)
class SdfBox:
    """SDF 静态长方体实体，中心与旋转矩阵均位于场地世界坐标系下。"""

    name: str
    center: np.ndarray  # (3,)
    rot: np.ndarray  # (3, 3), world_from_local
    half_size: np.ndarray  # (3,)


@dataclass(frozen=True)
class SdfCylinder:
    """SDF 静态圆柱体实体，中心与旋转矩阵均位于场地世界坐标系下。"""

    name: str
    center: np.ndarray  # (3,)
    rot: np.ndarray  # (3, 3), world_from_local
    radius: float
    half_length: float


@dataclass(frozen=True)
class SdfPolyline:
    """SDF 静态多边形挤出棱柱实体（局部 z ∈ [0, height]，底面顶点规范为逆时针 CCW）。"""

    name: str
    origin: np.ndarray  # (3,)
    rot: np.ndarray  # (3, 3), world_from_local
    points_2d: np.ndarray  # (M, 2), CCW
    height: float


SdfSolid = SdfBox | SdfCylinder | SdfPolyline


def _rot_from_rpy(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """SDF 外旋 XYZ (RPY) 转 3x3 旋转矩阵：Rz(yaw) @ Ry(pitch) @ Rx(roll)。"""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ], dtype=np.float64)


def _pose_matrix(element: ET.Element | None) -> np.ndarray:
    """读取元素内 <pose> 文本并构造 4x4 齐次变换矩阵；缺失时返回单位阵。"""
    mat = np.eye(4, dtype=np.float64)
    if element is None:
        return mat
    pose_text = element.findtext('pose')
    if not pose_text or not pose_text.strip():
        return mat
    vals = [float(v) for v in pose_text.strip().split()]
    if len(vals) != 6:
        raise ValueError(f'无效 SDF pose 字段：{pose_text}')
    mat[:3, :3] = _rot_from_rpy(vals[3], vals[4], vals[5])
    mat[:3, 3] = vals[:3]
    return mat


def parse_field_solids(sdf_path: Path, pedestal_mode: str = 'cylinder') -> list[SdfSolid]:
    """解析 nvwa_v3.sdf 中 competition_field 下含碰撞体的静态几何实体列表。"""
    if pedestal_mode not in ('cylinder', 'collision'):
        raise ValueError(f'不支持的 pedestal_mode={pedestal_mode}')

    root = ET.parse(sdf_path).getroot()
    model = root.find('.//model[@name="competition_field"]')
    if model is None:
        raise ValueError(f'在 {sdf_path} 中未找到 <model name="competition_field">')

    model_pose = _pose_matrix(model)
    solids: list[SdfSolid] = []

    for link in model.findall('link'):
        collisions = link.findall('collision')
        if not collisions:
            # 忽略纯 <visual> 地面标识贴纸，仅保留真实实体结构
            continue

        link_name = link.attrib.get('name', 'unnamed')
        link_tf = model_pose @ _pose_matrix(link)

        # 若为圆柱基座或含精确 polyline 视觉体的静态结构（且选用精确模式），优先使用 <visual> 精确几何
        if pedestal_mode == 'cylinder':
            vis_cyl = link.find('./visual/geometry/cylinder')
            if vis_cyl is not None:
                vis_el = link.find('visual')
                tf = link_tf @ _pose_matrix(vis_el)
                radius = float(vis_cyl.findtext('radius', '0'))
                length = float(vis_cyl.findtext('length', '0'))
                if radius <= 0 or length <= 0:
                    raise ValueError(f'{link_name} 圆柱尺寸无效：r={radius}, l={length}')
                solids.append(SdfCylinder(
                    name=link_name,
                    center=tf[:3, 3].copy(),
                    rot=tf[:3, :3].copy(),
                    radius=radius,
                    half_length=length * 0.5,
                ))
                continue

            vis_poly = link.find('./visual/geometry/polyline')
            if vis_poly is not None:
                vis_el = link.find('visual')
                tf = link_tf @ _pose_matrix(vis_el)
                pts_list = []
                for p_el in vis_poly.findall('point'):
                    if p_el.text and p_el.text.strip():
                        xy = [float(v) for v in p_el.text.strip().split()]
                        if len(xy) != 2:
                            raise ValueError(f'{link_name} polyline 点坐标无效：{p_el.text}')
                        pts_list.append(xy)
                height = float(vis_poly.findtext('height', '0'))
                if len(pts_list) < 3 or height <= 0:
                    raise ValueError(f'{link_name} polyline 顶点或高度无效：n={len(pts_list)}, h={height}')
                pts_arr = np.asarray(pts_list, dtype=np.float64)
                # 通过有符号面积保证顶点按逆时针 (CCW) 排列，从而使侧壁外法向严格朝外
                x = pts_arr[:, 0]
                y = pts_arr[:, 1]
                signed_area2 = float(np.sum(x * np.roll(y, -1) - np.roll(x, -1) * y))
                if abs(signed_area2) < 1e-12:
                    raise ValueError(f'{link_name} polyline 面积退化为零')
                if signed_area2 < 0.0:
                    pts_arr = pts_arr[::-1].copy()
                solids.append(SdfPolyline(
                    name=link_name,
                    origin=tf[:3, 3].copy(),
                    rot=tf[:3, :3].copy(),
                    points_2d=pts_arr,
                    height=height,
                ))
                continue

        for idx, col in enumerate(collisions):
            geom = col.find('geometry')
            if geom is None:
                continue
            tf = link_tf @ _pose_matrix(col)
            box_el = geom.find('box')
            cyl_el = geom.find('cylinder')
            if box_el is not None:
                size_text = box_el.findtext('size', '')
                size = np.fromstring(size_text, sep=' ', dtype=np.float64)
                if size.shape != (3,) or np.any(size <= 0):
                    raise ValueError(f'{link_name} collision[{idx}] box 尺寸无效：{size_text}')
                solids.append(SdfBox(
                    name=f'{link_name}:{col.attrib.get("name", idx)}',
                    center=tf[:3, 3].copy(),
                    rot=tf[:3, :3].copy(),
                    half_size=size * 0.5,
                ))
            elif cyl_el is not None:
                radius = float(cyl_el.findtext('radius', '0'))
                length = float(cyl_el.findtext('length', '0'))
                if radius <= 0 or length <= 0:
                    raise ValueError(f'{link_name} collision[{idx}] cylinder 尺寸无效')
                solids.append(SdfCylinder(
                    name=f'{link_name}:{col.attrib.get("name", idx)}',
                    center=tf[:3, 3].copy(),
                    rot=tf[:3, :3].copy(),
                    radius=radius,
                    half_length=length * 0.5,
                ))
            else:
                children = [child.tag for child in geom]
                raise ValueError(f'{link_name} 含未支持的碰撞体几何类型：{children}')

    return solids


def _centered_1d_samples(length: float, res: float) -> np.ndarray:
    """在 [-length/2, +length/2] 内生成半格居中均匀分布的一维采样坐标。"""
    n = max(1, int(round(length / res)))
    step = length / n
    return -0.5 * length + (np.arange(n, dtype=np.float64) + 0.5) * step


def sample_box_surfaces(box: SdfBox, res: float) -> tuple[np.ndarray, np.ndarray]:
    """对长方体 6 个表面按分辨率 res 均匀采点，返回世界坐标 (N,3) 与外法向 (N,3)。"""
    hx, hy, hz = box.half_size
    sx, sy, sz = 2.0 * hx, 2.0 * hy, 2.0 * hz
    xs = _centered_1d_samples(sx, res)
    ys = _centered_1d_samples(sy, res)
    zs = _centered_1d_samples(sz, res)

    local_pts_list: list[np.ndarray] = []
    local_nrm_list: list[np.ndarray] = []

    # 依次采样 ±X、±Y、±Z 六个矩形面
    faces = (
        (0, +1.0, hx, ys, zs),
        (0, -1.0, -hx, ys, zs),
        (1, +1.0, hy, xs, zs),
        (1, -1.0, -hy, xs, zs),
        (2, +1.0, hz, xs, ys),
        (2, -1.0, -hz, xs, ys),
    )
    for axis, sign, offset, u_vals, v_vals in faces:
        uu, vv = np.meshgrid(u_vals, v_vals, indexing='ij')
        u_flat = uu.ravel()
        v_flat = vv.ravel()
        n = u_flat.size
        pts = np.empty((n, 3), dtype=np.float64)
        nrm = np.zeros((n, 3), dtype=np.float64)
        nrm[:, axis] = sign
        if axis == 0:
            pts[:, 0], pts[:, 1], pts[:, 2] = offset, u_flat, v_flat
        elif axis == 1:
            pts[:, 0], pts[:, 1], pts[:, 2] = u_flat, offset, v_flat
        else:
            pts[:, 0], pts[:, 1], pts[:, 2] = u_flat, v_flat, offset
        local_pts_list.append(pts)
        local_nrm_list.append(nrm)

    local_pts = np.vstack(local_pts_list)
    local_nrm = np.vstack(local_nrm_list)
    world_pts = local_pts @ box.rot.T + box.center
    world_nrm = local_nrm @ box.rot.T
    return world_pts, world_nrm


def sample_cylinder_surfaces(cyl: SdfCylinder, res: float) -> tuple[np.ndarray, np.ndarray]:
    """对圆柱侧面及上下圆盘端面采点，返回世界坐标 (N,3) 与外法向 (N,3)。"""
    r = cyl.radius
    hl = cyl.half_length
    n_theta = max(16, int(round(2.0 * math.pi * r / res)))
    thetas = (np.arange(n_theta, dtype=np.float64) + 0.5) * (2.0 * math.pi / n_theta)
    zs = _centered_1d_samples(2.0 * hl, res)

    tt, zz = np.meshgrid(thetas, zs, indexing='ij')
    t_flat = tt.ravel()
    z_flat = zz.ravel()
    cos_t = np.cos(t_flat)
    sin_t = np.sin(t_flat)

    side_pts = np.column_stack((r * cos_t, r * sin_t, z_flat))
    side_nrm = np.column_stack((cos_t, sin_t, np.zeros_like(z_flat)))

    # 上下圆盘按正方形网格筛选落入圆内的点，保持面密度与长方体顶面一致
    uv = _centered_1d_samples(2.0 * r, res)
    uu, vv = np.meshgrid(uv, uv, indexing='ij')
    u_flat = uu.ravel()
    v_flat = vv.ravel()
    in_disk = (u_flat * u_flat + v_flat * v_flat) <= (r * r + 1e-9)
    u_disk = u_flat[in_disk]
    v_disk = v_flat[in_disk]

    top_pts = np.column_stack((u_disk, v_disk, np.full_like(u_disk, +hl)))
    top_nrm = np.column_stack((np.zeros_like(u_disk), np.zeros_like(u_disk), np.ones_like(u_disk)))
    bot_pts = np.column_stack((u_disk, v_disk, np.full_like(u_disk, -hl)))
    bot_nrm = np.column_stack((np.zeros_like(u_disk), np.zeros_like(u_disk), -np.ones_like(u_disk)))

    local_pts = np.vstack((side_pts, top_pts, bot_pts))
    local_nrm = np.vstack((side_nrm, top_nrm, bot_nrm))
    world_pts = local_pts @ cyl.rot.T + cyl.center
    world_nrm = local_nrm @ cyl.rot.T
    return world_pts, world_nrm


def _points_in_polygon_2d(pts_2d: np.ndarray, poly_2d: np.ndarray, tol: float = 0.0) -> np.ndarray:
    """向量化判断 2D 点是否在 CCW 简单多边形内部（或距边界 <= tol）。"""
    if pts_2d.shape[0] == 0:
        return np.zeros(0, dtype=bool)
    px = pts_2d[:, 0]
    py = pts_2d[:, 1]
    n_verts = poly_2d.shape[0]
    inside = np.zeros(pts_2d.shape[0], dtype=bool)
    near_edge = np.zeros(pts_2d.shape[0], dtype=bool)

    for i in range(n_verts):
        x1, y1 = float(poly_2d[i, 0]), float(poly_2d[i, 1])
        x2, y2 = float(poly_2d[(i + 1) % n_verts, 0]), float(poly_2d[(i + 1) % n_verts, 1])
        # Ray casting 奇偶判定
        cross = ((y1 > py) != (y2 > py)) & (px < (x2 - x1) * (py - y1) / ((y2 - y1) if y2 != y1 else 1e-30) + x1)
        inside ^= cross
        if tol > 0.0:
            dx, dy = x2 - x1, y2 - y1
            seg_len2 = dx * dx + dy * dy
            if seg_len2 > 1e-18:
                t = np.clip(((px - x1) * dx + (py - y1) * dy) / seg_len2, 0.0, 1.0)
                dist2 = (px - (x1 + t * dx)) ** 2 + (py - (y1 + t * dy)) ** 2
                near_edge |= (dist2 <= tol * tol)

    return inside | near_edge if tol > 0.0 else inside


def sample_polyline_surfaces(poly: SdfPolyline, res: float) -> tuple[np.ndarray, np.ndarray]:
    """对多边形挤出棱柱全部侧面及上下端面均匀采点，返回世界坐标 (N,3) 与外法向 (N,3)。"""
    local_pts_list: list[np.ndarray] = []
    local_nrm_list: list[np.ndarray] = []

    zs = _centered_1d_samples(poly.height, res)
    n_verts = poly.points_2d.shape[0]
    for i in range(n_verts):
        p0 = poly.points_2d[i]
        p1 = poly.points_2d[(i + 1) % n_verts]
        edge = p1 - p0
        edge_len = float(np.hypot(edge[0], edge[1]))
        if edge_len < 1e-9:
            continue
        # CCW 多边形绕边右手法向 (dy/L, -dx/L) 严格指向多边形外部
        out_nx = float(edge[1] / edge_len)
        out_ny = float(-edge[0] / edge_len)
        ts = (_centered_1d_samples(edge_len, res) + 0.5 * edge_len) / edge_len
        tt, zz = np.meshgrid(ts, zs, indexing='ij')
        t_flat = tt.ravel()
        z_flat = zz.ravel()
        xy = p0[None, :] + t_flat[:, None] * edge[None, :]
        pts = np.column_stack((xy[:, 0], xy[:, 1], z_flat + 0.5 * poly.height))
        nrm = np.tile(np.array([[out_nx, out_ny, 0.0]], dtype=np.float64), (pts.shape[0], 1))
        local_pts_list.append(pts)
        local_nrm_list.append(nrm)

    # 上下端面（z=0 与 z=height）按包围盒网格筛出多边形内部点
    min_xy = poly.points_2d.min(axis=0)
    max_xy = poly.points_2d.max(axis=0)
    xs = 0.5 * (min_xy[0] + max_xy[0]) + _centered_1d_samples(float(max_xy[0] - min_xy[0]), res)
    ys = 0.5 * (min_xy[1] + max_xy[1]) + _centered_1d_samples(float(max_xy[1] - min_xy[1]), res)
    xx, yy = np.meshgrid(xs, ys, indexing='ij')
    grid_xy = np.column_stack((xx.ravel(), yy.ravel()))
    in_poly = _points_in_polygon_2d(grid_xy, poly.points_2d, tol=1e-9)
    cap_xy = grid_xy[in_poly]
    if cap_xy.shape[0] > 0:
        n_cap = cap_xy.shape[0]
        top_pts = np.column_stack((cap_xy[:, 0], cap_xy[:, 1], np.full(n_cap, poly.height)))
        top_nrm = np.tile(np.array([[0.0, 0.0, 1.0]], dtype=np.float64), (n_cap, 1))
        bot_pts = np.column_stack((cap_xy[:, 0], cap_xy[:, 1], np.zeros(n_cap)))
        bot_nrm = np.tile(np.array([[0.0, 0.0, -1.0]], dtype=np.float64), (n_cap, 1))
        local_pts_list.extend((top_pts, bot_pts))
        local_nrm_list.extend((top_nrm, bot_nrm))

    local_pts = np.vstack(local_pts_list)
    local_nrm = np.vstack(local_nrm_list)
    world_pts = local_pts @ poly.rot.T + poly.origin
    world_nrm = local_nrm @ poly.rot.T
    return world_pts, world_nrm


def filter_exposed_points(
    solid_idx: int,
    pts: np.ndarray,
    normals: np.ndarray,
    solids: Sequence[SdfSolid],
    eps: float = 0.003,
) -> tuple[np.ndarray, np.ndarray]:
    """用外法向偏移探测剔除地下面（z<0）及被其他实体遮挡的贴合内表面。"""
    probe = pts + eps * normals
    # 地面以下与向地下方向伸出的法向面直接剔除（保留 z=0 地面上表面）
    keep = (pts[:, 2] >= -1e-4) & (probe[:, 2] >= -1e-4)
    if not np.any(keep):
        return pts[keep], normals[keep]

    for j, other in enumerate(solids):
        if j == solid_idx:
            continue
        if isinstance(other, SdfBox):
            local = (probe[keep] - other.center) @ other.rot
            inside = np.all(np.abs(local) <= other.half_size + 1e-4, axis=1)
        elif isinstance(other, SdfCylinder):
            local = (probe[keep] - other.center) @ other.rot
            r2 = local[:, 0] ** 2 + local[:, 1] ** 2
            inside = (r2 <= (other.radius + 1e-4) ** 2) & (np.abs(local[:, 2]) <= other.half_length + 1e-4)
        else:
            local = (probe[keep] - other.origin) @ other.rot
            in_z = (local[:, 2] >= -1e-4) & (local[:, 2] <= other.height + 1e-4)
            inside = np.zeros(local.shape[0], dtype=bool)
            if np.any(in_z):
                inside[in_z] = _points_in_polygon_2d(local[in_z, :2], other.points_2d, tol=1e-4)
        if np.any(inside):
            keep_indices = np.flatnonzero(keep)
            keep[keep_indices[inside]] = False
            if not np.any(keep):
                break

    return pts[keep], normals[keep]


def generate_field_pointcloud(
    sdf_path: Path,
    resolution: float = 0.02,
    yaw_deg: float = 0.0,
    pedestal_mode: str = 'cylinder',
) -> tuple[np.ndarray, np.ndarray]:
    """生成完整的场地外表面点云及基于法向的强度值（竖直面 100，水平/斜面 50）。"""
    if resolution <= 0:
        raise ValueError(f'resolution 必须大于 0，当前为 {resolution}')

    solids = parse_field_solids(sdf_path, pedestal_mode=pedestal_mode)
    kept_pts: list[np.ndarray] = []
    kept_nrm: list[np.ndarray] = []

    for idx, solid in enumerate(solids):
        if isinstance(solid, SdfBox):
            pts, nrm = sample_box_surfaces(solid, resolution)
        elif isinstance(solid, SdfCylinder):
            pts, nrm = sample_cylinder_surfaces(solid, resolution)
        else:
            pts, nrm = sample_polyline_surfaces(solid, resolution)
        pts_exposed, nrm_exposed = filter_exposed_points(idx, pts, nrm, solids)
        if pts_exposed.shape[0] > 0:
            kept_pts.append(pts_exposed)
            kept_nrm.append(nrm_exposed)

    all_pts = np.vstack(kept_pts)
    all_nrm = np.vstack(kept_nrm)

    if abs(yaw_deg) > 1e-9:
        rot_z = _rot_from_rpy(0.0, 0.0, math.radians(yaw_deg))
        all_pts = all_pts @ rot_z.T
        all_nrm = all_nrm @ rot_z.T

    # 竖直面（|n_z| < 0.5）赋值 100.0，水平/缓坡顶面赋值 50.0，方便强度可视化与筛选
    intensities = np.where(np.abs(all_nrm[:, 2]) < 0.5, 100.0, 50.0).astype(np.float32)
    return all_pts.astype(np.float32), intensities


def write_pcd(
    output_path: Path,
    points: np.ndarray,
    intensities: np.ndarray,
    fmt: str = 'binary',
    fields: str = 'xyzi',
) -> None:
    """按 PCL v0.7 标准写出 .pcd 文件（支持 binary/ascii 及 xyzi/xyz）。"""
    if fmt not in ('binary', 'ascii'):
        raise ValueError(f'不支持的 PCD 格式：{fmt}')
    if fields not in ('xyzi', 'xyz'):
        raise ValueError(f'不支持的 PCD 字段：{fields}')

    n = int(points.shape[0])
    if fields == 'xyzi':
        header_fields = 'x y z intensity'
        sizes = '4 4 4 4'
        types = 'F F F F'
        counts = '1 1 1 1'
        data = np.column_stack((points[:, 0], points[:, 1], points[:, 2], intensities)).astype('<f4', copy=False)
    else:
        header_fields = 'x y z'
        sizes = '4 4 4'
        types = 'F F F'
        counts = '1 1 1'
        data = points[:, :3].astype('<f4', copy=False)

    header = (
        '# .PCD v0.7 - Point Cloud Data file format\n'
        'VERSION 0.7\n'
        f'FIELDS {header_fields}\n'
        f'SIZE {sizes}\n'
        f'TYPE {types}\n'
        f'COUNT {counts}\n'
        f'WIDTH {n}\n'
        'HEIGHT 1\n'
        'VIEWPOINT 0 0 0 1 0 0 0\n'
        f'POINTS {n}\n'
        f'DATA {fmt}\n'
    )

    output_path.parent.mkdir(parents=True, exist_ok=True)
    with output_path.open('wb') as f:
        f.write(header.encode('ascii'))
        if fmt == 'binary':
            f.write(np.ascontiguousarray(data).tobytes())
        else:
            np_fmt = '%.5f %.5f %.5f %.1f' if fields == 'xyzi' else '%.5f %.5f %.5f'
            np.savetxt(f, data, fmt=np_fmt)


def build_parser() -> argparse.ArgumentParser:
    ws_dir = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description='从 nvwa_v3.sdf 生成标准场地 .pcd 点云图')
    parser.add_argument('--sdf', type=Path, default=ws_dir / 'worlds/nvwa_v3.sdf', help='输入 SDF 场地模型路径')
    parser.add_argument('-o', '--output', type=Path, default=ws_dir / 'maps/nvwa_v3_field.pcd', help='输出 .pcd 路径')
    parser.add_argument('--resolution', type=float, default=0.02, help='表面采点间距（m，默认 0.02）')
    parser.add_argument('--yaw-deg', type=float, default=0.0, help='绕场地中心 Z 轴旋转角度（度，默认 0.0）')
    parser.add_argument(
        '--pedestal-mode',
        choices=('cylinder', 'collision'),
        default='cylinder',
        help='精确采样模式：cylinder=光滑圆柱与精确 polyline 棱柱（默认），collision=全部使用原始碰撞盒',
    )
    parser.add_argument('--fields', choices=('xyzi', 'xyz'), default='xyzi', help='输出点云字段（默认 xyzi）')
    parser.add_argument('--format', choices=('binary', 'ascii'), default='binary', help='PCD 数据格式（默认 binary）')
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    sdf_path = args.sdf.expanduser().resolve()
    out_path = args.output.expanduser().resolve()
    pts, intensities = generate_field_pointcloud(
        sdf_path=sdf_path,
        resolution=args.resolution,
        yaw_deg=args.yaw_deg,
        pedestal_mode=args.pedestal_mode,
    )
    write_pcd(out_path, pts, intensities, fmt=args.format, fields=args.fields)

    mins = pts.min(axis=0)
    maxs = pts.max(axis=0)
    size_mb = out_path.stat().st_size / (1024.0 * 1024.0)
    print(f'[gen_field_pcd] 已生成：{out_path}', flush=True)
    print(
        f'[gen_field_pcd] 点数={pts.shape[0]}，分辨率={args.resolution:.3f} m，'
        f'yaw={args.yaw_deg:g}°，格式={args.format}/{args.fields}，大小={size_mb:.2f} MB',
        flush=True,
    )
    print(
        f'[gen_field_pcd] 范围 X=[{mins[0]:.3f}, {maxs[0]:.3f}], '
        f'Y=[{mins[1]:.3f}, {maxs[1]:.3f}], Z=[{mins[2]:.3f}, {maxs[2]:.3f}] m',
        flush=True,
    )
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
