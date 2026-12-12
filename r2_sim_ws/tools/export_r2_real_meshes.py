"""将 SolidWorks 导出的 R2 子零件 STL 批量清洗、对齐坐标系并导出为 Gazebo 分色轻量化二进制 STL。

坐标约定（严格右手刚体旋转，无镜像）：
- 原 SW 坐标系（mm）：主底盘 X ∈ [141.1, 683.1]（中心 412.10）、Y ∈ [40.2, 638.9]（中心 339.55）、轮底 Z0 = 24.25
- 仿真车体 base_link（m，原点在底盘主框中心、轮底行驶面 Z = 0）：
  - +X（车头）：干净无机构侧（原 -Y_sw，主框前沿 +0.299 m，干净横梁中心 +0.275 m）
  - -X（车尾）：两只外伸万向轮侧（原 +Y_sw，外探至 -0.379 m，轮底离地 +0.006 m）
  - +Y（车左）：R2 机械臂侧（原 +X_sw，宇树关节轴位于 (+0.00155, +0.2219, +0.31475) m）
  - -Y（车右）：地块夹爪侧（原 -X_sw，夹爪外探至 -0.408 m）
  - +Z（向上）：轮底行驶面竖直向上（四柱顶盖 +0.6934 m，底盘上层铝管顶面 +0.2574 m）
"""

from __future__ import annotations

import argparse
from pathlib import Path
import struct

import numpy as np
import open3d as o3d

CX_SW = 412.10
CY_SW = 339.55
Z0_SW = 24.25
# 宇树大臂关节旋转轴心（车体 base_link 坐标系，单位 m）
ARM_PIVOT_BODY = np.array([0.00155, 0.22190, 0.31475], dtype=np.float64)


def read_binary_stl_verts(path: Path) -> np.ndarray:
    """读取二进制 STL 顶点，返回 (3*N, 3) float64 数组（原 SW 毫米坐标）。"""
    data = path.read_bytes()
    if len(data) < 84:
        return np.empty((0, 3), dtype=np.float64)
    ntri = struct.unpack('<I', data[80:84])[0]
    if ntri == 0 or 84 + ntri * 50 != len(data):
        return np.empty((0, 3), dtype=np.float64)
    dtype = np.dtype([('n', '<f4', (3,)), ('v', '<f4', (3, 3)), ('a', '<u2')])
    arr = np.frombuffer(data, dtype=dtype, offset=84, count=ntri)
    return arr['v'].reshape(-1, 3).astype(np.float64)


def sw_to_body(verts_mm: np.ndarray) -> np.ndarray:
    """将 SW 毫米坐标按右手系旋转 +90° 并归零至车体 base_link（米）。"""
    x = -(verts_mm[:, 1] - CY_SW) / 1000.0
    y = +(verts_mm[:, 0] - CX_SW) / 1000.0
    z = +(verts_mm[:, 2] - Z0_SW) / 1000.0
    return np.column_stack((x, y, z))


def fold_arm_verts(verts_body: np.ndarray, fold_deg: float = 115.0) -> np.ndarray:
    """将机械臂动件绕车体 +X 轴旋转 fold_deg 度，向车体中央 (-Y/+Z) 折叠入 700 mm 检录框。"""
    rad = np.deg2rad(fold_deg)
    c, s = np.cos(rad), np.sin(rad)
    rel = verts_body - ARM_PIVOT_BODY
    ny = rel[:, 1] * c - rel[:, 2] * s
    nz = rel[:, 1] * s + rel[:, 2] * c
    out = rel.copy()
    out[:, 1] = ny
    out[:, 2] = nz
    return out + ARM_PIVOT_BODY


def write_binary_stl(path: Path, mesh: o3d.geometry.TriangleMesh) -> int:
    """将 Open3D 三角网格写为紧凑标准二进制 STL（含重算面法线）。"""
    mesh.compute_triangle_normals()
    verts = np.asarray(mesh.vertices, dtype=np.float32)
    tris = np.asarray(mesh.triangles, dtype=np.int32)
    norms = np.asarray(mesh.triangle_normals, dtype=np.float32)
    ntri = len(tris)
    header = f'R2 Real Gazebo Mesh ({path.stem}) - meters'.encode('ascii', errors='ignore')[:80].ljust(80, b'\x00')
    dtype = np.dtype([('n', '<f4', (3,)), ('v', '<f4', (3, 3)), ('a', '<u2')])
    buf = np.zeros(ntri, dtype=dtype)
    buf['n'] = norms
    buf['v'] = verts[tris]
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('wb') as f:
        f.write(header)
        f.write(struct.pack('<I', ntri))
        f.write(buf.tobytes())
    return ntri


def build_simplified(verts_list: list[np.ndarray], voxel_m: float, min_area: float) -> o3d.geometry.TriangleMesh:
    """合并同组零件并用体素聚类抽稀，保留清晰轮廓同时兼顾 Gazebo OGRE2 帧率。"""
    verts = np.vstack(verts_list)
    tris = np.arange(len(verts), dtype=np.int32).reshape(-1, 3)
    mesh = o3d.geometry.TriangleMesh()
    mesh.vertices = o3d.utility.Vector3dVector(verts)
    mesh.triangles = o3d.utility.Vector3iVector(tris)
    simp = mesh.simplify_vertex_clustering(
        voxel_size=voxel_m,
        contraction=o3d.geometry.SimplificationContraction.Average,
    )
    simp.remove_degenerate_triangles()
    simp.remove_duplicated_triangles()
    simp.remove_unreferenced_vertices()
    v2 = np.asarray(simp.vertices)
    t2 = np.asarray(simp.triangles)
    if len(t2) > 0:
        e1 = v2[t2[:, 1]] - v2[t2[:, 0]]
        e2 = v2[t2[:, 2]] - v2[t2[:, 0]]
        area = 0.5 * np.linalg.norm(np.cross(e1, e2), axis=1)
        t2 = t2[area > min_area]
        simp.triangles = o3d.utility.Vector3iVector(t2)
        simp.remove_unreferenced_vertices()
    return simp


def main() -> None:
    parser = argparse.ArgumentParser(description='导出 R2 真实分色轻量化 Gazebo STL 网格')
    parser.add_argument('--src', type=Path, default=Path(r'D:\codex_workspace\rc\江海彬'))
    parser.add_argument(
        '--dst',
        type=Path,
        default=Path(__file__).resolve().parents[1] / 'models/r2_real/meshes',
    )
    args = parser.parse_args()

    stls = sorted({str(p).lower(): p for p in list(args.src.rglob('*.STL')) + list(args.src.rglob('*.stl'))}.values())
    if not stls:
        raise FileNotFoundError(f'在 {args.src} 下未找到任何 STL 文件')

    buckets: dict[str, list[np.ndarray]] = {}
    skipped_outlier = 0
    skipped_small = 0

    for p in stls:
        v_mm = read_binary_stl_verts(p)
        if len(v_mm) == 0:
            continue
        vb = sw_to_body(v_mm)
        mn, mx = vb.min(axis=0), vb.max(axis=0)
        sz = mx - mn
        ctr = 0.5 * (mn + mx)

        # 过滤 SW 装配体车外悬浮多余散件（原 SW X≈60, Y≈730 -> body X < -0.32, Y < -0.29）
        if ctr[0] < -0.32 and ctr[1] < -0.29:
            skipped_outlier += 1
            continue
        # 过滤小于 10 mm 的细碎螺丝/垫片，避免无意义的三角面堆积
        if sz.max() < 0.010:
            skipped_small += 1
            continue

        name = p.name
        if 'R2机械臂.STEP-1' in name:
            if any(k in name for k in ('关节电机固定', '宇树关节电机', '交叉滚子轴承固定', '大臂关节垫片')):
                group = 'arm_base'
            else:
                group = 'arm_open'
        elif '地块夹爪' in name or '夹爪' in name:
            group = 'claw'
            # 同步拆出 r2_real_3d 可动夹爪分件（不影响旧版整体 claw.stl）
            if '地块夹爪.STEP-1' in name:
                # 注意前导空格避免误匹配父装配体前缀 "地块夹爪.STEP-1"
                moving_keys = (' 夹爪.STEP-', 'M3X80铝柱', '夹爪连接板', '齿条3', '桥架螺母.STEP-3',
                               '桥架螺母.STEP-4', '桥架螺母.STEP-5', '桥架螺母.STEP-6')
                if any(k in name for k in moving_keys):
                    sub = 'claw_finger_neg_x' if ctr[0] < 0.0 else 'claw_finger_pos_x'
                else:
                    sub = 'claw_base'
            else:
                sub = 'claw_frame'
            buckets.setdefault(sub, []).append(vb)
        elif '万向轮' in name or 'H型加固腿' in name:
            group = 'casters'
        elif '带滑车升降' in name or '下层固定滑车' in name:
            group = 'pillars'
        else:
            group = 'chassis'
        buckets.setdefault(group, []).append(vb)

    # 生成折叠态大臂组
    buckets['arm_folded'] = [fold_arm_verts(v, fold_deg=115.0) for v in buckets['arm_open']]

    # Gazebo 视觉渲染抽稀参数（约 6–10 mm 精度，肉眼清晰锐利，总文件约 1.5–2.5 MB）
    plan = {
        'chassis':           (0.010, 1.5e-5),
        'pillars':           (0.011, 1.5e-5),
        'claw':              (0.008, 1.0e-5),
        'claw_frame':        (0.008, 1.0e-5),
        'claw_base':         (0.007, 1.0e-5),
        'claw_finger_neg_x': (0.006, 1.0e-5),
        'claw_finger_pos_x': (0.006, 1.0e-5),
        'arm_base':          (0.008, 1.0e-5),
        'arm_open':          (0.007, 1.0e-5),
        'arm_folded':        (0.007, 1.0e-5),
        'casters':           (0.007, 1.0e-5),
    }

    print(f'输入零件: {len(stls)} 个（跳过车外散件 {skipped_outlier} 个、碎螺丝 {skipped_small} 个）')
    total_tris = 0
    total_bytes = 0
    for g, (vx, min_area) in plan.items():
        mesh = build_simplified(buckets[g], vx, min_area)
        out_path = args.dst / f'{g}.stl'
        ntri = write_binary_stl(out_path, mesh)
        fsize = out_path.stat().st_size
        v = np.asarray(mesh.vertices)
        total_tris += ntri
        total_bytes += fsize
        print(
            f'  {g:<11} | tris={ntri:6d} | {fsize/1024:6.1f} KB | '
            f'X:[{v[:,0].min():+.3f},{v[:,0].max():+.3f}] '
            f'Y:[{v[:,1].min():+.3f},{v[:,1].max():+.3f}] '
            f'Z:[{v[:,2].min():+.3f},{v[:,2].max():+.3f}] m'
        )
    print(f'导出完成：{args.dst}，合计 {total_tris:,} 三角面，{total_bytes/1024/1024:.2f} MB')


if __name__ == '__main__':
    main()
