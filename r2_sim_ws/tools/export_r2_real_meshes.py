"""将 SolidWorks 导出的 R2 子零件 STL 批量清洗、自动对齐坐标系并导出为 Gazebo 分色轻量化二进制 STL。

兼容两代装配体命名（旧版 `R2半成品 - ...STEP-1` 与新版 `总装 - R2底盘-1 ...`），
自动以四个主舵轮复用轮毂底面为行驶面 Z=0、以底盘主框前后左右铝管中点为水平原点 XY=0。

坐标约定（严格右手刚体旋转 +90°，无镜像）：
- 仿真车体 base_link（m，原点在底盘主框中心、主舵轮着地面 Z = 0）：
  - +X（车头）：干净无机构侧（原 -Y_sw，主框前沿 +0.2993 m，前铝管中心 +0.2893 m）
  - -X（车尾）：两只外伸万向轮侧（原 +Y_sw，外探至 -0.3793 m，轮底离地 +0.0059 m）
  - +Y（车左）：R2 机械臂侧（原 +X_sw，宇树肩关节轴约 (+0.002, +0.2218, +0.3145) m）
  - -Y（车右）：地块夹爪侧（原 -X_sw，夹爪外探至 -0.4080 m）
  - +Z（向上）：主舵轮着地面竖直向上（上层铝管顶面 +0.2574 m，四柱顶盖 +0.6934 m）

自动清洗项：
- 剔除机械自带的未更新雷达与旧支架（`mid-360` / `mid360`），由 SDF/launch 统一参数化控制；
- 剔除装配体参考天石样品（`SKY-1`）；
- 剔除中置第 5 腿的升降立柱、齿条、顶部限位、上下 5 号固定滑车及 3508 驱动电机传动件（2026-12-13 用户确认拆除中置升降腿与电机，仅保留底盘腹下的 85 全向支撑轮作被动辅助爬升支撑轮）；
- 剔除旧版车外悬浮散件与 `< 10 mm` 的细碎螺丝/垫片；
- 将底部 85 全向辅助爬升支撑轮单独导出为 `aux_leg.stl`，默认将轮底从 SW 下探态收平至 `+6.0 mm`
  （与后万向轮离地高度齐平，高度仅 `Z ∈ [+6, +91] mm`，完全位于底盘大玻纤板下方且不遮挡雷达）。
"""

from __future__ import annotations

import argparse
from pathlib import Path
import struct

import numpy as np
import open3d as o3d

# 回退默认基准（新版 stl2 将由铝管与舵轮轮毂自动精确标定覆盖）
DEFAULT_CX_SW = 412.10
DEFAULT_CY_SW = 341.35
DEFAULT_Z0_SW = 24.25
# 宇树大臂肩关节旋转轴心（车体 base_link 坐标系，单位 m）
ARM_PIVOT_BODY = np.array([0.00215, 0.22180, 0.31445], dtype=np.float64)
# 平地巡航态中置小辅助轮腿目标离地间隙（与后万向轮 +6.0 mm 对齐，避免穿地）
AUX_LEG_TARGET_CLEARANCE_M = 0.006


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


def detect_sw_origin(stls: list[Path]) -> tuple[float, float, float]:
    """根据四舵轮轮毂最低点与底盘主框前后/左右铝管自动标定 SW 坐标原点 (cx, cy, z0) mm。"""
    wheel_z_mins: list[float] = []
    frame_xs: list[tuple[float, float]] = []
    frame_ys: list[tuple[float, float]] = []
    for p in stls:
        name = p.name
        if '复用轮毂' in name:
            v = read_binary_stl_verts(p)
            if len(v):
                wheel_z_mins.append(float(v[:, 2].min()))
        elif '底盘左铝管' in name or '上层左铝管' in name:
            v = read_binary_stl_verts(p)
            if len(v):
                frame_xs.append((float(v[:, 0].min()), float(v[:, 0].max())))
        elif '底盘前铝管' in name or '上层前铝管' in name:
            v = read_binary_stl_verts(p)
            if len(v):
                frame_ys.append((float(v[:, 1].min()), float(v[:, 1].max())))

    z0 = min(wheel_z_mins) if wheel_z_mins else DEFAULT_Z0_SW
    cx = 0.5 * (min(a for a, _ in frame_xs) + max(b for _, b in frame_xs)) if frame_xs else DEFAULT_CX_SW
    cy = 0.5 * (min(a for a, _ in frame_ys) + max(b for _, b in frame_ys)) if frame_ys else DEFAULT_CY_SW
    return cx, cy, z0


def sw_to_body(verts_mm: np.ndarray, cx_sw: float, cy_sw: float, z0_sw: float) -> np.ndarray:
    """将 SW 毫米坐标按右手系旋转 +90° 并归零至车体 base_link（米）。"""
    x = -(verts_mm[:, 1] - cy_sw) / 1000.0
    y = +(verts_mm[:, 0] - cx_sw) / 1000.0
    z = +(verts_mm[:, 2] - z0_sw) / 1000.0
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
    parser.add_argument('--src', type=Path, default=Path(r'C:\Users\J\Downloads\stl2\stl2'))
    parser.add_argument(
        '--dst',
        type=Path,
        default=Path(__file__).resolve().parents[1] / 'models/r2_real/meshes',
    )
    parser.add_argument(
        '--keep-aux-leg-raw-z',
        action='store_true',
        help='保留小辅助轮腿在原 SW 中的下探 Z 高度（默认自动收平至离地 +6 mm 避免平地穿地）',
    )
    args = parser.parse_args()

    stls = sorted({str(p).lower(): p for p in list(args.src.rglob('*.STL')) + list(args.src.rglob('*.stl'))}.values())
    if not stls:
        raise FileNotFoundError(f'在 {args.src} 下未找到任何 STL 文件')

    cx_sw, cy_sw, z0_sw = detect_sw_origin(stls)
    print(f'自动标定 SW 原点：CX={cx_sw:.2f} mm, CY={cy_sw:.2f} mm, 轮底 Z0={z0_sw:.2f} mm')

    buckets: dict[str, list[np.ndarray]] = {}
    skipped_lidar = 0
    skipped_sky = 0
    skipped_aux_drive = 0
    skipped_outlier = 0
    skipped_small = 0

    aux_drive_root_keys = (
        '3508电机-1', '10x20x13涨紧套', '滑车升降圆柱齿轮',
        '滑车旁3508固定板', '滑车驱动3508固定打印件', '远侧3508固定板',
    )
    aux_column_keys = ('滑车铝管', '滑车齿条', '顶部限位')

    arm_base_keys = (
        '关节电机固定', '宇树关节电机', '交叉滚子轴承固定', '大臂关节垫片',
        '交叉滚子垫片SLDPRT', '交叉滚子轴承(真)-1', '交叉滚子外圈垫片-1',
        '交叉滚子轴承(真).STEP-1', '交叉滚子外圈垫片.STEP-1',
    )
    claw_moving_keys = (
        ' 夹爪-', ' 夹爪.STEP-', 'M3X80铝柱', '夹爪连接板', '齿条3',
        '桥架螺母-3', '桥架螺母-4', '桥架螺母-5', '桥架螺母-6',
        '桥架螺母.STEP-3', '桥架螺母.STEP-4', '桥架螺母.STEP-5', '桥架螺母.STEP-6',
    )

    for p in stls:
        name = p.name
        low_name = name.lower()

        # 1. 剔除机械自带的未更新雷达与旧支架打印件（雷达由 SDF/launch 参数化统一管理）
        if 'mid-360' in low_name or 'mid360' in low_name:
            skipped_lidar += 1
            continue
        # 2. 剔除机械臂末端夹持演示用的参考天石块 SKY-1.STL
        if 'sky-1' in low_name or name.endswith('SKY.STL'):
            skipped_sky += 1
            continue
        # 2b. 按 2026-12-13 用户确认：剔除中置第 5 腿的立柱/齿条/限位、上下 5 号固定滑车及 3508 驱动电机传动件
        #     （仅保留底部 85 全向支撑轮与固定座作为被动辅助爬升支撑轮；四根主升降腿均含“带滑车升降”不受影响）
        if (
            '上层固定滑车-5' in name
            or '下层固定滑车第二版-5' in name
            or ('带滑车升降' not in name and any(k in name for k in aux_drive_root_keys))
            or ('小辅助轮腿' in name and any(k in name for k in aux_column_keys))
        ):
            skipped_aux_drive += 1
            continue

        v_mm = read_binary_stl_verts(p)
        if len(v_mm) == 0:
            continue
        vb = sw_to_body(v_mm, cx_sw, cy_sw, z0_sw)
        mn, mx = vb.min(axis=0), vb.max(axis=0)
        sz = mx - mn
        ctr = 0.5 * (mn + mx)

        # 3. 过滤旧版车外悬浮多余散件
        if ctr[0] < -0.32 and ctr[1] < -0.29:
            skipped_outlier += 1
            continue
        # 4. 过滤小于 10 mm 的细碎螺丝/垫片
        if sz.max() < 0.010:
            skipped_small += 1
            continue

        if 'R2机械臂' in name:
            if any(k in name for k in arm_base_keys):
                group = 'arm_base'
            else:
                group = 'arm_open'
        elif '机械臂辅助固定' in name:
            group = 'arm_base'
        elif '小辅助轮腿' in name:
            group = 'aux_leg'
        elif '地块夹爪' in name or '夹爪' in name:
            group = 'claw'
            # 同步拆出 r2_real_3d 可动夹爪分件（不影响旧版整体 claw.stl）
            if '地块夹爪' in name:
                if '定位件-' in name or '定位件.' in name:
                    # 嵌于底盘铝管的静态定位块不随夹爪升降，归入 claw_frame 保持物理合理与向后兼容
                    sub = 'claw_frame'
                elif any(k in name for k in claw_moving_keys):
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
            if '下层固定滑车' in name:
                buckets.setdefault('pillars_fixed', []).append(vb)
            else:
                sx = 'f' if ctr[0] >= 0.0 else 'r'
                sy = 'l' if ctr[1] >= 0.0 else 'r'
                buckets.setdefault(f'leg_{sx}{sy}', []).append(vb)
        else:
            group = 'chassis'
        buckets.setdefault(group, []).append(vb)

    # 底盘腹下 85 全向辅助爬升支撑轮默认收平至离地 +6.0 mm，避免平地巡航视觉穿地
    if 'aux_leg' in buckets and not args.keep_aux_leg_raw_z:
        aux_min_z = min(float(v[:, 2].min()) for v in buckets['aux_leg'])
        dz = AUX_LEG_TARGET_CLEARANCE_M - aux_min_z
        if abs(dz) > 1e-4:
            print(f'底部辅助爬升支撑轮原轮底 Z={aux_min_z*1000:+.1f} mm → 自动上收 {dz*1000:+.1f} mm 至 +{AUX_LEG_TARGET_CLEARANCE_M*1000:.1f} mm 齐平后万向轮')
            buckets['aux_leg'] = [v + np.array([0.0, 0.0, dz]) for v in buckets['aux_leg']]

    # 生成折叠态大臂组
    buckets['arm_folded'] = [fold_arm_verts(v, fold_deg=115.0) for v in buckets['arm_open']]

    # Gazebo 视觉渲染抽稀参数（兼顾轮廓锐利度与 OGRE2 帧率）
    plan = {
        'chassis':           (0.010, 1.5e-5),
        'pillars':           (0.011, 1.5e-5),
        'pillars_fixed':     (0.009, 1.0e-5),
        'leg_fl':            (0.010, 1.5e-5),
        'leg_fr':            (0.010, 1.5e-5),
        'leg_rl':            (0.010, 1.5e-5),
        'leg_rr':            (0.010, 1.5e-5),
        'aux_leg':           (0.007, 1.0e-5),
        'claw':              (0.008, 1.0e-5),
        'claw_frame':        (0.006, 0.5e-5),
        'claw_base':         (0.007, 1.0e-5),
        'claw_finger_neg_x': (0.006, 1.0e-5),
        'claw_finger_pos_x': (0.006, 1.0e-5),
        'arm_base':          (0.008, 1.0e-5),
        'arm_open':          (0.007, 1.0e-5),
        'arm_folded':        (0.007, 1.0e-5),
        'casters':           (0.007, 1.0e-5),
    }

    print(
        f'输入零件: {len(stls)} 个（剔除旧雷达/支架 {skipped_lidar} 个、参考天石 {skipped_sky} 个、'
        f'中置辅助腿立柱与电机滑车 {skipped_aux_drive} 个、车外散件 {skipped_outlier} 个、碎螺丝 {skipped_small} 个）'
    )
    total_tris = 0
    total_bytes = 0
    for g, (vx, min_area) in plan.items():
        if g not in buckets or not buckets[g]:
            print(f'  [跳过空分组] {g}')
            continue
        mesh = build_simplified(buckets[g], vx, min_area)
        out_path = args.dst / f'{g}.stl'
        ntri = write_binary_stl(out_path, mesh)
        fsize = out_path.stat().st_size
        v = np.asarray(mesh.vertices)
        total_tris += ntri
        total_bytes += fsize
        print(
            f'  {g:<18} | tris={ntri:6d} | {fsize/1024:6.1f} KB | '
            f'X:[{v[:,0].min():+.3f},{v[:,0].max():+.3f}] '
            f'Y:[{v[:,1].min():+.3f},{v[:,1].max():+.3f}] '
            f'Z:[{v[:,2].min():+.3f},{v[:,2].max():+.3f}] m'
        )
    print(f'导出完成：{args.dst}，合计 {total_tris:,} 三角面，{total_bytes/1024/1024:.2f} MB')


if __name__ == '__main__':
    main()
