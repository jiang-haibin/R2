"""用场地 SDF 和 MID-360 扫描图案评估安装高度。长度为米，车轴为前、左、上。"""

import argparse
import csv
import hashlib
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import open3d as o3d
from scipy.spatial.transform import Rotation


WORKSPACE = Path(__file__).resolve().parents[1]
PATTERN_SHA256 = 'aa486c66092af45eab59fccb1119421470ba01981434b75d04367dd374576553'
HEIGHTS_CM = (10, 12, 15, 18, 20, 22, 25, 30, 35, 40, 41, 42, 43, 44, 45, 46,
              47, 48, 49, 50, 51, 55, 60, 65, 70, 75, 80, 90, 100)
PHASES = (0, 3, 5, 10, 13, 15, 20, 23, 25, 30, 33, 35)
BODY_SIDE = 0.65
MARGIN = 0.03
VOXEL = 0.05


def pose_matrix(element):
    xyz_rpy = np.fromstring(element.findtext('pose', '0 0 0 0 0 0'), sep=' ')
    matrix = np.eye(4)
    matrix[:3, :3] = Rotation.from_euler('xyz', xyz_rpy[3:]).as_matrix()
    matrix[:3, 3] = xyz_rpy[:3]
    return matrix


def load_field():
    """仅读 collision，六个交叉盒共用一个柱基标签。"""
    model = ET.parse(WORKSPACE / 'worlds/nvwa_v3.sdf').find('.//model')
    scene = o3d.t.geometry.RaycastingScene(nthreads=4)
    centers, ramp_top, ramp_up = [], None, None
    for link in model.findall('link'):
        link_pose = pose_matrix(model) @ pose_matrix(link)
        for collision in link.findall('collision'):
            size = np.fromstring(collision.findtext('geometry/box/size'), sep=' ')
            matrix = link_pose @ pose_matrix(collision)
            mesh = o3d.geometry.TriangleMesh.create_box(*size)
            mesh.translate(-size / 2).transform(matrix)
            ident = scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))
            assert ident == len(centers)
            name = link.get('name')
            centers.append(matrix[:2, 3] if name.endswith('pedestal') else [np.nan, np.nan])
            if name == 'ramp_west':
                ramp_up = matrix[:3, 2]
                ramp_top = matrix[:3, 3] + size[2] / 2 * ramp_up
    return scene, np.asarray(centers), ramp_top, ramp_up


def load_scans(path, phases, ideal, pitch_deg=10.):
    if hashlib.sha256(path.read_bytes()).hexdigest() != PATTERN_SHA256:
        raise ValueError('CSV 与本项目固定的 MID-360 扫描图案不一致')
    angles = np.loadtxt(path, delimiter=',', skiprows=1, usecols=(1, 2))
    model = ET.parse(WORKSPACE / 'models/mid360.sdf').find('.//plugin[csv_file_name]')
    samples, stride = int(model.findtext('samples')), int(model.findtext('downsample'))
    scans = []
    # 车轴为前、左、上。绕 +Y 转动使正前方射线向下，裁切盒仍在车体系内。
    pitch = Rotation.from_euler('y', pitch_deg, degrees=True).as_matrix()
    for phase in phases:
        azimuth, zenith = np.deg2rad(angles[phase*samples:(phase+1)*samples:stride]).T
        local = np.column_stack((np.sin(zenith) * np.cos(azimuth),
                                 np.sin(zenith) * np.sin(azimuth), np.cos(zenith)))
        rng = np.random.default_rng(int(model.findtext('noise_seed')) + phase)
        noise = rng.normal(0, 0 if ideal else float(model.findtext('range_noise_stddev')), len(local))
        drop = rng.random(len(local)) < (0 if ideal else float(model.findtext('dropout_rate')))
        scans.append((phase, local @ pitch.T, noise, drop))
    return scans, float(model.findtext('min_range')), float(model.findtext('max_range'))


def poses(ramp_top, ramp_up):
    """轮下支承中心是车体系原点。坡面上沿局部法线量安装高度。"""
    poses_flat = [('ground', -4.35, -5.15, 0, 0), ('ground', -4.60, 1.40, 0, 45),
                  ('L1', -2.20, 0.50, .60, 0), ('L1', -.85, -2.25, .60, 45),
                  ('L2', -1.00, .80, .90, 0), ('L2', -.80, -.80, .90, 45)]
    up = np.array([0., 0., 1.])
    extra = [('ground', -4.68, -1.72, 0, 20), ('ground', -2.55, -4.55, 0, 37),
             ('ground', -1.55, 4.58, 0, 68), ('L1', -2.25, -1.20, .60, 18),
             ('L1', -.80, 2.24, .60, 38), ('L1', -2.25, 1.86, .60, 71),
             ('L2', -.65, .57, .90, 17), ('L2', -.94, -.18, .90, 36),
             ('L2', -.51, -.93, .90, 68)]
    for group, entries in (('baseline', poses_flat), ('extra', extra)):
        for zone, x, y, z, start in entries:
            for yaw in range(start, 360, 90):
                yield group, zone, np.array([x, y, z]), yaw, up
    for y in (.0, 1.9):
        x = -3.50
        z = ramp_top[2] - np.dot(ramp_up[:2], [x-ramp_top[0], y-ramp_top[1]]) / ramp_up[2]
        for yaw in (90, 270):
            yield 'baseline', 'ramp', np.array([x, y, z]), yaw, ramp_up
    # 贴柱独立压力测试。模型柱基朝 -X 的最外表面位于 x=-0.1304 m。
    for gap_cm in (1, 5):
        x = -(.1304 + BODY_SIDE/2 + gap_cm/100)
        yield 'stress', f'gap{gap_cm}cm', np.array([x, 0., .90]), 0, up


def crop_mask(points_base, body_side):
    # 世界中的坡度、台面高程均不进入该判定。底面上移 2 cm 以保护轮下支承面。
    low = [-body_side/2 - MARGIN, -body_side/2 - MARGIN, .02]
    high = [body_side/2 + MARGIN, body_side/2 + MARGIN, body_side + MARGIN]
    return np.all((points_base >= low) & (points_base <= high), axis=1)


def voxel_indices(points):
    cells = np.floor(points / VOXEL).astype(np.int32)
    return np.unique(cells, axis=0, return_index=True)[1]


def plate_shadow(directions_base, ranges, clearance):
    """遮挡敏感性对照。光心下方一整块方板先于场地被击中时，后方没有回波。"""
    t = np.full(len(ranges), np.inf)
    down = directions_base[:, 2] < 0
    t[down] = -clearance / directions_base[down, 2]
    before = t < ranges
    covered = np.zeros(len(t), dtype=bool)
    covered[before] = np.max(np.abs(t[before, None] * directions_base[before, :2]), axis=1) <= BODY_SIDE/2
    return covered


def cast(scene, origin, directions):
    rays = np.empty((len(directions), 6), np.float32)
    rays[:, :3], rays[:, 3:] = origin, directions
    hits = scene.cast_rays(o3d.core.Tensor.from_numpy(rays), nthreads=4)
    return (hits['t_hit'].numpy().astype(float), hits['geometry_ids'].numpy(),
            hits['primitive_normals'].numpy().astype(float))


def rotation_z(yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])


def register_scan(scene, centers, rays_level, ranges, lever_level, ground_z, initial):
    """以试探位姿重新向地图发射射线，用可见面的点面残差求解 x/y/yaw。"""
    estimate = np.array(initial, dtype=float)
    if not len(ranges):
        return estimate
    for _ in range(12):
        rot = rotation_z(estimate[2])
        directions = rays_level @ rot.T
        lever = rot @ lever_level
        origin = np.r_[estimate[:2], ground_z] + lever
        expected, ids, normals = cast(scene, origin, directions)
        good = np.abs(expected - ranges) < .60
        normals = normals[good]
        rel = lever + ranges[good, None] * directions[good]
        predicted = origin + expected[good, None] * directions[good]
        # 柱基按真实圆柱的径向法线配准，防止用碰撞盒棱角虚增航向约束。
        center = centers[ids[good]]
        side = np.isfinite(center[:, 0]) & (np.abs(normals[:, 2]) < .1)
        radial = predicted[side, :2] - center[side]
        normals[side, :2] = radial / np.maximum(np.linalg.norm(radial, axis=1, keepdims=True), 1e-9)
        normals[side, 2] = 0.
        residual = (ranges[good] - expected[good]) * np.sum(directions[good] * normals, axis=1)
        keep = (np.abs(residual) < .25) & (np.linalg.norm(normals[:, :2], axis=1) > .1)
        if keep.sum() < 3:
            break
        xy, n, residual = rel[keep, :2], normals[keep, :2], residual[keep]
        jac = np.column_stack((n, xy[:, 0]*n[:, 1] - xy[:, 1]*n[:, 0]))
        weights = np.sqrt(np.minimum(1., .04 / np.maximum(np.abs(residual), 1e-9)))
        step = np.linalg.lstsq(jac * weights[:, None], -residual * weights, rcond=1e-4)[0]
        step /= max(1., np.linalg.norm(step[:2]) / .20, abs(step[2]) / np.deg2rad(8))
        estimate += step
        if np.linalg.norm(step) < .0001:
            break
    return estimate


def evaluate(scene, centers, anchor, yaw, up, height, scan, limits, do_match, plate_cm=None):
    _, directions_base, noise, drop = scan
    forward = np.array([np.cos(yaw), np.sin(yaw), 0.])
    forward[2] = -np.dot(up[:2], forward[:2]) / up[2]
    forward /= np.linalg.norm(forward)
    body = np.column_stack((forward, np.cross(up, forward), up))
    offset = np.array([0., 0., height])
    origin = anchor + body @ offset
    directions_world = directions_base @ body.T
    ranges, ids, normals = cast(scene, origin, directions_world)
    measured = ranges + noise
    # 先取最近表面，再检查仿真量程、定位盲区和三维裁切。裁掉首回波后不重发射线。
    valid = (~drop & (ranges >= limits[0]) & (ranges <= limits[1]) &
             (measured >= .15) & (measured < limits[1]))
    if plate_cm is not None:
        # 不透明盖板先击中时，后方场地点不进入裁切或地图配准。
        valid &= ~plate_shadow(directions_base, ranges, plate_cm / 100)
    directions_base, measured = directions_base[valid], measured[valid]
    points_base = offset + measured[:, None] * directions_base
    cut = crop_mask(points_base, BODY_SIDE)
    vertical = np.abs(normals[valid, 2]) <= np.sin(np.deg2rad(10))
    pillar = np.isfinite(centers[ids[valid], 0])
    straight = vertical & ~pillar & ~cut
    inside_xy = np.max(np.abs(points_base[:, :2]), axis=1) <= BODY_SIDE/2 + MARGIN
    row = dict(raw=len(measured), cut_xy=inside_xy.sum(), cut60=crop_mask(points_base, .60).sum(), cut65=cut.sum(),
               cut68=crop_mask(points_base, .68).sum(), kept=(~cut).sum(),
               vertical=(vertical & ~cut).sum(), straight=straight.sum(),
               straight_voxels=len(voxel_indices(points_base[straight])),
               pillar_side_raw=(pillar & vertical).sum(), pillar_side_kept=(pillar & vertical & ~cut).sum(),
               trials=0, passed=0, worst_xy_m='', worst_yaw_deg='')
    for clearance_cm in (5, 12):
        value = ''
        if height >= clearance_cm / 100:
            shadow = plate_shadow(directions_base, ranges[valid], clearance_cm / 100)
            value = (straight & ~shadow).sum()
        row[f'straight_plate{clearance_cm}'] = value
    if do_match:
        chosen = np.flatnonzero(~cut)[voxel_indices(points_base[~cut])]
        tilt = rotation_z(-yaw) @ body
        rays_level = directions_base[chosen] @ tilt.T
        lever_level = tilt @ offset
        errors = []
        for dx, dy in ((.10, 0), (-.10, 0), (0, .10), (0, -.10)):
            for dyaw in (-5, 5):
                initial = (anchor[0]+dx, anchor[1]+dy, yaw+np.deg2rad(dyaw))
                est = register_scan(scene, centers, rays_level, measured[chosen], lever_level,
                                    anchor[2], initial)
                yaw_error = abs(np.rad2deg(np.arctan2(np.sin(est[2]-yaw), np.cos(est[2]-yaw))))
                errors.append((np.linalg.norm(est[:2] - anchor[:2]), yaw_error))
        errors = np.array(errors)
        row.update(trials=len(errors), passed=((errors[:, 0] <= .03) & (errors[:, 1] <= 2)).sum(),
                   worst_xy_m=round(errors[:, 0].max(), 5), worst_yaw_deg=round(errors[:, 1].max(), 4))
    return row


def plot_results(result_path, image_path, reference_path=None, plate_cm=None):
    """按每个姿态等权汇总。贴柱压力测试只看误裁，不纳入常规位置排名。"""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    import pandas as pd

    tables = [pd.read_csv(result_path)]
    if reference_path is not None:
        tables.append(pd.read_csv(reference_path))
    for table in tables:
        if 'pitch_deg' not in table:
            table['pitch_deg'] = 10.  # 首次留存的 10° 数据早于角度字段。
    regular = pd.concat(tables, ignore_index=True).query("group != 'stress'")
    if 'plate_cm' not in regular:
        regular['plate_cm'] = np.nan
    if plate_cm is None and regular.plate_cm.notna().all():
        if regular.plate_cm.nunique() != 1:
            raise ValueError('绘图时应选定一种盖板净空')
        plate_cm = regular.plate_cm.iloc[0]
    regular = regular[regular.plate_cm.isna() if plate_cm is None else regular.plate_cm == plate_cm]
    if regular.empty:
        raise ValueError('没有对应盖板净空的常规姿态记录')
    plate_label = '光窗外露' if plate_cm is None else f'盖板净空 {plate_cm:g} cm'
    angles = sorted(regular.pitch_deg.unique())
    pose_keys = ['zone', 'x_m', 'y_m', 'yaw_deg']
    regular = regular.drop_duplicates(['pitch_deg', 'height_cm', *pose_keys, 'phase'])
    plt.rcParams.update({'font.sans-serif': ['Microsoft YaHei', 'Noto Sans CJK SC', 'DejaVu Sans'],
                         'axes.unicode_minus': False, 'font.size': 10, 'axes.spines.top': False,
                         'axes.spines.right': False, 'axes.edgecolor': '#aab4ba', 'text.color': '#20323b',
                         'axes.labelcolor': '#344953', 'xtick.color': '#40545e', 'ytick.color': '#40545e'})
    fig, (left, right) = plt.subplots(1, 2, figsize=(10.5, 4.25))
    fig.subplots_adjust(left=.075, right=.98, bottom=.22, top=.76, wspace=.28)
    title = 'MID-360 安装高度与场地定位' if len(angles) == 1 else 'MID-360 前倾角、安装高度与场地定位'
    fig.suptitle(title, x=.075, y=.96, ha='left', fontsize=18, weight='bold')
    left.set_title('最弱姿态保留的固定直立面', loc='left', fontsize=12)
    left.set_ylabel('柱基以外的 5 cm 体素数 / 帧')
    right.set_title('局部地图配准通过率', loc='left', fontsize=12)
    colors = ('#176d72', '#b85b20', '#685898', '#497b39')
    for i, pitch in enumerate(angles):
        data = regular[regular.pitch_deg == pitch]
        color, label = colors[i % len(colors)], f'{pitch:g}°'
        per_pose = data.groupby(['height_cm', *pose_keys]).straight_voxels.mean()
        weakest = per_pose.groupby('height_cm').min()
        left.plot(weakest.index, weakest, color=color, label=label, marker='o', markersize=2.5)
        curves = [(label, data, color)]
        if len(angles) == 1:
            best = weakest.idxmax()
            left.scatter([best], [weakest.loc[best]], color='#a84924', s=38, zorder=3)
            left.annotate(f'{best} cm', (best, weakest.loc[best]), xytext=(9, -2),
                          textcoords='offset points', color='#953d1a', weight='bold')
            curves = [('全部姿态', data, color), ('L2 台面', data[data.zone == 'L2'], '#a84924')]
        for name, subset, line_color in curves:
            attempts = subset.groupby('height_cm')[['passed', 'trials']].sum().query('trials > 0')
            if not attempts.empty:
                right.plot(attempts.index, 100*attempts.passed / attempts.trials, color=line_color,
                           label=name, marker='o', markersize=2.5)
    if regular.trials.sum():
        right.legend(frameon=False, loc='lower left')
    else:
        right.text(.5, .5, '本轮只统计几何观测', ha='center', transform=right.transAxes)
        if len(angles) > 1:
            left.legend(frameon=False, loc='upper right')
    right.set_ylabel('通过率（%）')
    lower = 0
    if len(angles) > 1 and right.lines:
        lowest_rate = min(line.get_ydata().min() for line in right.lines)
        lower = max(0., 10 * np.floor((lowest_rate-2) / 10))
    right.set_ylim(lower, 105)
    for ax in (left, right):
        ax.set_xlabel('点云原点高出行驶面（cm）')
        ax.grid(axis='y', color='#e1e6e8', linewidth=.7)
        ax.set_axisbelow(True)
    pitch_text = ' / '.join(f'{v:g}°' for v in angles)
    count = len(regular[pose_keys].drop_duplicates())
    fig.text(.075, .04, f'雷达居中前倾 {pitch_text}  ·  {plate_label}  ·  65 cm 简化外廓  ·  {count} 个常规姿态  ·  三维裁切后统计',
             fontsize=9, color='#50656e')
    fig.savefig(image_path, dpi=175, facecolor='white')
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('pattern', type=Path, help='项目固定版本的 mid360-real-centr.csv')
    parser.add_argument('output', type=Path, help='逐帧结果 CSV 路径')
    parser.add_argument('--heights-cm', type=int, nargs='+', default=HEIGHTS_CM)
    parser.add_argument('--pitch-deg', type=float, nargs='+', default=(10.,), help='雷达相对底盘的前倾角（度），可指定多档')
    parser.add_argument('--plate-cm', type=float, help='光心到 65 cm 方盖板的垂直净空（cm），影响可见点和配准')
    parser.add_argument('--phases', type=int, nargs='+', choices=range(40), default=PHASES)
    parser.add_argument('--match-phases', type=int, nargs='*', choices=range(40), default=(0, 13, 20, 33),
                        help='在指定图案帧上额外进行地图配准')
    parser.add_argument('--ideal', action='store_true', help='关闭距离噪声与丢点，供几何复核')
    parser.add_argument('--figure', type=Path, help='另外生成汇总图 PNG')
    parser.add_argument('--compare-with', type=Path, help='绘图时叠加此前的逐帧 CSV')
    args = parser.parse_args()
    if min(args.heights_cm) <= 0:
        parser.error('点云原点高度须高于行驶面')
    if not np.isfinite(args.pitch_deg).all():
        parser.error('前倾角须为有限数值')
    if args.plate_cm is not None and not 0 < args.plate_cm <= min(args.heights_cm):
        parser.error('盖板净空须为正，且板面须位于支承面或其上方')
    if args.compare_with is not None and args.figure is None:
        parser.error('--compare-with 需配合 --figure 使用')
    sources = {path.resolve() for path in (args.pattern, args.compare_with) if path is not None}
    outputs = [path.resolve() for path in (args.output, args.figure) if path is not None]
    if sources.intersection(outputs) or len(set(outputs)) != len(outputs):
        parser.error('图案、参考数据、结果和图像需使用各自的文件路径')
    scene, centers, ramp_top, ramp_up = load_field()
    scan_sets = [(pitch, *load_scans(args.pattern, args.phases, args.ideal, pitch)) for pitch in args.pitch_deg]
    with args.output.open('w', encoding='utf-8', newline='') as handle:
        writer = None
        for pitch, scans, rmin, rmax in scan_sets:
            for cm in args.heights_cm:
                for group, zone, anchor, yaw, up in poses(ramp_top, ramp_up):
                    for scan in scans:
                        phase = scan[0]
                        metrics = evaluate(scene, centers, anchor, np.deg2rad(yaw), up, cm/100,
                                           scan, (rmin, rmax), phase in args.match_phases and group != 'stress', args.plate_cm)
                        row = dict(height_cm=cm, group=group, zone=zone, x_m=anchor[0], y_m=anchor[1],
                                   z_m=round(anchor[2], 5), yaw_deg=yaw, phase=phase, **metrics,
                                   pitch_deg=pitch, plate_cm=args.plate_cm)
                        if writer is None:
                            writer = csv.DictWriter(handle, fieldnames=row.keys())
                            writer.writeheader()
                        writer.writerow(row)
                handle.flush()
                print(f'{pitch:g} deg / {cm} cm OK', flush=True)
    if args.figure is not None:
        plot_results(args.output, args.figure, args.compare_with, args.plate_cm)


if __name__ == '__main__':
    main()
