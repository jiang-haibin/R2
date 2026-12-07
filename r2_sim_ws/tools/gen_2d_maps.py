"""从 nvwa_v3.sdf 场地模型自动生成分层二维导航地图（PGM/YAML）与标称作业点表。

设计原则：
1. 单源几何真值：全部坐标与尺寸直接读取 worlds/nvwa_v3.sdf，避免手绘地图与仿真世界偏移。
2. 遵循 ROS map_server（trinary, negate: 0）坐标约定：
   - 像素 254 = 空闲（白），0 = 占用/禁行（黑），205 = 未知（灰）；
   - origin 为图像左下角对应的世界坐标 (x_min, y_min, 0.0)；
   - 栅格列号 col = floor((x - origin_x) / resolution)；
   - 自下而上行号 gy = floor((y - origin_y) / resolution)，图像行号 row = height - 1 - gy。
3. 高台悬崖负障碍保护：
   - l1_map：仅保留 L1 顶面自由区，台沿外侧与内缩安全带涂黑，且彻底封死坡道/传递区入口（满足进 L1 后不得回地面或伸入坡道的规则）；
   - l1_transfer_test_map：额外打通红/蓝方 1.00 m 传递区开口，仅用于仿真验证矩形足迹过窄口，不用于正式赛中巡航；
   - l2_map：仅保留 L2 3×3 m 顶面（扣除台沿安全带与中央圆柱基座）；
   - entry_map：打通地面 → 坡道 → 传递区 → L1 通道，坡道两侧悬崖涂黑，供后续带重力 3D 爬坡仿真使用。
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import yaml

# map_server trinary 模式像素定义（negate: 0）
FREE_PIXEL = 254
OCCUPIED_PIXEL = 0
UNKNOWN_PIXEL = 205


@dataclass(frozen=True)
class BoxLink:
    """SDF 中静态长方体链接的平面包络（单位：m，坐标系：场地 map）。"""

    name: str
    cx: float
    cy: float
    cz: float
    sx: float
    sy: float
    sz: float
    roll: float
    pitch: float
    yaw: float

    @property
    def x_min(self) -> float:
        return self.cx - self.sx * 0.5

    @property
    def x_max(self) -> float:
        return self.cx + self.sx * 0.5

    @property
    def y_min(self) -> float:
        return self.cy - self.sy * 0.5

    @property
    def y_max(self) -> float:
        return self.cy + self.sy * 0.5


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


def _rpy_from_rot(rot: np.ndarray) -> tuple[float, float, float]:
    """从 3x3 旋转矩阵反解外旋 XYZ (RPY)，与 SDF pose 约定一致。"""
    sp = max(-1.0, min(1.0, float(-rot[2, 0])))
    pitch = math.asin(sp)
    if abs(abs(sp) - 1.0) > 1e-9:
        roll = math.atan2(float(rot[2, 1]), float(rot[2, 2]))
        yaw = math.atan2(float(rot[1, 0]), float(rot[0, 0]))
    else:
        roll = 0.0
        yaw = math.atan2(float(-rot[0, 1]), float(rot[1, 1]))
    return roll, pitch, yaw


def _pose_matrix(element: ET.Element | None) -> np.ndarray:
    """读取元素内 <pose> 构造 4x4 齐次变换矩阵；缺失时返回单位阵。"""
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


def parse_sdf_boxes(sdf_path: Path) -> tuple[dict[str, BoxLink], dict[str, tuple[float, float, float]]]:
    """解析 nvwa_v3.sdf 中的静态 box 与 cylinder 链接（复合 link 与子元素 pose）。

    返回：
    - boxes: name -> BoxLink（优先取 collision 的 box，无 collision 时取 visual 的 box）
    - cylinders: name -> (cx, cy, radius)，取自 visual 圆柱定义
    """
    tree = ET.parse(sdf_path)
    root = tree.getroot()
    boxes: dict[str, BoxLink] = {}
    cylinders: dict[str, tuple[float, float, float]] = {}

    model = root.find('.//model[@name="competition_field"]')
    model_tf = _pose_matrix(model)
    for link in model.findall('link') if model is not None else []:
        name = link.attrib.get('name', '')
        if not name or link.find('pose') is None:
            continue
        link_tf = model_tf @ _pose_matrix(link)

        # 优先检测视觉圆柱（例如 l2_central_pedestal 和 ground_north_pedestal）
        cyl_radius_el = link.find('./visual/geometry/cylinder/radius')
        if cyl_radius_el is not None and cyl_radius_el.text:
            vis_tf = link_tf @ _pose_matrix(link.find('visual'))
            cylinders[name] = (float(vis_tf[0, 3]), float(vis_tf[1, 3]), float(cyl_radius_el.text.strip()))

        col_el = link.find('./collision')
        box_size_el = col_el.find('./geometry/box/size') if col_el is not None else None
        geom_owner = col_el
        if box_size_el is None:
            vis_el = link.find('./visual')
            box_size_el = vis_el.find('./geometry/box/size') if vis_el is not None else None
            geom_owner = vis_el
        if box_size_el is not None and box_size_el.text:
            box_tf = link_tf @ _pose_matrix(geom_owner)
            cx, cy, cz = (float(v) for v in box_tf[:3, 3])
            roll, pitch, yaw = _rpy_from_rot(box_tf[:3, :3])
            sx, sy, sz = (float(v) for v in box_size_el.text.strip().split())
            boxes[name] = BoxLink(name, cx, cy, cz, sx, sy, sz, roll, pitch, yaw)

    return boxes, cylinders


class GridCanvas:
    """二维占据栅格画布，封装世界坐标与 PGM 图像索引的精确换算。"""

    def __init__(self, x_min: float, x_max: float, y_min: float, y_max: float, resolution: float):
        if resolution <= 0:
            raise ValueError('分辨率必须为正数，单位 m/px')
        self.origin_x = float(x_min)
        self.origin_y = float(y_min)
        self.resolution = float(resolution)
        self.width = int(round((x_max - x_min) / resolution))
        self.height = int(round((y_max - y_min) / resolution))
        # 默认全部为禁行/占用，仅显式涂白确认可行驶的安全台面
        self.grid = np.full((self.height, self.width), OCCUPIED_PIXEL, dtype=np.uint8)

    def world_to_pixel(self, x: float, y: float) -> tuple[int, int]:
        """将世界坐标 (x, y) 转为 PGM 图像索引 (row, col)。"""
        col = math.floor((x - self.origin_x) / self.resolution)
        gy = math.floor((y - self.origin_y) / self.resolution)
        row = self.height - 1 - gy
        return row, col

    def pixel_to_world_center(self, row: int, col: int) -> tuple[float, float]:
        """将 PGM 图像索引 (row, col) 还原为该栅格中心的世界坐标 (x, y)。"""
        gy = self.height - 1 - row
        x = self.origin_x + (col + 0.5) * self.resolution
        y = self.origin_y + (gy + 0.5) * self.resolution
        return x, y

    def value_at_world(self, x: float, y: float) -> int:
        row, col = self.world_to_pixel(x, y)
        if not (0 <= row < self.height and 0 <= col < self.width):
            raise IndexError(f'世界点 ({x:.3f}, {y:.3f}) 超出地图边界')
        return int(self.grid[row, col])

    def paint_rect(self, x0: float, x1: float, y0: float, y1: float, value: int) -> None:
        """按面积覆盖给轴对齐矩形 [x0, x1] × [y0, y1] 涂色。"""
        lo_x, hi_x = min(x0, x1), max(x0, x1)
        lo_y, hi_y = min(y0, y1), max(y0, y1)
        if hi_x <= lo_x or hi_y <= lo_y:
            return
        # 栅格中心落在矩形内即覆盖，避免 1 像素方向偏移
        col_lo = max(0, math.ceil((lo_x - self.origin_x) / self.resolution - 0.5))
        col_hi = min(self.width - 1, math.floor((hi_x - self.origin_x) / self.resolution - 0.5))
        gy_lo = max(0, math.ceil((lo_y - self.origin_y) / self.resolution - 0.5))
        gy_hi = min(self.height - 1, math.floor((hi_y - self.origin_y) / self.resolution - 0.5))
        if col_lo > col_hi or gy_lo > gy_hi:
            return
        row_lo = self.height - 1 - gy_hi
        row_hi = self.height - 1 - gy_lo
        self.grid[row_lo:row_hi + 1, col_lo:col_hi + 1] = value

    def paint_circle(self, cx: float, cy: float, radius: float, value: int) -> None:
        """按圆心与半径给圆形障碍涂色。"""
        if radius <= 0:
            return
        xs = self.origin_x + (np.arange(self.width) + 0.5) * self.resolution
        ys = self.origin_y + (self.height - 1 - np.arange(self.height) + 0.5) * self.resolution
        dist2 = (xs[None, :] - cx) ** 2 + (ys[:, None] - cy) ** 2
        self.grid[dist2 <= radius ** 2] = value


def _ramp_horizontal_bounds(ramp: BoxLink) -> tuple[float, float, float, float]:
    """根据斜坡厚盒中心、厚度及绕 X 轴倾角 roll 计算其顶面的水平投影范围。"""
    # nvwa_v3.sdf 中坡道沿 Y 方向倾斜，顶面中心相对厚盒中心沿局部 +Z 偏移 sz/2，即 world_y += -(sz/2)*sin(roll)
    top_cy = ramp.cy - (ramp.sz * 0.5) * math.sin(ramp.roll)
    proj_y = ramp.sy * math.cos(ramp.roll)
    return ramp.x_min, ramp.x_max, top_cy - proj_y * 0.5, top_cy + proj_y * 0.5


def build_l1_map(
    boxes: dict[str, BoxLink],
    resolution: float = 0.02,
    edge_margin: float = 0.05,
    l2_margin: float = 0.03,
    include_transfer: bool = False,
) -> GridCanvas:
    """生成 L1 水平巡航二维占据图。

    - include_transfer=False（默认正式赛中用）：彻底封死西/东传递区与坡道口，满足进入 L1 后不得回地面/伸入坡道规则；
    - include_transfer=True（窄口专项仿真用）：打通 1.00 m 传递区开口与 transfer_west/east，测试矩形足迹过窄口。
    """
    canvas = GridCanvas(-6.0, 6.0, -6.0, 6.0, resolution)
    l1_west = boxes['l1_west']
    l1_east = boxes['l1_east']
    l2 = boxes['l2_platform']

    # 1. 涂白 L1 整体顶面（先按台沿内缩安全带收缩，防止贴悬崖）
    l1_x0 = min(l1_west.x_min, l1_east.x_min) + edge_margin
    l1_x1 = max(l1_west.x_max, l1_east.x_max) - edge_margin
    l1_y0 = min(l1_west.y_min, l1_east.y_min) + edge_margin
    l1_y1 = max(l1_west.y_max, l1_east.y_max) - edge_margin
    canvas.paint_rect(l1_x0, l1_x1, l1_y0, l1_y1, FREE_PIXEL)

    # 2. 若专项测试过 1.00 m 转运区窄口，打通东西传递区及对应 1.00 m 开口（传递区外三边仍内缩涂黑）
    if include_transfer:
        for side_key in ('transfer_west', 'transfer_east'):
            tf = boxes[side_key]
            if side_key == 'transfer_west':
                # 西、北、南三面有跌落或斜坡，保留内缩安全带；东面与 L1 打通
                canvas.paint_rect(tf.x_min + edge_margin, l1_x0 + 0.02,
                                  tf.y_min + edge_margin, tf.y_max - edge_margin, FREE_PIXEL)
            else:
                canvas.paint_rect(l1_x1 - 0.02, tf.x_max - edge_margin,
                                  tf.y_min + edge_margin, tf.y_max - edge_margin, FREE_PIXEL)

    # 3. 涂黑 L1 四周 5 cm 矮挡边与南北中线分隔条
    for wall_name in (
        'l1_wall_north', 'l1_wall_south',
        'l1_wall_west_north', 'l1_wall_west_south',
        'l1_wall_east_north', 'l1_wall_east_south',
        'l1_divider_north', 'l1_divider_south',
    ):
        wall = boxes[wall_name]
        canvas.paint_rect(wall.x_min, wall.x_max, wall.y_min, wall.y_max, OCCUPIED_PIXEL)

    # 4. 涂黑中央 L2 高台（+300 mm 竖直立面，向外额外扩 l2_margin 防擦碰）
    canvas.paint_rect(
        l2.x_min - l2_margin, l2.x_max + l2_margin,
        l2.y_min - l2_margin, l2.y_max + l2_margin,
        OCCUPIED_PIXEL,
    )
    return canvas


def build_l2_map(
    boxes: dict[str, BoxLink],
    cylinders: dict[str, tuple[float, float, float]],
    resolution: float = 0.02,
    edge_margin: float = 0.05,
    pillar_margin: float = 0.02,
) -> GridCanvas:
    """生成 L2（3×3 m）水平巡航二维占据图，台沿内缩涂黑，中央圆柱涂黑。"""
    canvas = GridCanvas(-6.0, 6.0, -6.0, 6.0, resolution)
    l2 = boxes['l2_platform']
    canvas.paint_rect(
        l2.x_min + edge_margin, l2.x_max - edge_margin,
        l2.y_min + edge_margin, l2.y_max - edge_margin,
        FREE_PIXEL,
    )
    cx, cy, radius = cylinders['l2_central_pedestal']
    canvas.paint_circle(cx, cy, radius + pillar_margin, OCCUPIED_PIXEL)
    return canvas


def build_entry_map(
    boxes: dict[str, BoxLink],
    cylinders: dict[str, tuple[float, float, float]],
    resolution: float = 0.02,
    edge_margin: float = 0.05,
) -> GridCanvas:
    """生成地面进场 → 西/东坡道 → 传递区 → L1 的连通二维图（供后续带重力 3D 爬坡仿真用）。"""
    canvas = GridCanvas(-6.0, 6.0, -6.0, 6.0, resolution)

    # 1. 涂白地面（扣除 8 cm 外围木边框）
    g_red = boxes['ground_red']
    g_blue = boxes['ground_blue']
    canvas.paint_rect(
        min(g_red.x_min, g_blue.x_min) + edge_margin,
        max(g_red.x_max, g_blue.x_max) - edge_margin,
        min(g_red.y_min, g_blue.y_min) + edge_margin,
        max(g_red.y_max, g_blue.y_max) - edge_margin,
        FREE_PIXEL,
    )

    # 2. 先把高台整体区域（L1 外包络）与坡道外侧安全隔离带涂黑，再重新雕刻可行驶走廊
    l1_west, l1_east = boxes['l1_west'], boxes['l1_east']
    l1_x0 = min(l1_west.x_min, l1_east.x_min)
    l1_x1 = max(l1_west.x_max, l1_east.x_max)
    l1_y0 = min(l1_west.y_min, l1_east.y_min)
    l1_y1 = max(l1_west.y_max, l1_east.y_max)
    canvas.paint_rect(l1_x0 - 0.05, l1_x1 + 0.05, l1_y0 - 0.05, l1_y1 + 0.05, OCCUPIED_PIXEL)

    # 涂黑地面障碍：北侧圆柱基座、地面分隔条、外围木边框以及南侧阶梯（R2 不走楼梯）
    px, py, pr = cylinders['ground_north_pedestal']
    canvas.paint_circle(px, py, pr + 0.03, OCCUPIED_PIXEL)
    for key in (
        'ground_wall_north', 'ground_wall_south', 'ground_wall_west', 'ground_wall_east',
        'ground_divider_south_outer', 'ground_divider_south_inner',
        'ground_divider_north_inner', 'ground_divider_north_outer',
        'stairs_west_1', 'stairs_west_2', 'stairs_west_3',
        'stairs_east_1', 'stairs_east_2', 'stairs_east_3',
    ):
        b = boxes[key]
        canvas.paint_rect(b.x_min, b.x_max, b.y_min, b.y_max, OCCUPIED_PIXEL)

    # 3. 坡道两侧外沿立面涂黑形成清晰走廊，内部按安全余量涂白，连接传递区与 L1 入口
    for ramp_key, tf_key in (('ramp_west', 'transfer_west'), ('ramp_east', 'transfer_east')):
        rx0, rx1, ry0, ry1 = _ramp_horizontal_bounds(boxes[ramp_key])
        tf = boxes[tf_key]
        # 坡道与传递区外侧设黑边，仅北口接地面、内侧接 L1
        canvas.paint_rect(rx0 - 0.08, rx1 + 0.08, ry0, ry1, OCCUPIED_PIXEL)
        canvas.paint_rect(tf.x_min - 0.08, tf.x_max + 0.08, tf.y_min - 0.08, tf.y_max, OCCUPIED_PIXEL)
        # 雕刻可通行坡道面与传递区（靠 L1 一侧直接打通至台内，不留接缝黑线）
        canvas.paint_rect(rx0 + edge_margin, rx1 - edge_margin, ry0 - 0.02, ry1 + 0.05, FREE_PIXEL)
        if tf_key == 'transfer_west':
            canvas.paint_rect(tf.x_min + edge_margin, tf.x_max + 0.15,
                              tf.y_min + edge_margin, tf.y_max + 0.02, FREE_PIXEL)
        else:
            canvas.paint_rect(tf.x_min - 0.15, tf.x_max - edge_margin,
                              tf.y_min + edge_margin, tf.y_max + 0.02, FREE_PIXEL)

    # 4. 叠加 L1 顶面自由区与通道打通
    l1_sub = build_l1_map(boxes, resolution=resolution, edge_margin=edge_margin, include_transfer=True)
    # 合并 L1 内部区域（x ∈ [-3.05, 3.05], y ∈ [-3.05, 3.05]）
    xs = canvas.origin_x + (np.arange(canvas.width) + 0.5) * canvas.resolution
    ys = canvas.origin_y + (canvas.height - 1 - np.arange(canvas.height) + 0.5) * canvas.resolution
    l1_mask = (np.abs(xs[None, :]) <= 3.05) & (np.abs(ys[:, None]) <= 3.05)
    canvas.grid[l1_mask] = l1_sub.grid[l1_mask]
    return canvas


def write_pgm_and_yaml(canvas: GridCanvas, output_dir: Path, stem: str) -> tuple[Path, Path]:
    """写出标准 binary PGM (P5) 与匹配的 Nav2 map_server YAML。"""
    output_dir.mkdir(parents=True, exist_ok=True)
    pgm_path = output_dir / f'{stem}.pgm'
    yaml_path = output_dir / f'{stem}.yaml'

    header = f'P5\n{canvas.width} {canvas.height}\n255\n'.encode('ascii')
    pgm_path.write_bytes(header + canvas.grid.tobytes())

    meta = {
        'image': pgm_path.name,
        'mode': 'trinary',
        'resolution': round(canvas.resolution, 6),
        'origin': [round(canvas.origin_x, 6), round(canvas.origin_y, 6), 0.0],
        'negate': 0,
        'occupied_thresh': 0.65,
        'free_thresh': 0.196,
    }
    yaml_path.write_text(yaml.safe_dump(meta, sort_keys=False), encoding='utf-8')
    return pgm_path, yaml_path


def build_waypoints(boxes: dict[str, BoxLink]) -> dict:
    """基于 nvwa_v3.sdf 坐标生成红方标称作业点与 A→B 验收测试点（frame: map, 单位 m / rad）。"""
    spot_wn = boxes['l1_spot_west_north']
    spot_ws = boxes['l1_spot_west_south']
    tf_w = boxes['transfer_west']
    l2_wn = boxes['l2_spot_west_north']
    l2_ws = boxes['l2_spot_west_south']

    return {
        'frame_id': 'map',
        'source_sdf': 'worlds/nvwa_v3.sdf',
        'notes': '标称坐标取自 nvwa_v3.sdf；接近位预留约 0.45 m 供末端 align_node 接管，实车须按赛场实测复核。',
        'red_l1': {
            'sim_spawn': {'x': -2.20, 'y': 0.50, 'yaw': 0.0},
            'observe_pose': {'x': -2.20, 'y': -1.30, 'yaw': 0.0},
            'transfer_mouth_inside': {'x': -2.35, 'y': -1.30, 'yaw': 3.1416},
            'spot_north_approach': {'x': round(spot_wn.cx + 0.50, 3), 'y': round(spot_wn.cy - 0.50, 3), 'yaw': 2.3562},
            'spot_south_approach': {'x': round(spot_ws.cx + 0.50, 3), 'y': round(spot_ws.cy + 0.50, 3), 'yaw': -2.3562},
            'l2_climb_align_west': {'x': -2.05, 'y': 0.00, 'yaw': 0.0},
            'ab_test_straight_goal': {'x': -2.20, 'y': 1.80, 'yaw': 1.5708},
            'ab_test_turn_goal': {'x': -1.10, 'y': 2.20, 'yaw': 0.0},
        },
        'red_entry': {
            'ground_start_inner': {'x': -4.35, 'y': -5.15, 'yaw': 1.5708},
            'ramp_bottom_align': {'x': -3.50, 'y': 3.30, 'yaw': -1.5708},
            'transfer_center': {'x': round(tf_w.cx, 3), 'y': round(tf_w.cy, 3), 'yaw': -1.5708},
        },
        'red_l2': {
            'l2_spawn': {'x': -0.80, 'y': -0.80, 'yaw': 0.0},
            'spot_north_approach': {'x': round(l2_wn.cx + 0.45, 3), 'y': round(l2_wn.cy - 0.45, 3), 'yaw': 2.3562},
            'spot_south_approach': {'x': round(l2_ws.cx + 0.45, 3), 'y': round(l2_ws.cy + 0.45, 3), 'yaw': -2.3562},
        },
    }


def verify_alignment(l1: GridCanvas, l1_tf: GridCanvas, l2: GridCanvas, entry: GridCanvas) -> list[str]:
    """三点不共线地标与关键安全边界自检，确保地图无翻转、偏移或封口错误。"""
    errors: list[str] = []

    # 1. 三点不共线坐标往返精度校验（误差必须 <= 分辨率一半）
    landmarks = [(-2.20, 0.50), (-1.10, 2.20), (2.20, -2.20)]
    half_diag = math.hypot(l1.resolution, l1.resolution) * 0.5 + 1e-9
    for lx, ly in landmarks:
        r, c = l1.world_to_pixel(lx, ly)
        rx, ry = l1.pixel_to_world_center(r, c)
        if math.hypot(rx - lx, ry - ly) > half_diag:
            errors.append(f'地标 ({lx}, {ly}) 像素往返误差超限: ({rx:.4f}, {ry:.4f})')

    # 2. L1 正式图：台面通道必须空闲，台沿/L2/传递区坡道口必须涂黑封死
    must_free_l1 = [(-2.20, 0.50), (-2.20, -1.30), (-2.20, 2.20), (-1.10, 2.20), (2.20, -2.20)]
    for x, y in must_free_l1:
        if l1.value_at_world(x, y) != FREE_PIXEL:
            errors.append(f'l1_map 期望空闲点 ({x}, {y}) 被涂黑')

    must_occ_l1 = [
        (-3.50, -1.30),  # 红方传递区：正式 l1_map 必须封死，防违规回坡道
        (-3.01, -1.30),  # 传递区开口边界外侧
        (-2.98, 1.00),   # 西挡边
        (-2.96, 0.50),   # 内缩台沿安全带
        (0.00, 0.00),    # L2 中心
        (-1.49, 0.00),   # L2 西沿
        (0.00, 1.875),   # L1 北中线分隔条
    ]
    for x, y in must_occ_l1:
        if l1.value_at_world(x, y) != OCCUPIED_PIXEL:
            errors.append(f'l1_map 期望禁行点 ({x}, {y}) 未涂黑')

    # 3. L1 窄口专项图：传递区中心与 1.00 m 开口中线必须连通空闲
    for x, y in [(-3.50, -1.30), (-3.00, -1.30), (-2.20, -1.30)]:
        if l1_tf.value_at_world(x, y) != FREE_PIXEL:
            errors.append(f'l1_transfer_test_map 窄口连通点 ({x}, {y}) 被阻断')

    # 4. L2 图：台面空闲，中央圆柱与台沿外必须涂黑
    for x, y in [(-0.80, -0.80), (0.80, 0.80), (-0.80, 0.80)]:
        if l2.value_at_world(x, y) != FREE_PIXEL:
            errors.append(f'l2_map 期望空闲点 ({x}, {y}) 被涂黑')
    for x, y in [(0.00, 0.00), (0.12, 0.00), (-1.48, 0.00), (-1.60, 0.00)]:
        if l2.value_at_world(x, y) != OCCUPIED_PIXEL:
            errors.append(f'l2_map 期望禁行点 ({x}, {y}) 未涂黑')

    # 5. 进场图：地面起点 → 坡底 → 坡道中线 → 传递区 → L1 观察位逐 1 cm 连续扫描，杜绝单像素接缝黑线
    for y in np.linspace(-1.30, 3.30, 461):
        if entry.value_at_world(-3.50, float(y)) != FREE_PIXEL:
            errors.append(f'entry_map 西坡道中线 (-3.50, {y:.2f}) 出现断流黑像素')
            break
    for x in np.linspace(-3.50, -2.20, 131):
        if entry.value_at_world(float(x), -1.30) != FREE_PIXEL:
            errors.append(f'entry_map 传递区入 L1 通道 ({x:.2f}, -1.30) 出现断流黑像素')
            break
    for x in np.linspace(2.20, 3.50, 131):
        if entry.value_at_world(float(x), -1.30) != FREE_PIXEL:
            errors.append(f'entry_map 蓝方传递区入 L1 通道 ({x:.2f}, -1.30) 出现断流黑像素')
            break
    for x, y in [(-4.35, -5.15), (-3.50, 3.30), (-3.50, 1.00), (-3.50, -1.30), (-2.20, -1.30)]:
        if entry.value_at_world(x, y) != FREE_PIXEL:
            errors.append(f'entry_map 进场通道点 ({x}, {y}) 被阻断')
    for x, y in [(-4.04, 1.00), (-2.96, 1.00), (-3.50, -2.25)]:  # 坡道左右悬崖 + 南侧楼梯
        if entry.value_at_world(x, y) != OCCUPIED_PIXEL:
            errors.append(f'entry_map 禁行边界 ({x}, {y}) 未涂黑')

    return errors


def generate_all(sdf_path: Path, output_dir: Path, resolution: float = 0.02, edge_margin: float = 0.05) -> dict:
    """端到端生成全部分层地图与作业点表，并执行严格坐标校验。"""
    boxes, cylinders = parse_sdf_boxes(sdf_path)
    l1 = build_l1_map(boxes, resolution=resolution, edge_margin=edge_margin, include_transfer=False)
    l1_tf = build_l1_map(boxes, resolution=resolution, edge_margin=edge_margin, include_transfer=True)
    l2 = build_l2_map(boxes, cylinders, resolution=resolution, edge_margin=edge_margin)
    entry = build_entry_map(boxes, cylinders, resolution=resolution, edge_margin=edge_margin)

    errors = verify_alignment(l1, l1_tf, l2, entry)
    if errors:
        raise RuntimeError('二维地图对齐自检失败：\n' + '\n'.join(errors))

    written = {
        'l1_map': write_pgm_and_yaml(l1, output_dir, 'l1_map'),
        'l1_transfer_test_map': write_pgm_and_yaml(l1_tf, output_dir, 'l1_transfer_test_map'),
        'l2_map': write_pgm_and_yaml(l2, output_dir, 'l2_map'),
        'entry_map': write_pgm_and_yaml(entry, output_dir, 'entry_map'),
    }
    waypoints = build_waypoints(boxes)
    wp_path = output_dir / 'waypoints.yaml'
    wp_path.write_text(yaml.safe_dump(waypoints, sort_keys=False, allow_unicode=True), encoding='utf-8')
    return {'maps': written, 'waypoints': wp_path, 'size': (l1.width, l1.height), 'resolution': resolution}


def main() -> None:
    workspace = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description='从 nvwa_v3.sdf 自动生成分层 2D 导航地图与作业点表')
    parser.add_argument('--sdf', type=Path, default=workspace / 'worlds/nvwa_v3.sdf', help='场地 SDF 文件路径')
    parser.add_argument('--out', type=Path, default=workspace / 'maps', help='地图输出目录')
    parser.add_argument('--resolution', type=float, default=0.02, help='地图分辨率（m/px），默认 0.02')
    parser.add_argument('--edge-margin', type=float, default=0.05, help='台沿内缩涂黑安全带（m），默认 0.05')
    args = parser.parse_args()

    result = generate_all(args.sdf, args.out, resolution=args.resolution, edge_margin=args.edge_margin)
    w, h = result['size']
    print(f"生成并校验通过：{w}x{h} px @ {result['resolution']} m/px -> {args.out}")
    for name, (pgm, yml) in result['maps'].items():
        print(f'  - {name}: {pgm.name}, {yml.name}')
    print(f"  - waypoints: {result['waypoints'].name}")


if __name__ == '__main__':
    main()
