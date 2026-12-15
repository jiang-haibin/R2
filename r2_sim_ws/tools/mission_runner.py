"""R2 仿真统一 YAML 任务解析器与通用执行引擎（上位机3 仿真域 87）。

职责：
1. 纯数据解析与校验（零 ROS 依赖，可离线单测）：
   - 读取统一任务 YAML（如 config/missions/demo.yaml），校验车型、定位模式、
     雷达外参、出生位姿及任务步骤列表（支持 leave_box / nav_to / climb_ramp / shift_to /
     switch_map / set_speed / wait / loop 8 种动作，角度统一使用度数 yaw_deg）；
   - 支持命令行 --dump-launch-env 输出安全的 shell 变量赋值，供 run_mission.sh
     按 YAML 自动拉起 Gazebo、FAST-LIO2、先验 .pcd 重定位与 Nav2，消除硬编码。
2. ROS 2 任务顺序执行：
   - 按需连接 /set_mode、/navigate_to_pose、/map_server/load_map 与动态调速服务；
   - 逐步执行展开后的任务序列，在终端实时打印中文进度与第三方真值误差审计（truth_audit），
     结束后输出完整 JSON 验收报告（含 prior_pcd_reloc_summary）。
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import shlex
import sys
import time
from typing import Any

import yaml


VALID_ROBOT_MODELS = ('r2_real_3d', 'r2_real', 'mid360')
VALID_LOCALIZATIONS = ('prior_fastlio', 'prior_pcd_reloc', 'open_loop_lio', 'ideal_odom')
VALID_STEP_TYPES = (
    'leave_box',
    'nav_to',
    'climb_ramp',
    'climb_l2',
    'descend_l1',
    'set_legs',
    'shift_to',
    'switch_map',
    'set_speed',
    'wait',
    'grab_block',
    'place_block',
    'lift_claw',
    'deliver_block',
    'include',
    'loop',
)
VALID_L2_EDGES = ('west', 'east', 'south', 'north')


def wrap_angle(rad: float) -> float:
    return math.atan2(math.sin(rad), math.cos(rad))


def clamp(val: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, val))


def rpy_from_quat(q) -> tuple[float, float, float]:
    norm = math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w)
    if norm <= 1e-12:
        return 0.0, 0.0, 0.0
    x, y, z, w = q.x / norm, q.y / norm, q.z / norm, q.w / norm
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    sinp = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.asin(sinp)
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return roll, pitch, yaw


def yaw_to_quat(yaw: float) -> tuple[float, float, float, float]:
    return 0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5)


def _finite_float(val: Any, name: str, lo: float | None = None, hi: float | None = None) -> float:
    f = float(val)
    if not math.isfinite(f):
        raise ValueError(f'参数 {name} 须为有限数，实际：{val}')
    if lo is not None and f < lo:
        raise ValueError(f'参数 {name}={f} 小于下限 {lo}')
    if hi is not None and f > hi:
        raise ValueError(f'参数 {name}={f} 大于上限 {hi}')
    return f


def resolve_sim_path(raw_path: str, sim_ws: Path) -> str:
    """将相对 r2_sim_ws 的地图/点云路径解析为绝对路径，保留已有的绝对路径或 ~ 路径。"""
    text = str(raw_path).strip()
    if not text:
        return ''
    p = Path(text).expanduser()
    if p.is_absolute():
        return str(p)
    return str((sim_ws / p).resolve())


def _resolve_include_path(raw_file: str, base_dir: Path | None) -> Path:
    """解析 include 积木 YAML 路径：依次尝试绝对路径、当前 YAML 目录、config/missions、r2_sim_ws 根目录。"""
    text = str(raw_file or '').strip()
    if not text:
        raise ValueError('include 步骤缺少 file 路径')
    sim_ws = Path(__file__).resolve().parents[1]
    missions_dir = sim_ws / 'config/missions'
    candidates: list[Path] = []
    p = Path(text).expanduser()
    if p.is_absolute():
        candidates.append(p)
    else:
        if base_dir is not None:
            candidates.append(base_dir / p)
        candidates.append(missions_dir / p)
        candidates.append(sim_ws / p)
    # 兼容省略 .yaml 后缀的简写（如 action/01_start_to_l1）
    expanded_cands: list[Path] = []
    for c in candidates:
        expanded_cands.append(c)
        if c.suffix.lower() not in ('.yaml', '.yml'):
            expanded_cands.append(c.with_suffix('.yaml'))
            expanded_cands.append(c.with_suffix('.yml'))
    for c in expanded_cands:
        if c.is_file():
            return c.resolve()
    raise FileNotFoundError(f'include 积木文件不存在：{text}（已搜索 {base_dir} 与 {missions_dir}）')


def _expand_steps(
    raw_steps: list[dict[str, Any]],
    control_defaults: dict[str, float],
    depth: int = 0,
    base_dir: Path | None = None,
    include_stack: tuple[Path, ...] = (),
    collected_blocks: list[dict[str, Any]] | None = None,
) -> list[dict[str, Any]]:
    if depth > 6:
        raise ValueError('任务 steps 中 loop/include 嵌套层数超过上限（6）')
    if not isinstance(raw_steps, list):
        raise ValueError('steps 必须是 YAML 列表')

    expanded: list[dict[str, Any]] = []
    for idx, item in enumerate(raw_steps):
        if not isinstance(item, dict):
            raise ValueError(f'第 {idx + 1} 步必须是键值对象')
        stype = str(item.get('type', '')).strip()
        if stype not in VALID_STEP_TYPES:
            raise ValueError(f'第 {idx + 1} 步 type="{stype}" 无效，可选：{VALID_STEP_TYPES}')
        label = str(item.get('name', f'{stype}_{idx + 1}')).strip() or f'{stype}_{idx + 1}'

        if stype == 'include':
            inc_file = str(item.get('file') or item.get('action') or '').strip()
            inc_path = _resolve_include_path(inc_file, base_dir)
            if inc_path in include_stack:
                chain = ' -> '.join(p.name for p in (*include_stack, inc_path))
                raise ValueError(f'检测到循环 include 引用：{chain}')
            inc_raw = yaml.safe_load(inc_path.read_text(encoding='utf-8'))
            if isinstance(inc_raw, list):
                inc_steps = inc_raw
                inc_blocks_raw = []
            elif isinstance(inc_raw, dict):
                inc_steps = inc_raw.get('steps', [])
                inc_sim = inc_raw.get('sim', {}) or {}
                inc_blocks_raw = inc_sim.get('blocks', []) if isinstance(inc_sim, dict) else []
            else:
                raise ValueError(f'include 积木文件格式无效：{inc_path}')
            if collected_blocks is not None and isinstance(inc_blocks_raw, list):
                for bitem in inc_blocks_raw:
                    if isinstance(bitem, dict) and str(bitem.get('name', '')).strip():
                        collected_blocks.append(dict(bitem))
            if not isinstance(inc_steps, list) or not inc_steps:
                raise ValueError(f'include 积木 "{inc_path.name}" 缺少非空 steps 列表')
            prefix = str(item.get('prefix', '')).strip()
            sub_exp = _expand_steps(
                inc_steps,
                control_defaults,
                depth=depth + 1,
                base_dir=inc_path.parent,
                include_stack=(*include_stack, inc_path),
                collected_blocks=collected_blocks,
            )
            for s in sub_exp:
                copied = dict(s)
                if prefix:
                    copied['name'] = f'[{prefix}] {s["name"]}'
                expanded.append(copied)
            continue

        if stype == 'loop':
            times = int(item.get('times', 1))
            if times < 1 or times > 20:
                raise ValueError(f'loop "{label}" 的 times={times} 须在 [1, 20] 内')
            sub_steps = item.get('steps', [])
            if not isinstance(sub_steps, list) or not sub_steps:
                raise ValueError(f'loop "{label}" 缺少非空 steps 列表')
            for rep in range(1, times + 1):
                sub_exp = _expand_steps(
                    sub_steps,
                    control_defaults,
                    depth=depth + 1,
                    base_dir=base_dir,
                    include_stack=include_stack,
                    collected_blocks=collected_blocks,
                )
                for s in sub_exp:
                    copied = dict(s)
                    copied['name'] = f'[第{rep}/{times}圈] {s["name"]}'
                    expanded.append(copied)
            continue

        step: dict[str, Any] = {'type': stype, 'name': label}
        if stype == 'leave_box':
            step['target_y'] = _finite_float(item.get('target_y', -4.75), f'{label}.target_y', -6.0, 6.0)
            step['timeout_sec'] = _finite_float(item.get('timeout_sec', 12.0), f'{label}.timeout_sec', 1.0, 120.0)
        elif stype == 'nav_to':
            step['x'] = _finite_float(item['x'], f'{label}.x', -6.0, 6.0)
            step['y'] = _finite_float(item['y'], f'{label}.y', -6.0, 6.0)
            step['yaw_deg'] = _finite_float(item.get('yaw_deg', 0.0), f'{label}.yaw_deg', -360.0, 360.0)
            step['timeout_sec'] = _finite_float(
                item.get('timeout_sec', control_defaults['default_timeout_sec']),
                f'{label}.timeout_sec', 2.0, 300.0,
            )
        elif stype == 'climb_ramp':
            step['target_x'] = _finite_float(item.get('target_x', -3.50), f'{label}.target_x', -6.0, 6.0)
            step['target_y'] = _finite_float(item.get('target_y', -1.30), f'{label}.target_y', -6.0, 6.0)
            step['yaw_deg'] = _finite_float(item.get('yaw_deg', 0.0), f'{label}.yaw_deg', -360.0, 360.0)
            step['speed'] = _finite_float(
                item.get('speed', control_defaults['climb_speed']), f'{label}.speed', 0.08, 0.80
            )
            step['mid_hold_sec'] = _finite_float(item.get('mid_hold_sec', 0.0), f'{label}.mid_hold_sec', 0.0, 30.0)
            step['timeout_sec'] = _finite_float(
                item.get('timeout_sec', control_defaults['default_timeout_sec']),
                f'{label}.timeout_sec', 5.0, 300.0,
            )
        elif stype in ('climb_l2', 'descend_l1'):
            edge = str(item.get('edge', 'west')).strip().lower()
            if edge not in VALID_L2_EDGES:
                raise ValueError(f'{stype} "{label}" 的 edge="{edge}" 无效，可选：{VALID_L2_EDGES}')
            step['edge'] = edge
            step['along'] = _finite_float(item.get('along', 0.0), f'{label}.along', -0.85, 0.85)
            step['leg_speed'] = _finite_float(item.get('leg_speed', 0.16), f'{label}.leg_speed', 0.05, 0.25)
            step['drive_speed'] = _finite_float(item.get('drive_speed', 0.13), f'{label}.drive_speed', 0.05, 0.22)
            if stype == 'climb_l2':
                step['l2_safe_s'] = _finite_float(item.get('l2_safe_s', 0.58), f'{label}.l2_safe_s', 0.35, 0.95)
            else:
                step['l1_exit_s'] = _finite_float(item.get('l1_exit_s', -0.65), f'{label}.l1_exit_s', -1.05, -0.45)
            step['timeout_sec'] = _finite_float(item.get('timeout_sec', 60.0), f'{label}.timeout_sec', 10.0, 180.0)
        elif stype == 'set_legs':
            step['leg_m'] = _finite_float(item.get('leg_m', 0.0), f'{label}.leg_m', -0.392, 0.0)
            step['leg_speed'] = _finite_float(item.get('leg_speed', 0.14), f'{label}.leg_speed', 0.05, 0.25)
            step['timeout_sec'] = _finite_float(item.get('timeout_sec', 20.0), f'{label}.timeout_sec', 5.0, 90.0)
        elif stype == 'shift_to':
            step['target_x'] = _finite_float(item['target_x'], f'{label}.target_x', -6.0, 6.0)
            step['target_y'] = _finite_float(item['target_y'], f'{label}.target_y', -6.0, 6.0)
            step['yaw_deg'] = _finite_float(item.get('yaw_deg', 0.0), f'{label}.yaw_deg', -360.0, 360.0)
            step['speed'] = _finite_float(
                item.get('speed', control_defaults['shift_speed']), f'{label}.speed', 0.08, 0.60
            )
            step['tol_xy_m'] = _finite_float(item.get('tol_xy_m', 0.020), f'{label}.tol_xy_m', 0.005, 0.15)
            step['tol_yaw_deg'] = _finite_float(item.get('tol_yaw_deg', 1.5), f'{label}.tol_yaw_deg', 0.3, 15.0)
            step['timeout_sec'] = _finite_float(
                item.get('timeout_sec', control_defaults['default_timeout_sec']),
                f'{label}.timeout_sec', 3.0, 300.0,
            )
        elif stype == 'switch_map':
            raw_map = str(item.get('map', '')).strip()
            if not raw_map:
                raise ValueError(f'switch_map "{label}" 缺少 map 路径')
            step['map'] = raw_map
        elif stype == 'set_speed':
            step['max_vel_xy'] = _finite_float(item.get('max_vel_xy', 0.50), f'{label}.max_vel_xy', 0.10, 1.20)
            step['max_vel_theta'] = _finite_float(
                item.get('max_vel_theta', 1.10), f'{label}.max_vel_theta', 0.20, 2.50
            )
        elif stype == 'wait':
            step['sec'] = _finite_float(item.get('sec', 1.0), f'{label}.sec', 0.0, 60.0)
        elif stype == 'grab_block':
            raw_blocks = item.get('blocks')
            block_list: list[str] = []
            if isinstance(raw_blocks, list):
                block_list = [str(b).strip() for b in raw_blocks if str(b).strip()]
            elif isinstance(raw_blocks, str) and raw_blocks.strip():
                block_list = [b.strip() for b in raw_blocks.split(',') if b.strip()]
            single_block = str(item.get('block', '')).strip()
            if not block_list and single_block:
                block_list = [single_block]
            stack_count = int(item.get('stack_count', len(block_list) or 1))
            if stack_count < 1 or stack_count > 3:
                raise ValueError(f'grab_block "{label}" 的 stack_count={stack_count} 须在 [1, 3] 内')
            stack_count = max(stack_count, len(block_list))
            step['block'] = block_list[0] if block_list else ''
            if block_list:
                step['blocks'] = block_list
            step['stack_count'] = stack_count
            step['tol_xy_m'] = _finite_float(item.get('tol_xy_m', 0.16), f'{label}.tol_xy_m', 0.02, 0.50)
            step['tol_yaw_deg'] = _finite_float(item.get('tol_yaw_deg', 22.0), f'{label}.tol_yaw_deg', 2.0, 45.0)
            default_cruise = 0.0
            step['cruise_lift_m'] = _finite_float(
                item.get('cruise_lift_m', default_cruise), f'{label}.cruise_lift_m', -0.16, 0.76
            )
            step['timeout_sec'] = _finite_float(item.get('timeout_sec', 18.0 if stack_count >= 2 else 15.0), f'{label}.timeout_sec', 2.0, 60.0)
        elif stype == 'place_block':
            step['layer'] = int(item.get('layer', 1))
            if step['layer'] < 1 or step['layer'] > 4:
                raise ValueError(f'place_block "{label}" 的 layer={step["layer"]} 须在 [1, 4] 内')
            step['clearance_m'] = _finite_float(item.get('clearance_m', 0.025), f'{label}.clearance_m', 0.005, 0.15)
            step['auto_stack'] = bool(item.get('auto_stack', True))
            if 'target_x' in item and 'target_y' in item:
                step['target_x'] = _finite_float(item['target_x'], f'{label}.target_x', -6.0, 6.0)
                step['target_y'] = _finite_float(item['target_y'], f'{label}.target_y', -6.0, 6.0)
            if 'support_top_z' in item and item['support_top_z'] is not None:
                step['support_top_z'] = _finite_float(item['support_top_z'], f'{label}.support_top_z', 0.0, 2.5)
            step['timeout_sec'] = _finite_float(item.get('timeout_sec', 18.0), f'{label}.timeout_sec', 2.0, 60.0)
        elif stype == 'lift_claw':
            if 'support_top_z' in item and item['support_top_z'] is not None:
                step['support_top_z'] = _finite_float(item['support_top_z'], f'{label}.support_top_z', 0.0, 2.5)
                step['layer'] = int(item.get('layer', 1))
                step['clearance_m'] = _finite_float(item.get('clearance_m', 0.04), f'{label}.clearance_m', 0.01, 0.30)
            elif 'layer' in item and item['layer'] is not None:
                step['layer'] = int(item['layer'])
                if step['layer'] < 1 or step['layer'] > 4:
                    raise ValueError(f'lift_claw "{label}" 的 layer={step["layer"]} 须在 [1, 4] 内')
                step['clearance_m'] = _finite_float(item.get('clearance_m', 0.04), f'{label}.clearance_m', 0.01, 0.25)
            else:
                step['lift_m'] = _finite_float(item.get('lift_m', 0.0), f'{label}.lift_m', -0.16, 0.76)
            step['timeout_sec'] = _finite_float(item.get('timeout_sec', 18.0), f'{label}.timeout_sec', 2.0, 60.0)
        elif stype == 'deliver_block':
            raw_blocks = item.get('blocks')
            block_list = []
            if isinstance(raw_blocks, list):
                block_list = [str(b).strip() for b in raw_blocks if str(b).strip()]
            elif isinstance(raw_blocks, str) and raw_blocks.strip():
                block_list = [b.strip() for b in raw_blocks.split(',') if b.strip()]
            bname = str(item.get('block', '')).strip()
            if not block_list and bname:
                block_list = [bname]
            if not block_list:
                raise ValueError(f'deliver_block "{label}" 缺少 block 或 blocks 名称')
            step['block'] = block_list[0]
            if len(block_list) > 1 or 'blocks' in item:
                step['blocks'] = block_list
            step['x'] = _finite_float(item['x'], f'{label}.x', -6.0, 6.0)
            step['y'] = _finite_float(item['y'], f'{label}.y', -6.0, 6.0)
            step['z'] = _finite_float(item.get('z', 0.78), f'{label}.z', 0.10, 2.0)
            step['yaw_deg'] = _finite_float(item.get('yaw_deg', 0.0), f'{label}.yaw_deg', -360.0, 360.0)
            step['stack_gap_m'] = _finite_float(item.get('stack_gap_m', 0.002), f'{label}.stack_gap_m', 0.0, 0.05)
            step['timeout_sec'] = _finite_float(item.get('timeout_sec', 14.0 if len(block_list) > 1 else 10.0), f'{label}.timeout_sec', 2.0, 60.0)

        expanded.append(step)
    return expanded


LIDAR_MOUNT_PRESETS: dict[str, dict[str, float]] = {
    'mid_front': {'x': 0.160, 'y': 0.0, 'height': 0.50, 'pitch_deg': 10.0},
    'mid_front_53': {'x': 0.160, 'y': 0.0, 'height': 0.53, 'pitch_deg': 10.0},
    'center': {'x': 0.0, 'y': 0.0, 'height': 0.44, 'pitch_deg': 10.0},
    'front': {'x': 0.275, 'y': 0.0, 'height': 0.40, 'pitch_deg': 15.0},
    'front_45': {'x': 0.275, 'y': 0.0, 'height': 0.45, 'pitch_deg': 15.0},
}


def load_mission_yaml(
    mission_path: str | Path,
    override_localization: str = '',
    override_mid_hold_sec: float | None = None,
    override_ramp_yaw_deg: float | None = None,
    override_lidar_mount: str = '',
) -> dict[str, Any]:
    """加载、校验并规范化统一仿真任务 YAML，支持命令行临时覆写。"""
    path = Path(mission_path).expanduser()
    if not path.is_file():
        raise FileNotFoundError(f'仿真任务 YAML 不存在：{path}')
    raw = yaml.safe_load(path.read_text(encoding='utf-8'))
    if not isinstance(raw, dict):
        raise ValueError(f'无效的任务 YAML 根对象：{path}')

    sim_raw = raw.get('sim', {})
    if not isinstance(sim_raw, dict):
        raise ValueError('sim 字段必须是对象')

    robot_model = str(sim_raw.get('robot_model', 'r2_real_3d')).strip()
    if robot_model not in VALID_ROBOT_MODELS:
        raise ValueError(f'无效 robot_model="{robot_model}"，可选：{VALID_ROBOT_MODELS}')

    loc_mode = str(override_localization or sim_raw.get('localization', 'prior_fastlio')).strip()
    if loc_mode not in VALID_LOCALIZATIONS:
        raise ValueError(f'无效 localization="{loc_mode}"，可选：{VALID_LOCALIZATIONS}')

    spawn_raw = sim_raw.get('spawn', {}) or {}
    lidar_raw = sim_raw.get('lidar', {}) or {}
    chassis_raw = sim_raw.get('chassis', {}) or {}
    ctrl_raw = raw.get('control', {}) or {}

    blocks_raw = sim_raw.get('blocks', []) or []
    if not isinstance(blocks_raw, list):
        raise ValueError('sim.blocks 必须是 YAML 列表')
    blocks: list[dict[str, Any]] = []
    seen_blocks: set[str] = set()
    for bidx, bitem in enumerate(blocks_raw):
        if not isinstance(bitem, dict):
            raise ValueError(f'sim.blocks 第 {bidx + 1} 项必须是键值对象')
        bname = str(bitem.get('name', f'earth_block_{bidx + 1}')).strip()
        if not bname or bname in seen_blocks:
            raise ValueError(f'sim.blocks 名称无效或重复：{bname}')
        seen_blocks.add(bname)
        spawn_on_start = bool(bitem.get('spawn_on_start', False))
        bentry: dict[str, Any] = {
            'name': bname,
            'spawn_on_start': spawn_on_start,
            'color': str(bitem.get('color', 'red')).strip() or 'red',
        }
        if spawn_on_start or ('x' in bitem and 'y' in bitem):
            bentry['x'] = _finite_float(bitem['x'], f'sim.blocks.{bname}.x', -6.0, 6.0)
            bentry['y'] = _finite_float(bitem['y'], f'sim.blocks.{bname}.y', -6.0, 6.0)
            bentry['z'] = _finite_float(bitem.get('z', 0.778), f'sim.blocks.{bname}.z', 0.10, 2.5)
            bentry['yaw_deg'] = _finite_float(bitem.get('yaw_deg', 0.0), f'sim.blocks.{bname}.yaw_deg', -360.0, 360.0)
        blocks.append(bentry)

    sim = {
        'robot_model': robot_model,
        'localization': loc_mode,
        'prior_pcd': str(sim_raw.get('prior_pcd', 'maps/field.pcd')).strip(),
        'initial_map': str(sim_raw.get('initial_map', 'maps/ground.yaml')).strip(),
        'use_stvl': bool(sim_raw.get('use_stvl', False)),
        'blocks': blocks,
        'spawn': {
            'x': _finite_float(spawn_raw.get('x', -4.35), 'sim.spawn.x', -6.0, 6.0),
            'y': _finite_float(spawn_raw.get('y', -5.15), 'sim.spawn.y', -6.0, 6.0),
            'surface_z': _finite_float(spawn_raw.get('surface_z', 0.0), 'sim.spawn.surface_z', 0.0, 1.5),
            'yaw_deg': _finite_float(spawn_raw.get('yaw_deg', 90.0), 'sim.spawn.yaw_deg', -360.0, 360.0),
        },
        'lidar': {
            'x': _finite_float(lidar_raw.get('x', 0.160), 'sim.lidar.x', -0.35, 0.35),
            'y': _finite_float(lidar_raw.get('y', 0.0), 'sim.lidar.y', -0.35, 0.35),
            'height': _finite_float(lidar_raw.get('height', 0.50), 'sim.lidar.height', 0.10, 1.20),
            'pitch_deg': _finite_float(lidar_raw.get('pitch_deg', 10.0), 'sim.lidar.pitch_deg', -45.0, 45.0),
        },
        'chassis': {
            'arm_folded': bool(chassis_raw.get('arm_folded', True)),
            'with_block': bool(chassis_raw.get('with_block', False)),
            'caster_collision': bool(chassis_raw.get('caster_collision', True)),
        },
    }
    mount_ov = str(override_lidar_mount or '').strip()
    if mount_ov:
        if mount_ov not in LIDAR_MOUNT_PRESETS:
            raise ValueError(f'无效 override_lidar_mount="{mount_ov}"，可选：{sorted(LIDAR_MOUNT_PRESETS)}')
        sim['lidar'] = dict(LIDAR_MOUNT_PRESETS[mount_ov])

    control = {
        'settle_sec': _finite_float(ctrl_raw.get('settle_sec', 1.0), 'control.settle_sec', 0.0, 15.0),
        'default_timeout_sec': _finite_float(
            ctrl_raw.get('default_timeout_sec', 60.0), 'control.default_timeout_sec', 5.0, 300.0
        ),
        'climb_speed': _finite_float(ctrl_raw.get('climb_speed', 0.32), 'control.climb_speed', 0.08, 0.80),
        'shift_speed': _finite_float(ctrl_raw.get('shift_speed', 0.25), 'control.shift_speed', 0.08, 0.60),
    }

    included_blocks: list[dict[str, Any]] = []
    steps = _expand_steps(
        raw.get('steps', []),
        control,
        base_dir=path.resolve().parent,
        include_stack=(path.resolve(),),
        collected_blocks=included_blocks,
    )
    if not steps:
        raise ValueError('任务 steps 不能为空')

    # 合并 include 积木中声明的地石（保留主任务优先配置，不重复注册）
    for bitem in included_blocks:
        bname = str(bitem.get('name', '')).strip()
        if not bname or bname in seen_blocks:
            continue
        seen_blocks.add(bname)
        blocks.append({
            'name': bname,
            'spawn_on_start': False,
            'color': str(bitem.get('color', 'red')).strip() or 'red',
        })

    # 自动补齐步骤中引用但未在 sim.blocks 声明的地石（默认开局不生成、红方），
    # 避免用户切双块递送/抓取时漏配 sim.blocks 导致爬完坡到交接区才报未知地石
    for step in steps:
        if step['type'] not in ('deliver_block', 'grab_block'):
            continue
        ref_names: list[str] = []
        if isinstance(step.get('blocks'), list):
            ref_names.extend(str(b).strip() for b in step['blocks'] if str(b).strip())
        elif step.get('block'):
            ref_names.append(str(step['block']).strip())
        for bn in ref_names:
            if bn and bn not in seen_blocks:
                seen_blocks.add(bn)
                blocks.append({
                    'name': bn,
                    'spawn_on_start': False,
                    'color': 'red',
                })

    # 应用命令行临时覆写（兼容 --mid-hold 与 --front-climb）
    for idx, step in enumerate(steps):
        if override_mid_hold_sec is not None and step['type'] == 'climb_ramp':
            step['mid_hold_sec'] = float(override_mid_hold_sec)
        if override_ramp_yaw_deg is not None:
            if step['type'] in ('climb_ramp', 'shift_to'):
                step['yaw_deg'] = float(override_ramp_yaw_deg)
            elif (
                step['type'] == 'nav_to'
                and idx + 1 < len(steps)
                and steps[idx + 1]['type'] == 'climb_ramp'
            ):
                step['yaw_deg'] = float(override_ramp_yaw_deg)

    return {
        'name': str(raw.get('name', path.stem)),
        'description': str(raw.get('description', '')),
        'source_file': str(path),
        'sim': sim,
        'control': control,
        'steps': steps,
    }


def emit_shell_vars(mission: dict[str, Any], sim_ws: Path) -> str:
    """导出经 shlex.quote 转义的 shell 变量赋值，供 run_mission.sh 直接 eval 加载。"""
    sim = mission['sim']
    sp = sim['spawn']
    ld = sim['lidar']
    ch = sim['chassis']
    needs_nav2 = any(s['type'] in ('nav_to', 'switch_map', 'set_speed') for s in mission['steps'])

    kv = {
        'MISSION_NAME': mission['name'],
        'MISSION_ROBOT_MODEL': sim['robot_model'],
        'MISSION_LOCALIZATION': sim['localization'],
        'MISSION_PRIOR_PCD': resolve_sim_path(sim['prior_pcd'], sim_ws),
        'MISSION_INITIAL_MAP': resolve_sim_path(sim['initial_map'], sim_ws),
        'MISSION_USE_STVL': 'true' if sim['use_stvl'] else 'false',
        'MISSION_NEEDS_NAV2': 'true' if needs_nav2 else 'false',
        'MISSION_SPAWN_X': f"{sp['x']:.4f}",
        'MISSION_SPAWN_Y': f"{sp['y']:.4f}",
        'MISSION_SURFACE_Z': f"{sp['surface_z']:.4f}",
        'MISSION_SPAWN_YAW_RAD': f"{math.radians(sp['yaw_deg']):.7f}",
        'MISSION_LIDAR_X': f"{ld['x']:.4f}",
        'MISSION_LIDAR_Y': f"{ld['y']:.4f}",
        'MISSION_LIDAR_HEIGHT': f"{ld['height']:.4f}",
        'MISSION_LIDAR_PITCH_DEG': f"{ld['pitch_deg']:.3f}",
        'MISSION_ARM_FOLDED': 'true' if ch['arm_folded'] else 'false',
        'MISSION_WITH_BLOCK': 'true' if ch['with_block'] else 'false',
        'MISSION_CASTER_COLLISION': 'true' if ch['caster_collision'] else 'false',
        'MISSION_BLOCKS_JSON': json.dumps(sim.get('blocks', []), ensure_ascii=False, separators=(',', ':')),
        'MISSION_STEP_COUNT': str(len(mission['steps'])),
    }
    return '\n'.join(f'{k}={shlex.quote(v)}' for k, v in kv.items())


def execute_mission_ros(mission: dict[str, Any], sim_ws: Path, odom_topic: str) -> None:
    """在 ROS 2 运行时按顺序执行解析后的统一仿真任务并打印 JSON 验收报告。"""
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from geometry_msgs.msg import PoseStamped, Twist
    from nav_msgs.msg import Odometry
    from nav2_msgs.action import NavigateToPose
    from nav2_msgs.srv import ClearEntireCostmap, LoadMap
    from r2_msgs.action import McuAction
    from r2_msgs.srv import SetMode
    from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
    from rcl_interfaces.srv import GetParameters, SetParameters
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String

    step_types = {s['type'] for s in mission['steps']}
    needs_nav2 = 'nav_to' in step_types
    needs_map_switch = 'switch_map' in step_types
    needs_speed_set = 'set_speed' in step_types
    needs_manipulator = bool(
        mission['sim'].get('blocks')
        or step_types.intersection({'grab_block', 'place_block', 'lift_claw', 'deliver_block'})
    )
    needs_climber = bool(step_types.intersection({'climb_l2', 'descend_l1', 'set_legs'}))

    class MissionRunnerNode(Node):
        def __init__(self) -> None:
            super().__init__('sim_mission_runner')
            self._odom_topic = odom_topic
            self._cmd_pub = self.create_publisher(Twist, '/cmd_vel_align', 10)
            self._last_odom: Odometry | None = None
            self._last_truth: Odometry | None = None
            self._reloc_samples: list[dict[str, Any]] = []

            self.create_subscription(Odometry, self._odom_topic, self._on_odom, 20)
            self.create_subscription(String, '/reloc/status', self._on_reloc_status, 20)
            if self._odom_topic != '/sim/chassis/odom':
                self.create_subscription(Odometry, '/sim/chassis/odom', self._on_truth, 20)

            self._mode_cli = self.create_client(SetMode, '/set_mode')
            self._nav_cli = ActionClient(self, NavigateToPose, '/navigate_to_pose') if needs_nav2 else None
            self._load_map_cli = self.create_client(LoadMap, '/map_server/load_map') if needs_map_switch else None
            self._clear_global_cli = (
                self.create_client(ClearEntireCostmap, '/global_costmap/clear_entirely_global_costmap')
                if needs_map_switch else None
            )
            self._clear_local_cli = (
                self.create_client(ClearEntireCostmap, '/local_costmap/clear_entirely_local_costmap')
                if needs_map_switch else None
            )
            self._ctrl_set_cli = (
                self.create_client(SetParameters, '/controller_server/set_parameters')
                if needs_speed_set else None
            )
            self._ctrl_get_cli = (
                self.create_client(GetParameters, '/controller_server/get_parameters')
                if needs_speed_set else None
            )
            self._smoother_set_cli = (
                self.create_client(SetParameters, '/velocity_smoother/set_parameters')
                if needs_speed_set else None
            )
            self._smoother_get_cli = (
                self.create_client(GetParameters, '/velocity_smoother/get_parameters')
                if needs_speed_set else None
            )
            self._mcu_action_cli = (
                ActionClient(self, McuAction, '/mcu_action')
                if (needs_manipulator or needs_climber) else None
            )
            self._manip_req_pub = self.create_publisher(String, '/sim/manipulator/request', 10) if needs_manipulator else None
            self._manip_state: dict[str, Any] | None = None
            self._manip_responses: dict[str, dict[str, Any]] = {}
            self._manip_seq = 0
            if needs_manipulator:
                latched_qos = QoSProfile(
                    depth=1, reliability=ReliabilityPolicy.RELIABLE,
                    durability=DurabilityPolicy.TRANSIENT_LOCAL,
                )
                self.create_subscription(String, '/sim/manipulator/state', self._on_manip_state, latched_qos)
                self.create_subscription(String, '/sim/manipulator/response', self._on_manip_response, latched_qos)

            self._climber_req_pub = self.create_publisher(String, '/sim/climber/request', 10) if needs_climber else None
            self._climber_state: dict[str, Any] | None = None
            self._climber_responses: dict[str, dict[str, Any]] = {}
            self._climber_seq = 0
            if needs_climber:
                climber_qos = QoSProfile(
                    depth=1, reliability=ReliabilityPolicy.RELIABLE,
                    durability=DurabilityPolicy.TRANSIENT_LOCAL,
                )
                self.create_subscription(String, '/sim/climber/state', self._on_climber_state, climber_qos)
                self.create_subscription(String, '/sim/climber/response', self._on_climber_response, climber_qos)

        def _on_odom(self, msg: Odometry) -> None:
            self._last_odom = msg

        def _on_truth(self, msg: Odometry) -> None:
            self._last_truth = msg

        def _on_reloc_status(self, msg: String) -> None:
            try:
                self._reloc_samples.append(json.loads(msg.data))
            except Exception:
                pass

        def _on_manip_state(self, msg: String) -> None:
            try:
                self._manip_state = json.loads(msg.data)
            except Exception:
                pass

        def _on_manip_response(self, msg: String) -> None:
            try:
                data = json.loads(msg.data)
                rid = str(data.get('req_id', ''))
                if rid:
                    self._manip_responses[rid] = data
            except Exception:
                pass

        def _on_climber_state(self, msg: String) -> None:
            try:
                self._climber_state = json.loads(msg.data)
            except Exception:
                pass

        def _on_climber_response(self, msg: String) -> None:
            try:
                data = json.loads(msg.data)
                rid = str(data.get('req_id', ''))
                if rid:
                    self._climber_responses[rid] = data
            except Exception:
                pass

        def truth_audit(self) -> dict[str, Any] | None:
            if self._last_odom is None or self._last_truth is None:
                return None
            ep = self._last_odom.pose.pose.position
            tp = self._last_truth.pose.pose.position
            _, _, eyaw = rpy_from_quat(self._last_odom.pose.pose.orientation)
            _, _, tyaw = rpy_from_quat(self._last_truth.pose.pose.orientation)
            return {
                'est_xyz': [round(ep.x, 4), round(ep.y, 4), round(ep.z, 4)],
                'truth_xyz': [round(tp.x, 4), round(tp.y, 4), round(tp.z, 4)],
                'xy_err_m': round(math.hypot(ep.x - tp.x, ep.y - tp.y), 4),
                'z_err_m': round(ep.z - tp.z, 4),
                'yaw_err_deg': round(math.degrees(abs(wrap_angle(eyaw - tyaw))), 2),
            }

        def reloc_summary(self) -> dict[str, Any] | None:
            if not self._reloc_samples:
                return None
            last = self._reloc_samples[-1]
            accepted = [s for s in self._reloc_samples if s.get('valid')]
            avg_ms = sum(float(s.get('elapsed_ms', 0.0)) for s in self._reloc_samples) / len(self._reloc_samples)
            avg_rmse = (
                sum(float(s.get('rmse_m', 0.0)) for s in accepted) / len(accepted)
                if accepted else None
            )
            return {
                'samples': len(self._reloc_samples),
                'match_count': int(last.get('match_count', len(self._reloc_samples))),
                'accept_count': int(last.get('accept_count', len(accepted))),
                'accept_rate': round(len(accepted) / max(1, len(self._reloc_samples)), 3),
                'avg_elapsed_ms': round(avg_ms, 2),
                'avg_accepted_rmse_m': round(avg_rmse, 4) if avg_rmse is not None else None,
                'last_map_odom_corr': last.get('map_odom_corr'),
            }

        def wait_ready(self, timeout_sec: float = 20.0) -> None:
            if not self._mode_cli.wait_for_service(timeout_sec=timeout_sec):
                raise RuntimeError('等待 /set_mode 超时')
            if self._nav_cli is not None and not self._nav_cli.wait_for_server(timeout_sec=timeout_sec):
                raise RuntimeError('等待 /navigate_to_pose 超时')
            deadline = time.monotonic() + timeout_sec
            while self._last_odom is None and time.monotonic() < deadline:
                rclpy.spin_once(self, timeout_sec=0.05)
            if self._last_odom is None:
                raise RuntimeError(f'未收到定位话题 {self._odom_topic}')
            if needs_manipulator or needs_climber:
                assert self._mcu_action_cli is not None
                if not self._mcu_action_cli.wait_for_server(timeout_sec=timeout_sec):
                    raise RuntimeError('等待 /mcu_action 超时')
            if needs_manipulator:
                m_deadline = time.monotonic() + timeout_sec
                while time.monotonic() < m_deadline:
                    rclpy.spin_once(self, timeout_sec=0.05)
                    st = self._manip_state
                    if st and st.get('ready'):
                        att = st.get('attached_states', {})
                        if all(v != 'attached' for v in att.values()):
                            break
                if not (self._manip_state and self._manip_state.get('ready')):
                    raise RuntimeError(f'等待 sim_manipulator 就绪超时：{self._manip_state}')
            if needs_climber:
                c_deadline = time.monotonic() + timeout_sec
                while time.monotonic() < c_deadline:
                    rclpy.spin_once(self, timeout_sec=0.05)
                    if self._climber_state and self._climber_state.get('ready'):
                        break
                if not (self._climber_state and self._climber_state.get('ready')):
                    raise RuntimeError(f'等待 sim_climber 就绪超时：{self._climber_state}')

        def set_mode(self, mode: int) -> None:
            req = SetMode.Request()
            req.mode = mode
            fut = self._mode_cli.call_async(req)
            rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
            resp = fut.result()
            if resp is None or not resp.success:
                raise RuntimeError(f'切换模式 {mode} 失败：{resp}')

        def publish_twist(self, vx: float, vy: float, wz: float) -> None:
            msg = Twist()
            msg.linear.x = float(vx)
            msg.linear.y = float(vy)
            msg.angular.z = float(wz)
            self._cmd_pub.publish(msg)

        def publish_world_twist(self, cur_yaw: float, wx: float, wy: float, wz: float) -> None:
            c, s = math.cos(cur_yaw), math.sin(cur_yaw)
            self.publish_twist(c * wx + s * wy, -s * wx + c * wy, wz)

        def state(self) -> dict[str, float]:
            assert self._last_odom is not None
            p = self._last_odom.pose.pose.position
            roll, pitch, yaw = rpy_from_quat(self._last_odom.pose.pose.orientation)
            tw = self._last_odom.twist.twist
            return {
                'x': p.x, 'y': p.y, 'z': p.z,
                'roll_deg': math.degrees(roll), 'pitch_deg': math.degrees(pitch),
                'yaw': yaw, 'yaw_deg': math.degrees(yaw),
                'vx': tw.linear.x, 'vy': tw.linear.y, 'vz': tw.linear.z, 'wz': tw.angular.z,
            }

        def round_state(self, st: dict[str, float]) -> dict[str, float]:
            return {k: round(v, 4) for k, v in st.items()}

        def spin_sleep(self, sec: float, keep_zero_cmd: bool = False) -> None:
            end_t = time.monotonic() + sec
            while time.monotonic() < end_t:
                if keep_zero_cmd:
                    self.publish_twist(0.0, 0.0, 0.0)
                rclpy.spin_once(self, timeout_sec=0.04)

        def wait_stopped(self, timeout_sec: float = 3.0, thresh: float = 0.03) -> bool:
            deadline = time.monotonic() + timeout_sec
            while time.monotonic() < deadline:
                self.publish_twist(0.0, 0.0, 0.0)
                rclpy.spin_once(self, timeout_sec=0.04)
                st = self.state()
                if max(abs(st['vx']), abs(st['vy']), abs(st['wz'])) < thresh:
                    return True
            return False

        def do_leave_box(self, step: dict[str, Any]) -> dict[str, Any]:
            st0 = self.state()
            target_y = step['target_y']
            if st0['y'] >= target_y:
                return {'skipped': True, 'reason': f'当前 y={st0["y"]:.3f} >= {target_y}'}
            target_x = st0['x']
            target_yaw = st0['yaw']
            self.set_mode(2)
            t0 = time.monotonic()
            while True:
                rclpy.spin_once(self, timeout_sec=0.04)
                st = self.state()
                if st['y'] >= target_y:
                    break
                if time.monotonic() - t0 > step['timeout_sec']:
                    self.publish_twist(0.0, 0.0, 0.0)
                    self.set_mode(0)
                    raise TimeoutError(f'离框超时：{self.round_state(st)}')
                wy = clamp(1.2 * (target_y + 0.05 - st['y']), 0.10, 0.30)
                wx = clamp(1.0 * (target_x - st['x']), -0.10, 0.10)
                wz = clamp(1.4 * wrap_angle(target_yaw - st['yaw']), -0.25, 0.25)
                self.publish_world_twist(st['yaw'], wx, wy, wz)
            self.publish_twist(0.0, 0.0, 0.0)
            self.set_mode(0)
            stopped = self.wait_stopped(timeout_sec=2.0)
            return {
                'elapsed_sec': round(time.monotonic() - t0, 3),
                'stopped_cleanly': stopped,
                'end_state': self.round_state(self.state()),
                'truth_audit': self.truth_audit(),
            }

        def do_nav_to(self, step: dict[str, Any]) -> dict[str, Any]:
            assert self._nav_cli is not None
            x, y = step['x'], step['y']
            yaw = math.radians(step['yaw_deg'])
            self.set_mode(1)
            goal = NavigateToPose.Goal()
            pose = PoseStamped()
            pose.header.frame_id = 'map'
            pose.header.stamp = self.get_clock().now().to_msg()
            pose.pose.position.x = x
            pose.pose.position.y = y
            qx, qy, qz, qw = yaw_to_quat(yaw)
            pose.pose.orientation.x = qx
            pose.pose.orientation.y = qy
            pose.pose.orientation.z = qz
            pose.pose.orientation.w = qw
            goal.pose = pose

            t0 = time.monotonic()
            send_fut = self._nav_cli.send_goal_async(goal)
            rclpy.spin_until_future_complete(self, send_fut, timeout_sec=5.0)
            handle = send_fut.result()
            if handle is None or not handle.accepted:
                raise RuntimeError(f'Nav2 目标 "{step["name"]}" ({x}, {y}) 被拒绝')
            res_fut = handle.get_result_async()
            while not res_fut.done():
                rclpy.spin_once(self, timeout_sec=0.05)
                if time.monotonic() - t0 > step['timeout_sec']:
                    handle.cancel_goal_async()
                    raise TimeoutError(f'Nav2 目标 "{step["name"]}" ({x}, {y}) 超时')
            wrapped = res_fut.result()
            stopped = self.wait_stopped(timeout_sec=3.0)
            end_st = self.state()
            res = {
                'target': {'x': x, 'y': y, 'yaw_deg': round(step['yaw_deg'], 2)},
                'action_status': int(wrapped.status),
                'elapsed_sec': round(time.monotonic() - t0, 3),
                'stopped_cleanly': stopped,
                'err_xy_m': round(math.hypot(end_st['x'] - x, end_st['y'] - y), 4),
                'err_yaw_deg': round(math.degrees(abs(wrap_angle(end_st['yaw'] - yaw))), 2),
                'end_state': self.round_state(end_st),
                'truth_audit': self.truth_audit(),
            }
            if int(wrapped.status) != 4:
                raise RuntimeError(f'Nav2 目标 "{step["name"]}" 失败（status={wrapped.status}）：{res}')
            return res

        def do_climb_ramp(self, step: dict[str, Any]) -> dict[str, Any]:
            target_x = step['target_x']
            target_y = step['target_y']
            target_yaw = math.radians(step['yaw_deg'])
            speed = step['speed']
            hold_sec = step['mid_hold_sec']
            self.set_mode(2)

            t0 = time.monotonic()
            last_log_t = -1.0
            max_lat_err = 0.0
            max_yaw_err_deg = 0.0
            mid_hold_report = None
            mid_hold_done = hold_sec <= 0.0

            while True:
                rclpy.spin_once(self, timeout_sec=0.04)
                st = self.state()
                now_el = time.monotonic() - t0
                if now_el - last_log_t >= 1.5:
                    last_log_t = now_el
                    print(
                        f'    [爬坡 {now_el:4.1f}s] pos=({st["x"]:.3f},{st["y"]:.3f},{st["z"]:.3f}) '
                        f'r={st["roll_deg"]:+5.1f}° p={st["pitch_deg"]:+5.1f}° y={st["yaw_deg"]:+6.1f}°',
                        file=sys.stderr, flush=True,
                    )
                max_lat_err = max(max_lat_err, abs(st['x'] - target_x))
                yaw_err = wrap_angle(target_yaw - st['yaw'])
                max_yaw_err_deg = max(max_yaw_err_deg, abs(math.degrees(yaw_err)))

                if not mid_hold_done and st['y'] <= 1.00 and st['z'] >= 0.25:
                    self.publish_twist(0.0, 0.0, 0.0)
                    self.set_mode(0)
                    self.wait_stopped(timeout_sec=2.0, thresh=0.03)
                    h_start = self.state()
                    self.spin_sleep(hold_sec, keep_zero_cmd=True)
                    h_end = self.state()
                    mid_hold_report = {
                        'hold_sec': hold_sec,
                        'drift_xy_mm': round(math.hypot(h_end['x'] - h_start['x'], h_end['y'] - h_start['y']) * 1000.0, 2),
                        'drift_z_mm': round((h_end['z'] - h_start['z']) * 1000.0, 2),
                    }
                    mid_hold_done = True
                    self.set_mode(2)
                    continue

                err_x = target_x - st['x']
                err_y = target_y - st['y']
                if abs(err_y) <= 0.04 and abs(err_x) <= 0.05 and abs(yaw_err) <= 0.06:
                    break
                if time.monotonic() - t0 > step['timeout_sec']:
                    self.publish_twist(0.0, 0.0, 0.0)
                    self.set_mode(0)
                    raise TimeoutError(f'爬坡 "{step["name"]}" 超时：{self.round_state(st)}')

                wy = clamp(1.2 * err_y, -speed, speed)
                if 0.0 < abs(wy) < 0.08 and abs(err_y) > 0.04:
                    wy = math.copysign(0.08, err_y)
                wx = clamp(1.5 * err_x, -0.12, 0.12)
                wz = clamp(1.6 * yaw_err, -0.30, 0.30)
                self.publish_world_twist(st['yaw'], wx, wy, wz)

            self.publish_twist(0.0, 0.0, 0.0)
            self.set_mode(0)
            stopped = self.wait_stopped(timeout_sec=3.0)
            return {
                'elapsed_sec': round(time.monotonic() - t0, 3),
                'ramp_max_lateral_err_m': round(max_lat_err, 4),
                'max_yaw_err_deg': round(max_yaw_err_deg, 2),
                'mid_ramp_hold': mid_hold_report,
                'stopped_cleanly': stopped,
                'end_state': self.round_state(self.state()),
                'truth_audit': self.truth_audit(),
            }

        def do_shift_to(self, step: dict[str, Any]) -> dict[str, Any]:
            target_x = step['target_x']
            target_y = step['target_y']
            target_yaw = math.radians(step['yaw_deg'])
            speed = step['speed']
            tol_xy = float(step.get('tol_xy_m', 0.020))
            tol_yaw = math.radians(float(step.get('tol_yaw_deg', 1.5)))
            self.set_mode(2)
            t0 = time.monotonic()
            while True:
                rclpy.spin_once(self, timeout_sec=0.04)
                st = self.state()
                err_x = target_x - st['x']
                err_y = target_y - st['y']
                yaw_err = wrap_angle(target_yaw - st['yaw'])
                dist = math.hypot(err_x, err_y)
                if dist <= tol_xy and abs(yaw_err) <= tol_yaw:
                    break
                if time.monotonic() - t0 > step['timeout_sec']:
                    self.publish_twist(0.0, 0.0, 0.0)
                    self.set_mode(0)
                    raise TimeoutError(f'平移 "{step["name"]}" 超时：{self.round_state(st)}')
                if dist > 1e-6:
                    # 柔和低速下限（0.025 m/s）确保精对位收敛至 1~2 cm 内而不来回过冲
                    v_mag = clamp(1.4 * dist, 0.025, speed)
                    wx = v_mag * (err_x / dist)
                    wy = v_mag * (err_y / dist)
                else:
                    wx, wy = 0.0, 0.0
                wz = clamp(1.8 * yaw_err, -0.35, 0.35)
                if abs(yaw_err) > tol_yaw * 0.5 and abs(wz) < 0.05:
                    wz = math.copysign(0.05, yaw_err)
                self.publish_world_twist(st['yaw'], wx, wy, wz)
            self.publish_twist(0.0, 0.0, 0.0)
            self.set_mode(0)
            stopped = self.wait_stopped(timeout_sec=3.0)
            return {
                'elapsed_sec': round(time.monotonic() - t0, 3),
                'stopped_cleanly': stopped,
                'end_state': self.round_state(self.state()),
                'truth_audit': self.truth_audit(),
            }

        def do_switch_map(self, step: dict[str, Any]) -> dict[str, Any]:
            assert self._load_map_cli is not None
            assert self._clear_global_cli is not None
            assert self._clear_local_cli is not None
            self.set_mode(0)
            self.wait_stopped(timeout_sec=2.0)
            map_url = resolve_sim_path(step['map'], sim_ws)
            for cli, label in (
                (self._load_map_cli, '/map_server/load_map'),
                (self._clear_global_cli, '/global_costmap/clear_entirely_global_costmap'),
                (self._clear_local_cli, '/local_costmap/clear_entirely_local_costmap'),
            ):
                if not cli.wait_for_service(timeout_sec=10.0):
                    raise RuntimeError(f'等待服务 {label} 超时')
            req = LoadMap.Request()
            req.map_url = map_url
            fut = self._load_map_cli.call_async(req)
            rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
            res = fut.result()
            if res is None or res.result != 0:
                raise RuntimeError(f'切换地图失败：{map_url} -> {res}')
            for cli in (self._clear_global_cli, self._clear_local_cli):
                cf = cli.call_async(ClearEntireCostmap.Request())
                rclpy.spin_until_future_complete(self, cf, timeout_sec=5.0)
            self.spin_sleep(0.4)
            return {'map_url': map_url, 'load_map_result': int(res.result)}

        def do_set_speed(self, step: dict[str, Any]) -> dict[str, Any]:
            assert self._ctrl_set_cli is not None
            assert self._ctrl_get_cli is not None
            assert self._smoother_set_cli is not None
            assert self._smoother_get_cli is not None
            for cli, label in (
                (self._ctrl_set_cli, '/controller_server/set_parameters'),
                (self._smoother_set_cli, '/velocity_smoother/set_parameters'),
            ):
                if not cli.wait_for_service(timeout_sec=10.0):
                    raise RuntimeError(f'等待服务 {label} 超时')

            vxy = step['max_vel_xy']
            vth = step['max_vel_theta']

            def _dp(name: str, val: float) -> Parameter:
                return Parameter(
                    name=name,
                    value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=val),
                )

            def _da(name: str, vals: list[float]) -> Parameter:
                return Parameter(
                    name=name,
                    value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE_ARRAY, double_array_value=vals),
                )

            f1 = self._ctrl_set_cli.call_async(SetParameters.Request(parameters=[
                _dp('FollowPath.max_vel_x', vxy),
                _dp('FollowPath.min_vel_x', -vxy),
                _dp('FollowPath.max_vel_y', vxy),
                _dp('FollowPath.min_vel_y', -vxy),
                _dp('FollowPath.max_speed_xy', vxy),
                _dp('FollowPath.max_vel_theta', vth),
            ]))
            rclpy.spin_until_future_complete(self, f1, timeout_sec=5.0)
            f2 = self._smoother_set_cli.call_async(SetParameters.Request(parameters=[
                _da('max_velocity', [vxy, vxy, vth]),
                _da('min_velocity', [-vxy, -vxy, -vth]),
            ]))
            rclpy.spin_until_future_complete(self, f2, timeout_sec=5.0)

            g1 = self._ctrl_get_cli.call_async(GetParameters.Request(names=['FollowPath.max_speed_xy']))
            rclpy.spin_until_future_complete(self, g1, timeout_sec=5.0)
            g2 = self._smoother_get_cli.call_async(GetParameters.Request(names=['max_velocity']))
            rclpy.spin_until_future_complete(self, g2, timeout_sec=5.0)
            return {
                'verified_dwb_max_speed_xy': round(g1.result().values[0].double_value, 4),
                'verified_smoother_max_velocity': [round(v, 4) for v in g2.result().values[0].double_array_value],
            }

        def _call_mcu_action(self, command: int, timeout_sec: float = 4.0) -> dict[str, Any]:
            """调用 r2_mcu 的 McuAction 走真实机构安全互锁（受理即锁 MODE_STOP）。"""
            assert self._mcu_action_cli is not None
            goal = McuAction.Goal()
            goal.command = int(command)
            goal.timeout_sec = float(timeout_sec)
            send_fut = self._mcu_action_cli.send_goal_async(goal)
            rclpy.spin_until_future_complete(self, send_fut, timeout_sec=5.0)
            handle = send_fut.result()
            if handle is None or not handle.accepted:
                raise RuntimeError(f'McuAction(command={command}) 被拒绝')
            res_fut = handle.get_result_async()
            rclpy.spin_until_future_complete(self, res_fut, timeout_sec=timeout_sec + 3.0)
            wrapped = res_fut.result()
            if wrapped is None or not wrapped.result.success:
                raise RuntimeError(f'McuAction(command={command}) 执行失败：{wrapped}')
            return {'action_id': int(wrapped.result.action_id), 'code': int(wrapped.result.code)}

        def _call_manipulator(self, payload: dict[str, Any], timeout_sec: float = 12.0) -> dict[str, Any]:
            assert self._manip_req_pub is not None
            self._manip_seq += 1
            req_id = f'req_{self._manip_seq}_{int(time.monotonic() * 1000)}'
            body = dict(payload)
            body['req_id'] = req_id
            msg = String()
            msg.data = json.dumps(body, ensure_ascii=False)
            self._manip_req_pub.publish(msg)
            deadline = time.monotonic() + float(timeout_sec)
            while time.monotonic() < deadline:
                rclpy.spin_once(self, timeout_sec=0.04)
                if req_id in self._manip_responses:
                    resp = self._manip_responses.pop(req_id)
                    if not resp.get('ok'):
                        raise RuntimeError(f'仿真机构执行失败：{resp.get("message")} | audit={resp.get("audit")}')
                    return resp
            raise TimeoutError(f'等待 sim_manipulator 响应超时：{body}')

        def _call_climber(self, payload: dict[str, Any], timeout_sec: float = 60.0) -> dict[str, Any]:
            assert self._climber_req_pub is not None
            self._climber_seq += 1
            req_id = f'climb_{self._climber_seq}_{int(time.monotonic() * 1000)}'
            body = dict(payload)
            body['req_id'] = req_id
            msg = String()
            msg.data = json.dumps(body, ensure_ascii=False)
            self._climber_req_pub.publish(msg)
            deadline = time.monotonic() + float(timeout_sec)
            while time.monotonic() < deadline:
                rclpy.spin_once(self, timeout_sec=0.04)
                if req_id in self._climber_responses:
                    resp = self._climber_responses.pop(req_id)
                    if not resp.get('ok'):
                        raise RuntimeError(f'仿真跨台执行失败：{resp.get("message")} | audit={resp.get("audit")}')
                    return resp
            raise TimeoutError(f'等待 sim_climber 响应超时：{body}')

        def do_climb_l2(self, step: dict[str, Any]) -> dict[str, Any]:
            self.set_mode(0)
            self.wait_stopped(timeout_sec=2.0)
            t0 = time.monotonic()
            # 经现有 McuAction(LIFT) 走通 r2_mcu 的 STOP 互锁，跨台期间上位机速度出口保持锁定 STOP
            mcu_res = self._call_mcu_action(McuAction.Goal.LIFT)
            resp = self._call_climber({
                'action': 'climb_l2',
                'edge': step['edge'],
                'along': step['along'],
                'l2_safe_s': step['l2_safe_s'],
                'leg_speed': step['leg_speed'],
                'drive_speed': step['drive_speed'],
            }, timeout_sec=step['timeout_sec'])
            return {
                'elapsed_sec': round(time.monotonic() - t0, 3),
                'mcu_action': mcu_res,
                'climber_audit': resp.get('audit'),
                'end_state': self.round_state(self.state()),
                'truth_audit': self.truth_audit(),
            }

        def do_descend_l1(self, step: dict[str, Any]) -> dict[str, Any]:
            self.set_mode(0)
            self.wait_stopped(timeout_sec=2.0)
            t0 = time.monotonic()
            mcu_res = self._call_mcu_action(McuAction.Goal.LIFT)
            resp = self._call_climber({
                'action': 'descend_l1',
                'edge': step['edge'],
                'along': step['along'],
                'l1_exit_s': step['l1_exit_s'],
                'leg_speed': step['leg_speed'],
                'drive_speed': step['drive_speed'],
            }, timeout_sec=step['timeout_sec'])
            return {
                'elapsed_sec': round(time.monotonic() - t0, 3),
                'mcu_action': mcu_res,
                'climber_audit': resp.get('audit'),
                'end_state': self.round_state(self.state()),
                'truth_audit': self.truth_audit(),
            }

        def do_set_legs(self, step: dict[str, Any]) -> dict[str, Any]:
            self.set_mode(0)
            self.wait_stopped(timeout_sec=2.0)
            t0 = time.monotonic()
            mcu_res = self._call_mcu_action(McuAction.Goal.LIFT)
            resp = self._call_climber({
                'action': 'set_legs',
                'leg_m': step['leg_m'],
                'leg_speed': step['leg_speed'],
            }, timeout_sec=step['timeout_sec'])
            return {
                'elapsed_sec': round(time.monotonic() - t0, 3),
                'mcu_action': mcu_res,
                'climber_audit': resp.get('audit'),
                'end_state': self.round_state(self.state()),
                'truth_audit': self.truth_audit(),
            }

        def do_grab_block(self, step: dict[str, Any]) -> dict[str, Any]:
            self.set_mode(0)
            self.wait_stopped(timeout_sec=2.0)
            t0 = time.monotonic()
            mcu_res = self._call_mcu_action(McuAction.Goal.GRAB)
            req: dict[str, Any] = {
                'action': 'grab',
                'block': step['block'],
                'stack_count': step.get('stack_count', 1),
                'tol_xy_m': step['tol_xy_m'],
                'tol_yaw_deg': step['tol_yaw_deg'],
                'cruise_lift_m': step['cruise_lift_m'],
            }
            if step.get('blocks'):
                req['blocks'] = list(step['blocks'])
            resp = self._call_manipulator(req, timeout_sec=step['timeout_sec'])
            return {
                'elapsed_sec': round(time.monotonic() - t0, 3),
                'mcu_action': mcu_res,
                'held_block': resp.get('held_block'),
                'held_blocks': resp.get('held_blocks'),
                'manipulator_audit': resp.get('audit'),
                'truth_audit': self.truth_audit(),
            }

        def do_place_block(self, step: dict[str, Any]) -> dict[str, Any]:
            self.set_mode(0)
            self.wait_stopped(timeout_sec=2.0)
            t0 = time.monotonic()
            mcu_res = self._call_mcu_action(McuAction.Goal.RELEASE)
            req: dict[str, Any] = {
                'action': 'place',
                'layer': step['layer'],
                'clearance_m': step['clearance_m'],
                'auto_stack': step['auto_stack'],
            }
            if 'target_x' in step and 'target_y' in step:
                req['target_x'] = step['target_x']
                req['target_y'] = step['target_y']
            if 'support_top_z' in step:
                req['support_top_z'] = step['support_top_z']
            resp = self._call_manipulator(req, timeout_sec=step['timeout_sec'])
            return {
                'elapsed_sec': round(time.monotonic() - t0, 3),
                'mcu_action': mcu_res,
                'manipulator_audit': resp.get('audit'),
                'truth_audit': self.truth_audit(),
            }

        def do_lift_claw(self, step: dict[str, Any]) -> dict[str, Any]:
            self.set_mode(0)
            self.wait_stopped(timeout_sec=2.0)
            t0 = time.monotonic()
            mcu_res = self._call_mcu_action(McuAction.Goal.LIFT)
            req: dict[str, Any] = {'action': 'lift'}
            if 'support_top_z' in step:
                req['support_top_z'] = step['support_top_z']
            if 'layer' in step:
                req['layer'] = step['layer']
                req['clearance_m'] = step['clearance_m']
            else:
                req['lift_m'] = step['lift_m']
            resp = self._call_manipulator(req, timeout_sec=step['timeout_sec'])
            return {
                'elapsed_sec': round(time.monotonic() - t0, 3),
                'mcu_action': mcu_res,
                'manipulator_audit': resp.get('audit'),
                'truth_audit': self.truth_audit(),
            }

        def do_deliver_block(self, step: dict[str, Any]) -> dict[str, Any]:
            # 确保车体先停稳再动态生成地石，避免生成瞬间 DetachableJoint 秒解绑时发生牵扯
            self.set_mode(0)
            self.wait_stopped(timeout_sec=2.0)
            t0 = time.monotonic()
            req: dict[str, Any] = {
                'action': 'deliver',
                'block': step['block'],
                'x': step['x'],
                'y': step['y'],
                'z': step['z'],
                'yaw_deg': step['yaw_deg'],
                'stack_gap_m': step.get('stack_gap_m', 0.002),
            }
            if step.get('blocks'):
                req['blocks'] = list(step['blocks'])
            resp = self._call_manipulator(req, timeout_sec=step['timeout_sec'])
            return {
                'elapsed_sec': round(time.monotonic() - t0, 3),
                'manipulator_audit': resp.get('audit'),
            }

        def do_wait(self, step: dict[str, Any]) -> dict[str, Any]:
            self.set_mode(0)
            self.wait_stopped(timeout_sec=2.0)
            s0 = self.state()
            self.spin_sleep(step['sec'], keep_zero_cmd=True)
            s1 = self.state()
            return {
                'wait_sec': step['sec'],
                'drift_xy_mm': round(math.hypot(s1['x'] - s0['x'], s1['y'] - s0['y']) * 1000.0, 2),
                'drift_z_mm': round((s1['z'] - s0['z']) * 1000.0, 2),
                'truth_audit': self.truth_audit(),
            }

    rclpy.init()
    node = MissionRunnerNode()
    try:
        node.wait_ready()
        if mission['control']['settle_sec'] > 0:
            node.spin_sleep(mission['control']['settle_sec'])
        t_all = time.monotonic()
        results: list[dict[str, Any]] = []
        total_n = len(mission['steps'])
        for idx, step in enumerate(mission['steps'], start=1):
            stype = step['type']
            print(f'[步骤 {idx}/{total_n}] ({stype}) {step["name"]}...', file=sys.stderr, flush=True)
            if stype == 'leave_box':
                r = node.do_leave_box(step)
            elif stype == 'nav_to':
                r = node.do_nav_to(step)
            elif stype == 'climb_ramp':
                r = node.do_climb_ramp(step)
            elif stype == 'climb_l2':
                r = node.do_climb_l2(step)
            elif stype == 'descend_l1':
                r = node.do_descend_l1(step)
            elif stype == 'set_legs':
                r = node.do_set_legs(step)
            elif stype == 'shift_to':
                r = node.do_shift_to(step)
            elif stype == 'switch_map':
                r = node.do_switch_map(step)
            elif stype == 'set_speed':
                r = node.do_set_speed(step)
            elif stype == 'wait':
                r = node.do_wait(step)
            elif stype == 'grab_block':
                r = node.do_grab_block(step)
            elif stype == 'place_block':
                r = node.do_place_block(step)
            elif stype == 'lift_claw':
                r = node.do_lift_claw(step)
            elif stype == 'deliver_block':
                r = node.do_deliver_block(step)
            else:
                raise ValueError(f'未处理的步骤类型：{stype}')
            ta = r.get('truth_audit')
            ta_txt = (
                f'，真值误差 {ta["xy_err_m"]*100:.2f} cm / {ta["yaw_err_deg"]:.2f}°'
                if isinstance(ta, dict) else ''
            )
            box_txt = ''
            ma = r.get('manipulator_audit')
            if isinstance(ma, dict) and isinstance(ma.get('settled'), dict):
                st_aud = ma['settled']
                if st_aud.get('inside_green_box') is not None:
                    flag = '绿框内得分' if st_aud['inside_green_box'] else '出绿框'
                    n_st = int(ma.get('stack_count', 1))
                    tag = f'{n_st}层叠塔{flag}' if n_st >= 2 else flag
                    box_txt = f'，[{tag} 最严余量 {st_aud["green_box_margin_cm"]:+.2f} cm / 顶高 {st_aud["top_z_m"]:.3f} m]'
            ca = r.get('climber_audit')
            if isinstance(ca, dict) and ca.get('final_z_m') is not None:
                box_txt += f'，[跨台落稳 z={ca["final_z_m"]:.3f} m / 最大倾角 {ca.get("max_tilt_deg", 0.0):.2f}°]'
            el_txt = f'耗时 {r["elapsed_sec"]:.2f}s' if 'elapsed_sec' in r else '完成'
            print(f'  -> {el_txt}{ta_txt}{box_txt}', file=sys.stderr, flush=True)
            results.append({'index': idx, 'type': stype, 'name': step['name'], 'result': r})

        node.set_mode(0)
        report = {
            'mission_name': mission['name'],
            'mission_file': mission['source_file'],
            'localization': mission['sim']['localization'],
            'lidar': mission['sim']['lidar'],
            'odom_topic': odom_topic,
            'step_count': total_n,
            'steps': results,
            'final_stop_verified': node.wait_stopped(timeout_sec=2.0),
            'final_truth_audit': node.truth_audit(),
            'final_blocks_state': (
                node._manip_state.get('blocks') if isinstance(node._manip_state, dict) else None
            ),
            'prior_pcd_reloc_summary': node.reloc_summary(),
            'total_elapsed_sec': round(time.monotonic() - t_all, 3),
        }
        print(json.dumps(report, ensure_ascii=False, indent=2))
    finally:
        try:
            node.publish_twist(0.0, 0.0, 0.0)
            node.set_mode(0)
        except Exception:
            pass
        try:
            node.destroy_node()
        except Exception:
            pass
        try:
            rclpy.try_shutdown()
        except Exception:
            pass


def main() -> None:
    sim_ws_default = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description='R2 仿真统一 YAML 任务解析与执行器')
    parser.add_argument(
        '--mission',
        default=str(sim_ws_default / 'config/missions/demo.yaml'),
        help='任务 YAML 文件路径',
    )
    parser.add_argument('--sim-ws', default=str(sim_ws_default), help='r2_sim_ws 根目录')
    parser.add_argument('--odom-topic', default='/localization/odom', help='闭环控制订阅的里程计话题')
    parser.add_argument('--override-localization', default='', help='可选临时覆写定位模式')
    parser.add_argument('--override-mid-hold-sec', type=float, default=None, help='可选临时覆写坡中驻停秒数')
    parser.add_argument('--override-ramp-yaw-deg', type=float, default=None, help='可选临时覆写爬坡/横移朝向(度)')
    parser.add_argument('--override-lidar-mount', default='', choices=['', 'center', 'front', 'front_45'],
                        help='可选临时覆写雷达安装位姿预设：center(居中44cm/10°)、front(前装40cm/15°)、front_45(前装45cm/15°)')
    parser.add_argument('--dump-launch-env', action='store_true', help='仅校验 YAML 并输出 shell 启动变量，不连 ROS')
    parser.add_argument('--validate-only', action='store_true', help='仅离线校验 YAML 格式并打印摘要')
    args = parser.parse_args()

    sim_ws = Path(args.sim_ws).expanduser().resolve()
    mission = load_mission_yaml(
        args.mission,
        override_localization=args.override_localization,
        override_mid_hold_sec=args.override_mid_hold_sec,
        override_ramp_yaw_deg=args.override_ramp_yaw_deg,
        override_lidar_mount=args.override_lidar_mount,
    )
    if args.dump_launch_env:
        print(emit_shell_vars(mission, sim_ws))
        return
    if args.validate_only:
        print(json.dumps({
            'valid': True,
            'name': mission['name'],
            'localization': mission['sim']['localization'],
            'step_count': len(mission['steps']),
        }, ensure_ascii=False, indent=2))
        return
    execute_mission_ros(mission, sim_ws, args.odom_topic)


if __name__ == '__main__':
    main()
