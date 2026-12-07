"""一键在 RViz2 中查看仿真扫出的 .pcd 点云图，并自动或指定按前倾角摆平到 map 水平系。"""

from __future__ import annotations

import argparse
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

TOOLS_DIR = Path(__file__).resolve().parent
WS_DIR = TOOLS_DIR.parent
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

from lio_pitch_bench import (  # noqa: E402
    _rot_from_rpy,
    load_pcd_xyz,
    load_sdf_collision_boxes,
    point_to_boxes_surface_distance,
)


def find_latest_pcd(maps_dir: Path) -> Path:
    """返回 ~/robot_data/sim/maps 下最新修改的非空 .pcd 文件。"""
    if not maps_dir.is_dir():
        raise FileNotFoundError(f'点云目录不存在：{maps_dir}')
    candidates = sorted(
        (p for p in maps_dir.glob('*.pcd') if p.is_file() and p.stat().st_size > 0),
        key=lambda p: p.stat().st_mtime,
        reverse=True,
    )
    if not candidates:
        raise FileNotFoundError(f'未在 {maps_dir} 下找到非空 .pcd 文件')
    return candidates[0]


def infer_pitch_deg(
    pcd_path: Path,
    sdf_path: Path,
    spawn_x: float,
    spawn_y: float,
    lidar_z: float,
    candidates_deg: tuple[float, ...] = (0.0, 10.0, 15.0, 20.0),
) -> tuple[float, dict[str, float]]:
    """通过比较候选前倾角旋回世界系后到真实场地碰撞面的中位距离，自动识别扫图倾角。"""
    import numpy as np

    pts_init = load_pcd_xyz(pcd_path)
    if pts_init.shape[0] == 0:
        return 0.0, {}
    non_origin = pts_init[np.linalg.norm(pts_init, axis=1) > 0.05]
    if non_origin.shape[0] == 0:
        return 0.0, {}

    probe = non_origin[::max(1, len(non_origin) // 2000)]
    boxes = load_sdf_collision_boxes(sdf_path)
    origin = np.array([spawn_x, spawn_y, lidar_z], dtype=np.float64)

    scores: dict[str, float] = {}
    best_deg = candidates_deg[0]
    best_med = float('inf')
    for deg in candidates_deg:
        rot = _rot_from_rpy(0.0, math.radians(deg), 0.0)
        dists = point_to_boxes_surface_distance(probe @ rot.T + origin, boxes)
        med_cm = round(float(np.median(dists)) * 100.0, 2)
        scores[f'{deg:g}°'] = med_cm
        if med_cm < best_med:
            best_med = med_cm
            best_deg = deg
    return best_deg, scores


def _kill_group(proc: subprocess.Popen, sig: int) -> None:
    """向子进程所属独立进程组发送信号，忽略已退出的进程组。"""
    try:
        os.killpg(proc.pid, sig)
    except OSError:
        pass


def stop_processes(procs: list[subprocess.Popen]) -> None:
    """按独立进程组向 ros2 run 及其拉起的实际 C++ 节点发 SIGINT，超时依次升为 SIGTERM / SIGKILL。"""
    for proc in procs:
        if proc.poll() is None:
            _kill_group(proc, signal.SIGINT)
    deadline = time.monotonic() + 3.0
    for proc in procs:
        remaining = max(0.0, deadline - time.monotonic())
        if proc.poll() is None:
            try:
                proc.wait(timeout=remaining)
            except subprocess.TimeoutExpired:
                pass
    for proc in procs:
        _kill_group(proc, signal.SIGTERM)
    deadline_term = time.monotonic() + 1.5
    for proc in procs:
        remaining = max(0.0, deadline_term - time.monotonic())
        if proc.poll() is None:
            try:
                proc.wait(timeout=remaining)
            except subprocess.TimeoutExpired:
                _kill_group(proc, signal.SIGKILL)
                proc.wait()


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description='一键用 RViz2 查看并摆平仿真 .pcd 点云地图')
    parser.add_argument('pcd', nargs='?', default='', help='要查看的 .pcd 路径（留空则自动选 ~/robot_data/sim/maps 最新文件）')
    parser.add_argument('--pitch-deg', default='auto', help='雷达前倾角（度），默认 auto 自动识别 0/10/15/20°')
    parser.add_argument('--spawn-x', type=float, default=-2.2, help='扫图起点 X（m，默认 -2.2）')
    parser.add_argument('--spawn-y', type=float, default=0.5, help='扫图起点 Y（m，默认 0.5）')
    parser.add_argument('--lidar-z', type=float, default=1.20, help='扫图光心场地 Z（m，默认 1.20）')
    parser.add_argument('--period-ms', type=int, default=1000, help='pcd_to_pointcloud 重发周期（ms，默认 1000）')
    parser.add_argument('--no-rviz', action='store_true', help='仅启动点云与静态 TF 发布，不开启 RViz2（供无桌面冒烟测试）')
    parser.add_argument('--duration-sec', type=float, default=0.0, help='可选运行秒数，超时自动退出（<=0 表示一直运行到关窗或 Ctrl+C）')
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    if args.pcd:
        pcd_path = Path(args.pcd).expanduser().resolve()
    else:
        pcd_path = find_latest_pcd(Path.home() / 'robot_data/sim/maps')

    if not pcd_path.is_file() or pcd_path.stat().st_size == 0:
        raise FileNotFoundError(f'.pcd 文件不存在或为空：{pcd_path}')

    sdf_path = WS_DIR / 'worlds/nvwa_v3.sdf'
    if str(args.pitch_deg).strip().lower() == 'auto':
        pitch_deg, scores = infer_pitch_deg(pcd_path, sdf_path, args.spawn_x, args.spawn_y, args.lidar_z)
        print(f'[view_pcd] 自动识别倾角：{pitch_deg:g}°（候选到真实面中位误差 cm：{scores}）', flush=True)
    else:
        pitch_deg = float(args.pitch_deg)
        if not math.isfinite(pitch_deg) or abs(pitch_deg) > 45.0:
            raise ValueError(f'无效 --pitch-deg={args.pitch_deg}')

    pitch_rad = math.radians(pitch_deg)
    rviz_cfg = WS_DIR / 'config/pcd_viewer.rviz'
    print(f'[view_pcd] 文件：{pcd_path} ({pcd_path.stat().st_size / 1024:.1f} KB)', flush=True)
    print(
        f'[view_pcd] map→camera_init: xyz=({args.spawn_x:.2f}, {args.spawn_y:.2f}, {args.lidar_z:.2f}), '
        f'pitch={pitch_deg:g}° ({pitch_rad:.6f} rad)',
        flush=True,
    )

    procs: list[subprocess.Popen] = []
    stopping = False

    def handle_sig(_signum, _frame):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, handle_sig)
    signal.signal(signal.SIGTERM, handle_sig)

    try:
        pcd_cmd = [
            'ros2', 'run', 'pcl_ros', 'pcd_to_pointcloud', '--ros-args',
            '-p', f'file_name:={pcd_path}',
            '-p', 'tf_frame:=camera_init',
            '-p', f'publishing_period_ms:={args.period_ms}',
        ]
        tf_cmd = [
            'ros2', 'run', 'tf2_ros', 'static_transform_publisher',
            '--x', f'{args.spawn_x:.6f}',
            '--y', f'{args.spawn_y:.6f}',
            '--z', f'{args.lidar_z:.6f}',
            '--roll', '0',
            '--pitch', f'{pitch_rad:.9f}',
            '--yaw', '0',
            '--frame-id', 'map',
            '--child-frame-id', 'camera_init',
        ]
        procs.append(subprocess.Popen(pcd_cmd, start_new_session=True))
        procs.append(subprocess.Popen(tf_cmd, start_new_session=True))
        time.sleep(0.6)

        rviz_proc = None
        if not args.no_rviz:
            rviz_cmd = ['rviz2', '-d', str(rviz_cfg)]
            rviz_proc = subprocess.Popen(rviz_cmd, start_new_session=True)
            procs.append(rviz_proc)
            print('[view_pcd] 已打开 RViz2，关闭窗口或按 Ctrl+C 即可退出。', flush=True)
        else:
            print('[view_pcd] 无窗口模式已启动 /cloud_pcd 与 /tf_static。', flush=True)

        start = time.monotonic()
        while not stopping:
            if rviz_proc is not None and rviz_proc.poll() is not None:
                break
            if args.duration_sec > 0.0 and (time.monotonic() - start) >= args.duration_sec:
                break
            if procs[0].poll() is not None or procs[1].poll() is not None:
                print('[view_pcd] 后台发布进程意外退出，正在收尾。', file=sys.stderr, flush=True)
                return 1
            time.sleep(0.15)
        return 0
    finally:
        stop_processes(procs)


if __name__ == '__main__':
    raise SystemExit(main())
