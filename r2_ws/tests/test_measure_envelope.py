"""r2_ws/tool/measure_envelope.py 离线核心算法与 CLI 回归单元测试。"""

from __future__ import annotations

import json
import math
from pathlib import Path
import sys
import tempfile
import unittest

import numpy as np

TOOL_DIR = Path(__file__).resolve().parents[1] / 'tool'
if str(TOOL_DIR) not in sys.path:
    sys.path.insert(0, str(TOOL_DIR))

import measure_envelope as me  # noqa: E402


class TestMeasureEnvelope(unittest.TestCase):
    def test_lidar_to_base_transform_center_and_front_mounts(self):
        # 1. 居中 44 cm / 10°：传感器原点在 base_link 应精确落在 (0, 0, 0.44)
        p0 = me.transform_lidar_to_base(np.array([[0.0, 0.0, 0.0]]), 0.0, 0.0, 0.44, 10.0)
        np.testing.assert_allclose(p0[0], [0.0, 0.0, 0.44], atol=1e-9)

        # 2. 沿传感器 +X 方向 1.0 m 的点，绕 +Y 轴俯倾 +10° 后，应向下偏 sin(10°)
        p1 = me.transform_lidar_to_base(np.array([[1.0, 0.0, 0.0]]), 0.0, 0.0, 0.44, 10.0)
        np.testing.assert_allclose(
            p1[0],
            [math.cos(math.radians(10.0)), 0.0, 0.44 - math.sin(math.radians(10.0))],
            atol=1e-9,
        )

        # 3. 前装 40 cm / 15° 预设一致性
        self.assertEqual(me.LIDAR_MOUNT_PRESETS['center'], (0.0, 0.0, 0.44, 10.0))
        self.assertEqual(me.LIDAR_MOUNT_PRESETS['front'], (0.275, 0.0, 0.40, 15.0))

    def test_voxel_neighborhood_denoise_drops_isolated_outliers_and_keeps_thin_arm(self):
        rng = np.random.default_rng(7)
        # 细长机械臂扫掠点云（连片实体）
        arm = np.column_stack([
            rng.uniform(-0.02, 0.06, 300),
            rng.uniform(0.22, 0.56, 300),
            rng.uniform(0.30, 0.56, 300),
        ])
        # 5 个远离实体的孤立单点飞点
        outliers = np.array([
            [0.85, 0.85, 1.20],
            [-0.90, -0.80, 0.90],
            [0.70, -0.95, 0.50],
            [-0.75, 0.90, 1.10],
            [0.95, 0.10, 0.80],
        ])
        res = me.compute_envelope_box(
            'arm', np.vstack([arm, outliers]), margin_m=0.03, floor_cut_m=0.03, min_neighbor_hits=3
        )
        self.assertIsNotNone(res)
        assert res is not None
        # 孤立飞点必须被彻底剔除，推荐盒紧贴真实细臂外廓 + 3 cm
        self.assertLess(res.padded_bounds[1], 0.12)
        self.assertGreater(res.padded_bounds[2], 0.15)
        self.assertLess(res.padded_bounds[3], 0.62)
        self.assertLess(res.padded_bounds[5], 0.62)

    def test_floor_cut_protects_ground_plane_from_padding(self):
        # 最低点位于 z=0.04 m，加 3 cm 余量后底面仍不得低于 floor_cut_m=0.03 m
        pts = np.array([
            [0.0, -0.45, 0.04],
            [0.01, -0.45, 0.045],
            [0.0, -0.46, 0.05],
            [0.01, -0.46, 0.30],
        ])
        res = me.compute_envelope_box('claw', pts, margin_m=0.03, floor_cut_m=0.03, min_neighbor_hits=2)
        self.assertIsNotNone(res)
        assert res is not None
        self.assertAlmostEqual(res.padded_bounds[4], 0.03, places=4)

    def test_diff_mode_isolates_moving_claw_from_static_chassis_and_clutter(self):
        rng = np.random.default_rng(123)
        # 静态背景（车架 + 旁边实验室铁架）
        bg = np.vstack([
            np.column_stack([rng.uniform(-0.35, 0.30, 800), rng.uniform(-0.30, 0.28, 800), rng.uniform(0.15, 0.68, 800)]),
            np.column_stack([rng.uniform(0.55, 0.75, 400), rng.uniform(0.40, 0.60, 400), rng.uniform(0.10, 1.00, 400)]),
        ])
        # 活动期仅新增右侧升降抱石夹爪（带 ±8 mm 测距抖动的静态背景）
        bg_jitter = bg + rng.normal(0.0, 0.005, size=bg.shape)
        claw = np.column_stack([
            rng.uniform(-0.18, 0.18, 600),
            rng.uniform(-0.66, -0.34, 600),
            rng.uniform(0.10, 0.92, 600),
        ])
        moving = me.subtract_static_background(np.vstack([bg_jitter, claw]), bg, voxel_size_m=0.02, dilate_voxels=1)
        res = me.compute_envelope_box('claw', moving, margin_m=0.03, floor_cut_m=0.03, min_neighbor_hits=3)
        self.assertIsNotNone(res)
        assert res is not None
        # 铁架（x>0.55, y>0.40）和车架（y>-0.30）均被干净减去，仅留右侧夹爪包络
        self.assertLess(res.padded_bounds[1], 0.25)
        self.assertGreater(res.padded_bounds[0], -0.25)
        self.assertLess(res.padded_bounds[3], -0.28)
        self.assertGreater(res.padded_bounds[2], -0.72)
        self.assertGreater(res.padded_bounds[5], 0.90)

    def test_demo_cli_and_pcd_roundtrip(self):
        # 1. --demo all & diff 均返回 0
        self.assertEqual(me.main(['--demo', '--mode', 'all', '--no-save']), 0)
        self.assertEqual(me.main(['--demo', '--mode', 'diff', '--name', 'demo_mech', '--no-save']), 0)

        # 2. 离线 ASCII PCD 读写与 JSON 报告输出校验
        with tempfile.TemporaryDirectory() as td:
            pcd_path = Path(td) / 'scan.pcd'
            out_json = Path(td) / 'report.json'
            static_l, active_l = me._generate_demo_pointclouds(0.0, 0.0, 0.44, 10.0)
            lines = [
                '# .PCD v0.7',
                'VERSION 0.7',
                'FIELDS x y z',
                'SIZE 4 4 4',
                'TYPE F F F',
                'COUNT 1 1 1',
                f'WIDTH {len(active_l)}',
                'HEIGHT 1',
                f'POINTS {len(active_l)}',
                'DATA ascii',
            ] + [f'{p[0]:.5f} {p[1]:.5f} {p[2]:.5f}' for p in active_l]
            pcd_path.write_text('\n'.join(lines) + '\n', encoding='utf-8')
            rc = me.main(['--from-pcd', str(pcd_path), '--mode', 'all', '--output', str(out_json)])
            self.assertEqual(rc, 0)
            rep = json.loads(out_json.read_text(encoding='utf-8'))
            self.assertIn('body_box', rep['envelopes'])
            self.assertIn('claw_block_box', rep['envelopes'])
            self.assertIn('arm_box', rep['envelopes'])
            self.assertIsNotNone(rep['envelopes']['claw_block_box'])
            self.assertIsNotNone(rep['envelopes']['arm_box'])


if __name__ == '__main__':
    unittest.main(verbosity=2)
