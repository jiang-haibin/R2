"""r2_nav 与仿真导航工具链的本机离线单元测试（零 ROS 运行时依赖）。

覆盖：
1. Nav2 YAML / 极简行为树 XML 约束校验（无 AMCL、无 BackUp/Spin、非圆形 footprint、速度 <= mcu.yaml）；
2. 仿真理想定位 SE(2) 换算与时间戳/NaN 防护；
3. 点云刚体变换、z_rel 高度切片与空爪/抱石 Self-CropBox 切换；
4. nvwa_v3.sdf 生成的 4 张分层 2D 占据图与 waypoints.yaml 坐标安全余量自检；
5. 全量新增/修改 Python 文件的语法编译检查。
"""

from __future__ import annotations

import ast
import math
from pathlib import Path
import sys
import unittest
import xml.etree.ElementTree as ET

import numpy as np
import yaml

def _find_sim_ws_dir(nav_dir: Path) -> Path:
    """兼容 R2 仓库 / 上位机平级目录（r2_ws 与 r2_sim_ws 同级）以及本机文档仓目录。"""
    candidates = [
        nav_dir.parents[2] / 'r2_sim_ws',
        Path.home() / 'r2_sim_ws',
    ]
    for parent in nav_dir.parents:
        candidates.append(parent / 'tasks/simulation_environment_setup/r2_sim_ws')
    for candidate in candidates:
        if (candidate / 'tools/gen_2d_maps.py').is_file():
            return candidate
    raise FileNotFoundError(f'未找到 r2_sim_ws，已尝试: {[str(p) for p in candidates]}')


R2_NAV_DIR = Path(__file__).resolve().parents[1]
R2_MCU_YAML = R2_NAV_DIR.parent / 'r2_mcu/config/mcu.yaml'
SIM_WS_DIR = _find_sim_ws_dir(R2_NAV_DIR)

sys.path.insert(0, str(R2_NAV_DIR))
sys.path.insert(0, str(SIM_WS_DIR / 'tools'))

from r2_nav.pointcloud_filter import CloudFilterConfig, filter_points_for_costmap  # noqa: E402
import gen_2d_maps  # noqa: E402
import sim_ideal_odom  # noqa: E402


class TestNavConfigAndSafety(unittest.TestCase):
    def setUp(self):
        self.nav_cfg = yaml.safe_load((R2_NAV_DIR / 'config/nav2_l1.yaml').read_text(encoding='utf-8'))
        self.ground_cfg = yaml.safe_load((R2_NAV_DIR / 'config/nav2_ground_override.yaml').read_text(encoding='utf-8'))
        self.fast_cfg = yaml.safe_load((R2_NAV_DIR / 'config/nav2_fast_override.yaml').read_text(encoding='utf-8'))
        self.stvl_cfg = yaml.safe_load((R2_NAV_DIR / 'config/nav2_stvl_override.yaml').read_text(encoding='utf-8'))
        self.mcu_cfg = yaml.safe_load(R2_MCU_YAML.read_text(encoding='utf-8'))

    def test_no_amcl_and_no_dangerous_recovery_bt(self):
        self.assertNotIn('amcl', self.nav_cfg)
        bt_plugins = self.nav_cfg['bt_navigator']['ros__parameters']['plugin_lib_names']
        for banned in ('nav2_back_up_action_bt_node', 'nav2_spin_action_bt_node'):
            self.assertNotIn(banned, bt_plugins)

        for xml_name in ('bt_navigate_simple.xml', 'bt_navigate_through_poses_simple.xml'):
            root = ET.parse(R2_NAV_DIR / 'config' / xml_name).getroot()
            tags = {elem.tag for elem in root.iter()}
            self.assertNotIn('BackUp', tags)
            self.assertNotIn('Spin', tags)
            self.assertIn('FollowPath', tags)

    def test_omni_dwb_limits_within_mcu_caps(self):
        mcu_p = self.mcu_cfg['/**']['ros__parameters']
        max_lin = float(mcu_p['max_linear_speed'])
        max_ang = float(mcu_p['max_angular_speed'])

        dwb = self.nav_cfg['controller_server']['ros__parameters']['FollowPath']
        self.assertEqual(dwb['plugin'], 'dwb_core::DWBLocalPlanner')
        # 必须启用舵轮全向平移且解绑差速对齐（使用 Twirling 而非 PathAlign / GoalAlign）
        self.assertLess(dwb['min_vel_y'], 0.0)
        self.assertGreater(dwb['max_vel_y'], 0.0)
        self.assertIn('Twirling', dwb['critics'])
        self.assertNotIn('PathAlign', dwb['critics'])
        self.assertNotIn('GoalAlign', dwb['critics'])
        # 奇数采样确保对称速度区间严格包含 0.0，避免终点微颤无法满足 StoppedGoalChecker
        self.assertEqual(dwb['vx_samples'] % 2, 1)
        self.assertEqual(dwb['vy_samples'] % 2, 1)
        self.assertEqual(dwb['vtheta_samples'] % 2, 1)
        self.assertLessEqual(dwb['sim_time'], 0.8)
        # 校验仿真域 FastDDS 纯 UDPv4 配置文件为合法 XML
        ET.parse(SIM_WS_DIR / 'config/fastdds_udp_only.xml')

        # 台上 (0.5 m/s)、台下 (0.8 m/s) 与高速测试档 (1.2 m/s) 均必须严格 <= mcu.yaml
        for label, cfg, expected_v in (
            ('platform', self.nav_cfg, 0.50),
            ('ground', self.ground_cfg, 0.80),
            ('fast', self.fast_cfg, 1.20),
        ):
            fp = cfg['controller_server']['ros__parameters']['FollowPath']
            self.assertAlmostEqual(fp['max_speed_xy'], expected_v, places=6, msg=label)
            self.assertLessEqual(fp['max_vel_x'], max_lin, label)
            self.assertLessEqual(abs(fp['min_vel_x']), max_lin, label)
            self.assertLessEqual(fp['max_vel_y'], max_lin, label)
            self.assertLessEqual(fp['max_speed_xy'], max_lin, label)
            self.assertLessEqual(fp['max_vel_theta'], max_ang, label)

            sm = cfg['velocity_smoother']['ros__parameters']
            self.assertAlmostEqual(sm['max_velocity'][0], expected_v, places=6, msg=label)
            self.assertLessEqual(sm['max_velocity'][0], max_lin, label)
            self.assertLessEqual(sm['max_velocity'][1], max_lin, label)
            self.assertLessEqual(sm['max_velocity'][2], max_ang, label)

        # 验证 nav2.launch.py 按地图自动选速逻辑（entry_map -> ground, L1/L2 -> platform）
        nav_launch_path = R2_NAV_DIR / 'launch/nav2.launch.py'
        tree = ast.parse(nav_launch_path.read_text(encoding='utf-8'), filename=str(nav_launch_path))
        fn_node = next(
            node for node in tree.body
            if isinstance(node, ast.FunctionDef) and node.name == '_resolve_speed_profile'
        )
        ns = {'Path': Path}
        exec(compile(ast.Module(body=[fn_node], type_ignores=[]), str(nav_launch_path), 'exec'), ns)
        resolve_fn = ns['_resolve_speed_profile']
        self.assertEqual(resolve_fn('auto', Path('/maps/entry_map.yaml')), 'ground')
        self.assertEqual(resolve_fn('auto', Path('/maps/l1_map.yaml')), 'platform')
        self.assertEqual(resolve_fn('auto', Path('/maps/l2_map.yaml')), 'platform')
        self.assertEqual(resolve_fn('fast', Path('/maps/l1_map.yaml')), 'fast')

        sm_base = self.nav_cfg['velocity_smoother']['ros__parameters']
        # 控制与平滑频率应 >= 20 Hz，避免仿真低 RTF 下误触 0.25 s 墙钟看门狗
        self.assertGreaterEqual(self.nav_cfg['controller_server']['ros__parameters']['controller_frequency'], 20.0)
        self.assertGreaterEqual(sm_base['smoothing_frequency'], 20.0)

    def test_rectangular_footprint_and_no_unknown_traversal(self):
        for scope in ('local_costmap', 'global_costmap'):
            params = self.nav_cfg[scope][scope]['ros__parameters']
            self.assertNotIn('robot_radius', params)
            self.assertIn('footprint', params)
            pts = ast.literal_eval(params['footprint'])
            self.assertEqual(len(pts), 4)
        planner = self.nav_cfg['planner_server']['ros__parameters']['GridBased']
        self.assertFalse(planner['allow_unknown'])

    def test_stvl_override_uses_time_decay_not_raytrace(self):
        lc = self.stvl_cfg['local_costmap']['local_costmap']['ros__parameters']
        self.assertIn('stvl_layer', lc['plugins'])
        stvl = lc['stvl_layer']
        self.assertGreater(stvl['voxel_decay'], 0.0)
        self.assertLessEqual(stvl['voxel_decay'], 2.0)
        src = stvl['filtered_lidar']
        self.assertTrue(src['marking'])
        self.assertFalse(src['clearing'])
        self.assertEqual(src['topic'], '/r2/lidar_points_filtered')

    def test_launch_files_syntax_and_remappings(self):
        nav_launch_text = (R2_NAV_DIR / 'launch/nav2.launch.py').read_text(encoding='utf-8')
        ast.parse(nav_launch_text)
        self.assertIn("('cmd_vel', '/cmd_vel_nav_raw')", nav_launch_text)
        self.assertIn("('cmd_vel_smoothed', '/cmd_vel_nav')", nav_launch_text)
        self.assertIn('TimerAction', nav_launch_text)
        self.assertIn('lifecycle_delay_sec', nav_launch_text)
        self.assertNotIn('nav2_amcl', nav_launch_text)

        for py_path in (
            SIM_WS_DIR / 'launch/field.launch.py',
            SIM_WS_DIR / 'tools/sim_ideal_odom.py',
            SIM_WS_DIR / 'tools/gen_2d_maps.py',
            SIM_WS_DIR / 'tools/nav_ab_smoke.py',
            SIM_WS_DIR / 'tools/ramp_entry_smoke.py',
            R2_NAV_DIR / 'r2_nav/cloud_filter_node.py',
        ):
            ast.parse(py_path.read_text(encoding='utf-8'), filename=str(py_path))


class TestIdealOdomAdapter(unittest.TestCase):
    def test_world_pose_roundtrip_with_yaw_wrap(self):
        adapter = sim_ideal_odom.IdealOdomAdapter(spawn_x=-2.2, spawn_y=0.5, spawn_yaw=2.8, odom_pose_is_world=True)
        world_pose = sim_ideal_odom.PlanarPose(-1.75, 1.35, -2.9)
        twist = sim_ideal_odom.PlanarTwist(0.18, -0.12, 0.35)
        res = adapter.convert(1_000_000_000, world_pose, twist)
        self.assertIsNotNone(res)
        odom_pose, out_twist = res
        reconstructed = sim_ideal_odom.compose_se2(adapter.map_to_odom, odom_pose)
        self.assertAlmostEqual(reconstructed.x, world_pose.x, places=9)
        self.assertAlmostEqual(reconstructed.y, world_pose.y, places=9)
        self.assertAlmostEqual(
            sim_ideal_odom.wrap_angle(reconstructed.yaw - world_pose.yaw), 0.0, places=9
        )
        self.assertEqual(out_twist, twist)

    def test_rejects_nan_and_backward_timestamp(self):
        adapter = sim_ideal_odom.IdealOdomAdapter(-2.2, 0.5)
        p = sim_ideal_odom.PlanarPose(-2.2, 0.5, 0.0)
        t = sim_ideal_odom.PlanarTwist(0.0, 0.0, 0.0)
        self.assertIsNotNone(adapter.convert(2_000, p, t))
        self.assertIsNone(adapter.convert(1_500, p, t))
        self.assertIsNone(adapter.convert(3_000, sim_ideal_odom.PlanarPose(float('nan'), 0.0, 0.0), t))

    def test_3d_pose_roundtrip_and_level_footprint_on_ramp(self):
        # 模拟从地面 (-3.50, 3.30, z=0, yaw=-90°) 出发，爬上 9.73° 西坡（抬头 pitch=-9.73°）
        adapter = sim_ideal_odom.IdealOdomAdapter(
            spawn_x=-3.50, spawn_y=3.30, spawn_z=0.0, spawn_yaw=-math.pi * 0.5, odom_pose_is_world=True
        )
        pitch_rad = -math.radians(9.73)
        roll_rad = math.radians(0.8)
        world_q = sim_ideal_odom.quaternion_from_rpy(roll_rad, pitch_rad, -math.pi * 0.5 + 0.05)
        world_pose = sim_ideal_odom.Pose3D(-3.48, 0.95, 0.30, *world_q)
        twist = sim_ideal_odom.Twist3D(0.35, 0.01, 0.06, 0.0, 0.0, 0.02)

        res = adapter.convert_3d(1_000_000_000, world_pose, twist)
        self.assertIsNotNone(res)
        odom_pose, out_twist, q_b2f = res
        reconstructed = sim_ideal_odom.compose_se3(adapter.map_to_odom_3d, odom_pose)
        self.assertAlmostEqual(reconstructed.x, world_pose.x, places=7)
        self.assertAlmostEqual(reconstructed.y, world_pose.y, places=7)
        self.assertAlmostEqual(reconstructed.z, world_pose.z, places=7)
        self.assertEqual(out_twist, twist)

        # 验证 odom -> base_link -> base_footprint 合成后 roll/pitch 严格归零且保留 yaw
        q_odom_fp = sim_ideal_odom.quat_mul(odom_pose.quat, q_b2f)
        fp_r, fp_p, fp_y = sim_ideal_odom.rpy_from_quaternion(*q_odom_fp)
        orig_y = sim_ideal_odom.yaw_from_quaternion(*odom_pose.quat)
        self.assertAlmostEqual(fp_r, 0.0, places=7)
        self.assertAlmostEqual(fp_p, 0.0, places=7)
        self.assertAlmostEqual(sim_ideal_odom.wrap_angle(fp_y - orig_y), 0.0, places=7)


class TestPointCloudFilter(unittest.TestCase):
    def test_pitched_lidar_slice_and_self_cropbox(self):
        # 模拟 MID-360 装在 (0, 0, 0.60 m)、向车头前倾 20°（绕 +Y 轴正转）
        pitch = math.radians(20.0)
        q_base_lidar = sim_ideal_odom.quaternion_from_rpy(0.0, pitch, 0.0)
        t_base_lidar = (0.0, 0.0, 0.60)
        # 构造目标水平车体系下的测试点，再反算到雷达系输入滤波器
        rot = np.array([
            [math.cos(pitch), 0.0, math.sin(pitch)],
            [0.0, 1.0, 0.0],
            [-math.sin(pitch), 0.0, math.cos(pitch)],
        ])
        base_targets = np.array([
            [1.50, 0.20, 0.35],   # 0: 真实台面障碍（对方 R2） -> 应保留
            [1.20, 0.00, 0.02],   # 1: 本层地板回波 (z < 0.08) -> 应滤除
            [2.00, 0.50, -0.55],  # 2: 台下地面回波 (z < 0)    -> 应滤除
            [0.20, 0.10, 0.30],   # 3: 车体自身点 (body_box)   -> 应滤除
            [0.40, 0.00, 0.25],   # 4: 前方抱持地石 (block_box)-> 空爪留，抱石滤
            [1.50, 0.00, 1.45],   # 5: 过高横梁 (z > 1.20)     -> 应滤除
        ])
        lidar_pts = (base_targets - np.array(t_base_lidar)) @ rot
        # 追加无回波零点与 NaN 脏点
        lidar_pts = np.vstack([lidar_pts, [[0.0, 0.0, 0.0], [np.nan, 1.0, 0.0]]])

        cfg = CloudFilterConfig()
        kept_empty = filter_points_for_costmap(lidar_pts, t_base_lidar, q_base_lidar, cfg, carrying_block=False)
        self.assertEqual(kept_empty.shape[0], 2)  # 仅保留真实障碍与未声明抱石的前方点

        kept_carry = filter_points_for_costmap(lidar_pts, t_base_lidar, q_base_lidar, cfg, carrying_block=True)
        self.assertEqual(kept_carry.shape[0], 1)  # 抱石模式自动剔除前方地石，仅留真实障碍
        np.testing.assert_allclose(kept_carry[0], base_targets[0], atol=1e-5)


class TestGeneratedMapsAndWaypoints(unittest.TestCase):
    def test_generated_files_and_l1_waypoints_safe(self):
        maps_dir = SIM_WS_DIR / 'maps'
        for stem in ('l1_map', 'l1_transfer_test_map', 'l2_map', 'entry_map'):
            self.assertTrue((maps_dir / f'{stem}.pgm').is_file())
            meta = yaml.safe_load((maps_dir / f'{stem}.yaml').read_text(encoding='utf-8'))
            self.assertEqual(meta['image'], f'{stem}.pgm')
            self.assertEqual(meta['negate'], 0)

        boxes, cylinders = gen_2d_maps.parse_sdf_boxes(SIM_WS_DIR / 'worlds/nvwa_v3.sdf')
        l1 = gen_2d_maps.build_l1_map(boxes)
        l1_tf = gen_2d_maps.build_l1_map(boxes, include_transfer=True)
        l2 = gen_2d_maps.build_l2_map(boxes, cylinders)
        entry = gen_2d_maps.build_entry_map(boxes, cylinders)
        self.assertEqual(gen_2d_maps.verify_alignment(l1, l1_tf, l2, entry), [])

        # 检查 waypoints.yaml 中全部 red_l1 与 red_l2 点位均位于对应层空闲区
        wp = yaml.safe_load((maps_dir / 'waypoints.yaml').read_text(encoding='utf-8'))
        for name, pose in wp['red_l1'].items():
            self.assertEqual(
                l1.value_at_world(pose['x'], pose['y']),
                gen_2d_maps.FREE_PIXEL,
                f'red_l1.{name} 落在非空闲区',
            )
        for name, pose in wp['red_l2'].items():
            self.assertEqual(
                l2.value_at_world(pose['x'], pose['y']),
                gen_2d_maps.FREE_PIXEL,
                f'red_l2.{name} 落在非空闲区',
            )


class TestSimRobotModelVisual(unittest.TestCase):
    def _load_build_model_xml(self):
        """无 ROS 依赖时从 field.launch.py 提取 _build_model_xml 纯函数做离线校验。"""
        launch_path = SIM_WS_DIR / 'launch/field.launch.py'
        tree = ast.parse(launch_path.read_text(encoding='utf-8'), filename=str(launch_path))
        fn_node = next(
            node for node in tree.body
            if isinstance(node, ast.FunctionDef) and node.name == '_build_model_xml'
        )
        ns = {'ET': ET, 'Path': Path, 'escape': __import__('xml.sax.saxutils', fromlist=['escape']).escape}
        exec(compile(ast.Module(body=[fn_node], type_ignores=[]), str(launch_path), 'exec'), ns)
        return ns['_build_model_xml']

    def test_mid360_sdf_chassis_visual_is_collision_free_and_aligned(self):
        sdf_text = (SIM_WS_DIR / 'models/mid360.sdf').read_text(encoding='utf-8')
        root = ET.fromstring(sdf_text)
        # 简化车身必须纯视觉、无 collision，避免无重力平面底盘碰撞弹飞或遮挡 MID-360 射线
        self.assertEqual(root.findall('.//collision'), [])
        self.assertIsNotNone(root.find('.//plugin[csv_file_name]'))
        self.assertEqual(len(root.findall('.//plugin')), 3)

        visuals = {v.get('name'): v for v in root.findall('.//link/visual')}
        self.assertIn('sensor_marker', visuals)
        self.assertIn('chassis_body', visuals)

        # 车身 XY 尺寸与 nav2_l1.yaml 的矩形 footprint 保持 1:1 对齐
        nav_cfg = yaml.safe_load((R2_NAV_DIR / 'config/nav2_l1.yaml').read_text(encoding='utf-8'))
        fp = np.asarray(ast.literal_eval(nav_cfg['local_costmap']['local_costmap']['ros__parameters']['footprint']))
        fp_size_xy = fp.max(axis=0) - fp.min(axis=0)
        body_size = np.fromstring(visuals['chassis_body'].findtext('geometry/box/size'), sep=' ')
        np.testing.assert_allclose(body_size[:2], fp_size_xy, atol=1e-6)

        # 四个轮子的最低点精确落在行驶面 z = -0.60 m
        for wheel_name in ('chassis_wheel_fl', 'chassis_wheel_fr', 'chassis_wheel_rl', 'chassis_wheel_rr'):
            self.assertIn(wheel_name, visuals)
            pose = np.fromstring(visuals[wheel_name].findtext('pose'), sep=' ')
            radius = float(visuals[wheel_name].findtext('geometry/cylinder/radius'))
            self.assertAlmostEqual(pose[2] - radius, -0.60, places=6)

        # 验证 field.launch.py 的 chassis:=true/false 切换逻辑
        build_model_xml = self._load_build_model_xml()
        dummy_pattern = Path('/tmp/pattern.csv')
        xml_with = ET.fromstring(build_model_xml(sdf_text, dummy_pattern, show_chassis=True))
        xml_bare = ET.fromstring(build_model_xml(sdf_text, dummy_pattern, show_chassis=False))
        names_with = {v.get('name') for v in xml_with.findall('.//visual')}
        names_bare = {v.get('name') for v in xml_bare.findall('.//visual')}
        self.assertIn('chassis_body', names_with)
        self.assertEqual(names_bare, {'sensor_marker'})
        self.assertEqual(xml_bare.findtext('.//plugin[csv_file_name]/csv_file_name'), str(dummy_pattern))

    def test_r2_real_3d_sdf_gravity_wheels_and_caster_toggle(self):
        sdf_text = (SIM_WS_DIR / 'models/r2_real/r2_real_3d.sdf').read_text(encoding='utf-8')
        root = ET.fromstring(sdf_text)
        # 3D 爬坡模型必须开启重力、具备 4 只球轮旋转关节与 3D 里程计
        gravs = [el.text.strip() for el in root.findall('.//link/gravity')]
        self.assertTrue(gravs and all(g == 'true' for g in gravs))
        wheel_joints = [j.get('name') for j in root.findall('.//joint[@type="revolute"]')]
        self.assertEqual(len(wheel_joints), 4)
        self.assertEqual(root.findtext('.//plugin[odom_topic="/sim/chassis/odom"]/dimensions'), '3')
        # 校验四轮底精确落在 Z=0
        for wname in ('front_left_wheel', 'front_right_wheel', 'rear_left_wheel', 'rear_right_wheel'):
            link = root.find(f'.//link[@name="{wname}"]')
            self.assertIsNotNone(link)
            pose = np.fromstring(link.findtext('pose'), sep=' ')
            radius = float(link.findtext('collision/geometry/sphere/radius'))
            self.assertAlmostEqual(pose[2] - radius, 0.0, places=6)

        # 验证 field.launch.py 的 _build_r2_real_xml 可正确开关 caster_collision 且保留 ignition:expressed_in
        launch_path = SIM_WS_DIR / 'launch/field.launch.py'
        tree = ast.parse(launch_path.read_text(encoding='utf-8'), filename=str(launch_path))
        fn_node = next(
            node for node in tree.body
            if isinstance(node, ast.FunctionDef) and node.name == '_build_r2_real_xml'
        )
        ns = {
            'ET': ET, 'Path': Path, 'math': math,
            'MID360_OPTIC_FROM_BASE_M': 0.0365, 'R2_CHASSIS_TOP_Z_M': 0.2574,
            'escape': __import__('xml.sax.saxutils', fromlist=['escape']).escape,
        }
        exec(compile(ast.Module(body=[fn_node], type_ignores=[]), str(launch_path), 'exec'), ns)
        build_fn = ns['_build_r2_real_xml']
        xml_no_caster = build_fn(
            sdf_text, Path('/tmp/p.csv'), SIM_WS_DIR / 'models/r2_real/meshes',
            0.275, 0.0, 0.40, math.radians(15.0), True, False, False,
        )
        self.assertIn('ignition:expressed_in="chassis_link"', xml_no_caster)
        root_nc = ET.fromstring(xml_no_caster)
        col_names = {c.get('name') for c in root_nc.findall('.//link[@name="chassis_link"]/collision')}
        self.assertNotIn('caster_left_collision', col_names)
        self.assertNotIn('caster_right_collision', col_names)
        self.assertIn('chassis_collision', col_names)


if __name__ == '__main__':
    unittest.main(verbosity=2)
