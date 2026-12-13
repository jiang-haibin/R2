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

from r2_nav.pointcloud_filter import CloudFilterConfig, box3d_from_bounds, filter_points_for_costmap  # noqa: E402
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

        # 验证 nav2.launch.py 按地图自动选速逻辑（ground -> ground, L1/L2 -> platform）
        nav_launch_path = R2_NAV_DIR / 'launch/nav2.launch.py'
        tree = ast.parse(nav_launch_path.read_text(encoding='utf-8'), filename=str(nav_launch_path))
        fn_node = next(
            node for node in tree.body
            if isinstance(node, ast.FunctionDef) and node.name == '_resolve_speed_profile'
        )
        ns = {'Path': Path}
        exec(compile(ast.Module(body=[fn_node], type_ignores=[]), str(nav_launch_path), 'exec'), ns)
        resolve_fn = ns['_resolve_speed_profile']
        self.assertEqual(resolve_fn('auto', Path('/maps/ground.yaml')), 'ground')
        self.assertEqual(resolve_fn('auto', Path('/maps/entry_map.yaml')), 'ground')
        self.assertEqual(resolve_fn('auto', Path('/maps/L1.yaml')), 'platform')
        self.assertEqual(resolve_fn('auto', Path('/maps/L2.yaml')), 'platform')
        self.assertEqual(resolve_fn('fast', Path('/maps/L1.yaml')), 'fast')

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
            SIM_WS_DIR / 'tools/sim_manipulator.py',
            SIM_WS_DIR / 'tools/mission_runner.py',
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
        # 模拟真车 r2_real_3d：MID-360 装在干净边 (+0.275, 0, 0.40 m)、向车头前倾 15°（绕 +Y 轴正转）
        pitch = math.radians(15.0)
        q_base_lidar = sim_ideal_odom.quaternion_from_rpy(0.0, pitch, 0.0)
        t_base_lidar = (0.275, 0.0, 0.40)
        # 构造目标水平车体系下的测试点，再反算到雷达系输入滤波器
        rot = np.array([
            [math.cos(pitch), 0.0, math.sin(pitch)],
            [0.0, 1.0, 0.0],
            [-math.sin(pitch), 0.0, math.cos(pitch)],
        ])
        base_targets = np.array([
            [1.50, 0.20, 0.35],    # 0: 真实台面障碍（对方 R2）          -> 应保留
            [1.20, 0.00, 0.02],    # 1: 本层地板回波 (z < 0.08)          -> 应滤除
            [2.00, 0.50, -0.55],   # 2: 台下地面回波 (z < 0)             -> 应滤除
            [0.20, 0.10, 0.30],    # 3: 主底盘自身点 (body_box)          -> 应滤除
            [0.10, -0.40, 0.30],   # 4: 右侧外探夹爪 (body_box)          -> 应滤除
            [-0.37, 0.04, 0.12],   # 5: 车尾外伸万向轮 (body_box)        -> 应滤除
            [0.00, -0.48, 0.25],   # 6: 右侧 (-Y) 抱持地石 (block_box)   -> 空爪留，抱石滤
            [0.45, 0.00, 0.25],    # 7: 车头正前方真实近障（回归防误裁） -> 无论是否抱石均应保留
            [0.00, 0.36, 0.30],    # 8: 车左侧贴边障碍（折臂外）         -> 无论是否抱石均应保留
            [1.50, 0.00, 1.45],    # 9: 过高横梁 (z > 1.20)              -> 应滤除
        ])
        lidar_pts = (base_targets - np.array(t_base_lidar)) @ rot
        # 追加无回波零点与 NaN 脏点
        lidar_pts = np.vstack([lidar_pts, [[0.0, 0.0, 0.0], [np.nan, 1.0, 0.0]]])

        cfg = CloudFilterConfig()
        kept_empty = filter_points_for_costmap(lidar_pts, t_base_lidar, q_base_lidar, cfg, carrying_block=False)
        self.assertEqual(kept_empty.shape[0], 4)  # 真实远障 + 右侧待抓石 + 前方近障 + 左侧贴边障
        np.testing.assert_allclose(kept_empty, base_targets[[0, 6, 7, 8]], atol=1e-5)

        kept_carry = filter_points_for_costmap(lidar_pts, t_base_lidar, q_base_lidar, cfg, carrying_block=True)
        self.assertEqual(kept_carry.shape[0], 3)  # 抱石模式仅剔除右侧地石，绝不误裁车头前方近障
        np.testing.assert_allclose(kept_carry, base_targets[[0, 7, 8]], atol=1e-5)

    def test_box3d_from_bounds_validation_and_lifted_block(self):
        # 合法解析：模拟右侧夹爪将地石抬升至第 2 层堆叠高度 (z ∈ [0.35, 0.82])
        lifted = box3d_from_bounds([-0.21, 0.21, -0.69, -0.27, 0.35, 0.82], 'block_box')
        self.assertEqual(lifted.as_list(), [-0.21, 0.21, -0.69, -0.27, 0.35, 0.82])
        cfg = CloudFilterConfig(block_box=lifted)
        pts = np.array([
            [0.00, -0.48, 0.65],  # 抬升后的右侧地石 -> 抱石态应滤除
            [0.00, -0.48, 0.20],  # 下方已建好的第 1 层塔身 -> 应保留为障碍
        ])
        kept = filter_points_for_costmap(
            pts, translation=(0.0, 0.0, 0.0), quaternion_xyzw=(0.0, 0.0, 0.0, 1.0),
            config=cfg, carrying_block=True,
        )
        self.assertEqual(kept.shape[0], 1)
        np.testing.assert_allclose(kept[0], pts[1], atol=1e-5)

        # 非法边界校验：长度错误、NaN、下界大于上界均应拒绝
        for bad in (
            [0.0, 1.0, 0.0, 1.0, 0.0],
            [0.0, float('nan'), -1.0, 1.0, 0.0, 1.0],
            [0.5, -0.5, -1.0, 1.0, 0.0, 1.0],
            [-0.5, 0.5, 1.0, -1.0, 0.0, 1.0],
            [-0.5, 0.5, -1.0, 1.0, 0.8, 0.2],
        ):
            with self.assertRaises(ValueError):
                box3d_from_bounds(bad, 'block_box')


class TestGeneratedMapsAndWaypoints(unittest.TestCase):
    def test_generated_files_and_l1_waypoints_safe(self):
        maps_dir = SIM_WS_DIR / 'maps'
        for stem in ('L1', 'L1_open', 'L2', 'ground'):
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
        # 3D 爬坡模型必须开启重力、具备 4 舵向 + 4 驱动共 8 只旋转关节与 3D 里程计
        gravs = [el.text.strip() for el in root.findall('.//link/gravity')]
        self.assertTrue(gravs and all(g == 'true' for g in gravs))
        rev_joints = [j.get('name') for j in root.findall('.//joint[@type="revolute"]')]
        self.assertEqual(len(rev_joints), 8)
        self.assertEqual(sum(1 for n in rev_joints if n.endswith('_steer_joint')), 4)
        self.assertEqual(sum(1 for n in rev_joints if n.endswith('_wheel_joint')), 4)
        self.assertEqual(root.findtext('.//plugin[odom_topic="/sim/chassis/odom"]/dimensions'), '3')
        # 校验四轮底精确落在 Z=0 且具备各向同性纯橡胶摩擦与柔度接触
        for wname in ('front_left_wheel', 'front_right_wheel', 'rear_left_wheel', 'rear_right_wheel'):
            link = root.find(f'.//link[@name="{wname}"]')
            self.assertIsNotNone(link)
            pose = np.fromstring(link.findtext('pose'), sep=' ')
            radius = float(link.findtext('collision/geometry/sphere/radius'))
            self.assertAlmostEqual(pose[2] - radius, 0.0, places=6)
            self.assertEqual(link.findtext('collision/surface/friction/ode/mu'), '1.5')
            self.assertEqual(link.findtext('collision/surface/friction/ode/mu2'), '1.5')
            self.assertIsNotNone(link.find('collision/surface/contact/ode/kp'))

        # 验证 field.launch.py 的 _build_r2_real_xml 可正确开关 caster_collision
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
        root_nc = ET.fromstring(xml_no_caster)
        col_names = {c.get('name') for c in root_nc.findall('.//link[@name="chassis_link"]/collision')}
        self.assertNotIn('caster_left_collision', col_names)
        self.assertNotIn('caster_right_collision', col_names)
        self.assertIn('chassis_collision', col_names)

        # 验证新版 stl2：右侧固连夹爪 2 个对开夹指 + 四角升降主立柱 4 个共 6 个 prismatic 关节（中置被动辅助小轮无升降关节）
        pris_joints = {j.get('name') for j in root.findall('.//joint[@type="prismatic"]')}
        self.assertEqual(
            pris_joints,
            {
                'claw_finger_pos_x_joint', 'claw_finger_neg_x_joint',
                'fl_leg_joint', 'fr_leg_joint', 'rl_leg_joint', 'rr_leg_joint',
            },
        )
        self.assertIn('aux_support_wheel_collision', col_names)
        self.assertEqual(root.find('.//joint[@name="claw_lift_joint"]').get('type'), 'fixed')
        import sim_manipulator
        dj_xml = sim_manipulator.render_detachable_joints_xml(['earth_block_1', 'earth_block_2'])
        xml_with_dj = build_fn(
            sdf_text, Path('/tmp/p.csv'), SIM_WS_DIR / 'models/r2_real/meshes',
            0.275, 0.0, 0.40, math.radians(15.0), True, False, True, dj_xml,
        )
        root_dj = ET.fromstring(xml_with_dj)
        dj_models = [el.text.strip() for el in root_dj.findall('.//plugin/child_model')]
        self.assertEqual(dj_models, ['earth_block_1', 'earth_block_2'])

    def test_earth_block_sdf_manipulator_geometry_and_build_tower_mission(self):
        import mission_runner
        import sim_manipulator

        # 1. 地石模板渲染为合法 0.35 m 单盒刚体 SDF
        tpl = (SIM_WS_DIR / 'models/earth_block.sdf').read_text(encoding='utf-8')
        rendered = sim_manipulator.render_earth_block_sdf(tpl, 'earth_block_1', color='red')
        root = ET.fromstring(rendered)
        self.assertEqual(root.find('./model').get('name'), 'earth_block_1')
        self.assertEqual(root.findtext('.//collision/geometry/box/size').strip(), '0.35 0.35 0.35')
        self.assertEqual(root.findtext('.//plugin/odom_topic').strip(), '/sim/blocks/earth_block_1/odom')

        # 2. 交接区取石几何对位：车在 (-2.72, -1.30, 0.60, yaw=-90°) 时固连右爪 (-Y) 零位即夹住单块上半腰 (重合 12.9 cm)
        q_south = sim_ideal_odom.quaternion_from_rpy(0.0, 0.0, -math.pi * 0.5)
        r_grab = sim_ideal_odom.Pose3D(-2.72, -1.30, 0.60, *q_south)
        b_ok = sim_ideal_odom.Pose3D(-3.20, -1.30, 0.775, 0.0, 0.0, 0.0, 1.0)
        chk_ok = sim_manipulator.select_graspable_block(r_grab, {'earth_block_1': b_ok})
        self.assertTrue(chk_ok.ok, chk_ok.reason)
        self.assertLess(chk_ok.xy_err_m, 0.005)
        self.assertAlmostEqual(chk_ok.recommended_lift_m, 0.000, places=3)
        self.assertAlmostEqual(
            sim_manipulator.compute_finger_overlap_m(0.60, 0.0, 0.60, 0.95), 0.129, places=3
        )

        # 超差模拟抓空拒绝（偏离 25 cm）
        b_far = sim_ideal_odom.Pose3D(-3.45, -1.30, 0.775, 0.0, 0.0, 0.0, 1.0)
        chk_miss = sim_manipulator.select_graspable_block(r_grab, {'earth_block_1': b_far}, tol_xy_m=0.14)
        self.assertFalse(chk_miss.ok)
        self.assertIn('模拟抓空', chk_miss.reason)

        # 3. 公共建造区叠第 1/2 层高度计算与落稳/倒塔审计
        q_ne = sim_ideal_odom.quaternion_from_rpy(0.0, 0.0, math.pi * 0.25)
        r_build = sim_ideal_odom.Pose3D(-0.34, -2.36, 0.60, *q_ne)
        claw_w = sim_manipulator.compute_claw_world_center(r_build, lift_m=0.0)
        self.assertAlmostEqual(claw_w[0], 0.0, delta=0.005)
        self.assertAlmostEqual(claw_w[1], -2.70, delta=0.005)

        lift_l1 = sim_manipulator.compute_place_lift_m(robot_z=0.60, layer=1, clearance_m=0.025, attach_dz_body=-0.147)
        lift_l2 = sim_manipulator.compute_place_lift_m(robot_z=0.60, layer=2, clearance_m=0.025, attach_dz_body=-0.147, support_top_z=0.95)
        self.assertAlmostEqual(lift_l1, 0.025, places=3)
        self.assertAlmostEqual(lift_l2, 0.375, places=3)
        self.assertAlmostEqual(lift_l2 - lift_l1, 0.35, places=4)

        b_placed = sim_ideal_odom.Pose3D(0.01, -2.69, 1.125, 0.0, 0.0, 0.0, 1.0)
        aud_ok = sim_manipulator.evaluate_block_settled(b_placed, expected_xy=(0.0, -2.70), min_center_z=0.70)
        self.assertTrue(aud_ok.ok)
        self.assertAlmostEqual(aud_ok.top_z_m, 1.30, places=3)
        self.assertTrue(aud_ok.inside_green_box)
        self.assertAlmostEqual(aud_ok.green_box_margin_cm, 6.5, places=1)

        # 45° 斜放偏差 3 cm 时对角宽 495 mm 必刺出 500 mm 绿框
        q_45 = sim_ideal_odom.quaternion_from_rpy(0.0, 0.0, math.radians(45.0))
        b_diag = sim_ideal_odom.Pose3D(0.03, -2.70, 0.775, *q_45)
        aud_diag = sim_manipulator.evaluate_block_settled(b_diag, expected_xy=(0.0, -2.70), min_center_z=0.70)
        self.assertTrue(aud_diag.ok)
        self.assertFalse(aud_diag.inside_green_box)
        self.assertLess(aud_diag.green_box_margin_cm, 0.0)

        q_tipped = sim_ideal_odom.quaternion_from_rpy(math.radians(35.0), 0.0, 0.0)
        b_tipped = sim_ideal_odom.Pose3D(0.0, -2.70, 0.90, *q_tipped)
        aud_bad = sim_manipulator.evaluate_block_settled(b_tipped, expected_xy=(0.0, -2.70), min_center_z=0.70)
        self.assertFalse(aud_bad.ok)
        self.assertIn('翻倒', aud_bad.reason)

        # 4. build_tower.yaml 校验（开局不提前生成地石） + 全部 L1 nav_to 航点位于空闲区
        m_tower = mission_runner.load_mission_yaml(SIM_WS_DIR / 'config/missions/build_tower.yaml')
        self.assertEqual(len(m_tower['sim']['blocks']), 2)
        self.assertTrue(all(not b['spawn_on_start'] for b in m_tower['sim']['blocks']))
        self.assertEqual(len(m_tower['steps']), 28)
        shell_out = mission_runner.emit_shell_vars(m_tower, SIM_WS_DIR)
        self.assertIn('MISSION_BLOCKS_JSON=', shell_out)
        self.assertIn('earth_block_1', shell_out)

        boxes, _ = gen_2d_maps.parse_sdf_boxes(SIM_WS_DIR / 'worlds/nvwa_v3.sdf')
        l1 = gen_2d_maps.build_l1_map(boxes)
        after_switch = False
        for st in m_tower['steps']:
            if st['type'] == 'switch_map':
                after_switch = True
            elif after_switch and st['type'] == 'nav_to':
                self.assertEqual(
                    l1.value_at_world(st['x'], st['y']),
                    gen_2d_maps.FREE_PIXEL,
                    f'build_tower 航点 {st["name"]} ({st["x"]}, {st["y"]}) 不在 L1 空闲区',
                )

        # 5. 双块紧紧上下叠放（总高 700 mm）同步抓放几何、动态包络盒扩高及 build_tower_dual.yaml 校验
        b_lo = sim_ideal_odom.Pose3D(-3.20, -1.30, 0.775, 0.0, 0.0, 0.0, 1.0)
        b_hi = sim_ideal_odom.Pose3D(-3.20, -1.30, 1.125, 0.0, 0.0, 0.0, 1.0)
        chk_dual = sim_manipulator.select_graspable_stack(
            r_grab, {'earth_block_1': b_lo, 'earth_block_2': b_hi},
            preferred_blocks=['earth_block_1', 'earth_block_2'], stack_count=2,
        )
        self.assertTrue(chk_dual.ok, chk_dual.reason)
        self.assertEqual(chk_dual.block_names, ('earth_block_1', 'earth_block_2'))
        # 夹爪应自动升至两块交界中线 Z=0.95 m（相对台面 0.35 m -> lift ≈ +0.028 m）
        self.assertAlmostEqual(chk_dual.recommended_lift_m, 0.028, places=3)

        # 上下块错位 20 cm 时拒绝双块叠抓
        b_hi_bad = sim_ideal_odom.Pose3D(-3.40, -1.30, 1.125, 0.0, 0.0, 0.0, 1.0)
        chk_dual_bad = sim_manipulator.select_graspable_stack(
            r_grab, {'earth_block_1': b_lo, 'earth_block_2': b_hi_bad},
            preferred_blocks=['earth_block_1', 'earth_block_2'], stack_count=2,
        )
        self.assertFalse(chk_dual_bad.ok)
        self.assertIn('水平错位', chk_dual_bad.reason)

        # 固连夹爪随底盘整体抬升，双块在 base_link 局部系顶面恒为 0.672 m（+12 cm 余量 -> 0.792 m）且水平 ±0.25 m
        dual_box = sim_manipulator.compute_dynamic_block_box(
            sim_manipulator.LIFT_CRUISE_DUAL_M, stack_count=2,
        )
        self.assertAlmostEqual(dual_box[0], -0.25, places=3)
        self.assertAlmostEqual(dual_box[1], 0.25, places=3)
        self.assertGreaterEqual(dual_box[5], 0.79)
        self.assertLessEqual(dual_box[4], 0.05)

        # 吸附抓偏 (dx, dy) 时动态包络盒应同步跟随平移，避免偏心/偏角角点漏出
        shifted_box = sim_manipulator.compute_dynamic_block_box(
            sim_manipulator.LIFT_CRUISE_DUAL_M, stack_count=2,
            attach_dx_body=0.05, attach_dy_body=-0.04,
        )
        self.assertAlmostEqual(shifted_box[0], -0.20, places=3)
        self.assertAlmostEqual(shifted_box[1], 0.30, places=3)
        self.assertAlmostEqual(shifted_box[2], -0.77, places=3)
        self.assertAlmostEqual(shifted_box[3], -0.27, places=3)

        # 四柱抬升底盘时常驻车体包络盒下界自动下扩滤除伸出立柱，过渡期取并集，顶界保持 0.80 m
        body_low = sim_manipulator.compute_dynamic_body_box(0.0)
        self.assertAlmostEqual(body_low[1], 0.42, places=3)
        self.assertAlmostEqual(body_low[4], 0.02, places=3)
        self.assertAlmostEqual(body_low[5], 0.80, places=3)
        body_hi = sim_manipulator.compute_dynamic_body_box(0.368)
        self.assertAlmostEqual(body_hi[4], -0.338, places=3)
        body_trans = sim_manipulator.compute_dynamic_body_box(0.0, prev_lift_m=0.368)
        self.assertAlmostEqual(body_trans[4], body_hi[4], places=3)

        # 双块放 L1 空地（0.053 m）、L1 跨层放 L2（0.353 m）及超行程软限位（0.390 m）校验
        lift_dual_l1 = sim_manipulator.compute_place_lift_m(robot_z=0.60, layer=1, clearance_m=0.025, stack_count=2)
        self.assertAlmostEqual(lift_dual_l1, 0.053, places=3)
        lift_dual_l2 = sim_manipulator.compute_place_lift_m(
            robot_z=0.60, layer=1, clearance_m=0.025, support_top_z=0.90, stack_count=2,
        )
        self.assertAlmostEqual(lift_dual_l2, 0.353, places=3)
        lift_dual_cap = sim_manipulator.compute_place_lift_m(
            robot_z=0.60, layer=3, clearance_m=0.025, support_top_z=1.30, stack_count=2,
        )
        self.assertAlmostEqual(lift_dual_cap, sim_manipulator.CHASSIS_LIFT_MAX_M, places=3)

        m_dual = mission_runner.load_mission_yaml(SIM_WS_DIR / 'config/missions/build_tower_dual.yaml')
        self.assertEqual(len(m_dual['steps']), 20)
        deliver_st = next(s for s in m_dual['steps'] if s['type'] == 'deliver_block')
        grab_st = next(s for s in m_dual['steps'] if s['type'] == 'grab_block')
        self.assertEqual(deliver_st['blocks'], ['earth_block_1', 'earth_block_2'])
        self.assertEqual(grab_st['blocks'], ['earth_block_1', 'earth_block_2'])
        self.assertEqual(grab_st['stack_count'], 2)
        self.assertAlmostEqual(grab_st['cruise_lift_m'], 0.09, places=3)
        after_sw = False
        for st in m_dual['steps']:
            if st['type'] == 'switch_map':
                after_sw = True
            elif after_sw and st['type'] == 'nav_to':
                self.assertEqual(
                    l1.value_at_world(st['x'], st['y']),
                    gen_2d_maps.FREE_PIXEL,
                    f'build_tower_dual 航点 {st["name"]} ({st["x"]}, {st["y"]}) 不在 L1 空闲区',
                )

    def test_lio_odom_bridge_se3_conversion_and_twist(self):
        import lio_odom_bridge
        from sim_ideal_odom import level_footprint_quat, quat_mul, quaternion_from_rpy, rpy_from_quaternion

        conv = lio_odom_bridge.LioPoseConverter(
            spawn_x=-4.35, spawn_y=-5.15, spawn_z=0.0, spawn_yaw=math.pi * 0.5,
            lidar_x=0.275, lidar_y=0.0, lidar_z=0.40, lidar_pitch=math.radians(15.0),
            vel_alpha=1.0,
        )
        # 静止零位姿应精确还原初始底盘位姿 (-4.35, -5.15, 0.0, yaw=90°)
        p0, v0, w0 = conv.convert_lio_pose((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0), 1.0)
        self.assertAlmostEqual(p0.x, -4.35, places=6)
        self.assertAlmostEqual(p0.y, -5.15, places=6)
        self.assertAlmostEqual(p0.z, 0.0, places=6)
        r0, pi0, y0 = rpy_from_quaternion(p0.qx, p0.qy, p0.qz, p0.qw)
        self.assertAlmostEqual(r0, 0.0, places=6)
        self.assertAlmostEqual(pi0, 0.0, places=6)
        self.assertAlmostEqual(y0, math.pi * 0.5, places=6)
        self.assertEqual(v0, (0.0, 0.0, 0.0))

        # 模拟侧爬西坡（车体从起点移至 (-3.50, 1.00, 0.30)，姿态 roll=-9.73°, yaw=0°）
        t_map_base = lio_odom_bridge.RigidTransform3D(
            pos=(-3.50, 1.00, 0.30),
            quat=quaternion_from_rpy(math.radians(-9.73), 0.0, 0.0),
        )
        t_cam_lidar = conv.t_map_camera_init.inverse().compose(t_map_base).compose(conv.t_base_lidar)
        p1, _, _ = conv.convert_lio_pose(t_cam_lidar.pos, t_cam_lidar.quat, 2.0)
        self.assertAlmostEqual(p1.x, -3.50, places=6)
        self.assertAlmostEqual(p1.y, 1.00, places=6)
        self.assertAlmostEqual(p1.z, 0.30, places=6)
        r1, pi1, y1 = rpy_from_quaternion(p1.qx, p1.qy, p1.qz, p1.qw)
        self.assertAlmostEqual(math.degrees(r1), -9.73, places=4)
        self.assertAlmostEqual(math.degrees(pi1), 0.0, places=4)
        self.assertAlmostEqual(math.degrees(y1), 0.0, places=4)
        # 验证动态调平后的 base_footprint 水平无倾角
        q_fp = quat_mul((p1.qx, p1.qy, p1.qz, p1.qw), level_footprint_quat((p1.qx, p1.qy, p1.qz, p1.qw)))
        rf, pf, yf = rpy_from_quaternion(*q_fp)
        self.assertAlmostEqual(rf, 0.0, places=6)
        self.assertAlmostEqual(pf, 0.0, places=6)
        self.assertAlmostEqual(yf, 0.0, places=6)

        # 验证沿车体 -Y 方向移动 0.032 m / 0.1 s 时局部速度差分精确等于 vy=-0.32 m/s
        t_map_base2 = lio_odom_bridge.RigidTransform3D(
            pos=(-3.50, 1.00 - 0.032 * math.cos(math.radians(9.73)), 0.30 + 0.032 * math.sin(math.radians(9.73))),
            quat=quaternion_from_rpy(math.radians(-9.73), 0.0, 0.0),
        )
        t_cam_lidar2 = conv.t_map_camera_init.inverse().compose(t_map_base2).compose(conv.t_base_lidar)
        _, v2, _ = conv.convert_lio_pose(t_cam_lidar2.pos, t_cam_lidar2.quat, 2.1)
        self.assertAlmostEqual(v2[0], 0.0, places=5)
        self.assertAlmostEqual(v2[1], -0.32, places=5)
        self.assertAlmostEqual(v2[2], 0.0, places=5)

    def test_swerve_kinematics_shortest_angle_and_hold(self):
        import sim_swerve_drive

        kin = sim_swerve_drive.SwerveKinematics(wheel_radius=0.050)
        # 1. 纯侧爬 vy=-0.32 m/s -> 四轮全转 -90°、正转 +6.4 rad/s
        c1 = kin.solve(0.0, -0.32, 0.0)
        for cmd in c1.values():
            self.assertAlmostEqual(cmd.steer_rad, -math.pi * 0.5, places=6)
            self.assertAlmostEqual(cmd.wheel_rad_s, 6.4, places=5)
        # 2. 反向 vy=+0.32 m/s -> 走最短转角优化：舵角保持 -90° 不转 180°，轮速直接取反为 -6.4 rad/s
        c2 = kin.solve(0.0, +0.32, 0.0)
        for cmd in c2.values():
            self.assertAlmostEqual(cmd.steer_rad, -math.pi * 0.5, places=6)
            self.assertAlmostEqual(cmd.wheel_rad_s, -6.4, places=5)
        # 3. 零速停车 -> 保持原舵角不乱抖，轮速归零
        c3 = kin.solve(0.0, 0.0, 0.0)
        for cmd in c3.values():
            self.assertAlmostEqual(cmd.steer_rad, -math.pi * 0.5, places=6)
            self.assertEqual(cmd.wheel_rad_s, 0.0)
        # 4. 切正向 vx=+0.25 m/s -> 舵角只需顺转 90° 回到 0°，轮速 +5.0 rad/s
        c4 = kin.solve(0.25, 0.0, 0.0)
        for cmd in c4.values():
            self.assertAlmostEqual(cmd.steer_rad, 0.0, places=6)
            self.assertAlmostEqual(cmd.wheel_rad_s, 5.0, places=5)

    def test_prior_pcd_matcher_4dof_convergence_and_gating(self):
        import numpy as np
        import lio_odom_bridge
        import pcd_localizer
        from sim_ideal_odom import quaternion_from_rpy, rpy_from_quaternion

        # 构造带水平地面 + L2 两正交竖墙的标准先验点云（完全约束 X/Y/Z/Yaw）
        xs, ys = np.meshgrid(np.linspace(-4.0, 1.0, 51), np.linspace(-4.0, 1.0, 51))
        floor = np.column_stack([xs.ravel(), ys.ravel(), np.zeros(xs.size)])
        wy, wz = np.meshgrid(np.linspace(-1.5, 1.5, 41), np.linspace(0.0, 0.9, 19))
        wall_x = np.column_stack([np.full(wy.size, -1.5), wy.ravel(), wz.ravel()])
        wx, wz2 = np.meshgrid(np.linspace(-1.5, 1.5, 41), np.linspace(0.0, 0.9, 19))
        wall_y = np.column_stack([wx.ravel(), np.full(wx.size, -1.5), wz2.ravel()])
        prior_pts = np.vstack([floor, wall_x, wall_y])

        map_idx = pcd_localizer.build_prior_map_index(prior_pts, map_voxel_m=0.05)
        t_base_lidar = lio_odom_bridge.RigidTransform3D(
            pos=(0.275, 0.0, 0.40),
            quat=quaternion_from_rpy(0.0, math.radians(15.0), 0.0),
        )
        matcher = pcd_localizer.PriorPcdMatcher(
            map_index=map_idx,
            lidar_to_base=t_base_lidar.inverse(),
            smooth_alpha=0.85,
            max_step_xy_m=0.35,
            max_step_yaw_rad=math.radians(10.0),
        )

        # 真实底盘位姿在 (-2.30, -2.25, 0.0, yaw=+30°)，假设纯开环 odom 漂移了 (+0.26, -0.20, +0.04, yaw=+5°)
        t_map_base_true = lio_odom_bridge.RigidTransform3D(
            pos=(-2.30, -2.25, 0.0),
            quat=quaternion_from_rpy(0.0, 0.0, math.radians(30.0)),
        )
        t_map_lidar_true = t_map_base_true.compose(t_base_lidar)
        t_lidar_map_true = t_map_lidar_true.inverse()
        rot_lm = pcd_localizer.rot_matrix_from_quat(t_lidar_map_true.quat)
        pts_lidar = (map_idx.planar_pts @ rot_lm.T) + np.array(t_lidar_map_true.pos)
        # 注入若干 r < 0.40 m 车体自遮挡杂点，验证预处理能滤除
        self_noise = np.array([[0.10, 0.05, 0.0], [0.20, -0.10, 0.05], [-0.15, 0.12, -0.05]])
        pts_lidar = np.vstack([pts_lidar[::3], self_noise])

        t_odom_base_drifted = lio_odom_bridge.RigidTransform3D(
            pos=(-2.04, -2.45, 0.04),
            quat=quaternion_from_rpy(0.0, 0.0, math.radians(35.0)),
        )
        for _ in range(5):
            res = matcher.update_from_scan(pts_lidar, t_odom_base_drifted)
            self.assertTrue(res.accepted, f'先验匹配应通过门控：{res}')

        t_est = matcher.map_to_odom_transform().compose(t_odom_base_drifted)
        self.assertLess(math.hypot(t_est.pos[0] - (-2.30), t_est.pos[1] - (-2.25)), 0.015)
        self.assertLess(abs(t_est.pos[2] - 0.0), 0.01)
        _, _, est_yaw = rpy_from_quaternion(*t_est.quat)
        self.assertLess(abs(math.degrees(pcd_localizer.wrap_angle(est_yaw - math.radians(30.0)))), 0.5)

        # 验证极端错配（平移 2.5 m）被门控拒绝且不污染已有纠偏量
        prev_corr = (matcher.corr_x, matcher.corr_y, matcher.corr_z, matcher.corr_yaw)
        t_bad = lio_odom_bridge.RigidTransform3D(pos=(0.5, 0.5, 0.0), quat=quaternion_from_rpy(0.0, 0.0, 0.0))
        res_bad = matcher.update_from_scan(pts_lidar, t_bad)
        self.assertFalse(res_bad.accepted)
        self.assertEqual(prev_corr, (matcher.corr_x, matcher.corr_y, matcher.corr_z, matcher.corr_yaw))

    def test_prior_pcd_matcher_degeneracy_freeze_and_rviz_prior_topic(self):
        import numpy as np
        import yaml
        import lio_odom_bridge
        import pcd_localizer

        # 仅有水平地面 + 单侧沿 Y 无限延伸直墙 x=1.5（沿 Y 方向完全退化）
        xs, ys = np.meshgrid(np.linspace(-2.0, 2.0, 41), np.linspace(-3.0, 3.0, 61))
        floor = np.column_stack([xs.ravel(), ys.ravel(), np.zeros(xs.size)])
        wy, wz = np.meshgrid(np.linspace(-3.0, 3.0, 61), np.linspace(0.0, 1.0, 21))
        wall = np.column_stack([np.full(wy.size, 1.5), wy.ravel(), wz.ravel()])
        map_idx = pcd_localizer.build_prior_map_index(np.vstack([floor, wall]), map_voxel_m=0.05)

        matcher = pcd_localizer.PriorPcdMatcher(
            map_index=map_idx,
            lidar_to_base=lio_odom_bridge.RigidTransform3D((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)),
            degeneracy_eig_thresh=15.0,
        )
        # 在 X 偏 +0.15 m、Z 偏 +0.06 m、同时沿退化轴 Y 偏 +0.20 m
        pts_perturbed = map_idx.planar_pts[::4] + np.array([0.15, 0.20, 0.06])
        res = matcher.align_map_points_4dof(pts_perturbed)
        self.assertTrue(res.accepted, f'单轴退化仍应在强约束轴生效：{res}')
        self.assertLess(res.active_dofs, 4)
        self.assertAlmostEqual(res.delta_x, -0.15, delta=0.015)
        self.assertAlmostEqual(res.delta_z, -0.06, delta=0.015)
        # 退化轴 Y 应被冻结（接近 0，不乱拉）
        self.assertLess(abs(res.delta_y), 0.02)

        rviz_path = SIM_WS_DIR / 'config/sim_lio_nav.rviz'
        rviz_cfg = yaml.safe_load(rviz_path.read_text(encoding='utf-8'))
        topics = [
            d.get('Topic', {}).get('Value')
            for d in rviz_cfg['Visualization Manager']['Displays']
            if isinstance(d.get('Topic'), dict)
        ]
        self.assertIn('/prior_pcd_map', topics)
        self.assertIn('/cloud_registered', topics)

    def test_mission_runner_yaml_presets_and_overrides(self):
        import mission_runner

        missions_dir = SIM_WS_DIR / 'config/missions'
        m_full = mission_runner.load_mission_yaml(missions_dir / 'demo.yaml')
        self.assertEqual(m_full['sim']['localization'], 'prior_fastlio')
        self.assertEqual(len(m_full['steps']), 15)

        m_quick = mission_runner.load_mission_yaml(missions_dir / 'quick.yaml')
        self.assertAlmostEqual(m_quick['sim']['spawn']['surface_z'], 0.60, places=4)
        self.assertEqual(len(m_quick['steps']), 6)

        m_2laps = mission_runner.load_mission_yaml(missions_dir / 'stress.yaml')
        # 6 步进场/切图/降速 + 2 圈 × 9 步 = 24 步
        self.assertEqual(len(m_2laps['steps']), 24)
        self.assertIn('第2/2圈', m_2laps['steps'][-1]['name'])

        m_build = mission_runner.load_mission_yaml(missions_dir / 'build.yaml')
        self.assertEqual(m_build['sim']['localization'], 'prior_fastlio')
        self.assertEqual(len(m_build['steps']), 11)
        self.assertEqual(m_build['steps'][6]['yaw_deg'], -90.0)
        self.assertGreaterEqual(m_build['steps'][9]['x'], -1.5)
        self.assertLessEqual(m_build['steps'][9]['x'], 0.2)
        self.assertGreaterEqual(m_build['steps'][9]['y'], -2.9)
        self.assertLessEqual(m_build['steps'][9]['y'], -1.6)

        # 验证命令行覆写联动（--open-loop-lio / --mid-hold 2.5 / --front-climb）
        m_ov = mission_runner.load_mission_yaml(
            missions_dir / 'demo.yaml',
            override_localization='open_loop_lio',
            override_mid_hold_sec=2.5,
            override_ramp_yaw_deg=-90.0,
        )
        self.assertEqual(m_ov['sim']['localization'], 'open_loop_lio')
        self.assertAlmostEqual(m_ov['steps'][1]['yaw_deg'], -90.0, places=4)
        self.assertAlmostEqual(m_ov['steps'][2]['yaw_deg'], -90.0, places=4)
        self.assertAlmostEqual(m_ov['steps'][2]['mid_hold_sec'], 2.5, places=4)
        self.assertAlmostEqual(m_ov['steps'][3]['yaw_deg'], -90.0, places=4)

        shell_out = mission_runner.emit_shell_vars(m_full, SIM_WS_DIR)
        self.assertIn('MISSION_LOCALIZATION=prior_fastlio', shell_out)
        self.assertIn('MISSION_NEEDS_NAV2=true', shell_out)

        editor_html = (SIM_WS_DIR / 'tools/mission_editor.html').read_text(encoding='utf-8')
        self.assertIn('<dialog id="paste-dialog"', editor_html)
        self.assertIn('run_mission.sh', editor_html)
        self.assertIn('/api/export', editor_html)
        self.assertIn('/api/pick-file', editor_html)
        self.assertIn('/api/pick-dir', editor_html)
        self.assertIn('/api/select-dir', editor_html)
        self.assertIn('id="conn-strip"', editor_html)
        self.assertIn('id="btn-pick-dir"', editor_html)
        # 3D 物理地石与叠塔操作控件及预设检查
        self.assertIn('value="build_tower_dual"', editor_html)
        self.assertIn('value="build_tower"', editor_html)
        self.assertIn('data-add="deliver_block"', editor_html)
        self.assertIn('data-add="grab_block"', editor_html)
        self.assertIn('data-add="lift_claw"', editor_html)
        self.assertIn('data-add="place_block"', editor_html)
        self.assertIn('id="sim-blocks-list"', editor_html)
        self.assertIn('id="btn-add-block"', editor_html)
        self.assertIn('ed-gb-mode', editor_html)
        self.assertIn('ed-db-mode', editor_html)
        # 步骤左侧按需亮灯控件检查
        self.assertIn('id="vis-lit"', editor_html)
        self.assertIn('id="vis-all"', editor_html)
        self.assertIn('id="btn-lit-none"', editor_html)
        self.assertIn("pinBtn.className = 'step-pin'", editor_html)

    def test_mission_editor_server_export_list_load_and_history(self):
        from http.server import ThreadingHTTPServer
        import json
        import tempfile
        import threading
        import urllib.error
        import urllib.request
        import mission_editor_server

        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            target_dir = root / 'custom_missions'
            second_dir = root / 'other_missions'
            second_dir.mkdir(parents=True, exist_ok=True)
            hist_path = root / 'history.json'
            store = mission_editor_server.MissionFileStore(default_dir=target_dir, history_path=hist_path)

            sample_yaml = (SIM_WS_DIR / 'config/missions/quick.yaml').read_text(encoding='utf-8')
            exp = store.export_yaml(str(target_dir), 'my_demo', sample_yaml)
            self.assertTrue(exp['ok'])
            self.assertEqual(exp['name'], 'my_demo.yaml')
            self.assertEqual(exp['step_count'], 6)
            self.assertTrue(Path(exp['path']).is_file())

            # 写入第二个目录中的任务文件，用于验证原生选文件导入后自动切换导出目录
            second_file = second_dir / 'alt_demo.yaml'
            second_file.write_text(sample_yaml, encoding='utf-8')

            listing = store.list_dir(str(target_dir))
            self.assertEqual(len(listing['files']), 1)
            self.assertEqual(listing['files'][0]['name'], 'my_demo.yaml')

            loaded = store.load_yaml(exp['path'])
            self.assertTrue(loaded['ok'])
            self.assertIn('L1.yaml', loaded['content'])

            info = store.get_info()
            self.assertGreaterEqual(info['server_version'], 3)
            self.assertIn('native_picker', info['capabilities'])
            actions = [f['action'] for f in info['recent_files']]
            self.assertEqual(actions[:2], ['import', 'export'])
            self.assertIn(str(target_dir.resolve()), info['recent_dirs'])

            # 验证 3D 物理地石与叠塔任务 YAML（build_tower.yaml + build_tower_dual.yaml）可直接校验导出与读回
            tower_yaml = (SIM_WS_DIR / 'config/missions/build_tower.yaml').read_text(encoding='utf-8')
            exp_tower = store.export_yaml(str(target_dir), 'my_tower', tower_yaml)
            self.assertTrue(exp_tower['ok'])
            self.assertEqual(exp_tower['name'], 'my_tower.yaml')
            self.assertEqual(exp_tower['step_count'], 28)
            loaded_tower = store.load_yaml(exp_tower['path'])
            self.assertTrue(loaded_tower['ok'])
            self.assertIn('deliver_block', loaded_tower['content'])
            self.assertIn('place_block', loaded_tower['content'])
            self.assertIn('spawn_on_start: false', loaded_tower['content'])

            dual_yaml = (SIM_WS_DIR / 'config/missions/build_tower_dual.yaml').read_text(encoding='utf-8')
            exp_dual = store.export_yaml(str(target_dir), 'my_dual', dual_yaml)
            self.assertTrue(exp_dual['ok'])
            self.assertEqual(exp_dual['step_count'], 20)
            loaded_dual = store.load_yaml(exp_dual['path'])
            self.assertTrue(loaded_dual['ok'])
            self.assertIn('stack_count: 2', loaded_dual['content'])

            # select_dir 应记忆目标目录并置顶 recent_dirs
            sel = store.select_dir(str(second_dir))
            self.assertTrue(sel['ok'])
            self.assertEqual(sel['dir'], str(second_dir.resolve()))
            self.assertEqual(sel['info']['last_dir'], str(second_dir.resolve()))
            self.assertEqual(sel['info']['recent_dirs'][0], str(second_dir.resolve()))

            # 拒绝非法 YAML 与非 yaml 扩展名
            with self.assertRaises(ValueError):
                store.export_yaml(str(target_dir), 'bad.yaml', 'name: bad\nsteps: []\n')
            with self.assertRaises(ValueError):
                store.load_yaml(str(hist_path))

            # HTTP 端到端测试：mock 原生选文件/选目录、取消、降级与跨源拦截
            pick_behavior = {'mode': 'select'}

            def fake_picker(mode: str, init_dir: Path) -> dict:
                if pick_behavior['mode'] == 'cancel':
                    return {'ok': True, 'cancelled': True}
                if pick_behavior['mode'] == 'unsupported':
                    return {'ok': False, 'unsupported': True, 'error': '无图形桌面'}
                if mode == 'file':
                    return {'ok': True, 'cancelled': False, 'path': str(second_file)}
                return {'ok': True, 'cancelled': False, 'path': str(target_dir)}

            httpd = ThreadingHTTPServer(
                ('127.0.0.1', 0),
                mission_editor_server.make_handler(store, SIM_WS_DIR / 'tools/mission_editor.html', picker_fn=fake_picker),
            )
            port = httpd.server_address[1]
            th = threading.Thread(target=httpd.serve_forever, daemon=True)
            th.start()
            try:
                base = f'http://127.0.0.1:{port}'

                def post_json(path: str, payload: dict, origin: str | None = None) -> tuple[int, dict]:
                    req = urllib.request.Request(
                        base + path,
                        data=json.dumps(payload).encode('utf-8'),
                        headers={'Content-Type': 'application/json', **({'Origin': origin} if origin else {})},
                        method='POST',
                    )
                    try:
                        with urllib.request.urlopen(req, timeout=5) as resp:
                            return resp.status, json.loads(resp.read().decode('utf-8'))
                    except urllib.error.HTTPError as err:
                        return err.code, json.loads(err.read().decode('utf-8'))

                # 1. 原生选文件导入：应返回内容、自动切换 last_dir 并记入 recent_files
                st, data = post_json('/api/pick-file', {'dir': str(target_dir)}, origin=base)
                self.assertEqual(st, 200)
                self.assertTrue(data['ok'])
                self.assertFalse(data['cancelled'])
                self.assertEqual(data['name'], 'alt_demo.yaml')
                self.assertEqual(data['dir'], str(second_dir.resolve()))
                self.assertEqual(data['info']['last_dir'], str(second_dir.resolve()))
                self.assertEqual(data['info']['recent_files'][0]['path'], str(second_file.resolve()))

                # 2. 原生选目录：应切换目标目录并刷新列表
                st, data = post_json('/api/pick-dir', {'dir': str(second_dir)}, origin=base)
                self.assertEqual(st, 200)
                self.assertTrue(data['ok'])
                self.assertEqual(data['dir'], str(target_dir.resolve()))
                self.assertEqual(len(data['listing']['files']), 3)

                # 3. 取消选择与无图形会话降级
                pick_behavior['mode'] = 'cancel'
                st, data = post_json('/api/pick-file', {}, origin=base)
                self.assertEqual(st, 200)
                self.assertTrue(data['ok'] and data['cancelled'])

                pick_behavior['mode'] = 'unsupported'
                st, data = post_json('/api/pick-file', {}, origin=base)
                self.assertEqual(st, 200)
                self.assertFalse(data['ok'])
                self.assertTrue(data['unsupported'])

                # 4. 跨源 Origin 应被 403 拦截，防止外部网页滥用写盘/弹窗
                st, data = post_json('/api/select-dir', {'dir': str(target_dir)}, origin='https://evil.example')
                self.assertEqual(st, 403)
                self.assertFalse(data['ok'])
            finally:
                httpd.shutdown()
                httpd.server_close()

    def test_center_lidar_default_and_front_mount_coexistence(self):
        import tempfile
        import lio_odom_bridge
        import mission_runner
        from sim_ideal_odom import quaternion_from_rpy

        # 1. 校验 field.launch.py 默认常量为居中 44cm/10° 且并存 front 预设
        launch_path = SIM_WS_DIR / 'launch/field.launch.py'
        launch_src = launch_path.read_text(encoding='utf-8')
        tree = ast.parse(launch_src, filename=str(launch_path))
        const_names = {
            'R2_REAL_LIDAR_MOUNTS', 'R2_REAL_DEFAULT_MOUNT',
            'R2_REAL_DEFAULT_LIDAR_X_M', 'R2_REAL_DEFAULT_LIDAR_HEIGHT_M', 'R2_REAL_DEFAULT_PITCH_DEG',
        }
        ns = {
            'ET': ET, 'Path': Path, 'math': math,
            'MID360_OPTIC_FROM_BASE_M': 0.0365, 'R2_CHASSIS_TOP_Z_M': 0.2574,
            'escape': __import__('xml.sax.saxutils', fromlist=['escape']).escape,
        }
        selected_nodes = []
        for node in tree.body:
            if isinstance(node, ast.Assign) and any(
                isinstance(t, ast.Name) and t.id in const_names for t in node.targets
            ):
                selected_nodes.append(node)
            elif isinstance(node, ast.FunctionDef) and node.name == '_build_r2_real_xml':
                selected_nodes.append(node)
        exec(compile(ast.Module(body=selected_nodes, type_ignores=[]), str(launch_path), 'exec'), ns)
        self.assertEqual(ns['R2_REAL_DEFAULT_MOUNT'], 'center')
        self.assertEqual(ns['R2_REAL_LIDAR_MOUNTS']['center'], (0.0, 0.0, 0.44, 10.0))
        self.assertEqual(ns['R2_REAL_LIDAR_MOUNTS']['front'], (0.275, 0.0, 0.40, 15.0))
        self.assertAlmostEqual(ns['R2_REAL_DEFAULT_LIDAR_X_M'], 0.0)
        self.assertAlmostEqual(ns['R2_REAL_DEFAULT_LIDAR_HEIGHT_M'], 0.44)
        self.assertAlmostEqual(ns['R2_REAL_DEFAULT_PITCH_DEG'], 10.0)

        # 2. 校验两套真车 SDF 渲染：居中保留跨梁且立柱=146.7mm；前装自动移除跨梁
        build_fn = ns['_build_r2_real_xml']
        for sdf_rel in ('models/r2_real/r2_real.sdf', 'models/r2_real/r2_real_3d.sdf'):
            sdf_text = (SIM_WS_DIR / sdf_rel).read_text(encoding='utf-8')
            xml_center = build_fn(
                sdf_text, Path('/tmp/p.csv'), SIM_WS_DIR / 'models/r2_real/meshes',
                0.0, 0.0, 0.44, math.radians(10.0), True, False, True,
            )
            root_c = ET.fromstring(xml_center)
            vis_c = {v.get('name'): v for v in root_c.findall('.//link[@name="chassis_link"]/visual')}
            self.assertIn('r2_lidar_center_crossbar', vis_c)
            post_sz = np.fromstring(vis_c['r2_lidar_bracket_post'].findtext('geometry/box/size'), sep=' ')
            expected_len = 0.44 - 0.0365 * math.cos(math.radians(10.0)) - 0.2574
            self.assertAlmostEqual(post_sz[2], expected_len, places=4)
            lidar_pose_c = np.fromstring(root_c.findtext('.//link[@name="mid360_link"]/pose'), sep=' ')
            self.assertAlmostEqual(lidar_pose_c[0], 0.0, places=5)
            self.assertAlmostEqual(lidar_pose_c[2], 0.44, places=5)
            self.assertAlmostEqual(lidar_pose_c[4], math.radians(10.0), places=5)

            xml_front = build_fn(
                sdf_text, Path('/tmp/p.csv'), SIM_WS_DIR / 'models/r2_real/meshes',
                0.275, 0.0, 0.40, math.radians(15.0), True, False, True,
            )
            root_f = ET.fromstring(xml_front)
            vis_f = {v.get('name') for v in root_f.findall('.//link[@name="chassis_link"]/visual')}
            self.assertNotIn('r2_lidar_center_crossbar', vis_f)
            lidar_pose_f = np.fromstring(root_f.findtext('.//link[@name="mid360_link"]/pose'), sep=' ')
            self.assertAlmostEqual(lidar_pose_f[0], 0.275, places=5)
            self.assertAlmostEqual(lidar_pose_f[2], 0.40, places=5)
            self.assertAlmostEqual(lidar_pose_f[4], math.radians(15.0), places=5)

        # 3. 校验官方任务 YAML 默认均为居中 + prior_fastlio，且支持覆写切回 front / prior_pcd_reloc
        for yname in ('demo.yaml', 'quick.yaml', 'build.yaml', 'build_tower.yaml', 'stress.yaml', 'dual_shared_place.yaml'):
            m = mission_runner.load_mission_yaml(SIM_WS_DIR / 'config/missions' / yname)
            self.assertEqual(m['sim']['lidar'], {'x': 0.0, 'y': 0.0, 'height': 0.44, 'pitch_deg': 10.0}, yname)
            self.assertEqual(m['sim']['localization'], 'prior_fastlio', yname)
        m_front = mission_runner.load_mission_yaml(
            SIM_WS_DIR / 'config/missions/demo.yaml',
            override_localization='prior_pcd_reloc',
            override_lidar_mount='front',
        )
        self.assertEqual(m_front['sim']['lidar'], {'x': 0.275, 'y': 0.0, 'height': 0.40, 'pitch_deg': 15.0})
        self.assertEqual(m_front['sim']['localization'], 'prior_pcd_reloc')

        with tempfile.TemporaryDirectory() as td:
            minimal = Path(td) / 'min.yaml'
            minimal.write_text('name: min\nsteps:\n  - type: wait\n    sec: 1.0\n', encoding='utf-8')
            m_min = mission_runner.load_mission_yaml(minimal)
            self.assertEqual(m_min['sim']['lidar'], {'x': 0.0, 'y': 0.0, 'height': 0.44, 'pitch_deg': 10.0})
            self.assertEqual(m_min['sim']['localization'], 'prior_fastlio')

        # 4. 校验居中外参下的点云自裁与 SE(3) 里程计转换
        pitch_c = math.radians(10.0)
        t_bl = (0.0, 0.0, 0.44)
        q_bl = quaternion_from_rpy(0.0, pitch_c, 0.0)
        rot = np.array([
            [math.cos(pitch_c), 0.0, math.sin(pitch_c)],
            [0.0, 1.0, 0.0],
            [-math.sin(pitch_c), 0.0, math.cos(pitch_c)],
        ])
        targets = np.array([
            [0.80, 0.00, 0.25],   # 前方真实障碍 -> 留
            [0.00, -0.48, 0.25],  # 右侧抱石 -> 空爪留、抱石裁
            [0.00, 0.00, 0.30],   # 车体中心立柱 -> 裁
        ])
        pts_lidar = (targets - np.array(t_bl)) @ rot
        cfg = CloudFilterConfig()
        self.assertEqual(len(filter_points_for_costmap(pts_lidar, t_bl, q_bl, cfg, carrying_block=False)), 2)
        self.assertEqual(len(filter_points_for_costmap(pts_lidar, t_bl, q_bl, cfg, carrying_block=True)), 1)

        conv = lio_odom_bridge.LioPoseConverter(
            spawn_x=-4.35, spawn_y=-5.15, spawn_z=0.0, spawn_yaw=math.pi * 0.5,
            lidar_x=0.0, lidar_y=0.0, lidar_z=0.44, lidar_pitch=pitch_c, vel_alpha=1.0,
        )
        p0, _, _ = conv.convert_lio_pose((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0), 1.0)
        self.assertAlmostEqual(p0.x, -4.35, places=6)
        self.assertAlmostEqual(p0.y, -5.15, places=6)
        self.assertAlmostEqual(p0.z, 0.0, places=6)

    def test_fastlio_envelope_crop_integration(self):
        import tempfile
        import mission_runner
        import sim_manipulator
        import patch_fastlio_envelope

        # 1. 固连夹爪随底盘整体升降时，base_link 局部系下右侧抱石包络盒由 attach_dz_body 与 stack_count 决定
        box_single = sim_manipulator.compute_dynamic_block_box(0.062, attach_dz_body=-0.147, stack_count=1)
        self.assertEqual(len(box_single), 6)
        self.assertAlmostEqual(box_single[0], -0.25, places=3)
        self.assertAlmostEqual(box_single[1], 0.25, places=3)
        self.assertGreaterEqual(box_single[4], 0.03)  # 地板底线保护
        self.assertAlmostEqual(box_single[5], 0.503, places=3)

        box_dual = sim_manipulator.compute_dynamic_block_box(0.368, attach_dz_body=0.0, stack_count=2)
        self.assertAlmostEqual(box_dual[4], 0.03, places=3)
        self.assertAlmostEqual(box_dual[5], 0.792, places=3)

        # 底盘四柱抬升时，车体 body_box 下界随伸腿量同步下扩，防止 368 mm 伸出立柱污染点云
        body_raised = sim_manipulator.compute_dynamic_body_box(0.368, prev_lift_m=0.09)
        self.assertAlmostEqual(body_raised[4], -0.338, places=3)
        self.assertAlmostEqual(body_raised[5], 0.80, places=3)

        # 2. field.launch.py 与 sim_manipulator.py 关键接入及更新顺序校验
        launch_src = (SIM_WS_DIR / 'launch/field.launch.py').read_text(encoding='utf-8')
        for key in (
            'envelope_crop', "'envelope.enable'", "'envelope.lidar_pos'",
            "'envelope.lidar_rpy_deg'", "'envelope.body_box'",
            "'envelope.carrying_block'", "'envelope.block_box'",
            "'publish.map_en': False",
            '[-0.41, 0.42, -0.44, 0.32, 0.02, 0.80]',
            '[-0.25, 0.25, -0.73, -0.23, 0.03, 0.88]',
        ):
            self.assertIn(key, launch_src)

        manip_src = (SIM_WS_DIR / 'tools/sim_manipulator.py').read_text(encoding='utf-8')
        for key in (
            '/laser_mapping/set_parameters',
            '/cloud_filter/set_parameters',
            'envelope.body_box',
            'envelope.carrying_block',
            'envelope.block_box',
            'compute_dynamic_body_box',
            'prev_lift_m=prev_lift',
        ):
            self.assertIn(key, manip_src)

        # 3. mission_runner 自动补注册缺失地石（防用户改双块递送漏配 sim.blocks 导致运行中报错）
        with tempfile.TemporaryDirectory() as td:
            yfile = Path(td) / 'autoreg_dual.yaml'
            yfile.write_text(
                'name: autoreg\n'
                'sim:\n'
                '  blocks:\n'
                '    - name: earth_block_1\n'
                '      spawn_on_start: false\n'
                '      color: red\n'
                'steps:\n'
                '  - type: deliver_block\n'
                '    name: dual_deliver\n'
                '    blocks: [earth_block_1, earth_block_2]\n'
                '    x: -3.20\n'
                '    y: -1.30\n'
                '    z: 0.78\n'
                '  - type: grab_block\n'
                '    name: dual_grab\n'
                '    blocks: [earth_block_1, earth_block_2]\n'
                '    stack_count: 2\n',
                encoding='utf-8',
            )
            parsed = mission_runner.load_mission_yaml(yfile)
            bnames = [b['name'] for b in parsed['sim']['blocks']]
            self.assertEqual(bnames, ['earth_block_1', 'earth_block_2'])
            self.assertFalse(parsed['sim']['blocks'][1]['spawn_on_start'])

        # 4. 补丁脚本语法与函数接口校验
        self.assertTrue(callable(patch_fastlio_envelope.patch_preprocess_h))
        self.assertTrue(callable(patch_fastlio_envelope.patch_preprocess_cpp))
        self.assertTrue(callable(patch_fastlio_envelope.patch_laser_mapping_cpp))

    def test_l2_four_leg_climber_geometry_and_missions(self):
        import tempfile
        import mission_runner
        import sim_climber

        # 1. 新拆分的 5 组独立立柱与固定滑车 STL 存在且非空
        mesh_dir = SIM_WS_DIR / 'models/r2_real/meshes'
        for stem in ('pillars_fixed', 'leg_fl', 'leg_fr', 'leg_rl', 'leg_rr'):
            p = mesh_dir / f'{stem}.stl'
            self.assertTrue(p.is_file(), f'缺少新立柱网格：{p}')
            self.assertGreater(p.stat().st_size, 1024)

        # 2. r2_real_3d.sdf 含 4 个 Z 轴 prismatic 腿关节、4 个腿控制器，且空载/抱单石/抱双石质心均在 [-0.343, -0.1865] 内
        sdf_text = (SIM_WS_DIR / 'models/r2_real/r2_real_3d.sdf').read_text(encoding='utf-8')
        # 替换占位符再校验 XML 合法性
        rendered = (
            sdf_text
            .replace('__R2_MESH_DIR__', 'file:///tmp')
            .replace('__R2_ARM_STL__', 'arm_folded.stl')
            .replace('__LIDAR_X__', '0.0').replace('__LIDAR_Y__', '0.0').replace('__LIDAR_Z__', '0.44')
            .replace('__MID360_PITCH_RAD__', '0.1745329')
            .replace('__BRACKET_MID_Z__', '0.33').replace('__BRACKET_LEN__', '0.14')
            .replace('__DETACHABLE_JOINTS__', '')
            .replace('__MID360_PATTERN__', '/tmp/p.csv')
        )
        root = ET.fromstring(rendered)
        joints = {j.get('name'): j for j in root.findall('.//joint')}
        for leg in ('fl', 'fr', 'rl', 'rr'):
            j = joints.get(f'{leg}_leg_joint')
            self.assertIsNotNone(j, f'缺少 {leg}_leg_joint')
            self.assertEqual(j.get('type'), 'prismatic')
            self.assertLessEqual(float(j.findtext('./axis/limit/lower')), -0.39)
            self.assertEqual(joints[f'{leg}_steer_joint'].findtext('parent'), f'{leg}_leg_link')
            self.assertIn(f'/sim/legs/{leg}/cmd', sdf_text)
        self.assertIsNone(joints.get('aux_leg_joint'), '已取消第 5 腿齿轮升降，不应再存在 aux_leg_joint')
        self.assertNotIn('/sim/legs/aux/cmd', sdf_text)

        # 新版 stl2 居中重心与被动辅助小轮校验：空载/单石/双石均稳落于四舵轮 [-0.1865,+0.1865] 与跨台支点 [-0.343,+0.088] 正中
        chassis_link = next(lk for lk in root.findall('.//link') if lk.get('name') == 'chassis_link')
        aux_col = next(
            (c for c in chassis_link.findall('./collision') if c.get('name') == 'aux_support_wheel_collision'),
            None,
        )
        self.assertIsNotNone(aux_col, 'chassis_link 缺少固连被动辅助小轮碰撞球 aux_support_wheel_collision')
        aux_pose = [float(v) for v in aux_col.findtext('./pose').split()]
        aux_r = float(aux_col.findtext('./geometry/sphere/radius'))
        self.assertAlmostEqual(aux_pose[0], sim_climber.AUX_WHEEL_X_M, places=3)
        # 被动辅助小轮留 2~5 mm 离地间隙，平地不抢四舵轮抓地力，跨台微倾 <1° 即稳压承重
        self.assertGreaterEqual(aux_pose[2] - aux_r, 0.002)
        self.assertLessEqual(aux_pose[2] - aux_r, 0.005)
        c_mass = float(chassis_link.findtext('./inertial/mass'))
        c_x = float(chassis_link.findtext('./inertial/pose').split()[0])
        other_mass = 4.6 + 0.9 + 0.265  # 四腿总成 + 夹爪 + MID-360
        for block_mass in (0.0, 1.2, 2.4):
            x_cg = (c_mass * c_x) / (c_mass + other_mass + block_mass)
            self.assertLess(abs(x_cg), 0.05, f'block={block_mass}kg 质心未保持居中')
            self.assertGreater(x_cg, -sim_climber.WHEEL_X_M + 0.05, f'block={block_mass}kg 平地抬底盘有后仰风险')
            self.assertLess(x_cg, sim_climber.AUX_WHEEL_X_M - 0.05, f'block={block_mass}kg 跨台收前轮有前栽风险')

        # 3. field_bridge.yaml 含四主腿桥接话题且无第 5 电机话题
        bridge = yaml.safe_load((SIM_WS_DIR / 'config/field_bridge.yaml').read_text(encoding='utf-8'))
        topics = {item['ros_topic_name'] for item in bridge}
        for leg in ('fl', 'fr', 'rl', 'rr'):
            self.assertIn(f'/sim/legs/{leg}/cmd', topics)
        self.assertNotIn('/sim/legs/aux/cmd', topics)

        # 4. sim_climber 四边通用坐标往返、目标朝向、速度方向、平滑斜坡与动态包络盒校验
        for edge, expected_deg in (('west', 180.0), ('east', 0.0), ('south', -90.0), ('north', 90.0)):
            yaw_deg = math.degrees(sim_climber.edge_target_yaw_rad(edge))
            self.assertAlmostEqual(abs(sim_climber.wrap_angle(math.radians(yaw_deg - expected_deg))), 0.0, places=6)
            wx, wy = sim_climber.edge_st_to_world(edge, -0.376, 0.25)
            s_back, t_back = sim_climber.world_to_edge_st(edge, wx, wy)
            self.assertAlmostEqual(s_back, -0.376, places=6)
            self.assertAlmostEqual(t_back, 0.25, places=6)
            plan = sim_climber.build_climb_plan_points(edge, along_coord=0.1)
            self.assertEqual(plan.edge, edge)

        # 车头 +X 背离 L2、-X 辅助小轮朝 L2：向 L2 推进 (target_s > cur_s) 应输出 vx_body < 0
        vx_in, _, _, ds_in, _ = sim_climber.compute_edge_body_twist('west', -1.90, 0.0, math.pi, -0.25, 0.0)
        self.assertGreater(ds_in, 0.0)
        self.assertLess(vx_in, 0.0)
        vx_out, _, _, ds_out, _ = sim_climber.compute_edge_body_twist('west', -1.20, 0.0, math.pi, -0.35, 0.0)
        self.assertLess(ds_out, 0.0)
        self.assertGreater(vx_out, 0.0)

        box_ext = sim_climber.compute_climb_body_box({n: -0.324 for n in sim_climber.LEG_NAMES})
        self.assertAlmostEqual(box_ext[4], -0.294, places=3)
        box_zero = sim_climber.compute_climb_body_box({n: 0.0 for n in sim_climber.LEG_NAMES})
        self.assertAlmostEqual(box_zero[4], 0.02, places=3)

        stepped = sim_climber.step_leg_targets({'fl': 0.0, 'fr': 0.0, 'rl': 0.0, 'rr': 0.0},
                                               {'fl': -0.32, 'fr': -0.32, 'rl': 0.0, 'rr': 0.0}, 0.05)
        self.assertAlmostEqual(stepped['fl'], -0.05, places=6)
        self.assertAlmostEqual(stepped['rl'], 0.0, places=6)

        # 5. 两份新跨台任务 YAML 校验通过 + 非法参数拦截
        for yname in ('climb_l2_quick.yaml', 'climb_l2.yaml'):
            m = mission_runner.load_mission_yaml(SIM_WS_DIR / 'config/missions' / yname)
            stypes = [s['type'] for s in m['steps']]
            self.assertIn('climb_l2', stypes)
            self.assertIn('descend_l1', stypes)

        with tempfile.TemporaryDirectory() as td:
            bad = Path(td) / 'bad_edge.yaml'
            bad.write_text('name: bad\nsteps:\n  - type: climb_l2\n    edge: diagonal\n', encoding='utf-8')
            with self.assertRaises(ValueError):
                mission_runner.load_mission_yaml(bad)

        # 校验 sim_climber.py 语法
        ast.parse((SIM_WS_DIR / 'tools/sim_climber.py').read_text(encoding='utf-8'))

    def test_l1_reach_l2_dual_support_and_mission(self):
        import tempfile
        import mission_runner
        import sim_manipulator

        # 1. 台面高程推断：L2 区域返回 0.900 m，L1 廊道返回 0.600 m，地面返回回退值
        self.assertAlmostEqual(sim_manipulator.infer_field_surface_z(-1.25, -1.25, 0.60), 0.900, places=6)
        self.assertAlmostEqual(sim_manipulator.infer_field_surface_z(-2.25, -1.25, 0.60), 0.600, places=6)
        self.assertAlmostEqual(sim_manipulator.infer_field_surface_z(-4.35, -5.15, 0.00), 0.000, places=6)

        # 2. 新版 stl2 无独立导轨纯靠四柱抬底盘行程校验（双块 L1->L2 落放 +0.353 m，越沿 +0.04 m 时 +0.368 m < 0.392 m）
        raise_place = sim_manipulator.compute_place_lift_m(
            robot_z=0.600, layer=1, clearance_m=0.025, support_top_z=0.900, stack_count=2,
        )
        self.assertAlmostEqual(raise_place, 0.353, places=3)
        raise_clear = sim_manipulator.compute_place_lift_m(
            robot_z=0.600, layer=1, clearance_m=0.040, support_top_z=0.900, stack_count=2,
        )
        self.assertAlmostEqual(raise_clear, 0.368, places=3)
        self.assertLess(raise_clear, sim_manipulator.CHASSIS_LIFT_MAX_M)

        # 3. 四柱抬升底盘 0.368 m 时，body_box 下界自动扩至 -0.338 m，顶界保持 0.80 m
        bb = sim_manipulator.compute_dynamic_body_box(lift_m=0.368, min_leg_m=-0.368)
        self.assertAlmostEqual(bb[4], -0.338, places=3)
        self.assertAlmostEqual(bb[5], 0.80, places=3)

        # 4. r2_real_3d.sdf 中 claw_collision 挂在随升降运动的 claw_carriage_link 上
        sdf_text = (SIM_WS_DIR / 'models/r2_real/r2_real_3d.sdf').read_text(encoding='utf-8')
        root = ET.fromstring(sdf_text)
        claw_link = root.find('.//link[@name="claw_carriage_link"]')
        self.assertIsNotNone(claw_link)
        self.assertIn('claw_collision', {c.get('name') for c in claw_link.findall('./collision')})

        # 5. l1_reach_l2_dual.yaml 可通过校验且包含两个 L2 support_top_z=0.90 跨层落放步骤，同时校验 set_legs 解析
        m = mission_runner.load_mission_yaml(SIM_WS_DIR / 'config/missions/l1_reach_l2_dual.yaml')
        places = [s for s in m['steps'] if s['type'] == 'place_block']
        self.assertEqual(len(places), 2)
        self.assertTrue(all(abs(p.get('support_top_z', 0.0) - 0.90) < 1e-6 for p in places))
        self.assertEqual(len(m['sim']['blocks']), 4)
        with tempfile.TemporaryDirectory() as td:
            legs_yaml = Path(td) / 'legs_check.yaml'
            legs_yaml.write_text(
                'name: legs\nsteps:\n  - type: set_legs\n    leg_m: -0.175\n    leg_speed: 0.13\n',
                encoding='utf-8',
            )
            ml = mission_runner.load_mission_yaml(legs_yaml)
            self.assertEqual(ml['steps'][0]['type'], 'set_legs')
            self.assertAlmostEqual(ml['steps'][0]['leg_m'], -0.175, places=6)

        ast.parse((SIM_WS_DIR / 'tools/sim_manipulator.py').read_text(encoding='utf-8'))
        ast.parse((SIM_WS_DIR / 'tools/mission_runner.py').read_text(encoding='utf-8'))


if __name__ == '__main__':
    unittest.main(verbosity=2)
