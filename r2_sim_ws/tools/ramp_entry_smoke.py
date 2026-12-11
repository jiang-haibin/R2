"""R2 3D 物理爬坡与进场三段接力验收脚本（上位机3 仿真域 87）。

支持两种入口：
1. --stage ramp（默认，专项验证爬坡与进台交接）：
   车体出生在西坡底对正位 (-3.50, 3.30, yaw=-pi/2，干净面 +X 朝坡顶/南)，依次完成：
   - 阶段 A：锁 yaw=-pi/2 沿中线 x=-3.50 爬上 9.73° 西坡至传递区 (-3.50, -1.30)，
            可选在坡中 (y≈1.0 m) 切 STOP 驻停 2 s 实测重力溜坡量；
   - 阶段 B：传递区停稳后，锁 yaw=-pi/2 纯左移 (+vy) 过 1.00 m 开口进入 L1 观察位 (-2.20, -1.30)；
   - 阶段 C（加 --with-nav2）：停稳切 STOP -> /map_server/load_map 切 l1_map -> 清代价地图
            -> 通过参数服务将 DWB 与 velocity_smoother 限速从 0.80 m/s 降回台上 0.50 m/s
            -> 切 NAV 导航至 L1 目标 (-2.20, 0.50, 0.0) 验收。
2. --stage full（完整地面进场）：
   车体从地面启动区出发，先用 entry_map Nav2 导航至西坡底对正位 (-3.50, 3.30, yaw=-pi/2)，
   再无缝衔接阶段 A -> B -> C。

注：传入 --direct-topic /sim/mid360/cmd_vel 时可不依赖 r2_mcu，直接配合 lio:=true 测试 FAST-LIO2 爬坡建图。
"""

from __future__ import annotations

import argparse
import json
import math
import time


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


def compute_body_error(
    cur_x: float,
    cur_y: float,
    cur_yaw: float,
    goal_x: float,
    goal_y: float,
) -> tuple[float, float]:
    """将世界平面位置误差投影到当前车体水平系 (e_forward, e_left)，单位 m。"""
    dx = goal_x - cur_x
    dy = goal_y - cur_y
    c, s = math.cos(cur_yaw), math.sin(cur_yaw)
    return c * dx + s * dy, -s * dx + c * dy


def run_cli() -> None:
    parser = argparse.ArgumentParser(description='R2 3D 物理上坡与三段进场交接验收脚本')
    parser.add_argument('--stage', choices=['ramp', 'full'], default='ramp',
                        help='ramp=从坡底直接爬坡进 L1；full=先用 Nav2 从地面开到坡底再爬坡')
    parser.add_argument('--with-nav2', action='store_true',
                        help='进 L1 后执行切 l1_map、清代价地图、降速至 0.50 m/s 与 L1 目标导航验收')
    parser.add_argument('--l1-tour', action='store_true',
                        help='需配合 --with-nav2：进 L1 切图降速后，按红方 L1 全域 7 个关键点环巡一遍回到观察位（不上 L2）')
    parser.add_argument('--odom-topic', default='/sim/chassis/odom',
                        help='闭环控制使用的里程计话题（理想定位用 /sim/chassis/odom；纯 FAST-LIO2 闭环传 /odom）')
    parser.add_argument('--ramp-yaw', type=float, default=-math.pi * 0.5,
                        help='爬西坡与进 L1 阶段锁定的车体朝向 yaw（rad）：0.0=侧爬雷达朝东，-1.5708=正爬干净边朝坡顶')
    parser.add_argument('--l1-map', default='', help='进台后切换的 l1_map.yaml 路径（留空默认 ~/r2_sim_ws/maps/l1_map.yaml）')
    parser.add_argument('--direct-topic', default='',
                        help='可选：不经 r2_mcu，直接向指定 Twist 话题（如 /sim/mid360/cmd_vel）发速')
    parser.add_argument('--climb-speed', type=float, default=0.35, help='斜坡直爬巡航速度 (m/s)')
    parser.add_argument('--shift-speed', type=float, default=0.25, help='传递区纯横移入 L1 速度 (m/s)')
    parser.add_argument('--mid-ramp-hold-sec', type=float, default=2.0,
                        help='在坡中 (y<=1.0 m) 驻停测溜坡的秒数，设 0 跳过')
    parser.add_argument('--settle-sec', type=float, default=1.0, help='起步前等待重力落稳秒数')
    parser.add_argument('--timeout-sec', type=float, default=45.0, help='单段最长超时秒数')
    args = parser.parse_args()

    import sys
    from pathlib import Path
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from geometry_msgs.msg import PoseStamped, Twist
    from nav_msgs.msg import Odometry
    from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
    from rcl_interfaces.srv import GetParameters, SetParameters
    from std_msgs.msg import String

    use_mcu = not bool(args.direct_topic.strip())
    if use_mcu:
        from r2_msgs.srv import SetMode
    if args.with_nav2 or args.stage == 'full':
        from nav2_msgs.action import NavigateToPose
        from nav2_msgs.srv import ClearEntireCostmap, LoadMap

    class RampEntrySmokeNode(Node):
        def __init__(self):
            super().__init__('ramp_entry_smoke')
            self._use_mcu = use_mcu
            self._cmd_topic = args.direct_topic.strip() if not use_mcu else '/cmd_vel_align'
            self._odom_topic = args.odom_topic.strip()
            self._ramp_yaw = float(args.ramp_yaw)
            self._cmd_pub = self.create_publisher(Twist, self._cmd_topic, 10)
            self._last_odom: Odometry | None = None
            self._last_truth: Odometry | None = None
            self._reloc_samples: list[dict] = []
            self.create_subscription(Odometry, self._odom_topic, self._on_odom, 20)
            self.create_subscription(String, '/reloc/status', self._on_reloc_status, 20)
            # 当使用 /odom 或 /localization/odom（FAST-LIO2/重定位）闭环时，仅只读旁路订阅 Gazebo 物理真值用于误差审计，不参与控制
            if self._odom_topic != '/sim/chassis/odom':
                self.create_subscription(Odometry, '/sim/chassis/odom', self._on_truth, 20)

            self._mode_cli = self.create_client(SetMode, '/set_mode') if use_mcu else None
            self._nav_cli = (
                ActionClient(self, NavigateToPose, '/navigate_to_pose')
                if (args.with_nav2 or args.stage == 'full') else None
            )
            self._load_map_cli = (
                self.create_client(LoadMap, '/map_server/load_map') if args.with_nav2 else None
            )
            self._clear_global_cli = (
                self.create_client(ClearEntireCostmap, '/global_costmap/clear_entirely_global_costmap')
                if args.with_nav2 else None
            )
            self._clear_local_cli = (
                self.create_client(ClearEntireCostmap, '/local_costmap/clear_entirely_local_costmap')
                if args.with_nav2 else None
            )
            self._ctrl_set_cli = (
                self.create_client(SetParameters, '/controller_server/set_parameters') if args.with_nav2 else None
            )
            self._ctrl_get_cli = (
                self.create_client(GetParameters, '/controller_server/get_parameters') if args.with_nav2 else None
            )
            self._smoother_set_cli = (
                self.create_client(SetParameters, '/velocity_smoother/set_parameters') if args.with_nav2 else None
            )
            self._smoother_get_cli = (
                self.create_client(GetParameters, '/velocity_smoother/get_parameters') if args.with_nav2 else None
            )

        def _on_odom(self, msg: Odometry) -> None:
            self._last_odom = msg

        def _on_truth(self, msg: Odometry) -> None:
            self._last_truth = msg

        def _on_reloc_status(self, msg: String) -> None:
            try:
                self._reloc_samples.append(json.loads(msg.data))
            except Exception:
                pass

        def reloc_summary(self) -> dict | None:
            """汇总全程先验 .pcd 重定位诊断（仅当启用 pcd_localizer 时有数据）。"""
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

        def truth_audit(self) -> dict | None:
            """当闭环消费 /odom 时，计算当前估计相对 Gazebo 物理真值的只读误差审计。"""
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

        def wait_ready(self, timeout_sec: float = 20.0) -> None:
            if self._mode_cli is not None and not self._mode_cli.wait_for_service(timeout_sec=timeout_sec):
                raise RuntimeError('等待 /set_mode 超时')
            if self._nav_cli is not None and not self._nav_cli.wait_for_server(timeout_sec=timeout_sec):
                raise RuntimeError('等待 /navigate_to_pose 超时')
            deadline = time.monotonic() + timeout_sec
            while self._last_odom is None and time.monotonic() < deadline:
                rclpy.spin_once(self, timeout_sec=0.05)
            if self._last_odom is None:
                raise RuntimeError(f'未收到 {self._odom_topic}')

        def set_mode(self, mode: int) -> None:
            if self._mode_cli is None:
                return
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

        def state(self) -> dict:
            assert self._last_odom is not None
            p = self._last_odom.pose.pose.position
            roll, pitch, yaw = rpy_from_quat(self._last_odom.pose.pose.orientation)
            tw = self._last_odom.twist.twist
            return {
                'x': p.x,
                'y': p.y,
                'z': p.z,
                'roll_deg': math.degrees(roll),
                'pitch_deg': math.degrees(pitch),
                'yaw': yaw,
                'yaw_deg': math.degrees(yaw),
                'vx': tw.linear.x,
                'vy': tw.linear.y,
                'vz': tw.linear.z,
                'wz': tw.angular.z,
            }

        def round_state(self, st: dict) -> dict:
            return {k: round(v, 4) for k, v in st.items()}

        def spin_sleep(self, sec: float, keep_zero_cmd: bool = False) -> None:
            end_t = time.monotonic() + sec
            while time.monotonic() < end_t:
                if keep_zero_cmd:
                    self.publish_twist(0.0, 0.0, 0.0)
                rclpy.spin_once(self, timeout_sec=0.04)

        def publish_world_twist(self, cur_yaw: float, wx: float, wy: float, wz: float) -> None:
            """将世界水平系速度 (wx, wy) 旋至车体局部系 (vx, vy) 发布，兼容任意朝向爬坡与进台。"""
            c, s = math.cos(cur_yaw), math.sin(cur_yaw)
            self.publish_twist(c * wx + s * wy, -s * wx + c * wy, wz)

        def wait_stopped(self, timeout_sec: float = 3.0, thresh: float = 0.03) -> bool:
            deadline = time.monotonic() + timeout_sec
            while time.monotonic() < deadline:
                self.publish_twist(0.0, 0.0, 0.0)
                rclpy.spin_once(self, timeout_sec=0.04)
                st = self.state()
                if max(abs(st['vx']), abs(st['vy']), abs(st['wz'])) < thresh:
                    return True
            return False

        def send_nav_goal(self, x: float, y: float, yaw: float, timeout_sec: float = 45.0) -> dict:
            assert self._nav_cli is not None
            self.set_mode(1)  # MODE_NAV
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
                raise RuntimeError(f'Nav2 目标 ({x}, {y}, {yaw}) 被拒绝')
            res_fut = handle.get_result_async()
            while not res_fut.done():
                rclpy.spin_once(self, timeout_sec=0.05)
                if time.monotonic() - t0 > timeout_sec:
                    handle.cancel_goal_async()
                    raise TimeoutError(f'Nav2 目标 ({x}, {y}) 超时')
            wrapped = res_fut.result()
            stopped = self.wait_stopped(timeout_sec=3.0)
            end_st = self.state()
            res = {
                'target': {'x': x, 'y': y, 'yaw': round(yaw, 4)},
                'action_status': int(wrapped.status),
                'elapsed_sec': round(time.monotonic() - t0, 3),
                'stopped_cleanly': stopped,
                'err_xy_m': round(math.hypot(end_st['x'] - x, end_st['y'] - y), 4),
                'err_yaw_deg': round(math.degrees(abs(wrap_angle(end_st['yaw'] - yaw))), 2),
                'end_state': self.round_state(end_st),
            }
            if int(wrapped.status) != 4:
                raise RuntimeError(f'Nav2 目标 ({x}, {y}) 未成功（status={wrapped.status}）：{res}')
            return res

        def leave_start_box(self, target_y: float = -4.75) -> dict:
            """开赛离框步：从紧贴南墙的 0.70 m 启动框直线北移脱离膨胀区，再交接给 Nav2。"""
            st0 = self.state()
            target_x = st0['x']
            target_yaw = st0['yaw']
            self.set_mode(2)  # MODE_ALIGN
            t0 = time.monotonic()
            while True:
                rclpy.spin_once(self, timeout_sec=0.04)
                st = self.state()
                if st['y'] >= target_y:
                    break
                if time.monotonic() - t0 > 10.0:
                    self.publish_twist(0.0, 0.0, 0.0)
                    self.set_mode(0)
                    raise TimeoutError(f'离框超时：{self.round_state(st)}')
                wy = clamp(1.2 * (target_y + 0.05 - st['y']), 0.10, 0.30)
                wx = clamp(1.0 * (target_x - st['x']), -0.10, 0.10)
                yaw_err = wrap_angle(target_yaw - st['yaw'])
                wz = clamp(1.4 * yaw_err, -0.25, 0.25)
                self.publish_world_twist(st['yaw'], wx, wy, wz)
            self.publish_twist(0.0, 0.0, 0.0)
            self.set_mode(0)
            stopped = self.wait_stopped(timeout_sec=2.0)
            return {
                'elapsed_sec': round(time.monotonic() - t0, 3),
                'stopped_cleanly': stopped,
                'end_state': self.round_state(self.state()),
            }

        def climb_west_ramp(self) -> dict:
            """阶段 A：锁 yaw=ramp_yaw，沿中线 x=-3.50 爬 9.73° 西坡至传递区中心 (-3.50, -1.30)。"""
            target_x = -3.50
            target_y = -1.30
            target_yaw = self._ramp_yaw
            self.set_mode(2)  # MODE_ALIGN

            t0 = time.monotonic()
            last_log_t = -1.0
            z_min, z_max = 1e9, -1e9
            pitch_min, pitch_max = 1e9, -1e9
            roll_abs_max = 0.0
            max_lat_err = 0.0
            max_yaw_err_deg = 0.0
            mid_hold_report = None
            mid_hold_done = args.mid_ramp_hold_sec <= 0.0

            print(
                f'  [爬坡起步] pos=({self.state()["x"]:.3f},{self.state()["y"]:.3f},{self.state()["z"]:.3f}) '
                f'yaw={self.state()["yaw_deg"]:.2f}° (target_yaw={math.degrees(target_yaw):.1f}°)',
                file=sys.stderr, flush=True,
            )

            while True:
                rclpy.spin_once(self, timeout_sec=0.04)
                st = self.state()
                now_el = time.monotonic() - t0
                if now_el - last_log_t >= 1.0:
                    last_log_t = now_el
                    print(
                        f'  [爬坡 {now_el:4.1f}s] pos=({st["x"]:.3f},{st["y"]:.3f},{st["z"]:.3f}) '
                        f'r={st["roll_deg"]:+5.1f}° p={st["pitch_deg"]:+5.1f}° y={st["yaw_deg"]:+6.1f}° '
                        f'tw=({st["vx"]:+.2f},{st["vy"]:+.2f},{st["wz"]:+.2f})',
                        file=sys.stderr, flush=True,
                    )
                z_min = min(z_min, st['z'])
                z_max = max(z_max, st['z'])
                pitch_min = min(pitch_min, st['pitch_deg'])
                pitch_max = max(pitch_max, st['pitch_deg'])
                roll_abs_max = max(roll_abs_max, abs(st['roll_deg']))
                lat_err = abs(st['x'] - target_x)
                max_lat_err = max(max_lat_err, lat_err)
                yaw_err = wrap_angle(target_yaw - st['yaw'])
                max_yaw_err_deg = max(max_yaw_err_deg, abs(math.degrees(yaw_err)))

                # 中途坡上静态驻停测试（y<=1.0 m，已完全处于 9.73° 坡面中段）
                if not mid_hold_done and st['y'] <= 1.00 and st['z'] >= 0.25:
                    self.publish_twist(0.0, 0.0, 0.0)
                    self.set_mode(0)  # MODE_STOP
                    self.wait_stopped(timeout_sec=2.0, thresh=0.03)
                    h_start = self.state()
                    self.spin_sleep(args.mid_ramp_hold_sec, keep_zero_cmd=True)
                    h_end = self.state()
                    mid_hold_report = {
                        'hold_sec': args.mid_ramp_hold_sec,
                        'start_pos': [round(h_start['x'], 4), round(h_start['y'], 4), round(h_start['z'], 4)],
                        'end_pos': [round(h_end['x'], 4), round(h_end['y'], 4), round(h_end['z'], 4)],
                        'drift_xy_mm': round(math.hypot(h_end['x'] - h_start['x'], h_end['y'] - h_start['y']) * 1000.0, 2),
                        'drift_z_mm': round((h_end['z'] - h_start['z']) * 1000.0, 2),
                        'pitch_deg': round(h_end['pitch_deg'], 2),
                        'roll_deg': round(h_end['roll_deg'], 2),
                    }
                    mid_hold_done = True
                    self.set_mode(2)  # 恢复 MODE_ALIGN 继续爬完
                    continue

                err_x = target_x - st['x']
                err_y = target_y - st['y']
                if abs(err_y) <= 0.04 and abs(err_x) <= 0.05 and abs(yaw_err) <= 0.06:
                    break
                if time.monotonic() - t0 > args.timeout_sec:
                    self.publish_twist(0.0, 0.0, 0.0)
                    self.set_mode(0)
                    raise TimeoutError(f'爬坡超时，当前状态：{self.round_state(st)}')

                # 沿世界 -Y 方向匀速爬坡，严格锁 x=-3.50 与 yaw=ramp_yaw（投影至车体系兼容正爬/侧爬）
                wy = clamp(1.2 * err_y, -args.climb_speed, 0.15)
                if 0.0 < abs(wy) < 0.08 and abs(err_y) > 0.04:
                    wy = math.copysign(0.08, err_y)
                wx = clamp(1.5 * err_x, -0.12, 0.12)
                wz = clamp(1.6 * yaw_err, -0.30, 0.30)
                self.publish_world_twist(st['yaw'], wx, wy, wz)

            self.publish_twist(0.0, 0.0, 0.0)
            self.set_mode(0)
            stopped = self.wait_stopped(timeout_sec=3.0)
            end_st = self.state()
            return {
                'target': {'x': target_x, 'y': target_y, 'yaw': round(target_yaw, 4)},
                'elapsed_sec': round(time.monotonic() - t0, 3),
                'z_min_m': round(z_min, 4),
                'z_max_m': round(z_max, 4),
                'pitch_min_deg': round(pitch_min, 2),
                'pitch_max_deg': round(pitch_max, 2),
                'roll_abs_max_deg': round(roll_abs_max, 2),
                'ramp_max_lateral_err_m': round(max_lat_err, 4),
                'max_yaw_err_deg': round(max_yaw_err_deg, 2),
                'mid_ramp_hold': mid_hold_report,
                'stopped_cleanly': stopped,
                'end_state': self.round_state(end_st),
                'truth_audit': self.truth_audit(),
            }

        def shift_transfer_into_l1(self) -> dict:
            """阶段 B：传递区停稳后，锁 yaw=ramp_yaw 沿 +X 过 1.00 m 开口进 L1 观察位 (-2.20, -1.30)。"""
            target_x = -2.20
            target_y = -1.30
            target_yaw = self._ramp_yaw
            self.set_mode(2)  # MODE_ALIGN

            t0 = time.monotonic()
            max_y_err = 0.0
            max_yaw_err_deg = 0.0
            while True:
                rclpy.spin_once(self, timeout_sec=0.04)
                st = self.state()
                max_y_err = max(max_y_err, abs(st['y'] - target_y))
                yaw_err = wrap_angle(target_yaw - st['yaw'])
                max_yaw_err_deg = max(max_yaw_err_deg, abs(math.degrees(yaw_err)))

                err_x = target_x - st['x']
                err_y = target_y - st['y']
                if abs(err_x) <= 0.04 and abs(err_y) <= 0.05 and abs(yaw_err) <= 0.06:
                    break
                if time.monotonic() - t0 > args.timeout_sec:
                    self.publish_twist(0.0, 0.0, 0.0)
                    self.set_mode(0)
                    raise TimeoutError(f'传递区入 L1 超时，当前状态：{self.round_state(st)}')

                wx = clamp(1.0 * err_x, -0.10, args.shift_speed)
                if 0.0 < abs(wx) < 0.08 and abs(err_x) > 0.04:
                    wx = math.copysign(0.08, err_x)
                wy = clamp(1.2 * err_y, -0.10, 0.10)
                wz = clamp(1.6 * yaw_err, -0.30, 0.30)
                self.publish_world_twist(st['yaw'], wx, wy, wz)

            self.publish_twist(0.0, 0.0, 0.0)
            self.set_mode(0)
            stopped = self.wait_stopped(timeout_sec=3.0)
            end_st = self.state()
            return {
                'target': {'x': target_x, 'y': target_y, 'yaw': round(target_yaw, 4)},
                'elapsed_sec': round(time.monotonic() - t0, 3),
                'max_y_err_m': round(max_y_err, 4),
                'max_yaw_err_deg': round(max_yaw_err_deg, 2),
                'stopped_cleanly': stopped,
                'end_state': self.round_state(end_st),
                'truth_audit': self.truth_audit(),
            }

        def handover_to_l1_nav2(self, run_l1_tour: bool = False) -> dict:
            """阶段 C：进 L1 停稳后切封口 l1_map、清代价地图、将限速降回台上 0.50 m/s，再跑 L1 导航或全域环巡。"""
            assert self._load_map_cli is not None
            assert self._clear_global_cli is not None
            assert self._clear_local_cli is not None
            assert self._ctrl_set_cli is not None
            assert self._ctrl_get_cli is not None
            assert self._smoother_set_cli is not None
            assert self._smoother_get_cli is not None

            l1_map = args.l1_map.strip() or str(Path.home() / 'r2_sim_ws/maps/l1_map.yaml')
            for cli, label in (
                (self._load_map_cli, '/map_server/load_map'),
                (self._clear_global_cli, '/global_costmap/clear_entirely_global_costmap'),
                (self._clear_local_cli, '/local_costmap/clear_entirely_local_costmap'),
                (self._ctrl_set_cli, '/controller_server/set_parameters'),
                (self._smoother_set_cli, '/velocity_smoother/set_parameters'),
            ):
                if not cli.wait_for_service(timeout_sec=10.0):
                    raise RuntimeError(f'等待服务 {label} 超时')

            # 1. 切换封死坡道口的 l1_map
            req = LoadMap.Request()
            req.map_url = l1_map
            fut = self._load_map_cli.call_async(req)
            rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
            load_res = fut.result()
            if load_res is None or load_res.result != 0:
                raise RuntimeError(f'加载 l1_map 失败：{load_res}')

            # 2. 清空全局与局部代价地图残影
            for cli in (self._clear_global_cli, self._clear_local_cli):
                cf = cli.call_async(ClearEntireCostmap.Request())
                rclpy.spin_until_future_complete(self, cf, timeout_sec=5.0)

            # 3. 下调 DWB 与 velocity_smoother 限速至台上 0.50 m/s、1.10 rad/s（解决 12-06 切图不降速问题）
            def _double_param(name: str, val: float) -> Parameter:
                return Parameter(
                    name=name,
                    value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=val),
                )

            def _double_arr_param(name: str, vals: list[float]) -> Parameter:
                return Parameter(
                    name=name,
                    value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE_ARRAY, double_array_value=vals),
                )

            ctrl_req = SetParameters.Request(parameters=[
                _double_param('FollowPath.max_vel_x', 0.50),
                _double_param('FollowPath.min_vel_x', -0.50),
                _double_param('FollowPath.max_vel_y', 0.50),
                _double_param('FollowPath.min_vel_y', -0.50),
                _double_param('FollowPath.max_speed_xy', 0.50),
                _double_param('FollowPath.max_vel_theta', 1.10),
            ])
            f1 = self._ctrl_set_cli.call_async(ctrl_req)
            rclpy.spin_until_future_complete(self, f1, timeout_sec=5.0)

            sm_req = SetParameters.Request(parameters=[
                _double_arr_param('max_velocity', [0.50, 0.50, 1.10]),
                _double_arr_param('min_velocity', [-0.50, -0.50, -1.10]),
            ])
            f2 = self._smoother_set_cli.call_async(sm_req)
            rclpy.spin_until_future_complete(self, f2, timeout_sec=5.0)

            # 读回核验
            g1 = self._ctrl_get_cli.call_async(GetParameters.Request(names=['FollowPath.max_speed_xy']))
            rclpy.spin_until_future_complete(self, g1, timeout_sec=5.0)
            g2 = self._smoother_get_cli.call_async(GetParameters.Request(names=['max_velocity']))
            rclpy.spin_until_future_complete(self, g2, timeout_sec=5.0)
            verified_dwb_v = g1.result().values[0].double_value
            verified_sm_v = list(g2.result().values[0].double_array_value)

            self.spin_sleep(0.5)
            out = {
                'load_map_result': int(load_res.result),
                'map_url': l1_map,
                'verified_dwb_max_speed_xy': round(verified_dwb_v, 4),
                'verified_smoother_max_velocity': [round(v, 4) for v in verified_sm_v],
            }
            if run_l1_tour:
                # 4a. 红方 L1 全域环巡（不上 L2）：
                #     - 严格沿西/北/南三条走廊正中线（x=-2.25、y=+2.25、y=-2.25）通行，
                #       在 1.38 m 有效宽度的走廊内给 0.65×0.65 m 矩形车体留出对称最大安全余量；
                #     - 车头前倾雷达始终面向赛场内部，南北廊东端改用 ∓30° 斜望 L2 壁面、中央柱与蓝方半场，
                #       同时提供 X/Y/Z 三轴强约束，避免 ±90° 贴壁直视平墙导致横移漂移与窄廊大转角扫墙。
                tour_waypoints = [
                    ('1_west_south_face_north', -2.25, -1.10, 1.2217),  # +70° 先在南端转向北偏东，直视 L2 西壁与北半场
                    ('2_west_mid_l2_align', -2.25, 0.20, 1.2217),       # +70° 沿西廊正中北上，不旋转不甩尾
                    ('3_northwest_spot', -2.25, 2.25, -0.7854),         # -45° 抵西北角开阔区，朝东南直视 L2 与中央柱
                    ('4_north_corridor_east', -1.10, 2.25, -0.5236),    # -30° 沿北廊正中东行，斜望 L2 北壁/中央柱/东半场
                    ('5_northwest_turn_south', -2.25, 2.25, -1.2217),   # -70° 沿北廊正中退回西北角后转向南偏东
                    ('6_southwest_spot', -2.25, -2.25, 0.7854),         # +45° 沿西廊正中南下抵西南角，朝东北直视 L2 与中央柱
                    ('7_south_corridor_east', -1.10, -2.25, 0.5236),    # +30° 沿南廊正中东行，斜望 L2 南壁/中央柱/东半场
                    ('8_southwest_return', -2.25, -2.25, 0.7854),       # +45° 沿南廊正中退回西南角（仅转 15° 防甩尾扫墙）
                    ('9_return_observe_pose', -2.25, -1.30, 0.0),       # 0° 沿西廊正中回到观察位面向东侧赛场
                ]
                tour_results = []
                tour_t0 = time.monotonic()
                for idx, (label, gx, gy, gyaw) in enumerate(tour_waypoints, start=1):
                    print(
                        f'[L1 环巡 {idx}/{len(tour_waypoints)}] 前往 {label} -> ({gx:.2f}, {gy:.2f}, yaw={math.degrees(gyaw):.0f}°)...',
                        file=sys.stderr, flush=True,
                    )
                    res = self.send_nav_goal(gx, gy, gyaw, timeout_sec=args.timeout_sec)
                    res['name'] = label
                    ta = self.truth_audit()
                    if ta is not None:
                        res['truth_audit'] = ta
                    tour_results.append(res)
                    ta_txt = (
                        f'，真值误差 {ta["xy_err_m"]*100:.2f} cm / {ta["yaw_err_deg"]:.2f}°'
                        if ta is not None else ''
                    )
                    print(
                        f'  -> 到点耗时 {res["elapsed_sec"]:.2f}s，控制误差 {res["err_xy_m"]*100:.2f} cm / {res["err_yaw_deg"]:.2f}°'
                        f'{ta_txt}，z={res["end_state"]["z"]:.3f} m',
                        file=sys.stderr, flush=True,
                    )
                self.set_mode(0)
                out['l1_tour_total_sec'] = round(time.monotonic() - tour_t0, 3)
                out['l1_tour_max_err_xy_m'] = round(max(r['err_xy_m'] for r in tour_results), 4)
                out['l1_tour_max_err_yaw_deg'] = round(max(r['err_yaw_deg'] for r in tour_results), 2)
                out['l1_tour_waypoints'] = tour_results
            else:
                # 4b. 默认单点验收
                l1_goal_res = self.send_nav_goal(-2.20, 0.50, 0.0, timeout_sec=args.timeout_sec)
                self.set_mode(0)
                out['l1_nav_goal'] = l1_goal_res
            return out

    rclpy.init()
    node = RampEntrySmokeNode()
    try:
        node.wait_ready()
        if args.settle_sec > 0:
            node.spin_sleep(args.settle_sec)
        report: dict = {
            'stage': args.stage,
            'use_mcu': use_mcu,
            'odom_topic': node._odom_topic,
            'ramp_yaw_deg': round(math.degrees(node._ramp_yaw), 2),
            'cmd_topic': node._cmd_topic,
            'start_state': node.round_state(node.state()),
        }
        t_all = time.monotonic()
        if args.stage == 'full':
            if node.state()['y'] < -4.85:
                print('[阶段 0a] 启动区直线离框...', file=sys.stderr, flush=True)
                report['stage_0a_leave_start_box'] = node.leave_start_box(target_y=-4.75)
            print(
                f'[阶段 0b] 地面 entry_map Nav2 绕行至西坡底对正位 (-3.50, 3.30, yaw={math.degrees(node._ramp_yaw):.0f}°)...',
                file=sys.stderr, flush=True,
            )
            report['stage_0_ground_nav_to_ramp_bottom'] = node.send_nav_goal(
                -3.50, 3.30, node._ramp_yaw, timeout_sec=args.timeout_sec
            )
        print(
            f'[阶段 1] 锁 yaw={math.degrees(node._ramp_yaw):.0f}° 沿中线直爬 9.73° 西坡至传递区 (-3.50, -1.30)...',
            file=sys.stderr, flush=True,
        )
        report['stage_1_west_ramp_climb'] = node.climb_west_ramp()
        print(
            f'[阶段 2] 传递区锁 yaw={math.degrees(node._ramp_yaw):.0f}° 过 1.00 m 开口入 L1 观察位 (-2.20, -1.30)...',
            file=sys.stderr, flush=True,
        )
        report['stage_2_transfer_shift_to_l1'] = node.shift_transfer_into_l1()
        if args.with_nav2:
            print('[阶段 3] 切换封口 l1_map + 清图 + 限速降回 0.50 m/s 并开始 L1 导航...', file=sys.stderr, flush=True)
            report['stage_3_l1_handover_and_nav'] = node.handover_to_l1_nav2(run_l1_tour=args.l1_tour)
        node.set_mode(0)
        report['final_stop_verified'] = node.wait_stopped(timeout_sec=2.0)
        report['final_truth_audit'] = node.truth_audit()
        report['prior_pcd_reloc_summary'] = node.reloc_summary()
        report['total_elapsed_sec'] = round(time.monotonic() - t_all, 3)
        print(json.dumps(report, ensure_ascii=False, indent=2))
    finally:
        try:
            node.publish_twist(0.0, 0.0, 0.0)
            node.set_mode(0)
        except Exception:
            pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    run_cli()
