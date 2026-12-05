"""Step 1 上位机3 仿真验收脚本：红方 L1 理想定位 A → B 到点与中途取消停车检查。

前置条件（上位机3 仿真域 87）：
  终端 1: source ~/r2_sim_ws/scripts/activate_ros.sh
          ros2 launch ~/r2_sim_ws/launch/field.launch.py mcu:=true lio:=false ideal_odom:=true
  终端 2: source ~/r2_sim_ws/scripts/activate_ros.sh
          ros2 launch r2_nav nav2.launch.py map:=$HOME/r2_sim_ws/maps/l1_map.yaml
  终端 3: source ~/r2_sim_ws/scripts/activate_ros.sh
          python3 ~/r2_sim_ws/tools/nav_ab_smoke.py
"""

from __future__ import annotations

import argparse
import json
import math
import time

from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from r2_msgs.srv import SetMode
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node


def _yaw_to_quat(yaw: float) -> tuple[float, float, float, float]:
    return 0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5)


def _quat_to_yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class NavAbSmokeNode(Node):
    def __init__(self):
        super().__init__('nav_ab_smoke')
        self._mode_cli = self.create_client(SetMode, '/set_mode')
        self._nav_cli = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self._last_odom: Odometry | None = None
        self.create_subscription(Odometry, '/sim/chassis/odom', self._on_odom, 20)

    def _on_odom(self, msg: Odometry) -> None:
        self._last_odom = msg

    def wait_ready(self, timeout_sec: float = 15.0) -> None:
        if not self._mode_cli.wait_for_service(timeout_sec=timeout_sec):
            raise RuntimeError('等待 /set_mode 服务超时')
        if not self._nav_cli.wait_for_server(timeout_sec=timeout_sec):
            raise RuntimeError('等待 /navigate_to_pose Action 超时')
        deadline = time.monotonic() + timeout_sec
        while self._last_odom is None and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
        if self._last_odom is None:
            raise RuntimeError('未收到 /sim/chassis/odom 反馈')

    def set_mode(self, mode: int) -> None:
        req = SetMode.Request()
        req.mode = mode
        fut = self._mode_cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
        resp = fut.result()
        if resp is None or not resp.success:
            raise RuntimeError(f'切换模式 {mode} 失败：{resp}')

    def current_state(self) -> dict:
        assert self._last_odom is not None
        p = self._last_odom.pose.pose.position
        yaw = _quat_to_yaw(self._last_odom.pose.pose.orientation)
        tw = self._last_odom.twist.twist
        return {
            'x': round(p.x, 4),
            'y': round(p.y, 4),
            'yaw': round(yaw, 4),
            'vx': round(tw.linear.x, 4),
            'vy': round(tw.linear.y, 4),
            'wz': round(tw.angular.z, 4),
        }

    def wait_stopped(self, timeout_sec: float = 3.0) -> bool:
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            st = self.current_state()
            if max(abs(st['vx']), abs(st['vy']), abs(st['wz'])) < 0.01:
                return True
        return False

    def send_goal(self, x: float, y: float, yaw: float, cancel_after_sec: float | None = None, timeout_sec: float = 45.0) -> dict:
        goal = NavigateToPose.Goal()
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = x
        pose.pose.position.y = y
        qx, qy, qz, qw = _yaw_to_quat(yaw)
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
            raise RuntimeError(f'导航目标 ({x}, {y}, {yaw}) 被拒绝')

        result_fut = handle.get_result_async()
        canceled = False
        while not result_fut.done():
            rclpy.spin_once(self, timeout_sec=0.05)
            elapsed = time.monotonic() - t0
            if cancel_after_sec is not None and not canceled and elapsed >= cancel_after_sec:
                cancel_fut = handle.cancel_goal_async()
                rclpy.spin_until_future_complete(self, cancel_fut, timeout_sec=5.0)
                canceled = True
            if elapsed > timeout_sec:
                handle.cancel_goal_async()
                raise TimeoutError(f'导航目标 ({x}, {y}) 超时 ({timeout_sec}s)')

        wrapped = result_fut.result()
        stopped = self.wait_stopped(timeout_sec=3.0)
        end_st = self.current_state()
        err_xy = math.hypot(end_st['x'] - x, end_st['y'] - y)
        err_yaw = abs(math.atan2(math.sin(end_st['yaw'] - yaw), math.cos(end_st['yaw'] - yaw)))
        return {
            'target': {'x': x, 'y': y, 'yaw': yaw},
            'canceled_requested': canceled,
            'action_status': int(wrapped.status),
            'elapsed_sec': round(time.monotonic() - t0, 3),
            'stopped_cleanly': stopped,
            'end_state': end_st,
            'err_xy_m': round(err_xy, 4),
            'err_yaw_rad': round(err_yaw, 4),
        }


def main() -> None:
    parser = argparse.ArgumentParser(description='红方 L1 理想定位 Nav2 A→B 冒烟验收')
    parser.add_argument('--cancel-sec', type=float, default=1.5, help='中途取消测试等待秒数')
    args = parser.parse_args()

    rclpy.init()
    node = NavAbSmokeNode()
    try:
        node.wait_ready()
        node.set_mode(1)  # MODE_NAV
        report = {
            'start_state': node.current_state(),
            'case_1_straight_to_north': node.send_goal(-2.20, 1.80, 1.5708),
            'case_2_turn_east_l1': node.send_goal(-1.10, 2.20, 0.0),
            'case_3_midway_cancel': node.send_goal(-2.20, -1.30, 0.0, cancel_after_sec=args.cancel_sec),
        }
        node.set_mode(0)  # MODE_STOP 收尾
        report['final_stop_verified'] = node.wait_stopped(timeout_sec=2.0)
        print(json.dumps(report, ensure_ascii=False, indent=2))
    finally:
        try:
            node.set_mode(0)
        except Exception:
            pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
