"""R2 仿真简化四舵轮逆运动学分配节点（将车体 Twist 转为 4 舵角 + 4 轮角速度）。

职责：
- 订阅底盘速度指令话题（默认 /sim/mid360/cmd_vel；MCU 模式下映射到 /sim/chassis/cmd_vel），
  按实测四舵轮坐标 (±0.1865, ±0.178) m 与轮径 R=0.050 m 解算四组 (steer_rad, wheel_rad_s)；
- 采用最短转角优化（偏差 > 90° 时舵角反转 180° 并反相轮速，连续角度无 ±pi 跳变），
  静止零速时保持当前舵角不乱抖；
- 向 Gazebo Fortress 桥接的 8 个关节命令话题发布目标舵角与驱动转速，实现正爬、侧爬与
  全向巡航一致的纯橡胶正向滚动抓地力。
"""

from __future__ import annotations

import math
from dataclasses import dataclass


WHEEL_NAMES = ('fl', 'fr', 'rl', 'rr')
# 精确匹配 pillars.stl 实测四舵轮触地位置 (x, y)，单位 m
DEFAULT_WHEEL_POSITIONS: dict[str, tuple[float, float]] = {
    'fl': (+0.1865, +0.1780),
    'fr': (+0.1865, -0.1780),
    'rl': (-0.1865, +0.1780),
    'rr': (-0.1865, -0.1780),
}


def wrap_angle(rad: float) -> float:
    return math.atan2(math.sin(rad), math.cos(rad))


@dataclass(frozen=True)
class SwerveWheelCommand:
    """单只舵轮的目标连续舵角（rad）与驱动轮角速度（rad/s）。"""

    steer_rad: float
    wheel_rad_s: float


class SwerveKinematics:
    """无 ROS 依赖的四舵轮全向逆运动学解算器（带最短转角优化、零速保角与轮速斜坡平滑）。"""

    def __init__(
        self,
        wheel_positions: dict[str, tuple[float, float]] | None = None,
        wheel_radius: float = 0.050,
        stop_eps: float = 1e-3,
        max_wheel_rad_s: float = 40.0,
        max_wheel_accel_rad_s2: float = 0.0,
    ) -> None:
        self.wheel_positions = dict(wheel_positions or DEFAULT_WHEEL_POSITIONS)
        self.wheel_radius = float(wheel_radius)
        self.stop_eps = float(stop_eps)
        self.max_wheel_rad_s = float(max_wheel_rad_s)
        self.max_wheel_accel_rad_s2 = float(max_wheel_accel_rad_s2)
        self._steer_state: dict[str, float] = {name: 0.0 for name in WHEEL_NAMES}
        self._wheel_vel_state: dict[str, float] = {name: 0.0 for name in WHEEL_NAMES}

    def solve(self, vx: float, vy: float, wz: float, dt: float | None = None) -> dict[str, SwerveWheelCommand]:
        """将车体局部系速度 (vx, vy, wz) 解算为 4 只舵轮目标 (steer_rad, wheel_rad_s)。

        传入正数 dt（秒）时，对轮速施加 max_wheel_accel_rad_s2 斜坡限幅，并在舵角大幅
        切换瞬间自动按 cos(delta) 降低轮速，避免高摩擦橡胶轮硬扯引发底盘高频抖动。
        """
        out: dict[str, SwerveWheelCommand] = {}
        max_dv = (
            self.max_wheel_accel_rad_s2 * dt
            if (dt is not None and dt > 0.0 and self.max_wheel_accel_rad_s2 > 0.0)
            else None
        )
        for name in WHEEL_NAMES:
            wx, wy = self.wheel_positions[name]
            vix = float(vx) - float(wz) * wy
            viy = float(vy) + float(wz) * wx
            speed = math.hypot(vix, viy)
            prev_theta = self._steer_state[name]
            prev_omega = self._wheel_vel_state[name]

            if speed < self.stop_eps:
                target_theta = prev_theta
                target_omega = 0.0
            else:
                raw_theta = math.atan2(viy, vix)
                delta = wrap_angle(raw_theta - prev_theta)
                omega = speed / self.wheel_radius
                if delta > math.pi * 0.5:
                    delta -= math.pi
                    omega = -omega
                elif delta < -math.pi * 0.5:
                    delta += math.pi
                    omega = -omega
                target_theta = prev_theta + delta
                target_omega = max(
                    -self.max_wheel_rad_s,
                    min(self.max_wheel_rad_s, omega),
                )

            if max_dv is not None:
                dv = target_omega - prev_omega
                if abs(dv) > max_dv:
                    target_omega = prev_omega + math.copysign(max_dv, dv)

            self._steer_state[name] = target_theta
            self._wheel_vel_state[name] = target_omega
            out[name] = SwerveWheelCommand(steer_rad=target_theta, wheel_rad_s=target_omega)
        return out


def main() -> None:
    import json
    import rclpy
    from geometry_msgs.msg import Twist
    from rclpy.node import Node
    from std_msgs.msg import Float64, String

    class SimSwerveDriveNode(Node):
        def __init__(self) -> None:
            super().__init__('sim_swerve_drive')
            self.declare_parameter('cmd_vel_topic', '/sim/mid360/cmd_vel')
            self.declare_parameter('wheel_radius', 0.050)
            self.declare_parameter('cmd_timeout_sec', 0.5)
            self.declare_parameter('climber_cmd_topic', '/sim/climber/drive_cmd')
            self.declare_parameter('climber_timeout_sec', 0.4)

            cmd_topic = str(self.get_parameter('cmd_vel_topic').value)
            radius = float(self.get_parameter('wheel_radius').value)
            self._timeout_sec = float(self.get_parameter('cmd_timeout_sec').value)
            self._climber_timeout_sec = float(self.get_parameter('climber_timeout_sec').value)
            self._kin = SwerveKinematics(wheel_radius=radius)
            self._last_cmd = (0.0, 0.0, 0.0)
            self._last_cmd_ns = 0
            # 跨台动作期间由 sim_climber 短时接管分组舵轮驱动（MCU 保持 STOP，带独立超时保护）
            self._climber_active = False
            self._climber_cmd = (0.0, 0.0, 0.0)
            self._climber_enabled_wheels: set[str] = set(WHEEL_NAMES)
            self._climber_cmd_ns = 0

            self._steer_pubs = {
                name: self.create_publisher(Float64, f'/sim/swerve/{name}/steer_cmd', 10)
                for name in WHEEL_NAMES
            }
            self._wheel_pubs = {
                name: self.create_publisher(Float64, f'/sim/swerve/{name}/wheel_cmd', 10)
                for name in WHEEL_NAMES
            }
            self.create_subscription(Twist, cmd_topic, self._on_cmd, 20)
            self.create_subscription(
                String, str(self.get_parameter('climber_cmd_topic').value), self._on_climber_cmd, 20,
            )
            self.create_timer(0.02, self._on_timer)  # 50 Hz 连续刷写，带超时保护
            self.get_logger().info(f'简化四舵轮运动学节点已启动：订阅 {cmd_topic} -> /sim/swerve/*/cmd')

        def _on_cmd(self, msg: Twist) -> None:
            self._last_cmd = (
                float(msg.linear.x),
                float(msg.linear.y),
                float(msg.angular.z),
            )
            self._last_cmd_ns = self.get_clock().now().nanoseconds

        def _on_climber_cmd(self, msg: String) -> None:
            try:
                data = json.loads(msg.data)
            except Exception:
                return
            active = bool(data.get('active', False))
            self._climber_active = active
            if not active:
                self._climber_cmd = (0.0, 0.0, 0.0)
                self._climber_enabled_wheels = set(WHEEL_NAMES)
                self._climber_cmd_ns = 0
                return
            vx = float(data.get('vx', 0.0))
            vy = float(data.get('vy', 0.0))
            wz = float(data.get('wz', 0.0))
            if not all(math.isfinite(v) for v in (vx, vy, wz)):
                vx, vy, wz = 0.0, 0.0, 0.0
            raw_wheels = data.get('enabled_wheels')
            if isinstance(raw_wheels, list):
                enabled = {str(w) for w in raw_wheels if str(w) in WHEEL_NAMES}
            else:
                enabled = set(WHEEL_NAMES)
            self._climber_cmd = (vx, vy, wz)
            self._climber_enabled_wheels = enabled
            self._climber_cmd_ns = self.get_clock().now().nanoseconds

        def _on_timer(self) -> None:
            now_ns = self.get_clock().now().nanoseconds
            enabled_wheels = set(WHEEL_NAMES)
            if self._climber_active:
                if (
                    self._climber_cmd_ns > 0
                    and (now_ns - self._climber_cmd_ns) <= int(self._climber_timeout_sec * 1e9)
                ):
                    vx, vy, wz = self._climber_cmd
                    enabled_wheels = self._climber_enabled_wheels
                else:
                    # 跨台控制断更超时自动安全停转并退出接管
                    self._climber_active = False
                    vx, vy, wz = 0.0, 0.0, 0.0
            elif self._last_cmd_ns > 0 and (now_ns - self._last_cmd_ns) > int(self._timeout_sec * 1e9):
                vx, vy, wz = 0.0, 0.0, 0.0
            else:
                vx, vy, wz = self._last_cmd
            cmds = self._kin.solve(vx, vy, wz, dt=0.02)
            for name, cmd in cmds.items():
                s_msg = Float64()
                s_msg.data = cmd.steer_rad
                w_msg = Float64()
                w_msg.data = cmd.wheel_rad_s if name in enabled_wheels else 0.0
                self._steer_pubs[name].publish(s_msg)
                self._wheel_pubs[name].publish(w_msg)

    from rclpy.executors import ExternalShutdownException
    try:
        from rclpy._rclpy_pybind11 import RCLError
    except ImportError:  # pragma: no cover
        RCLError = RuntimeError  # type: ignore[misc,assignment]

    rclpy.init()
    node = SimSwerveDriveNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RCLError:
        if rclpy.ok():
            raise
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        try:
            rclpy.try_shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
