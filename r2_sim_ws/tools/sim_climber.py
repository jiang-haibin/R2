"""R2 仿真四柱独立升降 L1 <-> L2 双向物理跨台控制器（严格采用估计定位闭环，零真值作弊）。

物理原理（匹配 r2_real_3d.sdf 与实车四柱 + 车尾 -X 辅助万向轮结构）：
- 车体配重偏 -X 侧（空载综合 x_cg ≈ -0.223 m，抱单/双石仍稳落于后舵轮 -0.1865 m 与辅助万向轮 -0.343 m 之间）。
- 跨台全程保持“辅助小轮 (-X 反面) 朝向 L2 台面内侧”的统一朝向：
  * 上台（climb_l2，L1 -> L2）：
    1) 车尾 (-X) 轻贴 L2 竖直立壁，四柱平滑同步下伸顶升至 L2 高度之上（约 -0.324 m，辅助小轮与导引球低摩擦贴壁滑升）；
    2) 四舵轮低速向 -X 推进使辅助小轮探上 L2 台面，四柱微降落座承重；
    3) 回收靠台沿的后两腿 (rl/rr) 至零位（fl/fr 在 L1、辅助小轮在 L2 稳托质心）；
    4) fl/fr 驱动整车继续向 -X 推进，使 rl/rr 深入 L2 顶面并压实承重；
    5) 回收最后两腿 (fl/fr) 至零位（rl/rr + 辅助小轮同在 L2 稳托质心，零倾覆）；
    6) rl/rr 与四轮共同驶入 L2 安全区并完成高度/倾角/真值误差审计。
  * 下台（descend_l1，L2 -> L1，严格镜像互逆）：
    1) 保持相同朝向（+X 车头朝外、-X 辅助小轮留 L2 内侧），前行送 fl/fr 探出 L2 台沿悬空；
    2) 伸出 fl/fr 落地 L1 承重（-0.305 m）；
    3) 继续前行送 rl/rr 探出 L2 台沿（辅助小轮仍稳托 L2）；
    4) 伸出 rl/rr 落地 L1，四柱微顶使辅助小轮离台并驶离 L2 立壁；
    5) 四柱同步平稳回缩至零位落回 L1 顶面，驶至 L1 安全廊道完成审计。

职责边界：
- 平时以 25 Hz 维持四根立柱锁定零位 (0.0 m)，不干预正常行驶；
- 收到 /sim/climber/request 后（此时 r2_mcu 已锁定 MODE_STOP），通过 /sim/climber/drive_cmd
  向 sim_swerve_drive.py 下发分组舵轮指令并驱动 /sim/legs/{fl,fr,rl,rr}/cmd；
- 跨台期间动态下扩 FAST-LIO2 与 /cloud_filter 的 body_box 下界（不修改 carrying_block / block_box），
  结束后立即恢复默认包络盒。
"""

from __future__ import annotations

from dataclasses import dataclass
import json
import math
import time
from typing import Any

from sim_ideal_odom import Pose3D, normalize_quat, rpy_from_quaternion


LEG_NAMES = ('fl', 'fr', 'rl', 'rr')
AUX_LEG_NAME = 'aux'
ALL_LEG_NAMES = ('fl', 'fr', 'rl', 'rr', 'aux')
FRONT_LEGS = ('fl', 'fr')
REAR_LEGS = ('rl', 'rr')

L1_SURFACE_Z_M = 0.600
L2_SURFACE_Z_M = 0.900
STEP_HEIGHT_M = L2_SURFACE_Z_M - L1_SURFACE_Z_M  # 0.300 m
L2_HALF_SIZE_M = 1.500

# 匹配新版 stl2 r2_real_3d.sdf 实测物理参数（居中重心 + 中置第 5 腿 aux_leg）
WHEEL_X_M = 0.1865
WHEEL_RADIUS_M = 0.050
CASTER_X_M = 0.343
CASTER_RADIUS_M = 0.025
CASTER_OUTER_X_M = CASTER_X_M + CASTER_RADIUS_M  # 0.368 m
AUX_LEG_X_M = 0.088
AUX_WHEEL_RADIUS_M = 0.0225

LEG_MIN_M = -0.392               # stl2 实测四柱硬行程（上滑车顶 291 mm -> 顶部限位底 683 mm）
LEG_MAX_M = 0.020
AUX_MIN_M = -0.270
AUX_MAX_M = 0.020
AUX_STOW_M = 0.000               # 平地收齐：85 全向轮底离地 +6 mm
AUX_SUPPORT_M = -0.008           # 跨台撑 L2 顶面：下伸 8 mm 压实承重，托住居中重心前倾力矩
LEG_EXTEND_CLEAR_M = -0.318       # 越沿净空 18 mm（配合 r=25 mm 球形小轮平滑滚上 L2）
LEG_EXTEND_SEAT_M = -0.300        # L1 撑地对齐 L2 顶面高度（辅助小轮稳落 L2）
LEG_EXTEND_PUSH_M = -0.314        # 推后轮越沿时前腿微抬 14 mm，使缩回的 rl/rr 离 L2 台面留净空防刮边
LEG_DESCEND_TOUCH_M = -0.302      # 下台时腿伸至 L1 顶面与 L2 顶面齐平（辅助小轮低摩擦 mu=0.015 贴面轻滑脱沿，零跌落）
LEG_DESCEND_LIFT_M = -0.304       # 退离前仅保齐平轻压，避免高举离沿时后仰刮边

# 沿 L2 边法线向 L2 内部的统一深入坐标 s（s=0 在台沿，s<0 在 L1，s>0 在 L2）
S_L1_WALL_M = -0.380       # 车尾辅助小轮外沿距 L2 竖直立壁 12 mm（贴壁滑升位）
S_L1_DESCEND_DROP_M = -0.386  # 下台脱沿后在距立壁 18 mm 处直接垂直回缩，避免小轮擦挂台沿边角
S_CASTER_ON_M = -0.268     # 辅助小轮深入 L2 7.5 cm，rl/rr 胶轮外沿距 L2 墙留 3.15 cm 防蹭墙爬升
S_REAR_ON_M = +0.125       # rl/rr 深入 L2 31.15 cm，中置 aux_leg(X=+0.088) 进 L2 3.7 cm 压实，fl/fr 胶轮外缘距墙留 1.15 cm
S_L2_SAFE_M = +0.580       # 四轮全入 L2 后安全停稳位（红方西沿对应 x=-0.92 m）
S_L2_PREPARE_M = +0.450    # 下台前在 L2 内的对正预备位
S_FRONT_OFF_M = +0.125     # 下台时 fl/fr 轮外缘越出台沿 1.15 cm 悬空直落 L1，中置 aux_leg 仍留 L2 内 3.7 cm 稳托前部
S_REAR_OFF_M = -0.262      # 下台时 rl/rr 越出台沿 2.55 cm 悬空（前轮 L1 + 车尾小轮 L2 稳托居中重心）
S_L1_EXIT_M = -0.650       # 下台落稳后驶入 L1 安全廊道位（红方西沿对应 x=-2.15 m）

DEFAULT_BODY_BOX = (-0.41, 0.42, -0.44, 0.32, 0.02, 0.80)

# 四条 L2 边几何定义：(inward_x, inward_y, tangent_x, tangent_y, edge_coord)
# 满足：world = edge_origin + s * inward + t * tangent；车头 +X 朝 outward = -inward（辅助小轮 -X 朝 L2 内侧）
EDGE_SPECS: dict[str, tuple[float, float, float, float, float]] = {
    'west':  (+1.0,  0.0,  0.0, +1.0, -L2_HALF_SIZE_M),  # x = -1.50, inward = +X, yaw = 180°
    'east':  (-1.0,  0.0,  0.0, -1.0, +L2_HALF_SIZE_M),  # x = +1.50, inward = -X, yaw = 0°
    'south': ( 0.0, +1.0, -1.0,  0.0, -L2_HALF_SIZE_M),  # y = -1.50, inward = +Y, yaw = -90°
    'north': ( 0.0, -1.0, +1.0,  0.0, +L2_HALF_SIZE_M),  # y = +1.50, inward = -Y, yaw = +90°
}


def clamp(val: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, float(val)))


def wrap_angle(rad: float) -> float:
    return math.atan2(math.sin(rad), math.cos(rad))


def pose_tilt_deg(qx: float, qy: float, qz: float, qw: float) -> float:
    x, y, z, w = normalize_quat(qx, qy, qz, qw)
    r22 = clamp(1.0 - 2.0 * (x * x + y * y), -1.0, 1.0)
    return math.degrees(math.acos(r22))


def validate_edge(edge: str) -> str:
    key = str(edge).strip().lower()
    if key not in EDGE_SPECS:
        raise ValueError(f'无效的 L2 台沿方向 edge="{edge}"，可选：{sorted(EDGE_SPECS)}')
    return key


def edge_target_yaw_rad(edge: str) -> float:
    """返回指定 L2 台沿对应的车体标准朝向（弧度）：+X 车头背离 L2，-X 辅助小轮朝向 L2。"""
    key = validate_edge(edge)
    inx, iny, _, _, _ = EDGE_SPECS[key]
    return math.atan2(-iny, -inx)


def world_to_edge_st(edge: str, x: float, y: float) -> tuple[float, float]:
    """将世界坐标 (x, y) 投影为相对指定 L2 台沿的 (s_inward, t_tangent)。"""
    key = validate_edge(edge)
    inx, iny, tx, ty, edge_coord = EDGE_SPECS[key]
    if key in ('west', 'east'):
        s = (float(x) - edge_coord) * inx
        t = float(y) * ty
    else:
        s = (float(y) - edge_coord) * iny
        t = float(x) * tx
    return s, t


def edge_st_to_world(edge: str, s: float, t: float) -> tuple[float, float]:
    """将台沿局部坐标 (s_inward, t_tangent) 还原为场地 map 坐标 (x, y)。"""
    key = validate_edge(edge)
    inx, iny, tx, ty, edge_coord = EDGE_SPECS[key]
    if key in ('west', 'east'):
        x = edge_coord + float(s) * inx
        y = float(t) * ty
    else:
        x = float(t) * tx
        y = edge_coord + float(s) * iny
    return x, y


@dataclass(frozen=True)
class ClimbPlanPoints:
    """单次跨台在世界系下的关键坐标里程碑（便于校验与可视化展示）。"""

    edge: str
    yaw_deg: float
    l1_wall_xy: tuple[float, float]
    caster_on_xy: tuple[float, float]
    rear_on_xy: tuple[float, float]
    l2_safe_xy: tuple[float, float]
    l1_exit_xy: tuple[float, float]


def build_climb_plan_points(
    edge: str,
    along_coord: float = 0.0,
    l2_safe_s: float = S_L2_SAFE_M,
    l1_exit_s: float = S_L1_EXIT_M,
) -> ClimbPlanPoints:
    """按台沿方向与沿边坐标（西/东边为 y，南/北边为 x）计算全部关键点。"""
    key = validate_edge(edge)
    _, _, tx, ty, _ = EDGE_SPECS[key]
    # along_coord 统一用世界系切向坐标（西/东边为 y_world，南/北边为 x_world），转换为 t_tangent
    if abs(along_coord) > 0.85:
        raise ValueError(f'沿台沿坐标 along={along_coord:.3f} m 过于靠近 L2 转角（须在 [-0.85, +0.85] m 内）')
    t = float(along_coord) * (ty if key in ('west', 'east') else tx)
    yaw_deg = round(math.degrees(edge_target_yaw_rad(key)), 2)
    return ClimbPlanPoints(
        edge=key,
        yaw_deg=yaw_deg,
        l1_wall_xy=tuple(round(v, 4) for v in edge_st_to_world(key, S_L1_WALL_M, t)),
        caster_on_xy=tuple(round(v, 4) for v in edge_st_to_world(key, S_CASTER_ON_M, t)),
        rear_on_xy=tuple(round(v, 4) for v in edge_st_to_world(key, S_REAR_ON_M, t)),
        l2_safe_xy=tuple(round(v, 4) for v in edge_st_to_world(key, l2_safe_s, t)),
        l1_exit_xy=tuple(round(v, 4) for v in edge_st_to_world(key, l1_exit_s, t)),
    )


def compute_climb_body_box(
    leg_positions: dict[str, float],
    base_z_max: float = DEFAULT_BODY_BOX[5],
) -> list[float]:
    """根据四腿实时伸长量计算车体自裁包络盒（下界随最长腿下探，保留 3 cm 地板不误裁）。"""
    min_leg = min(float(v) for v in leg_positions.values()) if leg_positions else 0.0
    z_min = round(min(DEFAULT_BODY_BOX[4], min_leg + 0.03), 3)
    z_max = round(max(DEFAULT_BODY_BOX[5], float(base_z_max)), 3)
    return [
        DEFAULT_BODY_BOX[0], DEFAULT_BODY_BOX[1],
        DEFAULT_BODY_BOX[2], DEFAULT_BODY_BOX[3],
        z_min, z_max,
    ]


def step_leg_targets(
    current: dict[str, float],
    desired: dict[str, float],
    max_step: float,
) -> dict[str, float]:
    """以限速步长平滑插值四根立柱目标位置，避免阶跃冲击 IMU。"""
    step = abs(float(max_step))
    out: dict[str, float] = {}
    for name in LEG_NAMES:
        cur = float(current[name])
        dst = clamp(float(desired[name]), LEG_MIN_M, LEG_MAX_M)
        diff = dst - cur
        if abs(diff) <= step:
            out[name] = dst
        else:
            out[name] = cur + math.copysign(step, diff)
    return out


def legs_reached(
    current: dict[str, float],
    desired: dict[str, float],
    tol_m: float = 0.002,
) -> bool:
    return all(abs(float(current[n]) - float(desired[n])) <= tol_m for n in LEG_NAMES)


def compute_edge_body_twist(
    edge: str,
    cur_x: float,
    cur_y: float,
    cur_yaw: float,
    target_s: float,
    target_t: float,
    max_speed: float = 0.13,
    allow_lateral_corr: bool = True,
) -> tuple[float, float, float, float, float]:
    """计算沿台沿法线单轴推进的车体局部系 (vx, vy, wz) 及剩余误差 (ds, yaw_err_rad)。

    说明：
    - 由于车头 +X 指向 outward（背离 L2），向 L2 内侧推进（ds > 0）对应车体局部 vx < 0；
      向 L1 外侧退出（ds < 0）对应车体局部 vx > 0；
    - 全程小增益锁正 yaw 与切向偏差 t，确保四轮或双轮推进均不歪斜擦碰台沿。
    """
    key = validate_edge(edge)
    inx, iny, tx, ty, _ = EDGE_SPECS[key]
    cur_s, cur_t = world_to_edge_st(key, cur_x, cur_y)
    ds = float(target_s) - cur_s
    dt = float(target_t) - cur_t
    target_yaw = edge_target_yaw_rad(key)
    yaw_err = wrap_angle(target_yaw - float(cur_yaw))

    v_in = clamp(1.3 * ds, -max_speed, max_speed)
    if 0.0 < abs(v_in) < 0.035 and abs(ds) > 0.012:
        v_in = math.copysign(0.035, ds)

    v_tan = clamp(0.8 * dt, -0.035, 0.035) if allow_lateral_corr else 0.0

    # 合成世界速度再旋转到当前车体局部系
    wx = v_in * inx + v_tan * tx
    wy = v_in * iny + v_tan * ty
    c, s_ang = math.cos(cur_yaw), math.sin(cur_yaw)
    vx_body = c * wx + s_ang * wy
    vy_body = -s_ang * wx + c * wy
    wz_body = clamp(1.5 * yaw_err, -0.22, 0.22)
    return vx_body, vy_body, wz_body, ds, yaw_err


def main() -> None:
    import rclpy
    from nav_msgs.msg import Odometry
    from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
    from rcl_interfaces.srv import SetParameters
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import Float64, String

    try:
        from rclpy._rclpy_pybind11 import RCLError
    except ImportError:  # pragma: no cover
        RCLError = RuntimeError  # type: ignore[misc,assignment]

    class SimClimberNode(Node):
        def __init__(self) -> None:
            super().__init__('sim_climber')
            self.declare_parameter('odom_topic', '/localization/odom')
            self.declare_parameter('truth_odom_topic', '/sim/chassis/odom')
            self.declare_parameter('leg_speed_m_s', 0.14)
            self.declare_parameter('drive_speed_m_s', 0.13)

            self._odom_topic = str(self.get_parameter('odom_topic').value)
            self._truth_topic = str(self.get_parameter('truth_odom_topic').value)
            self._leg_speed = max(0.05, min(0.25, float(self.get_parameter('leg_speed_m_s').value)))
            self._drive_speed = max(0.05, min(0.22, float(self.get_parameter('drive_speed_m_s').value)))

            self._est_pose: Pose3D | None = None
            self._truth_pose: Pose3D | None = None
            self._leg_cmd: dict[str, float] = {n: 0.0 for n in LEG_NAMES}
            self._aux_cmd: float = AUX_STOW_M
            self._manip_lift_m: float = 0.0
            self._busy = False
            self._phase = 'idle'
            self._pending_req: dict[str, Any] | None = None

            self._leg_pubs = {
                n: self.create_publisher(Float64, f'/sim/legs/{n}/cmd', 10)
                for n in LEG_NAMES
            }
            self._aux_pub = self.create_publisher(Float64, '/sim/legs/aux/cmd', 10)
            self._drive_pub = self.create_publisher(String, '/sim/climber/drive_cmd', 10)

            latched_qos = QoSProfile(
                depth=1, reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            )
            self._state_pub = self.create_publisher(String, '/sim/climber/state', latched_qos)
            self._resp_pub = self.create_publisher(String, '/sim/climber/response', latched_qos)

            self._lio_param_cli = self.create_client(SetParameters, '/laser_mapping/set_parameters')
            self._cloud_param_cli = self.create_client(SetParameters, '/cloud_filter/set_parameters')

            self.create_subscription(Odometry, self._odom_topic, self._on_est_odom, 20)
            if self._truth_topic != self._odom_topic:
                self.create_subscription(Odometry, self._truth_topic, self._on_truth_odom, 20)
            self.create_subscription(String, '/sim/climber/request', self._on_request, 10)
            self.create_subscription(String, '/sim/manipulator/state', self._on_manip_state, latched_qos)

            self.create_timer(0.04, self._on_leg_timer)   # 25 Hz 持续锁紧四柱目标
            self.create_timer(0.20, self._on_state_timer)
            self.get_logger().info(
                f'四柱物理跨台控制器已启动：估计定位={self._odom_topic}，腿速={self._leg_speed:.2f} m/s'
            )

        def _on_est_odom(self, msg: Odometry) -> None:
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            self._est_pose = Pose3D(p.x, p.y, p.z, q.x, q.y, q.z, q.w)

        def _on_truth_odom(self, msg: Odometry) -> None:
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            self._truth_pose = Pose3D(p.x, p.y, p.z, q.x, q.y, q.z, q.w)

        def _on_manip_state(self, msg: String) -> None:
            try:
                data = json.loads(msg.data)
                if 'target_lift_m' in data and data['target_lift_m'] is not None:
                    self._manip_lift_m = float(data['target_lift_m'])
            except Exception:
                pass

        def _current_body_box_z_max(self) -> float:
            # 新版 stl2 夹爪固连底盘（无独立夹爪竖直导轨），车体局部顶界保持 DEFAULT_BODY_BOX[5]=0.80 m
            return float(DEFAULT_BODY_BOX[5])

        def _on_request(self, msg: String) -> None:
            try:
                req = json.loads(msg.data)
            except Exception as exc:
                self.get_logger().error(f'忽略无效跨台请求 JSON：{exc}')
                return
            if self._busy:
                self._send_response(req.get('req_id', ''), False, '跨台控制器正忙，拒绝并发指令')
                return
            self._pending_req = req

        def _publish_legs(self) -> None:
            for name, val in self._leg_cmd.items():
                m = Float64()
                m.data = float(val)
                self._leg_pubs[name].publish(m)
            ma = Float64()
            ma.data = float(self._aux_cmd)
            self._aux_pub.publish(ma)

        def _publish_drive(
            self,
            active: bool,
            vx: float = 0.0,
            vy: float = 0.0,
            wz: float = 0.0,
            enabled_wheels: tuple[str, ...] | list[str] = LEG_NAMES,
        ) -> None:
            msg = String()
            msg.data = json.dumps({
                'active': bool(active),
                'vx': float(vx),
                'vy': float(vy),
                'wz': float(wz),
                'enabled_wheels': list(enabled_wheels),
            })
            self._drive_pub.publish(msg)

        def _on_leg_timer(self) -> None:
            self._publish_legs()

        def _on_state_timer(self) -> None:
            payload = {
                'ready': (self._est_pose is not None),
                'busy': self._busy,
                'phase': self._phase,
                'legs': {k: round(v, 4) for k, v in self._leg_cmd.items()},
                'aux_leg': round(self._aux_cmd, 4),
                'est_z': round(self._est_pose.z, 4) if self._est_pose is not None else None,
            }
            out = String()
            out.data = json.dumps(payload, ensure_ascii=False)
            self._state_pub.publish(out)

        def _send_response(
            self, req_id: str, ok: bool, message: str, audit: dict[str, Any] | None = None
        ) -> None:
            out = String()
            out.data = json.dumps({
                'req_id': req_id,
                'ok': bool(ok),
                'message': message,
                'audit': audit or {},
            }, ensure_ascii=False)
            self._resp_pub.publish(out)

        def _sync_body_box(self, body_box: list[float]) -> None:
            """仅热更新车体自裁盒 body_box（保留现有抱石 carrying_block 与 block_box 状态不干扰）。"""
            p_lio = Parameter(
                name='envelope.body_box',
                value=ParameterValue(
                    type=ParameterType.PARAMETER_DOUBLE_ARRAY,
                    double_array_value=list(body_box),
                ),
            )
            p_cf = Parameter(
                name='body_box',
                value=ParameterValue(
                    type=ParameterType.PARAMETER_DOUBLE_ARRAY,
                    double_array_value=list(body_box),
                ),
            )
            if self._lio_param_cli.service_is_ready():
                self._lio_param_cli.call_async(SetParameters.Request(parameters=[p_lio]))
            if self._cloud_param_cli.service_is_ready():
                self._cloud_param_cli.call_async(SetParameters.Request(parameters=[p_cf]))

        def _sim_now(self) -> float:
            return self.get_clock().now().nanoseconds * 1e-9

        def _sleep_sim(
            self,
            sec: float,
            keep_drive_active: bool = True,
            enabled_wheels: tuple[str, ...] = LEG_NAMES,
            vx: float = 0.0,
            vy: float = 0.0,
            wz: float = 0.0,
        ) -> None:
            t0 = self._sim_now()
            w0 = time.monotonic()
            while rclpy.ok():
                self._publish_legs()
                if keep_drive_active:
                    self._publish_drive(True, vx, vy, wz, enabled_wheels)
                rclpy.spin_once(self, timeout_sec=0.02)
                if self._sim_now() - t0 >= sec or time.monotonic() - w0 >= max(sec * 6.0, sec + 4.0):
                    break
                time.sleep(0.012)

        def _wait_est_odom_settle(
            self,
            enabled_wheels: tuple[str, ...] = LEG_NAMES,
            min_stable_sec: float = 0.35,
            max_wait_sec: float = 1.8,
            pos_tol_m: float = 0.012,
        ) -> None:
            """严格基于估计定位 (/localization/odom) 等待腿部伸缩后的短时震荡收敛，零真值作弊。"""
            t0 = self._sim_now()
            w0 = time.monotonic()
            stable_since: float | None = None
            ref_pose = self._est_pose
            while rclpy.ok():
                self._publish_legs()
                self._publish_drive(True, 0.0, 0.0, 0.0, enabled_wheels)
                rclpy.spin_once(self, timeout_sec=0.02)
                now = self._sim_now()
                if now - t0 >= max_wait_sec or time.monotonic() - w0 >= max_wait_sec * 4.0 + 1.0:
                    break
                cur = self._est_pose
                if cur is not None and ref_pose is not None:
                    dxy = math.hypot(cur.x - ref_pose.x, cur.y - ref_pose.y)
                    dz = abs(cur.z - ref_pose.z)
                    if dxy <= pos_tol_m and dz <= pos_tol_m:
                        if stable_since is None:
                            stable_since = now
                        elif now - stable_since >= min_stable_sec:
                            break
                    else:
                        stable_since = None
                        ref_pose = cur
                else:
                    ref_pose = cur
                time.sleep(0.015)

        def _ramp_legs(
            self,
            desired: dict[str, float],
            speed_m_s: float | None = None,
            settle_sec: float = 0.45,
            enabled_wheels: tuple[str, ...] = LEG_NAMES,
            wall_press_vx: float = 0.0,
            max_tilt_deg: float = 18.0,
            telemetry: dict[str, Any] | None = None,
            wait_odom_settle: bool = True,
            aux_target: float | None = None,
        ) -> None:
            """严格按仿真时钟余弦 S 曲线平滑伸缩四主柱及可选第 5 根中置辅助腿，实时监测倾角并联动 body_box。"""
            spd = self._leg_speed if speed_m_s is None else float(speed_m_s)
            start = {n: float(self._leg_cmd[n]) for n in LEG_NAMES}
            target = {n: clamp(float(desired[n]), LEG_MIN_M, LEG_MAX_M) for n in LEG_NAMES}
            aux_start = float(self._aux_cmd)
            aux_dst = aux_start if aux_target is None else clamp(float(aux_target), AUX_MIN_M, AUX_MAX_M)
            max_delta = max(
                max(abs(target[n] - start[n]) for n in LEG_NAMES),
                abs(aux_dst - aux_start),
            )
            # 余弦 S 曲线峰值速度为平均速度的 pi/2 倍，确保峰值不超出关节限速 0.22 m/s
            duration = max_delta / max(min(spd, 0.135), 0.02)
            t0_sim = self._sim_now()
            w0 = time.monotonic()
            while rclpy.ok():
                elapsed = max(0.0, self._sim_now() - t0_sim)
                alpha = 1.0 if duration <= 1e-6 else clamp(elapsed / duration, 0.0, 1.0)
                s_curve = 0.5 * (1.0 - math.cos(math.pi * alpha))
                self._leg_cmd = {
                    n: start[n] + (target[n] - start[n]) * s_curve
                    for n in LEG_NAMES
                }
                self._aux_cmd = aux_start + (aux_dst - aux_start) * s_curve
                self._publish_legs()
                self._publish_drive(True, wall_press_vx, 0.0, 0.0, enabled_wheels)
                rclpy.spin_once(self, timeout_sec=0.02)

                if self._truth_pose is not None:
                    tilt = pose_tilt_deg(
                        self._truth_pose.qx, self._truth_pose.qy,
                        self._truth_pose.qz, self._truth_pose.qw,
                    )
                    if telemetry is not None:
                        telemetry['max_tilt_deg'] = max(float(telemetry.get('max_tilt_deg', 0.0)), tilt)
                    if tilt > max_tilt_deg:
                        raise RuntimeError(f'阶段 {self._phase} 车体倾角异常 {tilt:.1f}° > {max_tilt_deg:.1f}°')

                if alpha >= 1.0:
                    break
                if time.monotonic() - w0 > max(duration * 5.0, 20.0):
                    raise TimeoutError(f'阶段 {self._phase} 四柱伸缩超时：{self._leg_cmd} -> {target}')
                time.sleep(0.012)

            self._sync_body_box(compute_climb_body_box(self._leg_cmd, base_z_max=self._current_body_box_z_max()))
            if settle_sec > 0.0:
                self._sleep_sim(settle_sec, keep_drive_active=True, enabled_wheels=enabled_wheels)
            if wait_odom_settle and max_delta >= 0.08:
                self._wait_est_odom_settle(enabled_wheels=enabled_wheels)

        def _log_stage_diag(self, tag: str, edge: str, telemetry: dict[str, Any]) -> None:
            audit = self._truth_audit()
            if audit is None:
                return
            tx, ty, tz = audit['truth_xyz']
            s_truth, _ = world_to_edge_st(edge, tx, ty)
            self.get_logger().info(
                f'  [{tag} 完成] s={s_truth:+.3f} m, z={tz:.3f} m, '
                f'tilt={audit["tilt_deg"]:.2f}° (max={telemetry.get("max_tilt_deg", 0.0):.2f}°), '
                f'err={audit["xy_err_m"]*100:.2f} cm / z={audit["z_err_m"]*100:+.2f} cm'
            )

        def _drive_to_s(
            self,
            edge: str,
            target_s: float,
            target_t: float,
            enabled_wheels: tuple[str, ...],
            speed: float | None = None,
            tol_s: float = 0.015,
            timeout_sec: float = 15.0,
            allow_lateral_corr: bool = True,
            max_tilt_deg: float = 18.0,
            telemetry: dict[str, Any] | None = None,
            monotone_sign: int = 0,
        ) -> None:
            """严格使用估计定位 (/localization/odom) 驱动指定着地轮组平滑移动到目标台沿深入坐标 s。

            monotone_sign:
              +1 表示单向深入 L2（若估计已越过 target_s 则立即到位，绝不倒拉下台沿）；
              -1 表示单向退出 L2（若估计已退出超过 target_s 则立即到位，绝不挤回台沿）；
               0 表示双向常规闭环对正。
            """
            spd = self._drive_speed if speed is None else float(speed)
            t0 = self._sim_now()
            w0 = time.monotonic()
            while rclpy.ok():
                self._publish_legs()
                rclpy.spin_once(self, timeout_sec=0.03)
                if self._est_pose is None:
                    continue
                _, _, yaw = rpy_from_quaternion(
                    self._est_pose.qx, self._est_pose.qy, self._est_pose.qz, self._est_pose.qw
                )
                vx, vy, wz, ds, yaw_err = compute_edge_body_twist(
                    edge, self._est_pose.x, self._est_pose.y, yaw,
                    target_s=target_s, target_t=target_t,
                    max_speed=spd, allow_lateral_corr=allow_lateral_corr,
                )
                if self._truth_pose is not None:
                    tilt = pose_tilt_deg(
                        self._truth_pose.qx, self._truth_pose.qy,
                        self._truth_pose.qz, self._truth_pose.qw,
                    )
                    if telemetry is not None:
                        telemetry['max_tilt_deg'] = max(float(telemetry.get('max_tilt_deg', 0.0)), tilt)
                    if tilt > max_tilt_deg:
                        raise RuntimeError(f'阶段 {self._phase} 推进倾角异常 {tilt:.1f}° > {max_tilt_deg:.1f}°')

                s_reached = (
                    (monotone_sign > 0 and ds <= tol_s)
                    or (monotone_sign < 0 and ds >= -tol_s)
                    or (monotone_sign == 0 and abs(ds) <= tol_s)
                )
                if s_reached and abs(yaw_err) <= math.radians(3.5):
                    break
                if (self._sim_now() - t0) > timeout_sec or (time.monotonic() - w0) > max(timeout_sec * 4.0, 25.0):
                    raise TimeoutError(
                        f'阶段 {self._phase} 推进至 s={target_s:+.3f} 超时（剩余 ds={ds:+.3f} m，yaw_err={math.degrees(yaw_err):+.1f}°）'
                    )
                self._publish_drive(True, vx, vy, wz, enabled_wheels)
                time.sleep(0.012)

            self._sleep_sim(0.30, keep_drive_active=True, enabled_wheels=enabled_wheels)

        def _truth_audit(self) -> dict[str, Any] | None:
            if self._est_pose is None or self._truth_pose is None:
                return None
            ep, tp = self._est_pose, self._truth_pose
            _, _, eyaw = rpy_from_quaternion(ep.qx, ep.qy, ep.qz, ep.qw)
            _, _, tyaw = rpy_from_quaternion(tp.qx, tp.qy, tp.qz, tp.qw)
            return {
                'est_xyz': [round(ep.x, 4), round(ep.y, 4), round(ep.z, 4)],
                'truth_xyz': [round(tp.x, 4), round(tp.y, 4), round(tp.z, 4)],
                'xy_err_m': round(math.hypot(ep.x - tp.x, ep.y - tp.y), 4),
                'z_err_m': round(ep.z - tp.z, 4),
                'yaw_err_deg': round(math.degrees(abs(wrap_angle(eyaw - tyaw))), 2),
                'tilt_deg': round(pose_tilt_deg(tp.qx, tp.qy, tp.qz, tp.qw), 2),
            }

        def process_pending_request(self) -> None:
            if self._pending_req is None:
                return
            req = self._pending_req
            self._pending_req = None
            self._busy = True
            req_id = str(req.get('req_id', ''))
            action = str(req.get('action', '')).strip().lower()
            try:
                if action == 'climb_l2':
                    self._handle_climb_l2(req_id, req)
                elif action == 'descend_l1':
                    self._handle_descend_l1(req_id, req)
                elif action == 'set_legs':
                    self._handle_set_legs(req_id, req)
                else:
                    self._send_response(req_id, False, f'未知跨台动作：{action}')
            except Exception as exc:
                self.get_logger().error(f'跨台动作 {action}（阶段={self._phase}）异常：{exc}')
                self._publish_drive(False)
                self._send_response(req_id, False, f'跨台异常（{self._phase}）：{exc}', {
                    'failed_phase': self._phase,
                    'legs': {k: round(v, 4) for k, v in self._leg_cmd.items()},
                    'truth_audit': self._truth_audit(),
                })
            finally:
                self._publish_drive(False)
                self._phase = 'idle'
                self._busy = False
                self._on_state_timer()

        def _handle_climb_l2(self, req_id: str, req: dict[str, Any]) -> None:
            if self._est_pose is None:
                self._send_response(req_id, False, '尚未收到估计定位位姿')
                return
            edge = validate_edge(req.get('edge', 'west'))
            along = float(req.get('along', 0.0))
            l2_safe_s = float(req.get('l2_safe_s', S_L2_SAFE_M))
            leg_speed = float(req.get('leg_speed', self._leg_speed))
            drive_speed = float(req.get('drive_speed', self._drive_speed))
            _, _, tx, ty, _ = EDGE_SPECS[edge]
            target_t = along * (ty if edge in ('west', 'east') else tx)
            t0 = time.monotonic()
            telemetry: dict[str, Any] = {'max_tilt_deg': 0.0, 'edge': edge, 'along': along}

            # 0. 先将 body_box 下界预扩至 -0.35 m，避免顶升瞬间伸出四柱污染定位/STVL
            self._sync_body_box(compute_climb_body_box({n: LEG_EXTEND_CLEAR_M for n in LEG_NAMES}))

            # 1. 靠贴 L2 竖直立壁对正（-X 辅助小轮朝向 L2，距墙 12 mm）
            self._phase = 'align_wall'
            self.get_logger().info(f'[L1->L2 1/6] 台沿 {edge} 对正贴壁 (s={S_L1_WALL_M:+.3f}, along={along:+.2f})')
            self._drive_to_s(edge, S_L1_WALL_M, target_t, LEG_NAMES, speed=drive_speed, tol_s=0.012, telemetry=telemetry)
            self._log_stage_diag('L1->L2 1/6', edge, telemetry)

            # 2. 四柱严格平行等长同步顶升至 L2 高度之上（居中重心四轮对称承重，零倾覆）
            self._phase = 'extend_all_legs'
            self.get_logger().info(f'[L1->L2 2/6] 四柱等长同步顶升至 {LEG_EXTEND_CLEAR_M:+.3f} m（越沿净空 18 mm）')
            self._ramp_legs(
                {n: LEG_EXTEND_CLEAR_M for n in LEG_NAMES},
                speed_m_s=leg_speed,
                settle_sec=0.20,
                enabled_wheels=LEG_NAMES,
                wall_press_vx=0.0,
                telemetry=telemetry,
                wait_odom_settle=False,
                aux_target=AUX_STOW_M,
            )
            self._log_stage_diag('L1->L2 2/6', edge, telemetry)

            # 3. 四轮单向向 -X 推进使辅助小轮探上 L2，再调平四柱落座承重
            self._phase = 'seat_casters_on_l2'
            self.get_logger().info(f'[L1->L2 3/6] 辅助小轮探入 L2 (s={S_CASTER_ON_M:+.3f}) 并调平落座承重')
            self._drive_to_s(
                edge, S_CASTER_ON_M, target_t, LEG_NAMES,
                speed=min(drive_speed, 0.11), tol_s=0.015, telemetry=telemetry, monotone_sign=+1,
            )
            self._ramp_legs(
                {n: LEG_EXTEND_SEAT_M for n in LEG_NAMES},
                speed_m_s=leg_speed * 0.8,
                settle_sec=0.40,
                enabled_wheels=LEG_NAMES,
                telemetry=telemetry,
                wait_odom_settle=True,
                aux_target=AUX_STOW_M,
            )
            self._log_stage_diag('L1->L2 3/6', edge, telemetry)

            # 4. 回收靠台沿的后两腿 (rl/rr) 至零位（fl/fr 在 L1 + 车尾小轮在 L2 跨住居中重心）
            self._phase = 'retract_rear_legs'
            self.get_logger().info('[L1->L2 4/6] 回收后两腿 (rl/rr -> 0.0 m)，fl/fr 与车尾小轮稳托居中重心')
            self._ramp_legs(
                {'fl': LEG_EXTEND_PUSH_M, 'fr': LEG_EXTEND_PUSH_M, 'rl': 0.0, 'rr': 0.0},
                speed_m_s=leg_speed,
                settle_sec=0.45,
                enabled_wheels=FRONT_LEGS,
                telemetry=telemetry,
                wait_odom_settle=True,
                aux_target=AUX_STOW_M,
            )
            self._log_stage_diag('L1->L2 4/6', edge, telemetry)

            # 5. 四轮单向同向推进使 rl/rr 与中置 aux_leg 深入 L2，压实 rl/rr 并微伸 aux_leg 撑台
            self._phase = 'push_rear_onto_l2'
            self.get_logger().info(
                f'[L1->L2 5/6] 协同推进使 rl/rr 与中置第 5 腿进入 L2 (s={S_REAR_ON_M:+.3f}) 并微伸 aux 撑台'
            )
            self._drive_to_s(
                edge, S_REAR_ON_M, target_t, LEG_NAMES,
                speed=drive_speed, tol_s=0.012, allow_lateral_corr=True, telemetry=telemetry, monotone_sign=+1,
            )
            self._ramp_legs(
                {'fl': LEG_EXTEND_SEAT_M, 'fr': LEG_EXTEND_SEAT_M, 'rl': 0.0, 'rr': 0.0},
                speed_m_s=leg_speed * 0.8,
                settle_sec=0.40,
                enabled_wheels=REAR_LEGS,
                telemetry=telemetry,
                aux_target=AUX_SUPPORT_M,
            )
            self._log_stage_diag('L1->L2 5/6', edge, telemetry)

            # 6. 回收最后两腿 (fl/fr) 至零位（aux_leg + rl/rr + 车尾小轮三排支点稳托居中重心），驶入 L2 后收回 aux_leg
            self._phase = 'retract_front_and_enter_l2'
            self.get_logger().info(f'[L1->L2 6/6] 回收前两腿 (fl/fr -> 0.0 m)，由中置第 5 腿+后轮托稳驶入 L2 (s={l2_safe_s:+.3f})')
            self._ramp_legs(
                {n: 0.0 for n in LEG_NAMES},
                speed_m_s=leg_speed,
                settle_sec=0.45,
                enabled_wheels=REAR_LEGS,
                telemetry=telemetry,
                aux_target=AUX_SUPPORT_M,
            )
            self._drive_to_s(
                edge, l2_safe_s, target_t, LEG_NAMES,
                speed=drive_speed, tol_s=0.025, allow_lateral_corr=True, telemetry=telemetry,
            )
            self._ramp_legs(
                {n: 0.0 for n in LEG_NAMES},
                speed_m_s=leg_speed,
                settle_sec=0.25,
                enabled_wheels=LEG_NAMES,
                telemetry=telemetry,
                wait_odom_settle=False,
                aux_target=AUX_STOW_M,
            )
            self._sleep_sim(0.35, keep_drive_active=False)
            self._publish_drive(False)
            self._sync_body_box(compute_climb_body_box({n: 0.0 for n in LEG_NAMES}, base_z_max=self._current_body_box_z_max()))
            self._log_stage_diag('L1->L2 6/6', edge, telemetry)

            # 审计最终是否稳稳落于 L2 (z ≈ 0.90 m)
            audit = self._truth_audit() or {}
            final_z = self._truth_pose.z if self._truth_pose is not None else self._est_pose.z
            final_tilt = float(audit.get('tilt_deg', 0.0))
            telemetry['max_tilt_deg'] = round(max(float(telemetry['max_tilt_deg']), final_tilt), 2)
            telemetry['elapsed_sec'] = round(time.monotonic() - t0, 3)
            telemetry['final_z_m'] = round(final_z, 4)
            telemetry['truth_audit'] = audit
            if abs(final_z - L2_SURFACE_Z_M) > 0.045:
                self._send_response(
                    req_id, False,
                    f'上台终点高度异常 z={final_z:.3f} m（期望 {L2_SURFACE_Z_M:.3f} m ± 0.045 m）',
                    telemetry,
                )
                return
            self.get_logger().info(
                f'L1 -> L2 上台成功！z={final_z:.3f} m，全程最大倾角={telemetry["max_tilt_deg"]:.2f}°，'
                f'定位误差={audit.get("xy_err_m", 0)*100:.2f} cm / z={audit.get("z_err_m", 0)*100:+.2f} cm'
            )
            self._send_response(req_id, True, f'已从 {edge} 台沿稳步登上 L2', telemetry)

        def _handle_descend_l1(self, req_id: str, req: dict[str, Any]) -> None:
            if self._est_pose is None:
                self._send_response(req_id, False, '尚未收到估计定位位姿')
                return
            edge = validate_edge(req.get('edge', 'west'))
            along = float(req.get('along', 0.0))
            l1_exit_s = float(req.get('l1_exit_s', S_L1_EXIT_M))
            leg_speed = float(req.get('leg_speed', self._leg_speed))
            drive_speed = float(req.get('drive_speed', self._drive_speed))
            _, _, tx, ty, _ = EDGE_SPECS[edge]
            target_t = along * (ty if edge in ('west', 'east') else tx)
            t0 = time.monotonic()
            telemetry: dict[str, Any] = {'max_tilt_deg': 0.0, 'edge': edge, 'along': along}

            self._sync_body_box(compute_climb_body_box({n: LEG_EXTEND_CLEAR_M for n in LEG_NAMES}))

            # 1. L2 台沿内侧先微伸中置第 5 腿 aux_leg 撑台，再送前轮 fl/fr 探出台沿悬空（aux_leg 仍留 L2 内 3.7 cm 托稳居中重心）
            self._phase = 'extend_front_over_edge'
            self.get_logger().info(f'[L2->L1 1/5] 中置第 5 腿撑台，送前轮 fl/fr 探出台沿 (s={S_FRONT_OFF_M:+.3f})')
            self._ramp_legs(
                {n: 0.0 for n in LEG_NAMES},
                speed_m_s=leg_speed,
                settle_sec=0.20,
                enabled_wheels=LEG_NAMES,
                telemetry=telemetry,
                wait_odom_settle=False,
                aux_target=AUX_SUPPORT_M,
            )
            self._drive_to_s(
                edge, S_FRONT_OFF_M, target_t, LEG_NAMES,
                speed=min(drive_speed, 0.10), tol_s=0.012, telemetry=telemetry, monotone_sign=-1,
            )
            self._log_stage_diag('L2->L1 1/5', edge, telemetry)

            # 2. 伸出前两腿 fl/fr 稳稳撑住 L1 顶面，随即收回中置 aux_leg 防过沿挂边
            self._phase = 'lower_front_legs_to_l1'
            self.get_logger().info(f'[L2->L1 2/5] 伸出前两腿 fl/fr -> {LEG_DESCEND_TOUCH_M:+.3f} m 落地 L1 并收回中置第 5 腿')
            self._ramp_legs(
                {'fl': LEG_DESCEND_TOUCH_M, 'fr': LEG_DESCEND_TOUCH_M, 'rl': 0.0, 'rr': 0.0},
                speed_m_s=leg_speed,
                settle_sec=0.45,
                enabled_wheels=REAR_LEGS,
                telemetry=telemetry,
                aux_target=AUX_SUPPORT_M,
            )
            self._ramp_legs(
                {'fl': LEG_DESCEND_TOUCH_M, 'fr': LEG_DESCEND_TOUCH_M, 'rl': 0.0, 'rr': 0.0},
                speed_m_s=leg_speed,
                settle_sec=0.20,
                enabled_wheels=LEG_NAMES,
                telemetry=telemetry,
                wait_odom_settle=False,
                aux_target=AUX_STOW_M,
            )
            self._log_stage_diag('L2->L1 2/5', edge, telemetry)

            # 3. fl/fr(L1) 与 rl/rr(L2) 四轮同向协同继续前行，将 rl/rr 送出 L2 台沿悬空（辅助小轮仍稳托 L2）
            self._phase = 'drive_rear_over_edge'
            self.get_logger().info(f'[L2->L1 3/5] 协同前行送后轮 rl/rr 探出台沿 (s={S_REAR_OFF_M:+.3f})')
            self._drive_to_s(edge, S_REAR_OFF_M, target_t, LEG_NAMES, speed=drive_speed, tol_s=0.016, telemetry=telemetry)
            self._log_stage_diag('L2->L1 3/5', edge, telemetry)

            # 4. 伸出后两腿 rl/rr 落地 L1（保持与 L2 顶面齐平 -0.302 m，辅助小轮低摩擦轻滑脱沿至立壁外侧 18 mm）
            self._phase = 'lower_rear_legs_and_clear_wall'
            self.get_logger().info(
                f'[L2->L1 4/5] 伸出后两腿 rl/rr -> {LEG_DESCEND_TOUCH_M:+.3f} m，齐平轻滑脱沿至 (s={S_L1_DESCEND_DROP_M:+.3f})'
            )
            self._ramp_legs(
                {n: LEG_DESCEND_TOUCH_M for n in LEG_NAMES},
                speed_m_s=leg_speed,
                settle_sec=0.45,
                enabled_wheels=LEG_NAMES,
                telemetry=telemetry,
            )
            self._drive_to_s(
                edge, S_L1_DESCEND_DROP_M, target_t, LEG_NAMES,
                speed=min(drive_speed, 0.09), tol_s=0.012, telemetry=telemetry, monotone_sign=-1,
            )
            self._log_stage_diag('L2->L1 4/5', edge, telemetry)

            # 5. 四柱严格等长同步回缩落回 L1 顶面（不施加负向贴壁速度防把小轮推回 L2 顶面挂边），确认落稳后驶入廊道
            self._phase = 'retract_all_to_l1'
            self.get_logger().info(f'[L2->L1 5/5] 四柱等长同步回缩落回 L1，并驶入安全廊道 (s={l1_exit_s:+.3f})')
            self._ramp_legs(
                {n: 0.0 for n in LEG_NAMES},
                speed_m_s=leg_speed,
                settle_sec=0.60,
                enabled_wheels=LEG_NAMES,
                wall_press_vx=0.0,
                telemetry=telemetry,
                wait_odom_settle=True,
            )
            self._drive_to_s(edge, l1_exit_s, target_t, LEG_NAMES, speed=drive_speed, tol_s=0.025, telemetry=telemetry)
            self._sleep_sim(0.45, keep_drive_active=False)
            self._publish_drive(False)
            self._sync_body_box(compute_climb_body_box({n: 0.0 for n in LEG_NAMES}, base_z_max=self._current_body_box_z_max()))
            self._log_stage_diag('L2->L1 5/5', edge, telemetry)

            audit = self._truth_audit() or {}
            final_z = self._truth_pose.z if self._truth_pose is not None else self._est_pose.z
            final_tilt = float(audit.get('tilt_deg', 0.0))
            telemetry['max_tilt_deg'] = round(max(float(telemetry['max_tilt_deg']), final_tilt), 2)
            telemetry['elapsed_sec'] = round(time.monotonic() - t0, 3)
            telemetry['final_z_m'] = round(final_z, 4)
            telemetry['truth_audit'] = audit
            if abs(final_z - L1_SURFACE_Z_M) > 0.045:
                self._send_response(
                    req_id, False,
                    f'下台终点高度异常 z={final_z:.3f} m（期望 {L1_SURFACE_Z_M:.3f} m ± 0.045 m）',
                    telemetry,
                )
                return
            self.get_logger().info(
                f'L2 -> L1 下台成功！z={final_z:.3f} m，全程最大倾角={telemetry["max_tilt_deg"]:.2f}°，'
                f'定位误差={audit.get("xy_err_m", 0)*100:.2f} cm / z={audit.get("z_err_m", 0)*100:+.2f} cm'
            )
            self._send_response(req_id, True, f'已从 {edge} 台沿稳步下回 L1', telemetry)

        def _handle_set_legs(self, req_id: str, req: dict[str, Any]) -> None:
            """四柱等长同步平滑升降到目标 leg_m（负值顶升车身、0.0 落回台面），用于 L1 越沿微顶等场景。"""
            if self._est_pose is None:
                self._send_response(req_id, False, '尚未收到估计定位位姿')
                return
            leg_m = clamp(float(req.get('leg_m', 0.0)), LEG_MIN_M, 0.0)
            leg_speed = float(req.get('leg_speed', self._leg_speed))
            t0 = time.monotonic()
            telemetry: dict[str, Any] = {'max_tilt_deg': 0.0, 'target_leg_m': round(leg_m, 4)}

            # 预扩 body_box 下界覆盖起止腿长并集，并保留当前夹爪高度上界
            union_min = min(leg_m, min(self._leg_cmd.values()))
            self._sync_body_box(
                compute_climb_body_box({n: union_min for n in LEG_NAMES}, base_z_max=self._current_body_box_z_max())
            )
            self._phase = 'set_legs'
            self.get_logger().info(f'[四柱同步调高] 目标 leg_m={leg_m:+.3f} m（leg_speed={leg_speed:.2f} m/s）')
            self._ramp_legs(
                {n: leg_m for n in LEG_NAMES},
                speed_m_s=leg_speed,
                settle_sec=float(req.get('settle_sec', 0.40)),
                enabled_wheels=LEG_NAMES,
                telemetry=telemetry,
                wait_odom_settle=bool(req.get('wait_odom_settle', True)),
                aux_target=AUX_STOW_M,
            )
            self._publish_drive(False)
            self._sync_body_box(
                compute_climb_body_box(self._leg_cmd, base_z_max=self._current_body_box_z_max())
            )

            audit = self._truth_audit() or {}
            final_z = self._truth_pose.z if self._truth_pose is not None else self._est_pose.z
            final_tilt = float(audit.get('tilt_deg', 0.0))
            telemetry['max_tilt_deg'] = round(max(float(telemetry['max_tilt_deg']), final_tilt), 2)
            telemetry['elapsed_sec'] = round(time.monotonic() - t0, 3)
            telemetry['final_z_m'] = round(final_z, 4)
            telemetry['legs'] = {k: round(v, 4) for k, v in self._leg_cmd.items()}
            telemetry['truth_audit'] = audit
            self.get_logger().info(
                f'四柱同步调高到位：leg_m={leg_m:+.3f} m，z={final_z:.3f} m，'
                f'最大倾角={telemetry["max_tilt_deg"]:.2f}°，定位误差={audit.get("xy_err_m", 0)*100:.2f} cm'
            )
            self._send_response(req_id, True, f'四柱已同步调至 {leg_m:+.3f} m', telemetry)

    rclpy.init()
    node = SimClimberNode()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.04)
            node.process_pending_request()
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
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
