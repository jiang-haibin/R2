"""R2 仿真右侧地块夹爪与 3D 物理地石抓取/叠塔控制节点。

职责：
1. 纯几何与 SDF 渲染内核（零 ROS 依赖，支持本机离线单元测试）：
   - 渲染标准 0.35 m 刚体地石 SDF（earth_block.sdf）与 r2_real_3d.sdf 的 DetachableJoint 注入块；
   - 按车体 6-DoF 位姿与夹爪升降行程计算右侧 (-Y) 抓取中心、校验地石抓取容差（超差模拟抓空）；
   - 按目标层号（1/2/3 层）或下方实测石塔顶面高度计算落放升降行程，并在释放后审计落点误差与倾角防倒塔。
2. ROS 2 仿真运行节点（SimManipulatorNode）：
   - 启动阶段自动监听所有地石 DetachableJoint 状态，一旦发现开机默认 attached 立即发 detach 释放为自由刚体；
   - 以 25 Hz 持续维护夹爪升降（/sim/claw/lift_cmd）与双指对称开合（/sim/claw/finger_{pos,neg}_cmd）；
   - 监听 /sim/manipulator/request（JSON），执行 grab / place / deliver / reset_claw 指令并返回审计结果；
   - 抓放与升降时自动联动 /laser_mapping（FAST-LIO2 预处理）与 /cloud_filter（Nav2 STVL）
     热更新抱石状态与动态包络盒高度（释放后立即关闭抱石包络盒，恢复车外石塔可见）。
"""

from __future__ import annotations

from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import subprocess
import time
from typing import Any
from xml.sax.saxutils import escape

from sim_ideal_odom import (
    Pose3D,
    normalize_quat,
    quat_conj,
    quat_rotate_vec,
    rpy_from_quaternion,
)


BLOCK_SIZE_M = 0.35
# lift=0 时右侧夹爪抱持 350 mm 地石中心的车体局部坐标（匹配 SW 夹爪中心 Z=0.322 m，内距 0.350 m）
CLAW_GRASP_OFFSET_BODY = (0.0, -0.48, 0.322)
LIFT_MIN_M = -0.16
LIFT_MAX_M = 0.76
LIFT_STOW_M = 0.00
LIFT_CRUISE_BLOCK_M = -0.085  # 抱石巡航位：地石底面离台面 ~6.2 cm，顶面 ~41.2 cm
FINGER_OPEN_M = 0.060
FINGER_CLOSE_M = 0.002

BLOCK_COLORS: dict[str, tuple[str, str, str, str]] = {
    'red': (
        '0.78 0.20 0.16 1', '0.88 0.26 0.20 1',
        '0.95 0.86 0.68 1', '0.98 0.90 0.74 1',
    ),
    'blue': (
        '0.14 0.42 0.78 1', '0.20 0.52 0.88 1',
        '0.84 0.93 0.98 1', '0.90 0.96 1.00 1',
    ),
    'earth': (
        '0.72 0.46 0.24 1', '0.82 0.54 0.30 1',
        '0.94 0.88 0.76 1', '0.96 0.91 0.80 1',
    ),
}


def clamp(val: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, float(val)))


def wrap_angle(rad: float) -> float:
    return math.atan2(math.sin(rad), math.cos(rad))


def cube_yaw_alignment_err(yaw_a: float, yaw_b: float) -> float:
    """正方体绕 Z 轴具 90° 四重对称性，返回最小对齐偏角（弧度，[0, pi/4]）。"""
    diff = wrap_angle(yaw_a - yaw_b)
    return min(abs(wrap_angle(diff - k * math.pi * 0.5)) for k in range(-2, 3))


def pose_tilt_deg(qx: float, qy: float, qz: float, qw: float) -> float:
    """计算物体局部 +Z 轴相对世界竖直 +Z 轴的倾斜角（度，0° 表示完全水平放稳）。"""
    x, y, z, w = normalize_quat(qx, qy, qz, qw)
    r22 = clamp(1.0 - 2.0 * (x * x + y * y), -1.0, 1.0)
    return math.degrees(math.acos(r22))


def compute_claw_world_center(robot_pose: Pose3D, lift_m: float) -> tuple[float, float, float]:
    """根据车体 6-DoF 位姿与夹爪升降量计算右侧抓取中心在世界系中的坐标。"""
    local_pt = (
        CLAW_GRASP_OFFSET_BODY[0],
        CLAW_GRASP_OFFSET_BODY[1],
        CLAW_GRASP_OFFSET_BODY[2] + float(lift_m),
    )
    rot = quat_rotate_vec((robot_pose.qx, robot_pose.qy, robot_pose.qz, robot_pose.qw), local_pt)
    return (
        robot_pose.x + rot[0],
        robot_pose.y + rot[1],
        robot_pose.z + rot[2],
    )


def world_point_in_robot_body(robot_pose: Pose3D, world_pt: tuple[float, float, float]) -> tuple[float, float, float]:
    """将世界系坐标点转换到车体 base_link 局部系。"""
    dx = world_pt[0] - robot_pose.x
    dy = world_pt[1] - robot_pose.y
    dz = world_pt[2] - robot_pose.z
    q_inv = quat_conj(normalize_quat(robot_pose.qx, robot_pose.qy, robot_pose.qz, robot_pose.qw))
    return quat_rotate_vec(q_inv, (dx, dy, dz))


def compute_grab_lift_m(robot_z: float, block_center_z: float) -> float:
    """计算让夹爪中心对准指定地石中心高度所需的升降量 lift_m。"""
    return clamp(block_center_z - robot_z - CLAW_GRASP_OFFSET_BODY[2], LIFT_MIN_M, LIFT_MAX_M)


def compute_place_lift_m(
    robot_z: float,
    layer: int = 1,
    clearance_m: float = 0.025,
    attach_dz_body: float = 0.0,
    support_top_z: float | None = None,
) -> float:
    """计算落放第 layer 层（或已知支承顶面 support_top_z）时的目标升降量 lift_m。

    attach_dz_body 为吸附瞬间地石中心相对夹爪中心的局部 Z 偏差，补偿后可精准控制释放净空。
    """
    if support_top_z is not None:
        target_block_center_z = float(support_top_z) + float(clearance_m) + BLOCK_SIZE_M * 0.5
    else:
        lvl = max(1, int(layer))
        target_block_center_z = float(robot_z) + (lvl - 1) * BLOCK_SIZE_M + BLOCK_SIZE_M * 0.5 + float(clearance_m)
    needed_claw_z = target_block_center_z - float(attach_dz_body)
    return clamp(needed_claw_z - float(robot_z) - CLAW_GRASP_OFFSET_BODY[2], LIFT_MIN_M, LIFT_MAX_M)


def compute_dynamic_block_box(
    lift_m: float,
    attach_dz_body: float = 0.0,
    prev_lift_m: float | None = None,
) -> list[float]:
    """按当前升降量（或升降过渡区间）计算右侧抱石在 base_link/base_footprint 下的包络盒。

    传入 prev_lift_m 时取起止高度的 Z 并集，防止夹爪升降过渡期间抱石点云漏进 FAST-LIO2 或 STVL。
    """
    lo_lift = float(lift_m) if prev_lift_m is None else min(float(lift_m), float(prev_lift_m))
    hi_lift = float(lift_m) if prev_lift_m is None else max(float(lift_m), float(prev_lift_m))
    lo_center_z = CLAW_GRASP_OFFSET_BODY[2] + lo_lift + float(attach_dz_body)
    hi_center_z = CLAW_GRASP_OFFSET_BODY[2] + hi_lift + float(attach_dz_body)
    z_min = max(0.03, round(lo_center_z - BLOCK_SIZE_M * 0.5 - 0.03, 3))
    z_max = round(hi_center_z + BLOCK_SIZE_M * 0.5 + 0.04, 3)
    return [-0.21, 0.21, -0.69, -0.27, z_min, z_max]


def render_earth_block_sdf(template_text: str, block_name: str, color: str = 'red') -> str:
    """将 earth_block.sdf 模板渲染为指定名称、颜色与位姿话题的独立地石 XML。"""
    amb, diff, trim_amb, trim_diff = BLOCK_COLORS.get(color.lower(), BLOCK_COLORS['red'])
    replacements = {
        '__BLOCK_NAME__': escape(block_name),
        '__BLOCK_AMBIENT__': amb,
        '__BLOCK_DIFFUSE__': diff,
        '__BLOCK_TRIM_AMBIENT__': trim_amb,
        '__BLOCK_TRIM_DIFFUSE__': trim_diff,
        '__BLOCK_ODOM_TOPIC__': escape(f'/sim/blocks/{block_name}/odom'),
    }
    xml = template_text
    for k, v in replacements.items():
        xml = xml.replace(k, v)
    return xml


def render_detachable_joints_xml(block_names: list[str], parent_link: str = 'claw_carriage_link') -> str:
    """生成注入 r2_real_3d.sdf 的 DetachableJoint 插件块（每块地石独立 attach/detach/state）。"""
    chunks: list[str] = []
    for name in block_names:
        safe = escape(name)
        chunks.append(
            '    <plugin filename="libignition-gazebo-detachable-joint-system.so"\n'
            '            name="ignition::gazebo::systems::DetachableJoint">\n'
            f'      <parent_link>{escape(parent_link)}</parent_link>\n'
            f'      <child_model>{safe}</child_model>\n'
            '      <child_link>block_link</child_link>\n'
            f'      <attach_topic>/sim/blocks/{safe}/attach</attach_topic>\n'
            f'      <detach_topic>/sim/blocks/{safe}/detach</detach_topic>\n'
            f'      <output_topic>/sim/blocks/{safe}/state</output_topic>\n'
            '      <suppress_child_warning>true</suppress_child_warning>\n'
            '    </plugin>'
        )
    return '\n'.join(chunks)


def build_blocks_bridge_entries(block_names: list[str]) -> list[dict[str, str]]:
    """为每块地石和夹爪关节生成 ros_gz_bridge 桥接项列表。"""
    entries: list[dict[str, str]] = [
        {
            'ros_topic_name': '/sim/claw/lift_cmd',
            'gz_topic_name': '/sim/claw/lift_cmd',
            'ros_type_name': 'std_msgs/msg/Float64',
            'gz_type_name': 'ignition.msgs.Double',
            'direction': 'ROS_TO_GZ',
        },
        {
            'ros_topic_name': '/sim/claw/finger_pos_cmd',
            'gz_topic_name': '/sim/claw/finger_pos_cmd',
            'ros_type_name': 'std_msgs/msg/Float64',
            'gz_type_name': 'ignition.msgs.Double',
            'direction': 'ROS_TO_GZ',
        },
        {
            'ros_topic_name': '/sim/claw/finger_neg_cmd',
            'gz_topic_name': '/sim/claw/finger_neg_cmd',
            'ros_type_name': 'std_msgs/msg/Float64',
            'gz_type_name': 'ignition.msgs.Double',
            'direction': 'ROS_TO_GZ',
        },
    ]
    for name in block_names:
        entries.extend([
            {
                'ros_topic_name': f'/sim/blocks/{name}/odom',
                'gz_topic_name': f'/sim/blocks/{name}/odom',
                'ros_type_name': 'nav_msgs/msg/Odometry',
                'gz_type_name': 'ignition.msgs.Odometry',
                'direction': 'GZ_TO_ROS',
            },
            {
                'ros_topic_name': f'/sim/blocks/{name}/state',
                'gz_topic_name': f'/sim/blocks/{name}/state',
                'ros_type_name': 'std_msgs/msg/String',
                'gz_type_name': 'ignition.msgs.StringMsg',
                'direction': 'GZ_TO_ROS',
            },
            {
                'ros_topic_name': f'/sim/blocks/{name}/attach',
                'gz_topic_name': f'/sim/blocks/{name}/attach',
                'ros_type_name': 'std_msgs/msg/Empty',
                'gz_type_name': 'ignition.msgs.Empty',
                'direction': 'ROS_TO_GZ',
            },
            {
                'ros_topic_name': f'/sim/blocks/{name}/detach',
                'gz_topic_name': f'/sim/blocks/{name}/detach',
                'ros_type_name': 'std_msgs/msg/Empty',
                'gz_type_name': 'ignition.msgs.Empty',
                'direction': 'ROS_TO_GZ',
            },
        ])
    return entries


@dataclass(frozen=True)
class GraspCheckResult:
    """抓取前几何对位容差校验结果。"""

    ok: bool
    block_name: str
    reason: str
    dx_body_m: float
    dy_err_m: float
    dz_body_m: float
    xy_err_m: float
    yaw_err_deg: float
    recommended_lift_m: float


def select_graspable_block(
    robot_pose: Pose3D,
    block_poses: dict[str, Pose3D],
    preferred_block: str = '',
    tol_xy_m: float = 0.14,
    tol_z_m: float = 0.12,
    tol_yaw_deg: float = 22.0,
) -> GraspCheckResult:
    """校验指定或最近的地石是否落在右侧夹爪可达抓持容差内，超差模拟抓空拒绝。"""
    if not block_poses:
        return GraspCheckResult(False, '', '场景中无可用地石位姿', 0.0, 0.0, 0.0, 9.99, 99.0, LIFT_STOW_M)

    candidates = (
        {preferred_block: block_poses[preferred_block]}
        if preferred_block and preferred_block in block_poses
        else block_poses
    )
    if preferred_block and preferred_block not in block_poses:
        return GraspCheckResult(
            False, preferred_block, f'未收到指定地石 {preferred_block} 的位姿',
            0.0, 0.0, 0.0, 9.99, 99.0, LIFT_STOW_M,
        )

    _, _, robot_yaw = rpy_from_quaternion(robot_pose.qx, robot_pose.qy, robot_pose.qz, robot_pose.qw)

    best_name = ''
    best_dist = 1e9
    best_metrics: tuple[float, float, float, float, float, float] | None = None

    for name, bpose in candidates.items():
        bx, by, bz = world_point_in_robot_body(robot_pose, (bpose.x, bpose.y, bpose.z))
        dy_err = by - CLAW_GRASP_OFFSET_BODY[1]
        xy_err = math.hypot(bx - CLAW_GRASP_OFFSET_BODY[0], dy_err)
        rec_lift = compute_grab_lift_m(robot_pose.z, bpose.z)
        claw_z_at_rec = CLAW_GRASP_OFFSET_BODY[2] + rec_lift
        dz_err = bz - claw_z_at_rec
        _, _, byaw = rpy_from_quaternion(bpose.qx, bpose.qy, bpose.qz, bpose.qw)
        yaw_err_deg = math.degrees(cube_yaw_alignment_err(byaw, robot_yaw))
        if xy_err < best_dist:
            best_dist = xy_err
            best_name = name
            best_metrics = (bx, dy_err, dz_err, xy_err, yaw_err_deg, rec_lift)

    assert best_metrics is not None
    bx, dy_err, dz_err, xy_err, yaw_err_deg, rec_lift = best_metrics
    reasons: list[str] = []
    if xy_err > tol_xy_m:
        reasons.append(f'平面偏离夹爪中心 {xy_err * 100:.1f} cm > {tol_xy_m * 100:.1f} cm')
    if abs(dz_err) > tol_z_m:
        reasons.append(f'高度超出升降行程偏差 {abs(dz_err) * 100:.1f} cm > {tol_z_m * 100:.1f} cm')
    if yaw_err_deg > tol_yaw_deg:
        reasons.append(f'航向偏角 {yaw_err_deg:.1f}° > {tol_yaw_deg:.1f}°')

    if reasons:
        return GraspCheckResult(
            False, best_name, '抓取对位超差（模拟抓空）：' + '；'.join(reasons),
            round(bx, 4), round(dy_err, 4), round(dz_err, 4),
            round(xy_err, 4), round(yaw_err_deg, 2), round(rec_lift, 4),
        )
    return GraspCheckResult(
        True, best_name, 'ok',
        round(bx, 4), round(dy_err, 4), round(dz_err, 4),
        round(xy_err, 4), round(yaw_err_deg, 2), round(rec_lift, 4),
    )


@dataclass(frozen=True)
class PlaceAuditResult:
    """落放后物理稳态与 500 mm 绿框四顶角得分审计结果。"""

    ok: bool
    reason: str
    block_xyz: tuple[float, float, float]
    top_z_m: float
    tilt_deg: float
    target_xy_err_m: float | None
    block_yaw_deg: float = 0.0
    inside_green_box: bool | None = None
    green_box_margin_cm: float | None = None


def evaluate_block_settled(
    block_pose: Pose3D,
    expected_xy: tuple[float, float] | None = None,
    max_tilt_deg: float = 10.0,
    min_center_z: float = 0.10,
    spot_size_m: float = 0.50,
) -> PlaceAuditResult:
    """审计释放后地石是否稳立在台面/石塔上，并校验四旋转顶角是否全落入 500 mm 绿框内。"""
    tilt = pose_tilt_deg(block_pose.qx, block_pose.qy, block_pose.qz, block_pose.qw)
    _, _, block_yaw = rpy_from_quaternion(block_pose.qx, block_pose.qy, block_pose.qz, block_pose.qw)
    top_z = block_pose.z + BLOCK_SIZE_M * 0.5
    xy_err = (
        math.hypot(block_pose.x - expected_xy[0], block_pose.y - expected_xy[1])
        if expected_xy is not None else None
    )
    inside_green: bool | None = None
    margin_cm: float | None = None
    if expected_xy is not None and spot_size_m > 0.0:
        # 350 mm 正方形绕 Z 旋转 block_yaw 后，在 X/Y 轴上的精确半包络为 0.175 * (|cos| + |sin|)
        half_proj = (BLOCK_SIZE_M * 0.5) * (abs(math.cos(block_yaw)) + abs(math.sin(block_yaw)))
        half_spot = spot_size_m * 0.5
        margin_x = half_spot - (abs(block_pose.x - expected_xy[0]) + half_proj)
        margin_y = half_spot - (abs(block_pose.y - expected_xy[1]) + half_proj)
        margin_m = min(margin_x, margin_y)
        inside_green = margin_m >= 0.0
        margin_cm = round(margin_m * 100.0, 2)
    reasons: list[str] = []
    if tilt > max_tilt_deg:
        reasons.append(f'地石倾角 {tilt:.1f}° > {max_tilt_deg:.1f}°（疑似翻倒）')
    if block_pose.z < min_center_z:
        reasons.append(f'地石高度 z={block_pose.z:.3f} m 异常跌落')
    return PlaceAuditResult(
        ok=(len(reasons) == 0),
        reason='ok' if not reasons else '；'.join(reasons),
        block_xyz=(round(block_pose.x, 4), round(block_pose.y, 4), round(block_pose.z, 4)),
        top_z_m=round(top_z, 4),
        tilt_deg=round(tilt, 2),
        target_xy_err_m=round(xy_err, 4) if xy_err is not None else None,
        block_yaw_deg=round(math.degrees(block_yaw), 2),
        inside_green_box=inside_green,
        green_box_margin_cm=margin_cm,
    )


def find_support_top_z(
    target_xy: tuple[float, float],
    block_poses: dict[str, Pose3D],
    exclude_block: str = '',
    footprint_radius_m: float = 0.25,
) -> float | None:
    """探测落点正下方是否已有已建石块，返回最高顶面 Z（用于自动叠塔）。"""
    best_top: float | None = None
    for name, bpose in block_poses.items():
        if name == exclude_block:
            continue
        if math.hypot(bpose.x - target_xy[0], bpose.y - target_xy[1]) <= footprint_radius_m:
            top_z = bpose.z + BLOCK_SIZE_M * 0.5
            if best_top is None or top_z > best_top:
                best_top = top_z
    return best_top


def main() -> None:
    import rclpy
    from nav_msgs.msg import Odometry
    from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
    from rcl_interfaces.srv import SetParameters
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import Empty, Float64, String

    try:
        from rclpy._rclpy_pybind11 import RCLError
    except ImportError:  # pragma: no cover
        RCLError = RuntimeError  # type: ignore[misc,assignment]

    class SimManipulatorNode(Node):
        def __init__(self) -> None:
            super().__init__('sim_manipulator')
            self.declare_parameter('blocks_spec_file', '')
            self.declare_parameter('block_sdf_template', '')
            self.declare_parameter('world_name', 'nvwa_v3')
            self.declare_parameter('chassis_odom_topic', '/sim/chassis/odom')

            spec_file = str(self.get_parameter('blocks_spec_file').value).strip()
            raw_specs = json.loads(Path(spec_file).read_text(encoding='utf-8')) if spec_file else []
            self._block_names: list[str] = [
                str(item['name']) for item in raw_specs if isinstance(item, dict) and item.get('name')
            ]
            self._block_specs: dict[str, dict[str, Any]] = {
                str(item['name']): dict(item) for item in raw_specs if isinstance(item, dict) and item.get('name')
            }
            self._initial_spawn_names: set[str] = {
                n for n in self._block_names if bool(self._block_specs.get(n, {}).get('spawn_on_start', False))
            }
            self._spawned_blocks: set[str] = set(self._initial_spawn_names)
            raw_tpl = str(self.get_parameter('block_sdf_template').value).strip()
            self._block_sdf_template = (
                Path(raw_tpl).expanduser()
                if raw_tpl else (Path(__file__).resolve().parents[1] / 'models/earth_block.sdf')
            )
            self._world_name = str(self.get_parameter('world_name').value)

            self._robot_pose: Pose3D | None = None
            self._block_poses: dict[str, Pose3D] = {}
            self._block_attached: dict[str, str] = {n: 'unknown' for n in self._block_names}
            self._held_block: str = ''
            self._attach_dz_body: float = 0.0
            self._desired_attach: str = ''
            self._busy = False

            # 当前期望夹爪姿态：初始高抬 + 微张，爬坡/进场零干涉
            self._target_lift = LIFT_STOW_M
            self._target_finger = FINGER_OPEN_M

            self._lift_pub = self.create_publisher(Float64, '/sim/claw/lift_cmd', 10)
            self._fpos_pub = self.create_publisher(Float64, '/sim/claw/finger_pos_cmd', 10)
            self._fneg_pub = self.create_publisher(Float64, '/sim/claw/finger_neg_cmd', 10)

            self._attach_pubs = {
                n: self.create_publisher(Empty, f'/sim/blocks/{n}/attach', 10)
                for n in self._block_names
            }
            self._detach_pubs = {
                n: self.create_publisher(Empty, f'/sim/blocks/{n}/detach', 10)
                for n in self._block_names
            }

            latched_qos = QoSProfile(
                depth=1, reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            )
            self._state_pub = self.create_publisher(String, '/sim/manipulator/state', latched_qos)
            self._resp_pub = self.create_publisher(String, '/sim/manipulator/response', latched_qos)
            self._cloud_param_cli = self.create_client(SetParameters, '/cloud_filter/set_parameters')
            self._lio_param_cli = self.create_client(SetParameters, '/laser_mapping/set_parameters')

            self.create_subscription(
                Odometry, str(self.get_parameter('chassis_odom_topic').value), self._on_robot_odom, 20
            )
            for name in self._block_names:
                self.create_subscription(
                    Odometry, f'/sim/blocks/{name}/odom',
                    lambda msg, n=name: self._on_block_odom(n, msg), 10,
                )
                self.create_subscription(
                    String, f'/sim/blocks/{name}/state',
                    lambda msg, n=name: self._on_block_state(n, msg), 10,
                )

            self._pending_req: dict[str, Any] | None = None
            self.create_subscription(String, '/sim/manipulator/request', self._on_request, 10)

            self._startup_t = time.monotonic()
            self._startup_detach_ticks = 0
            self.create_timer(0.04, self._on_control_timer)
            self.create_timer(0.20, self._on_state_timer)
            self.get_logger().info(
                f'仿真抓取建造控制器已启动：托管地石 {self._block_names}，初始自动解绑保护已启用'
            )

        def _on_robot_odom(self, msg: Odometry) -> None:
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            self._robot_pose = Pose3D(p.x, p.y, p.z, q.x, q.y, q.z, q.w)

        def _on_block_odom(self, name: str, msg: Odometry) -> None:
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            self._block_poses[name] = Pose3D(p.x, p.y, p.z, q.x, q.y, q.z, q.w)
            self._spawned_blocks.add(name)

        def _on_block_state(self, name: str, msg: String) -> None:
            val = msg.data.strip().lower()
            self._block_attached[name] = val
            # 防护：空闲或未请求吸附该块时，若 DetachableJoint 开机默认进入 attached 则立刻解绑
            if val == 'attached' and name != self._desired_attach and name != self._held_block:
                self._detach_pubs[name].publish(Empty())
                self.get_logger().info(f'自动解绑开机默认附着地石：{name}')

        def _on_request(self, msg: String) -> None:
            try:
                req = json.loads(msg.data)
            except Exception as exc:
                self.get_logger().error(f'忽略无效抓取请求 JSON：{exc}')
                return
            if self._busy:
                self._send_response(req.get('req_id', ''), False, '夹爪机构正忙，拒绝并发指令')
                return
            self._pending_req = req

        def _publish_claw_cmds(self) -> None:
            m_lift = Float64()
            m_lift.data = float(self._target_lift)
            m_f = Float64()
            m_f.data = float(self._target_finger)
            self._lift_pub.publish(m_lift)
            self._fpos_pub.publish(m_f)
            self._fneg_pub.publish(m_f)

        def _on_control_timer(self) -> None:
            self._publish_claw_cmds()
            # 启动前 2 秒持续对非持握地石补发 detach，确保无论模型先后 spawn 均保持自由刚体
            if self._startup_detach_ticks < 25 and not self._held_block and not self._desired_attach:
                self._startup_detach_ticks += 1
                if self._startup_detach_ticks % 5 == 0:
                    for name in self._block_names:
                        if self._block_attached.get(name) != 'detached':
                            self._detach_pubs[name].publish(Empty())

        def _on_state_timer(self) -> None:
            init_ready = all(n in self._block_poses for n in self._initial_spawn_names)
            payload = {
                'ready': (self._robot_pose is not None and init_ready),
                'busy': self._busy,
                'held_block': self._held_block,
                'spawned_blocks': sorted(self._spawned_blocks),
                'target_lift_m': round(self._target_lift, 4),
                'target_finger_m': round(self._target_finger, 4),
                'attached_states': dict(self._block_attached),
                'blocks': {
                    n: [round(p.x, 4), round(p.y, 4), round(p.z, 4)]
                    for n, p in self._block_poses.items()
                },
            }
            out = String()
            out.data = json.dumps(payload, ensure_ascii=False)
            self._state_pub.publish(out)

        def _send_response(self, req_id: str, ok: bool, message: str, audit: dict[str, Any] | None = None) -> None:
            out = String()
            out.data = json.dumps({
                'req_id': req_id,
                'ok': bool(ok),
                'message': message,
                'held_block': self._held_block,
                'audit': audit or {},
            }, ensure_ascii=False)
            self._resp_pub.publish(out)

        def _sync_envelope_boxes(
            self,
            carrying: bool,
            lift_m: float,
            prev_lift_m: float | None = None,
        ) -> None:
            """同步热更新 FAST-LIO2 (/laser_mapping) 与 Nav2 STVL (/cloud_filter) 的抱石包络盒。"""
            box = compute_dynamic_block_box(lift_m, self._attach_dz_body, prev_lift_m=prev_lift_m) if carrying else None

            if self._lio_param_cli.service_is_ready():
                req_lio = SetParameters.Request()
                p_carry = Parameter()
                p_carry.name = 'envelope.carrying_block'
                p_carry.value = ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=bool(carrying))
                params_lio = [p_carry]
                if box is not None:
                    p_box = Parameter()
                    p_box.name = 'envelope.block_box'
                    p_box.value = ParameterValue(
                        type=ParameterType.PARAMETER_DOUBLE_ARRAY,
                        double_array_value=box,
                    )
                    params_lio.append(p_box)
                req_lio.parameters = params_lio
                self._lio_param_cli.call_async(req_lio)

            if self._cloud_param_cli.service_is_ready():
                req_cf = SetParameters.Request()
                p_carry = Parameter()
                p_carry.name = 'carrying_block'
                p_carry.value = ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=bool(carrying))
                params_cf = [p_carry]
                if box is not None:
                    p_box = Parameter()
                    p_box.name = 'block_box'
                    p_box.value = ParameterValue(
                        type=ParameterType.PARAMETER_DOUBLE_ARRAY,
                        double_array_value=box,
                    )
                    params_cf.append(p_box)
                req_cf.parameters = params_cf
                self._cloud_param_cli.call_async(req_cf)

        def _sync_cloud_filter(
            self,
            carrying: bool,
            lift_m: float,
            prev_lift_m: float | None = None,
        ) -> None:
            """兼容别名：统一同步 FAST-LIO2 与 STVL 两端包络盒。"""
            self._sync_envelope_boxes(carrying, lift_m, prev_lift_m=prev_lift_m)

        def _sleep_spin(self, sec: float) -> None:
            end_t = time.monotonic() + float(sec)
            while time.monotonic() < end_t and rclpy.ok():
                self._publish_claw_cmds()
                rclpy.spin_once(self, timeout_sec=0.04)

        def _wait_attach_state(self, name: str, expect: str, timeout_sec: float = 2.0) -> bool:
            deadline = time.monotonic() + timeout_sec
            pub = self._attach_pubs[name] if expect == 'attached' else self._detach_pubs[name]
            next_pub = 0.0
            while time.monotonic() < deadline and rclpy.ok():
                now = time.monotonic()
                if now >= next_pub:
                    pub.publish(Empty())
                    next_pub = now + 0.25
                self._publish_claw_cmds()
                rclpy.spin_once(self, timeout_sec=0.04)
                if self._block_attached.get(name) == expect:
                    return True
            return self._block_attached.get(name) == expect

        def process_pending_request(self) -> None:
            if self._pending_req is None:
                return
            req = self._pending_req
            self._pending_req = None
            self._busy = True
            req_id = str(req.get('req_id', ''))
            action = str(req.get('action', '')).strip().lower()
            try:
                if action == 'grab':
                    self._handle_grab(req_id, req)
                elif action == 'place':
                    self._handle_place(req_id, req)
                elif action == 'deliver':
                    self._handle_deliver(req_id, req)
                elif action == 'lift':
                    self._handle_lift(req_id, req)
                elif action == 'reset_claw':
                    self._target_finger = FINGER_OPEN_M
                    self._target_lift = float(req.get('lift_m', LIFT_STOW_M))
                    self._sleep_spin(0.8)
                    self._send_response(req_id, True, '夹爪已复位')
                else:
                    self._send_response(req_id, False, f'未知动作：{action}')
            except Exception as exc:
                self.get_logger().error(f'抓取仿真动作 {action} 异常：{exc}')
                self._send_response(req_id, False, f'执行异常：{exc}')
            finally:
                self._desired_attach = ''
                self._busy = False
                self._on_state_timer()

        def _handle_lift(self, req_id: str, req: dict[str, Any]) -> None:
            """外围预升或复归夹爪高度（叠第 2/3 层前必须先抬过塔顶，避免横移撞翻下层石塔）。"""
            if self._robot_pose is None:
                self._send_response(req_id, False, '尚未收到底盘真值位姿')
                return
            if 'layer' in req and req['layer'] is not None:
                layer = int(req['layer'])
                clearance_m = float(req.get('clearance_m', 0.08))
                target_lift = compute_place_lift_m(
                    robot_z=self._robot_pose.z,
                    layer=layer,
                    clearance_m=clearance_m,
                    attach_dz_body=self._attach_dz_body if self._held_block else 0.0,
                    support_top_z=None,
                )
            else:
                target_lift = clamp(float(req.get('lift_m', LIFT_STOW_M)), LIFT_MIN_M, LIFT_MAX_M)
            prev_lift = self._target_lift
            self._target_lift = target_lift
            if self._held_block:
                self._sync_envelope_boxes(True, self._target_lift, prev_lift_m=prev_lift)
            self._sleep_spin(1.2)
            if self._held_block:
                self._sync_envelope_boxes(True, self._target_lift)
            audit = {
                'target_lift_m': round(target_lift, 4),
                'held_block': self._held_block,
            }
            if self._held_block and self._held_block in self._block_poses:
                bp = self._block_poses[self._held_block]
                audit['block_bottom_clearance_m'] = round(bp.z - BLOCK_SIZE_M * 0.5 - self._robot_pose.z, 4)
            self.get_logger().info(f'夹爪升降到位：lift={target_lift:+.3f} m，持石={self._held_block or "空"}')
            self._send_response(req_id, True, f'夹爪升降至 {target_lift:+.3f} m', audit)

        def _handle_grab(self, req_id: str, req: dict[str, Any]) -> None:
            if self._held_block:
                self._send_response(req_id, False, f'当前已持握 {self._held_block}，不能重复抓取')
                return
            if self._robot_pose is None:
                self._send_response(req_id, False, '尚未收到底盘真值位姿')
                return

            preferred = str(req.get('block', '')).strip()
            tol_xy = float(req.get('tol_xy_m', 0.14))
            tol_yaw = float(req.get('tol_yaw_deg', 22.0))
            cruise_lift = float(req.get('cruise_lift_m', LIFT_CRUISE_BLOCK_M))

            chk = select_graspable_block(
                self._robot_pose, self._block_poses,
                preferred_block=preferred, tol_xy_m=tol_xy, tol_yaw_deg=tol_yaw,
            )
            if not chk.ok:
                self._send_response(req_id, False, chk.reason, {'grasp_check': chk.__dict__})
                return

            target = chk.block_name
            # 1. 张开双指并下降至目标地石腰部高度
            self._target_finger = FINGER_OPEN_M
            self._target_lift = chk.recommended_lift_m
            self._sleep_spin(0.9)

            # 2. 闭合双指贴合地石两侧
            self._target_finger = FINGER_CLOSE_M
            self._sleep_spin(0.6)

            # 3. 触发 DetachableJoint 锁附并等待状态回执
            self._desired_attach = target
            attached = self._wait_attach_state(target, 'attached', timeout_sec=2.5)
            if not attached:
                self._desired_attach = ''
                self._target_finger = FINGER_OPEN_M
                self._target_lift = LIFT_STOW_M
                self._send_response(req_id, False, f'DetachableJoint 吸附 {target} 超时', {'grasp_check': chk.__dict__})
                return

            self._held_block = target
            # 记录吸附瞬间的局部 Z 偏置，保证后续落放净空精确到毫米级
            bpose = self._block_poses[target]
            _, _, bz_body = world_point_in_robot_body(self._robot_pose, (bpose.x, bpose.y, bpose.z))
            self._attach_dz_body = bz_body - (CLAW_GRASP_OFFSET_BODY[2] + self._target_lift)

            # 4. 抬升至巡航抱石高度并联动 FAST-LIO2 与 STVL 包络盒（过渡期覆盖起止 Z 并集，到位后收紧）
            prev_lift = self._target_lift
            self._target_lift = clamp(cruise_lift, LIFT_MIN_M, LIFT_MAX_M)
            self._sync_envelope_boxes(True, self._target_lift, prev_lift_m=prev_lift)
            self._sleep_spin(0.8)
            self._sync_envelope_boxes(True, self._target_lift)

            after_pose = self._block_poses[target]
            audit = {
                'block': target,
                'grasp_check': chk.__dict__,
                'lifted_block_xyz': [round(after_pose.x, 4), round(after_pose.y, 4), round(after_pose.z, 4)],
                'lifted_clearance_m': round(after_pose.z - BLOCK_SIZE_M * 0.5 - self._robot_pose.z, 4),
            }
            self.get_logger().info(
                f'抓取成功：{target}（平面偏置 {chk.xy_err_m * 100:.1f} cm，抬起净空 {audit["lifted_clearance_m"] * 100:.1f} cm）'
            )
            self._send_response(req_id, True, f'已抓起 {target}', audit)

        def _handle_place(self, req_id: str, req: dict[str, Any]) -> None:
            if not self._held_block:
                self._send_response(req_id, False, '当前未持握任何地石，无法执行放置')
                return
            if self._robot_pose is None:
                self._send_response(req_id, False, '尚未收到底盘真值位姿')
                return

            target = self._held_block
            layer = int(req.get('layer', 1))
            clearance_m = float(req.get('clearance_m', 0.025))
            auto_stack = bool(req.get('auto_stack', True))
            expected_xy = None
            if 'target_x' in req and 'target_y' in req:
                expected_xy = (float(req['target_x']), float(req['target_y']))

            # 探测落点下方是否已有已建石块，支持按真实塔顶高度自动落放
            claw_xy = compute_claw_world_center(self._robot_pose, self._target_lift)[:2]
            probe_xy = expected_xy if expected_xy is not None else claw_xy
            support_top = (
                find_support_top_z(probe_xy, self._block_poses, exclude_block=target)
                if auto_stack else None
            )
            place_lift = compute_place_lift_m(
                robot_z=self._robot_pose.z,
                layer=layer,
                clearance_m=clearance_m,
                attach_dz_body=self._attach_dz_body,
                support_top_z=support_top,
            )

            # 1. 升降到目标层落放高度并热更新抱石包络盒（过渡期覆盖起止 Z 并集，到位后收紧）
            prev_lift = self._target_lift
            self._target_lift = place_lift
            self._sync_envelope_boxes(True, self._target_lift, prev_lift_m=prev_lift)
            self._sleep_spin(1.2)
            self._sync_envelope_boxes(True, self._target_lift)

            # 2. 触发 DetachableJoint 释放，让地石在真实重力下平稳落放到台面/下层石顶
            self._desired_attach = ''
            self._held_block = ''
            detached = self._wait_attach_state(target, 'detached', timeout_sec=2.5)
            if not detached:
                self._held_block = target
                self._send_response(req_id, False, f'DetachableJoint 释放 {target} 超时')
                return

            # 3. 张开夹指等待落稳后关闭抱石包络盒（恢复已落石塔可见），再抬爪避让防止退车蹭倒石塔
            self._target_finger = FINGER_OPEN_M
            self._sleep_spin(0.9)
            self._target_lift = clamp(max(LIFT_STOW_M, place_lift + 0.14), LIFT_MIN_M, LIFT_MAX_M)
            self._sync_envelope_boxes(False, self._target_lift)
            self._sleep_spin(0.7)

            settled = evaluate_block_settled(
                self._block_poses[target],
                expected_xy=expected_xy,
                min_center_z=self._robot_pose.z + 0.10,
            )
            audit = {
                'block': target,
                'layer': layer,
                'support_top_z_m': round(support_top, 4) if support_top is not None else None,
                'place_lift_m': round(place_lift, 4),
                'settled': settled.__dict__,
            }
            if not settled.ok:
                self.get_logger().warning(f'落放审计告警：{target} -> {settled.reason}')
                self._send_response(req_id, False, settled.reason, audit)
                return
            self.get_logger().info(
                f'落放成功：{target}（第 {layer} 层，中心={settled.block_xyz}，顶高={settled.top_z_m:.3f} m，倾角={settled.tilt_deg:.2f}°）'
            )
            self._send_response(req_id, True, f'已落放 {target}', audit)

        def _handle_deliver(self, req_id: str, req: dict[str, Any]) -> None:
            """模拟 R1 递送地石至交接区：未生成则动态 create 出现并自动解绑，已生成则调用 set_pose 移位。"""
            target = str(req.get('block', '')).strip()
            if not target or target not in self._block_names:
                self._send_response(req_id, False, f'未知待递送地石：{target}')
                return
            if target == self._held_block:
                self._send_response(req_id, False, f'地石 {target} 当前正被 R2 持握，不能递送')
                return
            x = float(req['x'])
            y = float(req['y'])
            z = float(req.get('z', 0.78))
            yaw = math.radians(float(req.get('yaw_deg', 0.0)))
            qz = math.sin(yaw * 0.5)
            qw = math.cos(yaw * 0.5)

            if target not in self._spawned_blocks:
                color = str(req.get('color') or self._block_specs.get(target, {}).get('color', 'red'))
                tpl = self._block_sdf_template.read_text(encoding='utf-8')
                bxml = render_earth_block_sdf(tpl, target, color=color)
                tmp_sdf = Path(f'/tmp/r2_sim_block_{target}.sdf')
                tmp_sdf.write_text(bxml, encoding='utf-8')
                req_proto = (
                    f'sdf_filename: "{tmp_sdf}" name: "{target}" '
                    f'pose: {{position: {{x: {x:.4f}, y: {y:.4f}, z: {z:.4f}}}, '
                    f'orientation: {{x: 0.0, y: 0.0, z: {qz:.6f}, w: {qw:.6f}}}}}'
                )
                cmd = [
                    'ign', 'service',
                    '-s', f'/world/{self._world_name}/create',
                    '--reqtype', 'ignition.msgs.EntityFactory',
                    '--reptype', 'ignition.msgs.Boolean',
                    '--timeout', '3000',
                    '--req', req_proto,
                ]
                proc = subprocess.run(cmd, capture_output=True, text=True, env=os.environ.copy(), check=False)
                if proc.returncode != 0 or 'true' not in proc.stdout.lower():
                    self._send_response(
                        req_id, False,
                        f'动态生成地石 {target} 失败：rc={proc.returncode} out={proc.stdout.strip()} err={proc.stderr.strip()}',
                    )
                    return
                self._spawned_blocks.add(target)
                # DetachableJoint 在首次发现子模型瞬间会默认 attached，必须立即解绑为自由刚体
                detached = self._wait_attach_state(target, 'detached', timeout_sec=3.0)
                if not detached:
                    self._send_response(req_id, False, f'动态生成地石 {target} 后解绑超时')
                    return
                # 等待首帧位姿并让地石在重力下平稳落地
                deadline = time.monotonic() + 3.0
                while target not in self._block_poses and time.monotonic() < deadline and rclpy.ok():
                    self._publish_claw_cmds()
                    rclpy.spin_once(self, timeout_sec=0.04)
                self._sleep_spin(0.8)
                mode = 'dynamic_create'
            else:
                self._wait_attach_state(target, 'detached', timeout_sec=1.5)
                req_proto = (
                    f'name: "{target}" '
                    f'position: {{x: {x:.4f}, y: {y:.4f}, z: {z:.4f}}} '
                    f'orientation: {{x: 0.0, y: 0.0, z: {qz:.6f}, w: {qw:.6f}}}'
                )
                cmd = [
                    'ign', 'service',
                    '-s', f'/world/{self._world_name}/set_pose',
                    '--reqtype', 'ignition.msgs.Pose',
                    '--reptype', 'ignition.msgs.Boolean',
                    '--timeout', '3000',
                    '--req', req_proto,
                ]
                proc = subprocess.run(cmd, capture_output=True, text=True, env=os.environ.copy(), check=False)
                if proc.returncode != 0 or 'true' not in proc.stdout.lower():
                    self._send_response(
                        req_id, False,
                        f'递送地石 {target} 调用 set_pose 失败：rc={proc.returncode} out={proc.stdout.strip()} err={proc.stderr.strip()}',
                    )
                    return
                self._sleep_spin(0.8)
                mode = 'set_pose'

            p = self._block_poses.get(target)
            audit = {
                'block': target,
                'mode': mode,
                'target_xyz': [round(x, 4), round(y, 4), round(z, 4)],
                'actual_xyz': [round(p.x, 4), round(p.y, 4), round(p.z, 4)] if p is not None else None,
            }
            self.get_logger().info(f'模拟 R1 递送地石完成({mode})：{target} -> {audit["actual_xyz"]}')
            self._send_response(req_id, True, f'已递送 {target} 至交接区', audit)

    rclpy.init()
    node = SimManipulatorNode()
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
