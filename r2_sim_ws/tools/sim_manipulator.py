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
# 固连底盘的右侧夹爪（无独立竖直导轨，竖直高度完全由四柱升降底盘驱动）：
# 实测 stl2 夹板范围 Z∈[0.221, 0.423] m（中心 Z=0.322 m，内距 0.350 m），抓取中心 Y=-0.480 m
CLAW_GRASP_OFFSET_BODY = (0.0, -0.48, 0.322)
CLAW_FINGER_Z_MIN_BODY = 0.221
CLAW_FINGER_Z_MAX_BODY = 0.423
CHASSIS_LIFT_MIN_M = 0.000
CHASSIS_LIFT_MAX_M = 0.390    # 匹配 stl2 实测四柱硬行程 392 mm（预留 2 mm 软限位）
LIFT_MIN_M = CHASSIS_LIFT_MIN_M
LIFT_MAX_M = CHASSIS_LIFT_MAX_M
LIFT_STOW_M = 0.000
LIFT_CRUISE_BLOCK_M = 0.000   # 默认零位抓取不抬底盘（需离地巡航时由 YAML 显式传 cruise_lift_m > 0）
LIFT_CRUISE_DUAL_M = 0.000    # 双块零位夹板 [0.221, 0.423] 已跨咬下块 12.9 cm + 上块 7.3 cm，默认不抬底盘
LIFT_LEGACY_NEG_CRUISE_M = 0.062  # 仅兼容旧单块 YAML 的负巡航值（如 -0.085 m）
DUAL_STACK_GAP_M = 0.002      # 递送双块紧叠时的微落坐间隙（2 mm，防止初始穿透弹跳）
FINGER_OPEN_M = 0.060
FINGER_CLOSE_M = 0.002
# 实测 STL 外廓：立柱顶 Z=0.693 m、夹指顶 Z=0.423 m、张开 +0.06 m 时指尖 X_max=+0.393 m
CLAW_FINGER_TOP_BASE_Z = 0.423
DEFAULT_BODY_BOX: tuple[float, float, float, float, float, float] = (-0.41, 0.42, -0.44, 0.32, 0.02, 0.80)
BLOCK_BOX_HALF_XY = 0.25      # 350 mm 方块半边 0.175 m，旋转 22° 投影 0.228 m，取 0.25 m 防角点漏出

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


def compute_claw_world_center(robot_pose: Pose3D, lift_m: float = 0.0) -> tuple[float, float, float]:
    """根据车体 6-DoF 位姿计算固连在底盘上的右侧抓取中心在世界系中的坐标（lift_m 为兼容保留参数，固定夹爪不叠加）。"""
    _ = lift_m
    local_pt = CLAW_GRASP_OFFSET_BODY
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


def compute_grab_lift_m(
    surface_z: float,
    block_center_z: float,
    block_z_min: float | None = None,
    block_z_max: float | None = None,
    min_zero_overlap_m: float = 0.08,
) -> float:
    """计算四柱抬升底盘使固连夹爪可达目标地石的抬升量。

    - 台面上的单块（[0, 0.35] m）在 0 mm 零位重合 12.9 cm，无需抬底盘；
    - 台面上的双叠（[0, 0.70] m）在 0 mm 零位下咬 12.9 cm、上咬 7.3 cm，同样无需抬底盘；
    - 仅当目标位于更高层（零位够不到或未跨咬上下两块各 5 cm）时，才按需计算抬升量。
    """
    if block_z_min is not None and block_z_max is not None:
        zero_ov = compute_finger_overlap_m(surface_z, 0.0, block_z_min, block_z_max)
        if zero_ov >= float(min_zero_overlap_m):
            span = float(block_z_max) - float(block_z_min)
            if span < BLOCK_SIZE_M * 1.5:
                return CHASSIS_LIFT_MIN_M
            mid_z = 0.5 * (float(block_z_min) + float(block_z_max))
            lo_ov = compute_finger_overlap_m(surface_z, 0.0, block_z_min, mid_z)
            hi_ov = compute_finger_overlap_m(surface_z, 0.0, mid_z, block_z_max)
            if lo_ov >= 0.05 and hi_ov >= 0.05:
                return CHASSIS_LIFT_MIN_M
    return clamp(block_center_z - surface_z - CLAW_GRASP_OFFSET_BODY[2], CHASSIS_LIFT_MIN_M, CHASSIS_LIFT_MAX_M)


def compute_finger_overlap_m(
    surface_z: float,
    chassis_raise_m: float,
    block_z_min: float,
    block_z_max: float,
) -> float:
    """计算指定底盘抬升量下，固连夹板 (Z∈[0.221,0.423]) 与待抓石块竖直区间的重合夹持高度（m）。"""
    f_lo = float(surface_z) + float(chassis_raise_m) + CLAW_FINGER_Z_MIN_BODY
    f_hi = float(surface_z) + float(chassis_raise_m) + CLAW_FINGER_Z_MAX_BODY
    return max(0.0, min(f_hi, float(block_z_max)) - max(f_lo, float(block_z_min)))


def compute_place_lift_m(
    robot_z: float,
    layer: int = 1,
    clearance_m: float = 0.025,
    attach_dz_body: float = 0.0,
    support_top_z: float | None = None,
    stack_count: int = 1,
) -> float:
    """计算落放第 layer 层（或已知支承顶面 support_top_z）时所需的四柱底盘抬升量 raise_m ∈ [0, 0.390] m。

    - robot_z 传入当前车轮所处台面基准高度 surface_z（如 L1 为 0.600 m、L2 为 0.900 m）；
    - 单块零位夹上腰时 attach_dz_body ≈ -0.147 m，放 L1 空地仅需抬 0.025 m、叠第 2 层需抬 0.375 m；
    - 双块跨夹交界时 attach_dz_body ≈ 0.000 m，L1 跨层放 L2 (support_top_z=0.900) 需抬 0.353 m（越沿 +0.04 m 时 0.368 m）。
    """
    n_stack = max(1, int(stack_count))
    half_h = n_stack * BLOCK_SIZE_M * 0.5
    if support_top_z is not None:
        target_stack_center_z = float(support_top_z) + float(clearance_m) + half_h
    else:
        lvl = max(1, int(layer))
        target_stack_center_z = float(robot_z) + (lvl - 1) * BLOCK_SIZE_M + half_h + float(clearance_m)
    needed_chassis_z = target_stack_center_z - float(attach_dz_body) - CLAW_GRASP_OFFSET_BODY[2]
    return clamp(needed_chassis_z - float(robot_z), CHASSIS_LIFT_MIN_M, CHASSIS_LIFT_MAX_M)


def compute_dynamic_body_box(
    lift_m: float,
    prev_lift_m: float | None = None,
    min_leg_m: float = 0.0,
) -> list[float]:
    """按四柱抬升量计算常驻车体包络盒：下界随四腿伸出自动下扩防立柱漏点，顶界固连夹爪保持 0.80 m。"""
    hi_raise = max(0.0, float(lift_m), float(prev_lift_m or 0.0))
    eff_min_leg = min(float(min_leg_m), -hi_raise)
    z_min = round(min(DEFAULT_BODY_BOX[4], eff_min_leg + 0.03), 3)
    return [
        DEFAULT_BODY_BOX[0], DEFAULT_BODY_BOX[1],
        DEFAULT_BODY_BOX[2], DEFAULT_BODY_BOX[3],
        z_min, float(DEFAULT_BODY_BOX[5]),
    ]


def infer_field_surface_z(x: float, y: float, fallback_z: float) -> float:
    """按 nvwa_v3.sdf 静态台面几何推断 (x, y) 正下方的支撑台面高度（用于 L1 跨层向 L2 放石）。"""
    ax, ay = abs(float(x)), abs(float(y))
    if ax <= 1.50 and ay <= 1.50:
        return 0.900
    if ax <= 3.00 and ay <= 3.00:
        return 0.600
    return float(fallback_z)


def compute_dynamic_block_box(
    lift_m: float,
    attach_dz_body: float = 0.0,
    prev_lift_m: float | None = None,
    stack_count: int = 1,
    attach_dx_body: float = 0.0,
    attach_dy_body: float = 0.0,
) -> list[float]:
    """按固连夹爪的抱石叠数与吸附偏置计算 base_link 局部系下的右侧抱石包络盒。

    因夹爪固连底盘并随四柱与底盘一起整体升降，抱持地石在 base_link 局部系中的 Z 坐标恒定为
    CLAW_GRASP_OFFSET_BODY[2] + attach_dz_body（不随底盘抬升量偏移），避免高举漏点或误裁地板。
    """
    _ = (lift_m, prev_lift_m)
    n_stack = max(1, int(stack_count))
    half_h = n_stack * BLOCK_SIZE_M * 0.5
    center_z = CLAW_GRASP_OFFSET_BODY[2] + float(attach_dz_body)
    cx = CLAW_GRASP_OFFSET_BODY[0] + float(attach_dx_body)
    cy = CLAW_GRASP_OFFSET_BODY[1] + float(attach_dy_body)
    x_min = round(cx - BLOCK_BOX_HALF_XY, 3)
    x_max = round(cx + BLOCK_BOX_HALF_XY, 3)
    y_min = round(cy - BLOCK_BOX_HALF_XY, 3)
    y_max = round(cy + BLOCK_BOX_HALF_XY, 3)
    z_min = max(0.03, round(center_z - half_h - 0.03, 3))
    z_max = round(max(center_z + half_h + 0.12, CLAW_FINGER_TOP_BASE_Z + 0.08), 3)
    return [x_min, x_max, y_min, y_max, z_min, z_max]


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
    """抓取前几何对位容差校验结果（兼容单块与多块紧叠同步抓取）。"""

    ok: bool
    block_name: str
    reason: str
    dx_body_m: float
    dy_err_m: float
    dz_body_m: float
    xy_err_m: float
    yaw_err_deg: float
    recommended_lift_m: float
    block_names: tuple[str, ...] = ()


def select_graspable_stack(
    robot_pose: Pose3D,
    block_poses: dict[str, Pose3D],
    preferred_blocks: list[str] | tuple[str, ...] | None = None,
    stack_count: int = 1,
    tol_xy_m: float = 0.14,
    tol_z_m: float = 0.12,
    tol_yaw_deg: float = 22.0,
    stack_align_xy_m: float = 0.12,
) -> GraspCheckResult:
    """校验单块或上下紧紧叠放的多块地石是否处于右侧夹爪可达抓持容差内。

    - stack_count=1 时与单块抓持完全一致；
    - stack_count>=2 时要求所选石块按 Z 从低到高紧密叠放（相邻高度差约 0.35 m、水平同轴 <= 12 cm），
      并计算整叠垂直中点（如双块交界 Z≈0.35 m，对应 lift≈+0.028 m）供夹爪跨夹中间位置。
    """
    pref = [str(n).strip() for n in (preferred_blocks or []) if str(n).strip()]
    need_n = max(1, int(stack_count), len(pref))
    if need_n == 1:
        single = select_graspable_block(
            robot_pose, block_poses,
            preferred_block=pref[0] if pref else '',
            tol_xy_m=tol_xy_m, tol_z_m=tol_z_m, tol_yaw_deg=tol_yaw_deg,
        )
        return GraspCheckResult(
            ok=single.ok,
            block_name=single.block_name,
            reason=single.reason,
            dx_body_m=single.dx_body_m,
            dy_err_m=single.dy_err_m,
            dz_body_m=single.dz_body_m,
            xy_err_m=single.xy_err_m,
            yaw_err_deg=single.yaw_err_deg,
            recommended_lift_m=single.recommended_lift_m,
            block_names=(single.block_name,) if single.block_name else (),
        )

    if not block_poses:
        return GraspCheckResult(False, '', '场景中无可用地石位姿', 0.0, 0.0, 0.0, 9.99, 99.0, LIFT_STOW_M, ())

    if pref:
        missing = [n for n in pref if n not in block_poses]
        if missing:
            return GraspCheckResult(
                False, pref[0], f'未收到指定叠放地石位姿：{missing}',
                0.0, 0.0, 0.0, 9.99, 99.0, LIFT_STOW_M, tuple(pref),
            )
        chosen = sorted(pref, key=lambda n: block_poses[n].z)
    else:
        # 自动挑选离夹爪平面最近的一列垂直紧叠石块（按 Z 由低到高取 need_n 块）
        by_dist: list[tuple[float, str]] = []
        for name, bpose in block_poses.items():
            bx, by, _ = world_point_in_robot_body(robot_pose, (bpose.x, bpose.y, bpose.z))
            by_dist.append((math.hypot(bx - CLAW_GRASP_OFFSET_BODY[0], by - CLAW_GRASP_OFFSET_BODY[1]), name))
        by_dist.sort()
        anchor_name = by_dist[0][1]
        ap = block_poses[anchor_name]
        col = [
            name for name, bp in block_poses.items()
            if math.hypot(bp.x - ap.x, bp.y - ap.y) <= stack_align_xy_m
        ]
        col.sort(key=lambda n: block_poses[n].z)
        if len(col) < need_n:
            return GraspCheckResult(
                False, anchor_name,
                f'右侧夹爪附近仅检测到 {len(col)} 块同列地石，不足期望的 {need_n} 块紧叠抓取',
                0.0, 0.0, 0.0, round(by_dist[0][0], 4), 0.0, LIFT_STOW_M, tuple(col),
            )
        chosen = col[:need_n]

    _, _, robot_yaw = rpy_from_quaternion(robot_pose.qx, robot_pose.qy, robot_pose.qz, robot_pose.qw)
    poses = [block_poses[n] for n in chosen]

    reasons: list[str] = []
    # 1. 校验上下块确实紧紧叠放（同轴且层距合理）
    for i in range(1, len(poses)):
        p_lo, p_hi = poses[i - 1], poses[i]
        gap_xy = math.hypot(p_hi.x - p_lo.x, p_hi.y - p_lo.y)
        gap_z = p_hi.z - p_lo.z
        if gap_xy > stack_align_xy_m:
            reasons.append(f'{chosen[i - 1]} 与 {chosen[i]} 水平错位 {gap_xy * 100:.1f} cm > {stack_align_xy_m * 100:.1f} cm')
        if not (BLOCK_SIZE_M - 0.05 <= gap_z <= BLOCK_SIZE_M + 0.07):
            reasons.append(f'{chosen[i - 1]} 与 {chosen[i]} 竖直层距 {gap_z * 100:.1f} cm 异常（标准 35.0 cm）')

    # 2. 计算每块相对夹爪中心的平面与航向偏差（取最严格上界），并以整叠中点定抓取高度
    body_pts = [world_point_in_robot_body(robot_pose, (p.x, p.y, p.z)) for p in poses]
    mean_bx = sum(pt[0] for pt in body_pts) / len(body_pts)
    mean_by = sum(pt[1] for pt in body_pts) / len(body_pts)
    mid_world_z = 0.5 * (poses[0].z + poses[-1].z)
    mid_body_z = 0.5 * (body_pts[0][2] + body_pts[-1][2])

    worst_xy = 0.0
    worst_yaw = 0.0
    for name, p, (bx, by, _) in zip(chosen, poses, body_pts):
        xy_err = math.hypot(bx - CLAW_GRASP_OFFSET_BODY[0], by - CLAW_GRASP_OFFSET_BODY[1])
        _, _, byaw = rpy_from_quaternion(p.qx, p.qy, p.qz, p.qw)
        yaw_err_deg = math.degrees(cube_yaw_alignment_err(byaw, robot_yaw))
        worst_xy = max(worst_xy, xy_err)
        worst_yaw = max(worst_yaw, yaw_err_deg)
        if xy_err > tol_xy_m:
            reasons.append(f'{name} 平面偏离夹爪中心 {xy_err * 100:.1f} cm > {tol_xy_m * 100:.1f} cm')
        if yaw_err_deg > tol_yaw_deg:
            reasons.append(f'{name} 航向偏角 {yaw_err_deg:.1f}° > {tol_yaw_deg:.1f}°')

    stack_z_min = poses[0].z - BLOCK_SIZE_M * 0.5
    stack_z_max = poses[-1].z + BLOCK_SIZE_M * 0.5
    rec_lift = compute_grab_lift_m(
        robot_pose.z, mid_world_z,
        block_z_min=stack_z_min, block_z_max=stack_z_max,
    )
    overlap_m = compute_finger_overlap_m(
        robot_pose.z, rec_lift, stack_z_min, stack_z_max
    )
    claw_z_at_rec = robot_pose.z + rec_lift + CLAW_GRASP_OFFSET_BODY[2]
    dz_err = mid_world_z - claw_z_at_rec
    if overlap_m < 0.08 or abs(dz_err) > max(tol_z_m, 0.16):
        reasons.append(f'叠块交界高度超出底盘四柱升降可达范围（夹板重合 {overlap_m * 100:.1f} cm < 8.0 cm）')

    dy_err = mean_by - CLAW_GRASP_OFFSET_BODY[1]
    if reasons:
        return GraspCheckResult(
            False, chosen[0], '双块叠抓对位超差（模拟抓空）：' + '；'.join(reasons),
            round(mean_bx, 4), round(dy_err, 4), round(dz_err, 4),
            round(worst_xy, 4), round(worst_yaw, 2), round(rec_lift, 4),
            tuple(chosen),
        )
    return GraspCheckResult(
        True, chosen[0], 'ok',
        round(mean_bx, 4), round(dy_err, 4), round(dz_err, 4),
        round(worst_xy, 4), round(worst_yaw, 2), round(rec_lift, 4),
        tuple(chosen),
    )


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
        b_z_min = bpose.z - BLOCK_SIZE_M * 0.5
        b_z_max = bpose.z + BLOCK_SIZE_M * 0.5
        rec_lift = compute_grab_lift_m(
            robot_pose.z, bpose.z,
            block_z_min=b_z_min, block_z_max=b_z_max,
        )
        overlap_m = compute_finger_overlap_m(
            robot_pose.z, rec_lift, b_z_min, b_z_max
        )
        dz_err = bpose.z - (robot_pose.z + rec_lift + CLAW_GRASP_OFFSET_BODY[2])
        _, _, byaw = rpy_from_quaternion(bpose.qx, bpose.qy, bpose.qz, bpose.qw)
        yaw_err_deg = math.degrees(cube_yaw_alignment_err(byaw, robot_yaw))
        if xy_err < best_dist:
            best_dist = xy_err
            best_name = name
            best_metrics = (bx, dy_err, dz_err, xy_err, yaw_err_deg, rec_lift, overlap_m)

    assert best_metrics is not None
    bx, dy_err, dz_err, xy_err, yaw_err_deg, rec_lift, overlap_m = best_metrics
    reasons: list[str] = []
    if xy_err > tol_xy_m:
        reasons.append(f'平面偏离夹爪中心 {xy_err * 100:.1f} cm > {tol_xy_m * 100:.1f} cm')
    if overlap_m < 0.08:
        reasons.append(f'高度超出底盘四柱升降可达范围（夹板重合 {overlap_m * 100:.1f} cm < 8.0 cm）')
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
    exclude_blocks: set[str] | tuple[str, ...] | list[str] | None = None,
) -> float | None:
    """探测落点正下方是否已有已建石块，返回最高顶面 Z（用于自动叠塔，支持排除多块持握地石）。"""
    excluded: set[str] = set(exclude_blocks or ())
    if exclude_block:
        excluded.add(exclude_block)
    best_top: float | None = None
    for name, bpose in block_poses.items():
        if name in excluded:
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
            self._held_blocks: list[str] = []  # 按 Z 从低到高保存当前同步持握的地石列表
            self._attach_dx_body: float = 0.0
            self._attach_dy_body: float = 0.0
            self._attach_dz_body: float = 0.0
            self._desired_attach: set[str] = set()
            self._min_leg_m: float = 0.0
            self._climber_ready: bool = False
            self._climber_responses: dict[str, dict[str, Any]] = {}
            self._climber_seq: int = 0
            self._busy = False

            # 当前期望底盘抬升量与双指开合（固连夹爪无独立竖直导轨，由 sim_climber 四柱驱动底盘升降）
            self._target_lift = LIFT_STOW_M
            self._target_finger = FINGER_OPEN_M

            self._lift_pub = self.create_publisher(Float64, '/sim/claw/lift_cmd', 10)
            self._fpos_pub = self.create_publisher(Float64, '/sim/claw/finger_pos_cmd', 10)
            self._fneg_pub = self.create_publisher(Float64, '/sim/claw/finger_neg_cmd', 10)
            self._climber_req_pub = self.create_publisher(String, '/sim/climber/request', 10)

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
            self.create_subscription(String, '/sim/climber/state', self._on_climber_state, latched_qos)
            self.create_subscription(String, '/sim/climber/response', self._on_climber_response, latched_qos)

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
            if val == 'attached' and name not in self._desired_attach and name not in self._held_blocks:
                self._detach_pubs[name].publish(Empty())
                self.get_logger().info(f'自动解绑开机默认附着地石：{name}')

        def _on_climber_state(self, msg: String) -> None:
            try:
                data = json.loads(msg.data)
                if data.get('ready'):
                    self._climber_ready = True
                legs = data.get('legs')
                if isinstance(legs, dict) and legs:
                    self._min_leg_m = min(0.0, min(float(v) for v in legs.values()))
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

        def _surface_z(self) -> float:
            """根据车体当前真值 Z 与四柱伸长量还原轮底所处台面基准高度（如 L1=0.60, L2=0.90）。"""
            assert self._robot_pose is not None
            return float(self._robot_pose.z) + float(self._min_leg_m)

        def _set_chassis_raise(self, raise_m: float, leg_speed: float = 0.14, timeout_sec: float = 18.0) -> float:
            """经 sim_climber 四柱同步平滑抬升/回落底盘（固连夹爪随底盘一起升降）。"""
            clamped = clamp(float(raise_m), CHASSIS_LIFT_MIN_M, CHASSIS_LIFT_MAX_M)
            target_leg = -clamped
            prev_lift = max(0.0, -float(self._min_leg_m))
            self._target_lift = clamped
            if abs(target_leg - self._min_leg_m) <= 0.002:
                self._sync_envelope_boxes(bool(self._held_blocks), clamped)
                return clamped
            self._sync_envelope_boxes(bool(self._held_blocks), clamped, prev_lift_m=prev_lift)
            self._climber_seq += 1
            req_id = f'manip_legs_{self._climber_seq}_{int(time.monotonic() * 1000)}'
            msg = String()
            msg.data = json.dumps({
                'req_id': req_id,
                'action': 'set_legs',
                'leg_m': round(target_leg, 4),
                'leg_speed': float(leg_speed),
                'settle_sec': 0.30 if abs(target_leg - self._min_leg_m) >= 0.06 else 0.18,
                'wait_odom_settle': abs(target_leg - self._min_leg_m) >= 0.10,
            })
            self._climber_req_pub.publish(msg)
            deadline = time.monotonic() + float(timeout_sec)
            while time.monotonic() < deadline and rclpy.ok():
                self._publish_claw_cmds()
                rclpy.spin_once(self, timeout_sec=0.04)
                if req_id in self._climber_responses:
                    resp = self._climber_responses.pop(req_id)
                    if not resp.get('ok'):
                        raise RuntimeError(f'底盘四柱调高至 {clamped:.3f} m 失败：{resp.get("message")}')
                    self._min_leg_m = target_leg
                    self._sync_envelope_boxes(bool(self._held_blocks), clamped)
                    return clamped
            raise TimeoutError(f'等待 sim_climber 底盘调高至 {clamped:.3f} m 超时')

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
            if self._startup_detach_ticks < 25 and not self._held_blocks and not self._desired_attach:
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
                'held_block': self._held_blocks[0] if self._held_blocks else '',
                'held_blocks': list(self._held_blocks),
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
                'held_block': self._held_blocks[0] if self._held_blocks else '',
                'held_blocks': list(self._held_blocks),
                'audit': audit or {},
            }, ensure_ascii=False)
            self._resp_pub.publish(out)

        def _sync_envelope_boxes(
            self,
            carrying: bool,
            lift_m: float,
            prev_lift_m: float | None = None,
            stack_count: int | None = None,
        ) -> None:
            """同步热更新 FAST-LIO2 (/laser_mapping) 与 Nav2 STVL (/cloud_filter) 的车体与抱石包络盒。

            更新顺序防竞态：开启抱石时先下发扩高后的 body_box/block_box 再置 carrying_block=True，
            避免 rclcpp 逐参数回调瞬间用旧小盒漏出上块点云；释放时先置 carrying_block=False 再缩回 body_box。
            """
            n_stack = max(1, len(self._held_blocks)) if stack_count is None else max(1, int(stack_count))
            body_box = compute_dynamic_body_box(lift_m, prev_lift_m=prev_lift_m, min_leg_m=self._min_leg_m)
            block_box = (
                compute_dynamic_block_box(
                    lift_m,
                    self._attach_dz_body,
                    prev_lift_m=prev_lift_m,
                    stack_count=n_stack,
                    attach_dx_body=self._attach_dx_body,
                    attach_dy_body=self._attach_dy_body,
                )
                if carrying else None
            )

            def _mk_arr_param(pname: str, vals: list[float]) -> Parameter:
                p = Parameter()
                p.name = pname
                p.value = ParameterValue(
                    type=ParameterType.PARAMETER_DOUBLE_ARRAY,
                    double_array_value=vals,
                )
                return p

            def _mk_bool_param(pname: str, val: bool) -> Parameter:
                p = Parameter()
                p.name = pname
                p.value = ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=bool(val))
                return p

            if self._lio_param_cli.service_is_ready():
                req_lio = SetParameters.Request()
                if carrying:
                    params_lio = [_mk_arr_param('envelope.body_box', body_box)]
                    if block_box is not None:
                        params_lio.append(_mk_arr_param('envelope.block_box', block_box))
                    params_lio.append(_mk_bool_param('envelope.carrying_block', True))
                else:
                    params_lio = [
                        _mk_bool_param('envelope.carrying_block', False),
                        _mk_arr_param('envelope.body_box', body_box),
                    ]
                req_lio.parameters = params_lio
                self._lio_param_cli.call_async(req_lio)

            if self._cloud_param_cli.service_is_ready():
                req_cf = SetParameters.Request()
                if carrying:
                    params_cf = [_mk_arr_param('body_box', body_box)]
                    if block_box is not None:
                        params_cf.append(_mk_arr_param('block_box', block_box))
                    params_cf.append(_mk_bool_param('carrying_block', True))
                else:
                    params_cf = [
                        _mk_bool_param('carrying_block', False),
                        _mk_arr_param('body_box', body_box),
                    ]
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
                    target_raise = clamp(float(req.get('lift_m', LIFT_STOW_M)), CHASSIS_LIFT_MIN_M, CHASSIS_LIFT_MAX_M)
                    self._set_chassis_raise(target_raise)
                    self._sleep_spin(0.35)
                    self._send_response(req_id, True, '夹爪与四柱已复位')
                else:
                    self._send_response(req_id, False, f'未知动作：{action}')
            except Exception as exc:
                self.get_logger().error(f'抓取仿真动作 {action} 异常：{exc}')
                self._send_response(req_id, False, f'执行异常：{exc}')
            finally:
                self._desired_attach.clear()
                self._busy = False
                self._on_state_timer()

        def _handle_lift(self, req_id: str, req: dict[str, Any]) -> None:
            """经四柱同步抬升或降回底盘高度（固连夹爪随底盘越过 L2 台沿或下层石塔）。"""
            if self._robot_pose is None:
                self._send_response(req_id, False, '尚未收到底盘真值位姿')
                return
            n_held = max(1, len(self._held_blocks))
            surf_z = self._surface_z()
            explicit_support = (
                float(req['support_top_z'])
                if 'support_top_z' in req and req['support_top_z'] is not None
                else None
            )
            if ('layer' in req and req['layer'] is not None) or explicit_support is not None:
                layer = max(1, int(req.get('layer', 1)))
                clearance_m = float(req.get('clearance_m', 0.04))
                effective_support = (
                    explicit_support + (layer - 1) * BLOCK_SIZE_M
                    if explicit_support is not None else None
                )
                target_raise = compute_place_lift_m(
                    robot_z=surf_z,
                    layer=layer,
                    clearance_m=clearance_m,
                    attach_dz_body=self._attach_dz_body if self._held_blocks else 0.0,
                    support_top_z=effective_support,
                    stack_count=n_held,
                )
            else:
                target_raise = clamp(float(req.get('lift_m', LIFT_STOW_M)), CHASSIS_LIFT_MIN_M, CHASSIS_LIFT_MAX_M)
            actual_raise = self._set_chassis_raise(target_raise)
            audit = {
                'target_lift_m': round(actual_raise, 4),
                'chassis_raise_m': round(actual_raise, 4),
                'held_block': self._held_blocks[0] if self._held_blocks else '',
                'held_blocks': list(self._held_blocks),
            }
            if self._held_blocks and self._held_blocks[0] in self._block_poses:
                bp = self._block_poses[self._held_blocks[0]]
                audit['block_bottom_clearance_m'] = round(bp.z - BLOCK_SIZE_M * 0.5 - surf_z, 4)
            self.get_logger().info(f'四柱抬升底盘到位：raise={actual_raise:+.3f} m，持石={self._held_blocks or "空"}')
            self._send_response(req_id, True, f'底盘四柱已调至 {actual_raise:+.3f} m', audit)

        def _handle_grab(self, req_id: str, req: dict[str, Any]) -> None:
            if self._held_blocks:
                self._send_response(req_id, False, f'当前已持握 {self._held_blocks}，不能重复抓取')
                return
            if self._robot_pose is None:
                self._send_response(req_id, False, '尚未收到底盘真值位姿')
                return

            raw_blocks = req.get('blocks')
            if isinstance(raw_blocks, list):
                preferred_list = [str(b).strip() for b in raw_blocks if str(b).strip()]
            else:
                preferred_single = str(req.get('block', '')).strip()
                preferred_list = [preferred_single] if preferred_single else []
            stack_count = max(1, int(req.get('stack_count', len(preferred_list) or 1)), len(preferred_list))
            tol_xy = float(req.get('tol_xy_m', 0.14))
            tol_yaw = float(req.get('tol_yaw_deg', 22.0))
            default_cruise = LIFT_CRUISE_DUAL_M if stack_count >= 2 else LIFT_CRUISE_BLOCK_M
            raw_cruise = float(req.get('cruise_lift_m', default_cruise))
            # 仅对历史旧虚拟夹爪负值（如 -0.085 m）做兼容映射；0.0 m 保持真正零抬升不抬底盘
            cruise_lift = LIFT_LEGACY_NEG_CRUISE_M if raw_cruise < 0.0 else clamp(raw_cruise, CHASSIS_LIFT_MIN_M, CHASSIS_LIFT_MAX_M)

            surf_z = self._surface_z()
            ground_robot_pose = Pose3D(
                self._robot_pose.x, self._robot_pose.y, surf_z,
                self._robot_pose.qx, self._robot_pose.qy, self._robot_pose.qz, self._robot_pose.qw,
            )
            chk = select_graspable_stack(
                ground_robot_pose, self._block_poses,
                preferred_blocks=preferred_list,
                stack_count=stack_count,
                tol_xy_m=tol_xy, tol_yaw_deg=tol_yaw,
            )
            if not chk.ok:
                self._send_response(req_id, False, chk.reason, {'grasp_check': chk.__dict__})
                return

            targets = list(chk.block_names) if chk.block_names else [chk.block_name]
            # 1. 张开双指并按需调至抓取高度（台面单/双块均返回 0.0 m，四柱不动直接夹持）
            self._target_finger = FINGER_OPEN_M
            self._set_chassis_raise(chk.recommended_lift_m)
            self._sleep_spin(0.35)

            # 2. 闭合双指贴合地石两侧（双块时跨夹上下两块交界处）
            self._target_finger = FINGER_CLOSE_M
            self._sleep_spin(0.6)

            # 3. 逐块触发 DetachableJoint 同步锁附（全部加入 _desired_attach 防止回调误解绑）
            self._desired_attach = set(targets)
            attached_ok: list[str] = []
            for tname in targets:
                if not self._wait_attach_state(tname, 'attached', timeout_sec=2.5):
                    # 任一块吸附失败则安全回滚释放已吸附块
                    self._desired_attach.clear()
                    for prev_b in attached_ok:
                        self._wait_attach_state(prev_b, 'detached', timeout_sec=1.5)
                    self._target_finger = FINGER_OPEN_M
                    self._set_chassis_raise(LIFT_STOW_M)
                    self._sync_envelope_boxes(False, LIFT_STOW_M)
                    self._send_response(
                        req_id, False, f'DetachableJoint 吸附 {tname} 超时', {'grasp_check': chk.__dict__},
                    )
                    return
                attached_ok.append(tname)

            self._held_blocks = list(targets)
            # 记录吸附瞬间整叠垂直中点相对固连夹爪中心的局部 XYZ 偏置（随底盘整体运动恒定不变）
            b_lo = self._block_poses[targets[0]]
            b_hi = self._block_poses[targets[-1]]
            mid_pt = (0.5 * (b_lo.x + b_hi.x), 0.5 * (b_lo.y + b_hi.y), 0.5 * (b_lo.z + b_hi.z))
            bx_body, by_body, bz_body = world_point_in_robot_body(self._robot_pose, mid_pt)
            self._attach_dx_body = bx_body - CLAW_GRASP_OFFSET_BODY[0]
            self._attach_dy_body = by_body - CLAW_GRASP_OFFSET_BODY[1]
            self._attach_dz_body = bz_body - CLAW_GRASP_OFFSET_BODY[2]

            # 4. 吸附瞬间立即联动抱石包络盒，再经四柱抬升底盘至巡航离地高度
            self._sync_envelope_boxes(True, max(cruise_lift, chk.recommended_lift_m))
            self._set_chassis_raise(cruise_lift)

            lo_after = self._block_poses[targets[0]]
            hi_after = self._block_poses[targets[-1]]
            audit = {
                'block': targets[0],
                'blocks': list(targets),
                'stack_count': len(targets),
                'chassis_raise_m': round(cruise_lift, 4),
                'grasp_check': chk.__dict__,
                'lifted_block_xyz': [round(lo_after.x, 4), round(lo_after.y, 4), round(lo_after.z, 4)],
                'lifted_top_z_m': round(hi_after.z + BLOCK_SIZE_M * 0.5, 4),
                'lifted_clearance_m': round(lo_after.z - BLOCK_SIZE_M * 0.5 - surf_z, 4),
                'envelope_body_box': compute_dynamic_body_box(cruise_lift, min_leg_m=self._min_leg_m),
                'envelope_block_box': compute_dynamic_block_box(
                    cruise_lift,
                    self._attach_dz_body,
                    stack_count=len(targets),
                    attach_dx_body=self._attach_dx_body,
                    attach_dy_body=self._attach_dy_body,
                ),
            }
            self.get_logger().info(
                f'抓取成功：{targets}（叠数={len(targets)}，平面偏置 {chk.xy_err_m * 100:.1f} cm，'
                f'底面离地 {audit["lifted_clearance_m"] * 100:.1f} cm，顶高 {audit["lifted_top_z_m"]:.3f} m）'
            )
            self._send_response(req_id, True, f'已抓起 {",".join(targets)}', audit)

        def _handle_place(self, req_id: str, req: dict[str, Any]) -> None:
            if not self._held_blocks:
                self._send_response(req_id, False, '当前未持握任何地石，无法执行放置')
                return
            if self._robot_pose is None:
                self._send_response(req_id, False, '尚未收到底盘真值位姿')
                return

            targets = list(self._held_blocks)
            n_stack = len(targets)
            layer = int(req.get('layer', 1))
            clearance_m = float(req.get('clearance_m', 0.025))
            auto_stack = bool(req.get('auto_stack', True))
            expected_xy = None
            if 'target_x' in req and 'target_y' in req:
                expected_xy = (float(req['target_x']), float(req['target_y']))

            # 探测落点下方支承面高度：支持显式 support_top_z、下方已建石块自动叠塔、以及车在 L1 跨层放置到 L2 (0.900 m)
            surf_z = self._surface_z()
            claw_xy = compute_claw_world_center(self._robot_pose)[:2]
            probe_xy = expected_xy if expected_xy is not None else claw_xy
            explicit_support = (
                float(req['support_top_z'])
                if 'support_top_z' in req and req['support_top_z'] is not None
                else None
            )
            if explicit_support is not None:
                base_layer_top = explicit_support + (max(1, layer) - 1) * BLOCK_SIZE_M
                if auto_stack and layer >= 2:
                    block_top = find_support_top_z(probe_xy, self._block_poses, exclude_blocks=set(targets))
                    support_top = max(block_top, explicit_support) if block_top is not None else base_layer_top
                else:
                    support_top = base_layer_top
            else:
                block_top = (
                    find_support_top_z(probe_xy, self._block_poses, exclude_blocks=set(targets))
                    if auto_stack else None
                )
                surface_at_target = infer_field_surface_z(probe_xy[0], probe_xy[1], surf_z)
                if block_top is not None:
                    support_top = max(block_top, surface_at_target)
                elif layer == 1 and abs(surface_at_target - surf_z) > 0.05:
                    support_top = surface_at_target
                else:
                    support_top = None
            place_raise = compute_place_lift_m(
                robot_z=surf_z,
                layer=layer,
                clearance_m=clearance_m,
                attach_dz_body=self._attach_dz_body,
                support_top_z=support_top,
                stack_count=n_stack,
            )

            # 1. 经四柱平滑升降底盘至目标层落放高度
            self._set_chassis_raise(place_raise)

            # 2. 同步向全部持握地石发送 detach（同时松手让双块整体自由下落 2.5 cm 坐稳，防上下错动）
            self._desired_attach.clear()
            self._held_blocks = []
            for tname in targets:
                self._detach_pubs[tname].publish(Empty())
            deadline = time.monotonic() + 2.5
            next_pub = time.monotonic() + 0.25
            while time.monotonic() < deadline and rclpy.ok():
                if all(self._block_attached.get(t) == 'detached' for t in targets):
                    break
                if time.monotonic() >= next_pub:
                    for tname in targets:
                        if self._block_attached.get(tname) != 'detached':
                            self._detach_pubs[tname].publish(Empty())
                    next_pub = time.monotonic() + 0.25
                self._publish_claw_cmds()
                rclpy.spin_once(self, timeout_sec=0.04)
            still_attached = [t for t in targets if self._block_attached.get(t) != 'detached']
            if still_attached:
                self._held_blocks = list(still_attached)
                self._send_response(req_id, False, f'DetachableJoint 释放 {still_attached} 超时')
                return

            # 3. 张开夹指等待落稳后关闭抱石包络盒（保持当前底盘高度，方便张爪水平直退脱离石塔后再降腿）
            self._target_finger = FINGER_OPEN_M
            self._sleep_spin(0.95 if n_stack >= 2 else 0.85)
            self._attach_dx_body = 0.0
            self._attach_dy_body = 0.0
            self._attach_dz_body = 0.0
            self._sync_envelope_boxes(False, place_raise)

            # 4. 逐块审计落稳倾角、层高与 500 mm 绿框四顶角得分余量
            settled_list: list[dict[str, Any]] = []
            failed_reasons: list[str] = []
            worst_margin: float | None = None
            all_inside_green: bool | None = None
            base_check_z = support_top if support_top is not None else surf_z
            for idx_b, tname in enumerate(targets):
                st = evaluate_block_settled(
                    self._block_poses[tname],
                    expected_xy=expected_xy,
                    min_center_z=base_check_z + 0.10 + idx_b * (BLOCK_SIZE_M - 0.05),
                )
                entry = {'block': tname, 'layer': layer + idx_b, **st.__dict__}
                settled_list.append(entry)
                if not st.ok:
                    failed_reasons.append(f'{tname}(L{layer + idx_b}): {st.reason}')
                if st.inside_green_box is not None:
                    all_inside_green = st.inside_green_box if all_inside_green is None else (all_inside_green and st.inside_green_box)
                if st.green_box_margin_cm is not None:
                    worst_margin = st.green_box_margin_cm if worst_margin is None else min(worst_margin, st.green_box_margin_cm)

            # 汇总视图保持与既有单块 audit['settled'] 字段完全兼容（顶高取最高块、绿框余量取最严块）
            summary_settled = dict(settled_list[0])
            summary_settled['top_z_m'] = max(item['top_z_m'] for item in settled_list)
            summary_settled['tilt_deg'] = max(item['tilt_deg'] for item in settled_list)
            if all_inside_green is not None:
                summary_settled['inside_green_box'] = all_inside_green
            if worst_margin is not None:
                summary_settled['green_box_margin_cm'] = worst_margin
            summary_settled['ok'] = len(failed_reasons) == 0
            summary_settled['reason'] = 'ok' if not failed_reasons else '；'.join(failed_reasons)

            audit = {
                'block': targets[0],
                'blocks': list(targets),
                'stack_count': n_stack,
                'layer': layer,
                'top_layer': layer + n_stack - 1,
                'support_top_z_m': round(support_top, 4) if support_top is not None else None,
                'place_lift_m': round(place_raise, 4),
                'chassis_raise_m': round(place_raise, 4),
                'settled': summary_settled,
                'settled_blocks': settled_list,
            }
            if failed_reasons:
                msg_err = '；'.join(failed_reasons)
                self.get_logger().warning(f'落放审计告警：{targets} -> {msg_err}')
                self._send_response(req_id, False, msg_err, audit)
                return
            self.get_logger().info(
                f'落放成功：{targets}（第 {layer}~{layer + n_stack - 1} 层，顶高={summary_settled["top_z_m"]:.3f} m，'
                f'最大倾角={summary_settled["tilt_deg"]:.2f}°，绿框最严余量={worst_margin} cm）'
            )
            self._send_response(req_id, True, f'已落放 {",".join(targets)}', audit)

        def _deliver_single_block(self, target: str, x: float, y: float, z: float, yaw_deg: float, color_override: str = '') -> dict[str, Any]:
            """在 Gazebo 中生成或重定位单块地石，并完成解绑与重力落稳。"""
            yaw = math.radians(yaw_deg)
            qz = math.sin(yaw * 0.5)
            qw = math.cos(yaw * 0.5)

            if target not in self._spawned_blocks:
                color = str(color_override or self._block_specs.get(target, {}).get('color', 'red'))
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
                    raise RuntimeError(
                        f'动态生成地石 {target} 失败：rc={proc.returncode} out={proc.stdout.strip()} err={proc.stderr.strip()}'
                    )
                self._spawned_blocks.add(target)
                detached = self._wait_attach_state(target, 'detached', timeout_sec=3.0)
                if not detached:
                    raise RuntimeError(f'动态生成地石 {target} 后解绑超时')
                deadline = time.monotonic() + 3.0
                while target not in self._block_poses and time.monotonic() < deadline and rclpy.ok():
                    self._publish_claw_cmds()
                    rclpy.spin_once(self, timeout_sec=0.04)
                self._sleep_spin(0.55)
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
                    raise RuntimeError(
                        f'递送地石 {target} 调用 set_pose 失败：rc={proc.returncode} out={proc.stdout.strip()} err={proc.stderr.strip()}'
                    )
                self._sleep_spin(0.55)
                mode = 'set_pose'

            p = self._block_poses.get(target)
            return {
                'block': target,
                'mode': mode,
                'target_xyz': [round(x, 4), round(y, 4), round(z, 4)],
                'actual_xyz': [round(p.x, 4), round(p.y, 4), round(p.z, 4)] if p is not None else None,
            }

        def _handle_deliver(self, req_id: str, req: dict[str, Any]) -> None:
            """模拟 R1 递送单块或上下紧叠多块地石至交接区（下块落稳后紧贴顶面生成上块）。"""
            raw_blocks = req.get('blocks')
            if isinstance(raw_blocks, list) and raw_blocks:
                targets = [str(b).strip() for b in raw_blocks if str(b).strip()]
            else:
                one = str(req.get('block', '')).strip()
                targets = [one] if one else []
            if not targets:
                self._send_response(req_id, False, '缺少待递送地石名称')
                return
            for t in targets:
                if t not in self._block_names:
                    self._send_response(req_id, False, f'未知待递送地石：{t}')
                    return
                if t in self._held_blocks:
                    self._send_response(req_id, False, f'地石 {t} 当前正被 R2 持握，不能递送')
                    return

            x = float(req['x'])
            y = float(req['y'])
            base_z = float(req.get('z', 0.78))
            yaw_deg = float(req.get('yaw_deg', 0.0))
            stack_gap = float(req.get('stack_gap_m', DUAL_STACK_GAP_M))
            color_ov = str(req.get('color', ''))

            delivered: list[dict[str, Any]] = []
            cur_z = base_z
            for idx_b, tname in enumerate(targets):
                if idx_b > 0:
                    prev_pose = self._block_poses.get(targets[idx_b - 1])
                    if prev_pose is not None:
                        cur_z = prev_pose.z + BLOCK_SIZE_M + stack_gap
                    else:
                        cur_z = base_z + idx_b * (BLOCK_SIZE_M + stack_gap)
                rec = self._deliver_single_block(tname, x, y, cur_z, yaw_deg, color_override=color_ov)
                delivered.append(rec)

            # 整叠落稳后再做一次短暂沉降等待，确保两块完全贴紧无晃动
            self._sleep_spin(0.35)
            for rec in delivered:
                p = self._block_poses.get(rec['block'])
                if p is not None:
                    rec['actual_xyz'] = [round(p.x, 4), round(p.y, 4), round(p.z, 4)]

            audit = {
                'block': targets[0],
                'blocks': list(targets),
                'stack_count': len(targets),
                'mode': delivered[0]['mode'],
                'target_xyz': delivered[0]['target_xyz'],
                'actual_xyz': delivered[0]['actual_xyz'],
                'delivered': delivered,
            }
            self.get_logger().info(
                f'模拟 R1 递送地石完成（叠数={len(targets)}）：'
                + ', '.join(f'{r["block"]}@{r["actual_xyz"]}' for r in delivered)
            )
            self._send_response(req_id, True, f'已递送 {",".join(targets)} 至交接区', audit)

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
