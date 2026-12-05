"""R2 轻量监控核心：无 ROS 依赖的状态统计、跨链路死锁诊断、话题目录与终端回显服务。"""
import array
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import os
from pathlib import Path
import platform
import shutil
import threading
import time
from urllib.parse import parse_qs, urlparse

# 与 r2_msgs/msg/McuState.msg 枚举数值严格保持一致，避免核心层强绑 rosidl 编译产物。
TEAM_UNKNOWN = 0
TEAM_RED = 1
TEAM_BLUE = 2

ACTION_IDLE = 0
ACTION_RUNNING = 1
ACTION_SUCCEEDED = 2
ACTION_CANCELED = 3
ACTION_FAILED = 4

MODE_STOP = 0
MODE_NAV = 1
MODE_ALIGN = 2
MODE_MANUAL = 3

TEAM_NAMES = {TEAM_UNKNOWN: 'UNKNOWN', TEAM_RED: 'RED', TEAM_BLUE: 'BLUE'}
ACTION_NAMES = {
    ACTION_IDLE: 'IDLE',
    ACTION_RUNNING: 'RUNNING',
    ACTION_SUCCEEDED: 'SUCCEEDED',
    ACTION_CANCELED: 'CANCELED',
    ACTION_FAILED: 'FAILED',
}
MODE_NAMES = {
    MODE_STOP: 'STOP',
    MODE_NAV: 'NAV',
    MODE_ALIGN: 'ALIGN',
    MODE_MANUAL: 'MANUAL',
}


def quat_to_yaw(qx: float, qy: float, qz: float, qw: float) -> float:
    """将四元数转换为绕 Z 轴偏航角 yaw，单位 rad，逆时针为正。"""
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


def yaw_to_quat(yaw: float) -> tuple[float, float, float, float]:
    """将平面偏航角 yaw (rad) 转换为纯绕 Z 轴旋转的四元数 (x, y, z, w)。"""
    half = 0.5 * float(yaw)
    return 0.0, 0.0, round(math.sin(half), 6), round(math.cos(half), 6)


def wrap_angle(angle_rad: float) -> float:
    """将角度归一化至 (-pi, pi] 区间，单位 rad。"""
    return math.atan2(math.sin(angle_rad), math.cos(angle_rad))


def _format_scalar(val) -> str:
    if isinstance(val, bool):
        return 'true' if val else 'false'
    if isinstance(val, int):
        return str(val)
    if isinstance(val, float):
        if math.isnan(val):
            return '.nan'
        if math.isinf(val):
            return '.inf' if val > 0 else '-.inf'
        # 消除常见双精度尾数毛刺，保持像 ros2 topic echo 一样干净易读
        cleaned = round(val, 6)
        if cleaned == 0.0:
            cleaned = 0.0
        return f'{cleaned:g}' if abs(cleaned) >= 1e4 else str(cleaned)
    if val is None:
        return 'null'
    text = str(val)
    if len(text) > 240:
        text = text[:240] + f'... (共 {len(val)} 字符)'
    if text == '' or any(ch in text for ch in (':', '#', '\n', '\r', '\t')) or text.strip() != text:
        escaped = text.replace('\\', '\\\\').replace('"', '\\"').replace('\n', '\\n')
        return f'"{escaped}"'
    return text


def _is_ros_msg(obj) -> bool:
    return hasattr(obj, 'get_fields_and_field_types') and callable(obj.get_fields_and_field_types)


def _extract_mapping(obj) -> list[tuple[str, object]] | None:
    if isinstance(obj, dict):
        return list(obj.items())
    if _is_ros_msg(obj):
        return [(field, getattr(obj, field)) for field in obj.get_fields_and_field_types().keys()]
    return None


def format_msg_yaml(obj, max_items: int = 8, _indent: int = 0, _depth: int = 0) -> str:
    """将任意 ROS 2 消息对象或嵌套字典格式化为 ros2 topic echo 风格的 YAML 文本，自动折叠长数组。"""
    pad = '  ' * _indent
    limit = max(2, min(64, int(max_items)))
    if _depth > 10:
        return f'{pad}# ... (嵌套层级过深，已省略)'

    pairs = _extract_mapping(obj)
    if pairs is not None:
        if not pairs:
            return f'{pad}{{}}'
        lines = []
        for key, value in pairs:
            sub_pairs = _extract_mapping(value)
            if sub_pairs is not None:
                if not sub_pairs:
                    lines.append(f'{pad}{key}: {{}}')
                else:
                    lines.append(f'{pad}{key}:')
                    lines.append(format_msg_yaml(value, limit, _indent + 1, _depth + 1))
            elif isinstance(value, (bytes, bytearray, memoryview, array.array)) or (
                hasattr(value, 'tolist') and hasattr(value, 'shape')
            ):
                seq = value.tolist() if hasattr(value, 'tolist') else list(value)
                total = len(seq)
                shown = [_format_scalar(v) for v in seq[:limit]]
                suffix = f', ... # 共 {total} 项，已截断' if total > limit else ''
                lines.append(f'{pad}{key}: [{", ".join(shown)}{suffix}]')
            elif isinstance(value, (list, tuple)):
                total = len(value)
                if total == 0:
                    lines.append(f'{pad}{key}: []')
                elif all(_extract_mapping(item) is None and not isinstance(item, (list, tuple))
                         for item in value[:limit]):
                    shown = [_format_scalar(v) for v in value[:limit]]
                    suffix = f', ... # 共 {total} 项，已截断' if total > limit else ''
                    lines.append(f'{pad}{key}: [{", ".join(shown)}{suffix}]')
                else:
                    lines.append(f'{pad}{key}:')
                    struct_limit = min(limit, 5)
                    for item in value[:struct_limit]:
                        item_yaml = format_msg_yaml(item, limit, _indent + 2, _depth + 1)
                        stripped = item_yaml.lstrip(' ')
                        first_nl = stripped.find('\n')
                        if first_nl == -1:
                            lines.append(f'{pad}  - {stripped}')
                        else:
                            lines.append(f'{pad}  - {stripped[:first_nl]}')
                            lines.append(stripped[first_nl + 1:])
                    if total > struct_limit:
                        lines.append(f'{pad}  # ... (其余 {total - struct_limit} 项结构体已折叠)')
            else:
                lines.append(f'{pad}{key}: {_format_scalar(value)}')
        return '\n'.join(lines)

    return f'{pad}{_format_scalar(obj)}'


class TopicEchoHub:
    """线程安全的按需话题监听中心：仅在有前端连接时激活目标话题，支持测量真实 Hz、带宽与按需节流。"""

    def __init__(self, clock=time.monotonic):
        self._clock = clock
        self._cond = threading.Condition()
        self._Watchers: dict[str, dict[int, dict]] = {}  # topic -> {watcher_id: {...}}
        self._client_watchers: dict[str, tuple[str, int]] = {}  # client_id -> (topic, watcher_id)
        self._next_watcher_id = 1
        self._trackers: dict[str, TopicTracker] = {}
        self._frames: dict[str, dict] = {}  # topic -> {'seq': int, 'yaml': str, 'bytes': int, ...}
        self._last_decode_mono: dict[str, float] = {}

    def _unregister_locked(self, clean_topic: str, watcher_id: int):
        bucket = self._Watchers.get(clean_topic)
        if bucket is not None:
            info = bucket.pop(watcher_id, None)
            if info is not None:
                cid = info.get('client_id')
                if cid and self._client_watchers.get(cid) == (clean_topic, watcher_id):
                    self._client_watchers.pop(cid, None)
            if not bucket:
                self._Watchers.pop(clean_topic, None)
                self._trackers.pop(clean_topic, None)
                self._frames.pop(clean_topic, None)
                self._last_decode_mono.pop(clean_topic, None)

    def register_watcher(self, topic: str, max_hz: float = 5.0, max_items: int = 8,
                         client_id: str | None = None) -> int:
        clean_topic = str(topic).strip()
        clean_client = str(client_id).strip() if client_id else ''
        clamped_hz = max(0.5, min(20.0, float(max_hz)))
        clamped_items = max(2, min(64, int(max_items)))
        with self._cond:
            # 同一前端标签页切换话题时，立即淘汰其旧 watcher 并唤醒旧 SSE 线程秒退，防止占满浏览器连接池
            if clean_client and clean_client in self._client_watchers:
                old_topic, old_wid = self._client_watchers.pop(clean_client)
                self._unregister_locked(old_topic, old_wid)
            wid = self._next_watcher_id
            self._next_watcher_id += 1
            bucket = self._Watchers.setdefault(clean_topic, {})
            bucket[wid] = {
                'max_hz': clamped_hz,
                'max_items': clamped_items,
                'client_id': clean_client or None,
            }
            if clean_client:
                self._client_watchers[clean_client] = (clean_topic, wid)
            if clean_topic not in self._trackers:
                self._trackers[clean_topic] = TopicTracker(
                    expected_hz=0.0, stale_ms=1500, window_sec=2.0, clock=self._clock)
            self._cond.notify_all()
            return wid

    def unregister_watcher(self, topic: str, watcher_id: int):
        clean_topic = str(topic).strip()
        with self._cond:
            self._unregister_locked(clean_topic, watcher_id)
            self._cond.notify_all()

    def is_watcher_active(self, topic: str, watcher_id: int) -> bool:
        clean_topic = str(topic).strip()
        with self._cond:
            bucket = self._Watchers.get(clean_topic)
            return bucket is not None and watcher_id in bucket

    def active_topics(self) -> dict[str, dict]:
        """返回当前有活跃前端监听的话题及其聚合采样需求（供 ROS 主线程创建/销毁订阅）。"""
        with self._cond:
            result = {}
            for topic, bucket in self._Watchers.items():
                if not bucket:
                    continue
                max_hz = max(cfg['max_hz'] for cfg in bucket.values())
                max_items = max(cfg['max_items'] for cfg in bucket.values())
                result[topic] = {
                    'max_hz': max_hz,
                    'max_items': max_items,
                    'watchers': len(bucket),
                }
            return result

    def should_decode_now(self, topic: str, raw_size_bytes: int,
                          now: float | None = None) -> tuple[bool, int]:
        """在收到原始字节包时先轻量记一次频率；仅当到达抽样间隔时返回 True 执行反序列化。"""
        current = self._clock() if now is None else float(now)
        with self._cond:
            bucket = self._Watchers.get(topic)
            if not bucket:
                return False, 8
            tracker = self._trackers.get(topic)
            if tracker is not None:
                tracker.tick(current)
            max_hz = max(cfg['max_hz'] for cfg in bucket.values())
            max_items = max(cfg['max_items'] for cfg in bucket.values())
            min_interval = 1.0 / max_hz
            last_t = self._last_decode_mono.get(topic, -999.0)
            if (current - last_t) < min_interval * 0.92:
                # 更新最新字节大小但不做重型反序列化
                if topic in self._frames:
                    self._frames[topic]['bytes'] = int(raw_size_bytes)
                return False, max_items
            self._last_decode_mono[topic] = current
            return True, max_items

    def publish_formatted(self, topic: str, msg_type: str, yaml_text: str,
                          raw_size_bytes: int = 0, record_tick: bool = False,
                          now: float | None = None):
        """推送已格式化好的单帧 YAML 文本并唤醒等待中的 SSE 客户端。"""
        current = self._clock() if now is None else float(now)
        with self._cond:
            if topic not in self._Watchers:
                return
            tracker = self._trackers.get(topic)
            if record_tick and tracker is not None:
                tracker.tick(current)
            stats = tracker.stats(current) if tracker is not None else {'hz': 0.0, 'count': 1}
            prev_seq = self._frames[topic]['seq'] if topic in self._frames else 0
            self._frames[topic] = {
                'seq': prev_seq + 1,
                'topic': topic,
                'type': msg_type,
                'time': time.strftime('%H:%M:%S'),
                'hz': stats['hz'],
                'total_msgs': stats['count'],
                'bytes': int(raw_size_bytes),
                'yaml': yaml_text,
            }
            self._cond.notify_all()

    def wait_next_frame(self, topic: str, last_seq: int, timeout: float = 0.3,
                        stop_event: threading.Event | None = None,
                        watcher_id: int | None = None) -> dict | None:
        deadline = self._clock() + max(0.05, float(timeout))
        with self._cond:
            while True:
                if stop_event is not None and stop_event.is_set():
                    return None
                if watcher_id is not None:
                    bucket = self._Watchers.get(topic)
                    if bucket is None or watcher_id not in bucket:
                        return None
                frame = self._frames.get(topic)
                if frame is not None and frame['seq'] > last_seq:
                    return dict(frame)
                remaining = deadline - self._clock()
                if remaining <= 0.0:
                    return None
                self._cond.wait(timeout=min(0.1, remaining))


class TopicTracker:
    """使用单调时钟统计话题实时频率(Hz)与断流时长(ms)，不受仿真 /clock 暂停影响。"""

    def __init__(self, expected_hz: float = 0.0, stale_ms: int = 500,
                 window_sec: float = 2.0, clock=time.monotonic):
        self.expected_hz = float(expected_hz)
        self.stale_ms = int(stale_ms)
        self.window_sec = float(window_sec)
        self._clock = clock
        self._stamps = deque()
        self.last_mono: float | None = None
        self.total_count = 0

    def tick(self, now: float | None = None):
        stamp = self._clock() if now is None else float(now)
        self.last_mono = stamp
        self.total_count += 1
        self._stamps.append(stamp)
        self._prune(stamp)

    def _prune(self, now: float):
        cutoff = now - self.window_sec
        while self._stamps and self._stamps[0] < cutoff:
            self._stamps.popleft()

    def stats(self, now: float | None = None) -> dict:
        current = self._clock() if now is None else float(now)
        if self.last_mono is None:
            return {
                'hz': 0.0,
                'age_ms': None,
                'count': 0,
                'status': 'idle',
            }
        self._prune(current)
        age_ms = max(0, round((current - self.last_mono) * 1000.0))
        hz = round(len(self._stamps) / self.window_sec, 1)
        if age_ms > self.stale_ms:
            status = 'stale'
        elif self.expected_hz > 0.0 and hz < self.expected_hz * 0.6 and self.total_count >= 5:
            status = 'warn'
        else:
            status = 'ok'
        return {
            'hz': hz,
            'age_ms': age_ms,
            'count': self.total_count,
            'status': status,
        }


class LioAlignmentTracker:
    """按时间戳插值配对局部里程计与仿真真值，输出首帧对齐后的场地坐标与定位误差。"""

    def __init__(self):
        self.reset()

    def reset(self):
        self.truth = deque(maxlen=50)
        self.pending = deque(maxlen=50)
        self.anchors = None
        self.count = 0
        self.square_total = 0.0
        self.latest_metrics: dict | None = None
        self.latest_aligned_pose: dict | None = None

    def add_estimate(self, stamp_sec: float, pose_xyzyaw: tuple[float, float, float, float]):
        if not all(math.isfinite(v) for v in (stamp_sec, *pose_xyzyaw)):
            return
        self.pending.append((float(stamp_sec), tuple(float(v) for v in pose_xyzyaw)))
        self._compare_ready()

    def add_truth(self, stamp_sec: float, pose_xyzyaw: tuple[float, float, float, float]):
        if not all(math.isfinite(v) for v in (stamp_sec, *pose_xyzyaw)):
            return
        stamp = float(stamp_sec)
        pose = tuple(float(v) for v in pose_xyzyaw)
        # 仿真重置后时钟回退，清空旧锚点与累计误差重新对齐。
        if self.truth and stamp < self.truth[-1][0]:
            self.reset()
        if not self.truth or stamp > self.truth[-1][0]:
            self.truth.append((stamp, pose))
        self._compare_ready()

    def _compare_ready(self):
        if len(self.truth) < 2:
            return
        truth_list = list(self.truth)
        while self.pending and self.pending[0][0] <= truth_list[-1][0]:
            stamp, estimated = self.pending.popleft()
            for (before, a), (after, b) in zip(truth_list, truth_list[1:]):
                if before <= stamp <= after and (after - before) <= 0.15:
                    span = after - before
                    fraction = 0.0 if span <= 1e-9 else (stamp - before) / span
                    yaw_change = wrap_angle(b[3] - a[3])
                    interp = (
                        a[0] + fraction * (b[0] - a[0]),
                        a[1] + fraction * (b[1] - a[1]),
                        a[2] + fraction * (b[2] - a[2]),
                        wrap_angle(a[3] + fraction * yaw_change),
                    )
                    self._compare_pair(estimated, interp)
                    break

    def _compare_pair(self, measured: tuple[float, float, float, float],
                      reference: tuple[float, float, float, float]):
        if self.anchors is None:
            self.anchors = (measured, reference)
            self.latest_aligned_pose = {
                'x': round(reference[0], 3),
                'y': round(reference[1], 3),
                'z': round(reference[2], 3),
                'yaw': round(reference[3], 4),
            }
            return

        est_start, true_start = self.anchors
        heading = true_start[3] - est_start[3]
        dx = measured[0] - est_start[0]
        dy = measured[1] - est_start[1]
        dz = measured[2] - est_start[2]
        aligned_x = true_start[0] + math.cos(heading) * dx - math.sin(heading) * dy
        aligned_y = true_start[1] + math.sin(heading) * dx + math.cos(heading) * dy
        aligned_z = true_start[2] + dz
        aligned_yaw = wrap_angle(measured[3] + heading)

        xy_err = math.hypot(aligned_x - reference[0], aligned_y - reference[1])
        z_err = aligned_z - reference[2]
        yaw_err_deg = abs(math.degrees(wrap_angle(aligned_yaw - reference[3])))

        self.count += 1
        self.square_total += xy_err ** 2 + z_err ** 2
        rmse_3d = math.sqrt(self.square_total / self.count)

        self.latest_aligned_pose = {
            'x': round(aligned_x, 3),
            'y': round(aligned_y, 3),
            'z': round(aligned_z, 3),
            'yaw': round(aligned_yaw, 4),
        }
        self.latest_metrics = {
            'xy_err_m': round(xy_err, 4),
            'z_err_m': round(z_err, 4),
            'yaw_err_deg': round(yaw_err_deg, 2),
            'rmse_3d_m': round(rmse_3d, 4),
            'samples': self.count,
        }


def read_host_metrics(disk_path: str = '/') -> dict:
    """零外部依赖读取上位机系统负载、内存、温度和磁盘可用容量。"""
    metrics = {
        'platform': platform.system(),
        'load_1m': None,
        'cpu_cores': os.cpu_count() or 1,
        'mem_used_pct': None,
        'cpu_temp_c': None,
        'disk_free_gib': None,
    }
    if hasattr(os, 'getloadavg'):
        try:
            metrics['load_1m'] = round(os.getloadavg()[0], 2)
        except OSError:
            pass

    meminfo = Path('/proc/meminfo')
    if meminfo.is_file():
        try:
            values = {}
            for line in meminfo.read_text(encoding='utf-8', errors='ignore').splitlines():
                parts = line.split(':')
                if len(parts) == 2:
                    num = parts[1].strip().split()[0]
                    values[parts[0]] = int(num)
            total = values.get('MemTotal', 0)
            avail = values.get('MemAvailable', 0)
            if total > 0:
                metrics['mem_used_pct'] = round((1.0 - avail / total) * 100.0, 1)
        except (OSError, ValueError):
            pass

    thermal_root = Path('/sys/class/thermal')
    if thermal_root.is_dir():
        temps = []
        for zone in thermal_root.glob('thermal_zone*/temp'):
            try:
                raw = int(zone.read_text(encoding='utf-8').strip())
                if 0 < raw < 150000:
                    temps.append(raw / 1000.0)
            except (OSError, ValueError):
                continue
        if temps:
            metrics['cpu_temp_c'] = round(max(temps), 1)

    try:
        target = disk_path if os.path.exists(disk_path) else os.getcwd()
        usage = shutil.disk_usage(target)
        metrics['disk_free_gib'] = round(usage.free / (1024 ** 3), 1)
    except OSError:
        pass
    return metrics


class MonitorStateStore:
    """线程安全的全车运行状态聚合仓，负责快照输出、话题目录维护与跨模块阻塞诊断。"""

    def __init__(self, clock=time.monotonic, mode_label: str = 'ros2'):
        self._clock = clock
        self._lock = threading.RLock()
        self._started_at = self._clock()
        self.mode_label = mode_label
        self.echo_hub = TopicEchoHub(clock=clock)

        self.trackers = {
            'mcu_state': TopicTracker(expected_hz=10.0, stale_ms=500, clock=clock),
            'odom': TopicTracker(expected_hz=10.0, stale_ms=350, clock=clock),
            'chassis_odom': TopicTracker(expected_hz=20.0, stale_ms=400, clock=clock),
            'ground_truth': TopicTracker(expected_hz=10.0, stale_ms=400, clock=clock),
            'imu': TopicTracker(expected_hz=200.0, stale_ms=300, clock=clock),
            'yolo': TopicTracker(expected_hz=10.0, stale_ms=600, clock=clock),
            'cmd_nav': TopicTracker(expected_hz=0.0, stale_ms=300, clock=clock),
            'cmd_align': TopicTracker(expected_hz=0.0, stale_ms=300, clock=clock),
            'cmd_manual': TopicTracker(expected_hz=0.0, stale_ms=300, clock=clock),
        }
        self.mcu: dict | None = None
        self.cmd_latest = {
            'cmd_nav': {'vx': 0.0, 'vy': 0.0, 'wz': 0.0},
            'cmd_align': {'vx': 0.0, 'vy': 0.0, 'wz': 0.0},
            'cmd_manual': {'vx': 0.0, 'vy': 0.0, 'wz': 0.0},
        }
        self.odom_pose: dict | None = None       # 原始 LIO 里程计位姿
        self.odom_twist: dict | None = None      # 里程计或理想底盘反馈实速
        self.chassis_pose: dict | None = None    # 仿真底盘或场地系位姿
        self.truth_pose: dict | None = None      # 仿真真值场地坐标
        self.odom_source: str = 'none'
        self.lio_align = LioAlignmentTracker()
        self.trail = deque(maxlen=140)           # 场地 2D 近期轨迹 [(x, y), ...]

        self.yolo_summary = {
            'detections': 0,
            'top_label': None,
            'frame_id': None,
        }
        self.task_hint = {
            'stage': '待接入 r2_task',
            'branch': '当前由外部命令或人工切换模式',
        }
        self.diagnostics: dict[str, dict] = {}
        self.nodes: list[str] = []
        self.topics: list[dict] = []             # [{'name', 'type', 'pubs', 'subs'}, ...]
        self.logs = deque(maxlen=80)
        self.host_metrics: dict = read_host_metrics()
        self._last_host_poll = -999.0

    def update_mcu(self, *, connected: bool, simulated: bool, estop: bool, team: int,
                   buttons: int, block_detected: bool, block_detected_valid: bool,
                   action_id: int, action_state: int, control_mode: int,
                   vx: float, vy: float, wz: float, detail: str = '',
                   now: float | None = None):
        with self._lock:
            self.trackers['mcu_state'].tick(now)
            self.mcu = {
                'connected': bool(connected),
                'simulated': bool(simulated),
                'estop': bool(estop),
                'team_code': int(team),
                'team': TEAM_NAMES.get(int(team), f'RAW_{team}'),
                'buttons': int(buttons),
                'block_valid': bool(block_detected_valid),
                'block_detected': bool(block_detected),
                'action_id': int(action_id),
                'action_code': int(action_state),
                'action_state': ACTION_NAMES.get(int(action_state), f'RAW_{action_state}'),
                'mode_code': int(control_mode),
                'mode': MODE_NAMES.get(int(control_mode), f'RAW_{control_mode}'),
                'vx': round(float(vx), 3),
                'vy': round(float(vy), 3),
                'wz': round(float(wz), 3),
                'detail': str(detail),
            }

    def update_cmd_vel(self, key: str, vx: float, vy: float, wz: float,
                       now: float | None = None):
        if key not in self.cmd_latest:
            return
        with self._lock:
            self.trackers[key].tick(now)
            self.cmd_latest[key] = {
                'vx': round(float(vx), 3),
                'vy': round(float(vy), 3),
                'wz': round(float(wz), 3),
            }

    def update_lio_odom(self, stamp_sec: float, x: float, y: float, z: float, yaw: float,
                        vx: float = 0.0, vy: float = 0.0, wz: float = 0.0,
                        source: str = '/Odometry', now: float | None = None):
        with self._lock:
            self.trackers['odom'].tick(now)
            self.odom_source = source
            self.odom_pose = {
                'x': round(float(x), 3),
                'y': round(float(y), 3),
                'z': round(float(z), 3),
                'yaw': round(float(yaw), 4),
            }
            self.odom_twist = {
                'vx': round(float(vx), 3),
                'vy': round(float(vy), 3),
                'wz': round(float(wz), 3),
            }
            self.lio_align.add_estimate(stamp_sec, (x, y, z, yaw))
            display = self._select_map_pose_locked()
            if display is not None:
                self._append_trail_locked(display['x'], display['y'])

    def update_chassis_odom(self, x: float, y: float, z: float, yaw: float,
                            vx: float = 0.0, vy: float = 0.0, wz: float = 0.0,
                            now: float | None = None):
        with self._lock:
            self.trackers['chassis_odom'].tick(now)
            self.chassis_pose = {
                'x': round(float(x), 3),
                'y': round(float(y), 3),
                'z': round(float(z), 3),
                'yaw': round(float(yaw), 4),
            }
            self.odom_twist = {
                'vx': round(float(vx), 3),
                'vy': round(float(vy), 3),
                'wz': round(float(wz), 3),
            }
            display = self._select_map_pose_locked()
            if display is not None:
                self._append_trail_locked(display['x'], display['y'])

    def update_ground_truth(self, stamp_sec: float, x: float, y: float, z: float, yaw: float,
                            now: float | None = None):
        with self._lock:
            self.trackers['ground_truth'].tick(now)
            self.truth_pose = {
                'x': round(float(x), 3),
                'y': round(float(y), 3),
                'z': round(float(z), 3),
                'yaw': round(float(yaw), 4),
            }
            self.lio_align.add_truth(stamp_sec, (x, y, z, yaw))
            display = self._select_map_pose_locked()
            if display is not None:
                self._append_trail_locked(display['x'], display['y'])

    def hit_imu(self, now: float | None = None):
        with self._lock:
            self.trackers['imu'].tick(now)

    def update_yolo(self, detections_count: int, top_label: str | None = None,
                    frame_id: str | None = None, now: float | None = None):
        with self._lock:
            self.trackers['yolo'].tick(now)
            self.yolo_summary = {
                'detections': int(detections_count),
                'top_label': top_label,
                'frame_id': frame_id,
            }

    def update_task_hint(self, stage: str, branch: str):
        with self._lock:
            self.task_hint = {'stage': str(stage), 'branch': str(branch)}

    def update_diagnostic(self, name: str, level: int, message: str, values: dict | None = None):
        with self._lock:
            self.diagnostics[str(name)] = {
                'level': int(level),
                'message': str(message),
                'values': dict(values or {}),
            }

    def update_nodes(self, node_full_names: list[str]):
        with self._lock:
            self.nodes = sorted(set(node_full_names))

    def update_topics(self, topic_entries: list[dict]):
        """更新当前 ROS 2 域已发现的话题清单 [{'name', 'type', 'pubs', 'subs'}, ...]。"""
        normalized = []
        for item in topic_entries:
            name = str(item.get('name', '')).strip()
            if not name:
                continue
            normalized.append({
                'name': name,
                'type': str(item.get('type', 'unknown')),
                'pubs': int(item.get('pubs', 0)),
                'subs': int(item.get('subs', 0)),
            })
        normalized.sort(key=lambda x: (0 if x['pubs'] > 0 else 1, x['name']))
        with self._lock:
            self.topics = normalized

    def get_topic_type(self, topic_name: str) -> str | None:
        with self._lock:
            for item in self.topics:
                if item['name'] == topic_name and item['type'] and item['type'] != 'unknown':
                    return item['type']
        return None

    def add_log(self, level: int, node_name: str, message: str, stamp_str: str | None = None):
        if int(level) < 30:
            return
        lvl_name = 'FATAL' if level >= 50 else ('ERROR' if level >= 40 else 'WARN')
        with self._lock:
            self.logs.appendleft({
                'time': stamp_str or time.strftime('%H:%M:%S'),
                'level': int(level),
                'level_name': lvl_name,
                'node': str(node_name),
                'msg': str(message),
            })

    def _select_map_pose_locked(self) -> dict | None:
        # 优先采用与真值对齐后的 LIO 估计位姿；其次仿真底盘坐标；再次真值或局部里程计。
        if self.lio_align.latest_aligned_pose is not None:
            return {**self.lio_align.latest_aligned_pose, 'frame': 'map (首帧对齐 LIO)'}
        if self.chassis_pose is not None:
            return {**self.chassis_pose, 'frame': 'sim_field (理想底盘)'}
        if self.truth_pose is not None:
            return {**self.truth_pose, 'frame': 'sim_field (Gazebo 真值)'}
        if self.odom_pose is not None:
            return {**self.odom_pose, 'frame': f'{self.odom_source} (局部系)'}
        return None

    def _append_trail_locked(self, x: float, y: float):
        if not (math.isfinite(x) and math.isfinite(y)):
            return
        if self.trail:
            last_x, last_y = self.trail[-1]
            if math.hypot(x - last_x, y - last_y) > 2.0:
                # 跳变超过 2m 视为仿真重置或切图，清空旧残影轨迹。
                self.trail.clear()
            elif math.hypot(x - last_x, y - last_y) < 0.04:
                return
        self.trail.append((round(x, 3), round(y, 3)))

    def snapshot(self, now: float | None = None) -> dict:
        current = self._clock() if now is None else float(now)
        with self._lock:
            if (current - self._last_host_poll) >= 2.0:
                self.host_metrics = read_host_metrics()
                self._last_host_poll = current

            rates = {name: tracker.stats(current) for name, tracker in self.trackers.items()}
            alerts = self._evaluate_alerts_locked(rates)
            preflight = self._build_preflight_locked(rates)
            display_pose = self._select_map_pose_locked()

            return {
                'server_time': time.strftime('%H:%M:%S'),
                'uptime_sec': round(max(0.0, current - self._started_at), 1),
                'mode_label': self.mode_label,
                'ros_env': {
                    'domain_id': os.environ.get('ROS_DOMAIN_ID', '0 (默认)'),
                    'localhost_only': os.environ.get('ROS_LOCALHOST_ONLY', '0'),
                },
                'preflight': preflight,
                'alerts': alerts,
                'rates': rates,
                'mcu': self.mcu,
                'cmd_inputs': dict(self.cmd_latest),
                'pose': {
                    'display': display_pose,
                    'raw_odom': self.odom_pose,
                    'odom_source': self.odom_source,
                    'twist': self.odom_twist,
                    'truth': self.truth_pose,
                    'lio_error': self.lio_align.latest_metrics,
                    'trail': list(self.trail),
                },
                'yolo': dict(self.yolo_summary),
                'task': dict(self.task_hint),
                'diagnostics': dict(self.diagnostics),
                'nodes': list(self.nodes),
                'topics': list(self.topics),
                'host': dict(self.host_metrics),
                'logs': list(self.logs),
            }

    def _evaluate_alerts_locked(self, rates: dict) -> list[dict]:
        alerts = []

        def push(severity: str, title: str, hint: str):
            alerts.append({'severity': severity, 'title': title, 'hint': hint})

        mcu_age = rates['mcu_state']['age_ms']
        if mcu_age is None:
            push('error', '未收到 /mcu_state 状态',
                 '请确认已启动 r2_start/comm.launch.py 或仿真 mcu:=true，且 ROS_DOMAIN_ID 一致。')
        elif mcu_age > 500:
            push('error', f'/mcu_state 通信超时 ({mcu_age} ms)',
                 'McuNode 进程可能已退出或阻塞；节点退出后无法继续发 false，必须立即检查进程与串口。')
        elif self.mcu is not None:
            m = self.mcu
            if not m['connected']:
                push('error', 'MCU 下位机通道未连接 (connected=false)',
                     '检查串口线缆、供电及串口设备权限。')
            if m['estop']:
                push('error', '急停已触发 (estop=true)',
                     '当前所有底盘速度已清零且拒绝新 McuAction，解除物理急停后再继续。')

            # 跨话题交叉诊断：检查是否存在“上游正在发速度，但被 mcu_node 当前模式静默丢弃”
            source_checks = (
                ('cmd_nav', MODE_NAV, '/cmd_vel_nav (导航)'),
                ('cmd_align', MODE_ALIGN, '/cmd_vel_align (精对位)'),
                ('cmd_manual', MODE_MANUAL, '/cmd_vel_manual (人工接管)'),
            )
            for key, required_mode, label in source_checks:
                age = rates[key]['age_ms']
                cmd = self.cmd_latest[key]
                non_zero = any(abs(cmd[k]) > 1e-4 for k in ('vx', 'vy', 'wz'))
                if age is not None and age <= 300 and non_zero and m['mode_code'] != required_mode:
                    reason = (
                        '机构动作期间与结束后默认锁死 STOP，需由任务层重新调用 /set_mode 切回移动模式。'
                        if m['mode_code'] == MODE_STOP
                        else f'mcu_node 只接受 {m["mode"]} 对应话题，其余分路已被静默忽略。'
                    )
                    push('warn', f'速度指令被拦截：{label} 活跃，但当前模式为 {m["mode"]}', reason)

            if m['action_code'] == ACTION_FAILED:
                push('warn', f'最近一次机构动作 #{m["action_id"]} 执行失败或超时',
                     '请查看 McuAction 结果或下位机反馈，确认机构未卡阻后再重试。')

        odom_stats = rates['odom']
        if odom_stats['age_ms'] is not None and odom_stats['age_ms'] > 350:
            push('error', f'定位里程计断流 ({odom_stats["age_ms"]} ms)',
                 f'{self.odom_source} 已停止更新，检查 MID-360 网口 enp3s0 与 LIO 节点。')

        lio_err = self.lio_align.latest_metrics
        if lio_err is not None and lio_err['xy_err_m'] > 0.15:
            push('warn', f'定位水平误差偏大 (XY={lio_err["xy_err_m"] * 100:.1f} cm)',
                 '超过 15 cm 警戒线，请检查雷达遮挡、剧烈打滑或初始配准。')

        temp = self.host_metrics.get('cpu_temp_c')
        if temp is not None and temp >= 85.0:
            push('warn', f'上位机 CPU 温度偏高 ({temp:.1f} °C)', '注意机箱散热与风扇进风口遮挡。')

        disk = self.host_metrics.get('disk_free_gib')
        if disk is not None and disk < 5.0:
            push('warn', f'磁盘可用空间不足 ({disk:.1f} GiB)', '录包前请清理 ~/robot_data/bags 旧数据。')

        return alerts

    def _build_preflight_locked(self, rates: dict) -> list[dict]:
        items = []
        mcu_ok = (rates['mcu_state']['status'] == 'ok'
                  and self.mcu is not None and self.mcu['connected'])
        items.append({
            'label': 'MCU 通信',
            'status': 'ok' if mcu_ok else 'err',
            'detail': (
                f"{'模拟' if self.mcu['simulated'] else '实机'} {rates['mcu_state']['hz']}Hz"
                if mcu_ok else '离线/超时'
            ),
        })

        estop_ok = self.mcu is not None and not self.mcu['estop']
        items.append({
            'label': '急停释放',
            'status': 'ok' if estop_ok else ('err' if self.mcu else 'idle'),
            'detail': '正常释放' if estop_ok else ('急停按下' if self.mcu else '未知'),
        })

        team_name = self.mcu['team'] if self.mcu else 'UNKNOWN'
        items.append({
            'label': '比赛阵营',
            'status': 'ok' if team_name in ('RED', 'BLUE') else 'warn',
            'detail': team_name,
        })

        odom_st = rates['odom']['status']
        chassis_st = rates['chassis_odom']['status']
        if odom_st == 'ok':
            loc_status, loc_detail = 'ok', f'LIO {rates["odom"]["hz"]}Hz'
        elif chassis_st == 'ok':
            loc_status, loc_detail = 'warn', f'仅理想底盘 {rates["chassis_odom"]["hz"]}Hz'
        elif odom_st in ('stale', 'warn'):
            loc_status, loc_detail = 'err', '定位断流/降频'
        else:
            loc_status, loc_detail = 'idle', '未启动'
        items.append({'label': '定位链路', 'status': loc_status, 'detail': loc_detail})

        yolo_st = rates['yolo']['status']
        items.append({
            'label': 'YOLO 感知',
            'status': 'ok' if yolo_st == 'ok' else ('err' if yolo_st == 'stale' else 'idle'),
            'detail': f'{rates["yolo"]["hz"]}Hz' if yolo_st == 'ok' else (
                '断流' if yolo_st == 'stale' else '待接入'
            ),
        })

        disk = self.host_metrics.get('disk_free_gib')
        temp = self.host_metrics.get('cpu_temp_c')
        host_ok = (disk is None or disk >= 5.0) and (temp is None or temp < 85.0)
        host_parts = []
        if temp is not None:
            host_parts.append(f'{temp:.0f}°C')
        if disk is not None:
            host_parts.append(f'余{disk:.0f}G')
        items.append({
            'label': '上位机健康',
            'status': 'ok' if host_ok else 'warn',
            'detail': ' · '.join(host_parts) if host_parts else '正常',
        })
        return items


class DemoSimulator:
    """本机无 ROS 环境下的演示模拟器：复现红方进场、爬阶、模式拦截告警、话题列表与终端打印流。"""

    DEMO_TOPICS = [
        {'name': '/mcu_state', 'type': 'r2_msgs/msg/McuState', 'pubs': 1, 'subs': 2},
        {'name': '/Odometry', 'type': 'nav_msgs/msg/Odometry', 'pubs': 1, 'subs': 2},
        {'name': '/cmd_vel_nav', 'type': 'geometry_msgs/msg/Twist', 'pubs': 1, 'subs': 2},
        {'name': '/cmd_vel_align', 'type': 'geometry_msgs/msg/Twist', 'pubs': 1, 'subs': 2},
        {'name': '/cmd_vel_manual', 'type': 'geometry_msgs/msg/Twist', 'pubs': 0, 'subs': 2},
        {'name': '/sim/chassis/cmd_vel', 'type': 'geometry_msgs/msg/Twist', 'pubs': 1, 'subs': 1},
        {'name': '/sim/ground_truth/odometry', 'type': 'nav_msgs/msg/Odometry', 'pubs': 1, 'subs': 2},
        {'name': '/livox/lidar', 'type': 'livox_ros_driver2/msg/CustomMsg', 'pubs': 1, 'subs': 1},
        {'name': '/livox/imu', 'type': 'sensor_msgs/msg/Imu', 'pubs': 1, 'subs': 1},
        {'name': '/yolo/detections', 'type': 'vision_msgs/msg/Detection2DArray', 'pubs': 1, 'subs': 1},
        {'name': '/rosout', 'type': 'rcl_interfaces/msg/Log', 'pubs': 6, 'subs': 1},
        {'name': '/parameter_events', 'type': 'rcl_interfaces/msg/ParameterEvent', 'pubs': 6, 'subs': 0},
    ]

    def __init__(self, store: MonitorStateStore):
        self.store = store
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    def start(self):
        self.store.update_nodes([
            '/mcu',
            '/r2_monitor',
            '/fastlio_mapping',
            '/livox_lidar_publisher',
            '/yolo_detector',
            '/align_node',
        ])
        self.store.update_topics(self.DEMO_TOPICS)
        self.store.add_log(30, 'r2_mcu', '[DEMO] 当前为本机离线演示流，模拟红方 V3 场地运行与话题回显')
        self._thread = threading.Thread(target=self._loop, name='r2-monitor-demo', daemon=True)
        self._thread.start()

    def stop(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)

    def _emit_demo_echo(self, elapsed: float, x: float, y: float, z: float, yaw: float,
                        mode: int, act_id: int, act_state: int, has_block: bool,
                        vx: float, vy: float, wz: float,
                        nav_cmd: tuple[float, float, float],
                        align_cmd: tuple[float, float, float], detail: str, top_label: str):
        active = self.store.echo_hub.active_topics()
        if not active:
            return
        sec = int(elapsed)
        nanosec = int((elapsed - sec) * 1e9)
        stamp_dict = {'sec': sec, 'nanosec': nanosec}
        qx, qy, qz, qw = yaw_to_quat(yaw)

        for topic in active.keys():
            payload_obj = None
            raw_size = 128
            msg_type = self.store.get_topic_type(topic) or 'unknown'

            if topic == '/mcu_state':
                raw_size = 96
                payload_obj = {
                    'header': {'stamp': stamp_dict, 'frame_id': 'base_link'},
                    'connected': True,
                    'simulated': True,
                    'estop': False,
                    'team': TEAM_RED,
                    'buttons': 1,
                    'block_detected': has_block,
                    'block_detected_valid': True,
                    'action_id': act_id,
                    'action_state': act_state,
                    'control_mode': mode,
                    'commanded_velocity': {
                        'linear': {'x': round(vx, 3), 'y': round(vy, 3), 'z': 0.0},
                        'angular': {'x': 0.0, 'y': 0.0, 'z': round(wz, 3)},
                    },
                    'detail': detail,
                }
            elif topic in ('/Odometry', '/sim/ground_truth/odometry'):
                raw_size = 720
                is_truth = topic.endswith('odometry')
                px = x if is_truth else round(x + 4.35, 4)
                py = y if is_truth else round(y + 5.15, 4)
                payload_obj = {
                    'header': {
                        'stamp': stamp_dict,
                        'frame_id': 'world' if is_truth else 'camera_init',
                    },
                    'child_frame_id': 'mid360_link' if is_truth else 'body',
                    'pose': {
                        'pose': {
                            'position': {'x': round(px, 4), 'y': round(py, 4), 'z': round(z, 4)},
                            'orientation': {'x': qx, 'y': qy, 'z': qz, 'w': qw},
                        },
                        'covariance': [0.0004 if i % 7 == 0 else 0.0 for i in range(36)],
                    },
                    'twist': {
                        'twist': {
                            'linear': {'x': round(vx, 3), 'y': round(vy, 3), 'z': 0.0},
                            'angular': {'x': 0.0, 'y': 0.0, 'z': round(wz, 3)},
                        },
                    },
                }
            elif topic in ('/cmd_vel_nav', '/cmd_vel_align', '/sim/chassis/cmd_vel'):
                cmd = (
                    nav_cmd if topic == '/cmd_vel_nav'
                    else (align_cmd if topic == '/cmd_vel_align' else (vx, vy, wz))
                )
                if cmd == (0.0, 0.0, 0.0) and topic != '/sim/chassis/cmd_vel':
                    continue
                raw_size = 48
                payload_obj = {
                    'linear': {'x': round(cmd[0], 3), 'y': round(cmd[1], 3), 'z': 0.0},
                    'angular': {'x': 0.0, 'y': 0.0, 'z': round(cmd[2], 3)},
                }
            elif topic == '/livox/lidar':
                # 模拟 20000 点雷达大包，验证截断保护效果
                raw_size = 384064
                sample_pts = [
                    {
                        'offset_time': i * 5000,
                        'x': round(1.85 + 0.12 * i, 3),
                        'y': round(-0.42 + 0.09 * i, 3),
                        'z': round(0.15 - 0.03 * i, 3),
                        'reflectivity': 84 + i * 3,
                        'tag': 16,
                        'line': i % 4,
                    }
                    for i in range(6)
                ] + [None] * 19994
                should_go, max_items = self.store.echo_hub.should_decode_now(topic, raw_size)
                if should_go:
                    # 构造截断展示
                    header_yaml = format_msg_yaml({
                        'header': {'stamp': stamp_dict, 'frame_id': 'mid360_link'},
                        'timebase': sec * 1000000000 + nanosec,
                        'point_num': 20000,
                        'lidar_id': 1,
                        'points': sample_pts[:5],
                    }, max_items=max_items)
                    header_yaml += '\n  # ... (其余 19995 项结构体已折叠)'
                    self.store.echo_hub.publish_formatted(
                        topic, msg_type, header_yaml, raw_size_bytes=raw_size, record_tick=False)
                continue
            elif topic == '/livox/imu':
                raw_size = 304
                payload_obj = {
                    'header': {'stamp': stamp_dict, 'frame_id': 'mid360_link'},
                    'orientation': {'x': qx, 'y': qy, 'z': qz, 'w': qw},
                    'angular_velocity': {'x': 0.002, 'y': -0.001, 'z': round(wz, 4)},
                    'linear_acceleration': {'x': 0.04, 'y': -0.02, 'z': 9.806},
                }
            elif topic == '/yolo/detections':
                raw_size = 256
                cls_name = top_label.split(' ')[0]
                payload_obj = {
                    'header': {'stamp': stamp_dict, 'frame_id': 'dabai_color_optical_frame'},
                    'detections': [
                        {
                            'results': [{'hypothesis': {'class_id': cls_name, 'score': 0.94}}],
                            'bbox': {'center': {'position': {'x': 318.5, 'y': 246.0}},
                                     'size_x': 142.0, 'size_y': 136.0},
                        }
                    ],
                }
            elif topic == '/rosout':
                if not self.store.logs:
                    continue
                top_log = self.store.logs[0]
                raw_size = 160
                payload_obj = {
                    'stamp': stamp_dict,
                    'level': top_log['level'],
                    'name': top_log['node'],
                    'msg': top_log['msg'],
                }

            if payload_obj is not None:
                should_go, max_items = self.store.echo_hub.should_decode_now(topic, raw_size)
                if should_go:
                    yaml_txt = format_msg_yaml(payload_obj, max_items=max_items)
                    self.store.echo_hub.publish_formatted(
                        topic, msg_type, yaml_txt, raw_size_bytes=raw_size, record_tick=False)

    def _loop(self):
        t0 = time.monotonic()
        last_warn_phase = -1
        action_id = 0
        # 循环周期 26 秒：进场到梯口 -> 爬阶动作锁 STOP -> 演示 3s 速度拦截 -> NAV 到塔前 -> ALIGN 放石
        while not self._stop.wait(0.1):
            elapsed = time.monotonic() - t0
            cycle = elapsed % 26.0
            phase = 0
            mode = MODE_STOP
            act_state = ACTION_SUCCEEDED if action_id > 0 else ACTION_IDLE
            block_valid, has_block = True, False
            vx = vy = wz = 0.0
            nav_cmd = (0.0, 0.0, 0.0)
            align_cmd = (0.0, 0.0, 0.0)
            detail = 'demo: idle'

            if cycle < 5.0:
                # 1. 红方内发车区 (-4.35, -5.15) 移向南阶梯口 (-3.50, -2.85)
                phase = 1
                u = cycle / 5.0
                x = -4.35 + (0.85 * u)
                y = -5.15 + (2.30 * u)
                z = 0.0
                yaw = 1.22
                mode = MODE_ALIGN
                vx, vy, wz = 0.24, 0.0, 0.0
                align_cmd = (0.24, 0.0, 0.0)
                stage, branch = '固定进场', '南阶梯口法线精对正 (ALIGN)'
                detail = 'demo: align to west stairs'
            elif cycle < 9.0:
                # 2. 发起 McuAction 爬三级台阶上 L1 传递区 (-3.50, -1.30)
                phase = 2
                if last_warn_phase != 2:
                    action_id += 1
                    self.store.add_log(
                        30, 'r2_mcu', f'受理 McuAction #{action_id} (LIFT_CLIMB)，自动切换至 MODE_STOP'
                    )
                    last_warn_phase = 2
                u = (cycle - 5.0) / 4.0
                x = -3.50
                y = -2.85 + 1.55 * u
                z = 0.60 * u
                yaw = math.pi / 2.0
                mode = MODE_STOP
                act_state = ACTION_RUNNING
                stage, branch = '跨阶爬升 (McuAction)', '锁死上位机速度，下位机闭环爬梯中'
                detail = f'demo: climbing L1 stairs #{action_id}'
            elif cycle < 12.5:
                # 3. 故意演示：爬完梯动作结束仍锁在 MODE_STOP，但 Nav2 已开始发 /cmd_vel_nav！
                phase = 3
                if last_warn_phase != 3:
                    self.store.add_log(
                        30, 'r2_nav', 'Nav2 已输出 /cmd_vel_nav，等待 r2_task 调用 /set_mode 切入 NAV'
                    )
                    last_warn_phase = 3
                x, y, z, yaw = -3.50, -1.30, 0.60, 0.78
                mode = MODE_STOP
                act_state = ACTION_SUCCEEDED
                has_block = True
                nav_cmd = (0.22, 0.0, 0.15)  # 触发“速度被拦截”高亮诊断！
                stage, branch = '台上作业 (L1)', '持石准备巡航 → 等待模式切换交接'
                detail = 'demo: post-action hold STOP (blocking nav_vel)'
            elif cycle < 20.5:
                # 4. 正常切入 MODE_NAV，从传递区 (-3.5, -1.3) 巡航至西北绿框接近位 (-2.35, 2.25)
                phase = 4
                if last_warn_phase != 4:
                    last_warn_phase = 4
                u = (cycle - 12.5) / 8.0
                x = -3.50 + 1.15 * u
                y = -1.30 + 3.55 * u
                z = 0.60
                yaw = math.atan2(3.55, 1.15)
                mode = MODE_NAV
                act_state = ACTION_SUCCEEDED
                has_block = True
                vx, vy, wz = 0.26, 0.0, 0.02
                nav_cmd = (0.26, 0.0, 0.02)
                stage, branch = '台上作业 (L1 建塔)', '重度裁剪 Nav2 水平巡航至绿框前 45cm'
                detail = 'demo: cruising on L1 in MODE_NAV'
            else:
                # 5. 末端切 MODE_ALIGN 精对位到西北建塔绿框 (-2.70, 2.70) 前落石
                phase = 5
                u = min(1.0, (cycle - 20.5) / 3.5)
                x = -2.35 - 0.25 * u
                y = 2.25 + 0.35 * u
                z = 0.60
                yaw = 2.15
                has_block = cycle < 24.5
                if cycle < 24.0:
                    mode = MODE_ALIGN
                    vx, vy, wz = 0.08, 0.02, 0.0
                    align_cmd = (0.08, 0.02, 0.0)
                    stage, branch = '台上作业 (L1 建塔)', '双激光+YOLO11 绿框四边拟合精对位 (ALIGN)'
                    detail = 'demo: fine aligning to l1_spot_west_north'
                else:
                    if last_warn_phase != 5:
                        action_id += 1
                        self.store.add_log(
                            30, 'r2_task', f'到位停稳，执行 McuAction #{action_id} (RELEASE) 首块地石落放'
                        )
                        last_warn_phase = 5
                    mode = MODE_STOP
                    act_state = ACTION_RUNNING if cycle < 25.2 else ACTION_SUCCEEDED
                    stage, branch = '台上作业 (L1 建塔)', '释放地石并核验空爪收回机构'
                    detail = f'demo: releasing block #{action_id}'

            # 注入轻微正弦观测偏差模拟真实 FAST-LIO2 厘米级波动（约 1.8 ~ 3.2 cm）
            err_x = 0.018 * math.sin(elapsed * 0.9)
            err_y = 0.015 * math.cos(elapsed * 0.7)
            err_yaw = 0.008 * math.sin(elapsed * 0.5)

            self.store.update_ground_truth(elapsed, x, y, z, yaw)
            self.store.update_lio_odom(
                elapsed, x + 4.35 + err_x, y + 5.15 + err_y, z + 0.004, yaw + err_yaw,
                vx=vx, vy=vy, wz=wz, source='/Odometry',
            )
            self.store.hit_imu()
            self.store.hit_imu()
            if nav_cmd != (0.0, 0.0, 0.0):
                self.store.update_cmd_vel('cmd_nav', *nav_cmd)
            if align_cmd != (0.0, 0.0, 0.0):
                self.store.update_cmd_vel('cmd_align', *align_cmd)
            top_lbl = 'tower_spot_empty (0.94)' if phase in (4, 5) else 'earth_block_red (0.91)'
            self.store.update_yolo(
                detections_count=2 if phase in (4, 5) else 1,
                top_label=top_lbl,
                frame_id='dabai_color_optical_frame',
            )
            self.store.update_task_hint(stage, branch)
            self.store.update_mcu(
                connected=True,
                simulated=True,
                estop=False,
                team=TEAM_RED,
                buttons=1,
                block_detected=has_block,
                block_detected_valid=block_valid,
                action_id=action_id,
                action_state=act_state,
                control_mode=mode,
                vx=vx,
                vy=vy,
                wz=wz,
                detail=detail,
            )
            self._emit_demo_echo(
                elapsed, x, y, z, yaw, mode, action_id, act_state, has_block,
                vx, vy, wz, nav_cmd, align_cmd, detail, top_lbl,
            )


class _QuietThreadingHTTPServer(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True


def create_http_server(host: str, port: int, store: MonitorStateStore,
                       html_path: Path, stop_event: threading.Event,
                       push_hz: float = 5.0) -> ThreadingHTTPServer:
    """创建零外部依赖的 HTTP + SSE 监控服务器，支持全景状态流与单话题按需回显流。"""
    interval = 1.0 / max(0.5, min(20.0, float(push_hz)))

    class MonitorRequestHandler(BaseHTTPRequestHandler):
        def log_message(self, _format, *_args):
            # 屏蔽每秒高频请求刷屏终端，保持 ROS 控制台干净。
            return

        def do_GET(self):
            parsed = urlparse(self.path)
            route = parsed.path
            query = parse_qs(parsed.query)

            if route in ('/', '/index.html'):
                try:
                    body = html_path.read_bytes()
                except OSError as exc:
                    self._send_json(500, {'error': f'无法读取前端页面: {exc}'})
                    return
                self.send_response(200)
                self.send_header('Content-Type', 'text/html; charset=utf-8')
                self.send_header('Cache-Control', 'no-cache')
                self.send_header('Content-Length', str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return

            if route == '/api/snapshot':
                self._send_json(200, store.snapshot())
                return

            if route == '/events':
                self._begin_sse()
                try:
                    while not stop_event.is_set():
                        payload = json.dumps(store.snapshot(), ensure_ascii=False)
                        self.wfile.write(f'data: {payload}\n\n'.encode('utf-8'))
                        self.wfile.flush()
                        if stop_event.wait(interval):
                            break
                except (BrokenPipeError, ConnectionResetError, OSError):
                    return
                return

            if route == '/api/topic_echo':
                topic = (query.get('topic') or [''])[0].strip()
                if not topic or not topic.startswith('/'):
                    self._send_json(400, {'error': '必须提供以 / 开头的有效话题名'})
                    return
                client_id = (query.get('client_id') or [''])[0].strip() or None
                try:
                    max_hz = float((query.get('max_hz') or ['5.0'])[0])
                    max_items = int((query.get('max_items') or ['8'])[0])
                except ValueError:
                    max_hz, max_items = 5.0, 8

                self._begin_sse()
                watcher_id = store.echo_hub.register_watcher(
                    topic, max_hz=max_hz, max_items=max_items, client_id=client_id)
                last_seq = 0
                try:
                    # 立即发一条连接确认行，确保前端 EventSource 触发 onopen
                    meta_type = store.get_topic_type(topic) or '等待发现类型...'
                    hello = json.dumps(
                        {'event': 'subscribed', 'topic': topic, 'type': meta_type},
                        ensure_ascii=False,
                    )
                    self.wfile.write(f'data: {hello}\n\n'.encode('utf-8'))
                    self.wfile.flush()

                    while not stop_event.is_set():
                        if not store.echo_hub.is_watcher_active(topic, watcher_id):
                            break
                        frame = store.echo_hub.wait_next_frame(
                            topic, last_seq, timeout=0.35,
                            stop_event=stop_event, watcher_id=watcher_id)
                        if stop_event.is_set() or not store.echo_hub.is_watcher_active(topic, watcher_id):
                            break
                        if frame is None:
                            # 发送 SSE 心跳行，若前端已断开可立即触发 BrokenPipe 回收订阅！
                            self.wfile.write(b': keepalive\n\n')
                            self.wfile.flush()
                            continue
                        last_seq = frame['seq']
                        payload = json.dumps({'event': 'msg', **frame}, ensure_ascii=False)
                        self.wfile.write(f'data: {payload}\n\n'.encode('utf-8'))
                        self.wfile.flush()
                except (BrokenPipeError, ConnectionResetError, OSError):
                    pass
                finally:
                    store.echo_hub.unregister_watcher(topic, watcher_id)
                return

            self._send_json(404, {'error': 'Not Found'})

        def _begin_sse(self):
            self.send_response(200)
            self.send_header('Content-Type', 'text/event-stream; charset=utf-8')
            self.send_header('Cache-Control', 'no-cache, no-transform')
            self.send_header('Connection', 'keep-alive')
            self.send_header('X-Accel-Buffering', 'no')
            self.end_headers()

        def _send_json(self, status_code: int, payload: dict):
            raw = json.dumps(payload, ensure_ascii=False).encode('utf-8')
            self.send_response(status_code)
            self.send_header('Content-Type', 'application/json; charset=utf-8')
            self.send_header('Cache-Control', 'no-cache')
            self.send_header('Content-Length', str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)

    return _QuietThreadingHTTPServer((host, int(port)), MonitorRequestHandler)
