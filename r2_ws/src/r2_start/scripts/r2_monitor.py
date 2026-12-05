#!/usr/bin/python3
"""R2 轻量只读前端监控节点：支持 ROS 2 实时订阅、动态话题回显与 --demo 本机无 ROS 离线演示。"""
import argparse
from pathlib import Path
import signal
import sys
import threading


def _resolve_resource_root() -> Path:
    """兼容源码直接运行与 colcon install 安装区运行两种目录布局。"""
    here = Path(__file__).resolve()
    # 1. 源码布局: r2_start/scripts/r2_monitor.py -> r2_start/
    source_root = here.parent.parent
    if (source_root / 'monitor' / 'monitor_core.py').is_file():
        return source_root
    # 2. 安装区相对布局: install/r2_start/lib/r2_start/monitor -> ../../share/r2_start/
    rel_share = here.parents[2] / 'share' / 'r2_start'
    if (rel_share / 'monitor' / 'monitor_core.py').is_file():
        return rel_share
    # 3. ament_index 兜底查找
    try:
        from ament_index_python.packages import get_package_share_directory
        pkg_share = Path(get_package_share_directory('r2_start'))
        if (pkg_share / 'monitor' / 'monitor_core.py').is_file():
            return pkg_share
    except Exception:
        pass
    raise RuntimeError(f'无法定位 r2_start 监控资源目录 (当前入口: {here})')


RESOURCE_ROOT = _resolve_resource_root()
if str(RESOURCE_ROOT) not in sys.path:
    sys.path.insert(0, str(RESOURCE_ROOT))

from monitor.monitor_core import (  # noqa: E402
    DemoSimulator,
    MonitorStateStore,
    create_http_server,
    format_msg_yaml,
    quat_to_yaw,
)


def _run_demo_mode(host: str, port: int, push_hz: float, html_path: Path) -> int:
    stop_event = threading.Event()
    store = MonitorStateStore(mode_label='demo (离线模拟)')
    simulator = DemoSimulator(store)
    server = create_http_server(host, port, store, html_path, stop_event, push_hz=push_hz)

    def _on_signal(_signum, _frame):
        stop_event.set()

    signal.signal(signal.SIGINT, _on_signal)
    if hasattr(signal, 'SIGTERM'):
        signal.signal(signal.SIGTERM, _on_signal)

    simulator.start()
    serve_thread = threading.Thread(
        target=server.serve_forever, kwargs={'poll_interval': 0.1},
        name='r2-monitor-http', daemon=True)
    serve_thread.start()
    display_host = '127.0.0.1' if host == '0.0.0.0' else host
    print(f'[r2_monitor] 离线演示看板已启动: http://{display_host}:{port}  (按 Ctrl+C 退出)', flush=True)
    try:
        while not stop_event.wait(0.2):
            pass
    except KeyboardInterrupt:
        stop_event.set()
    finally:
        stop_event.set()
        simulator.stop()
        server.shutdown()
        server.server_close()
    return 0


def _run_ros2_mode(cli_args, ros_argv: list[str], html_path: Path) -> int:
    import rclpy
    from diagnostic_msgs.msg import DiagnosticArray
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rcl_interfaces.msg import Log, ParameterDescriptor
    from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from rclpy.serialization import deserialize_message
    from rclpy.signals import SignalHandlerOptions
    from rosidl_runtime_py.utilities import get_message
    from r2_msgs.msg import McuState

    try:
        from vision_msgs.msg import Detection2DArray
    except ImportError:
        Detection2DArray = None

    try:
        from sensor_msgs.msg import Imu
    except ImportError:
        Imu = None

    stop_event = threading.Event()
    store = MonitorStateStore(mode_label='ros2 (实时监控)')

    class R2MonitorRosNode(Node):
        def __init__(self, ros_context):
            super().__init__('r2_monitor', context=ros_context)
            defaults = {
                'host': cli_args.host,
                'port': int(cli_args.port),
                'push_hz': float(cli_args.push_hz),
                'subscribe_imu': False,
                'yolo_topic': '/yolo/detections',
            }
            for name, val in defaults.items():
                self.declare_parameter(name, val, ParameterDescriptor(read_only=True))
            self.http_host = str(self.get_parameter('host').value)
            self.http_port = int(self.get_parameter('port').value)
            self.push_hz = float(self.get_parameter('push_hz').value)
            sub_imu = bool(self.get_parameter('subscribe_imu').value)
            yolo_topic = str(self.get_parameter('yolo_topic').value)

            # 按需话题回显的动态订阅表（仅在 ROS 执行器主线程内增删，避免跨线程竞态）
            self._echo_subs: dict[str, object] = {}
            self._echo_error_reported: set[str] = set()

            # 对齐 mcu_node.py 的 TRANSIENT_LOCAL 状态发布策略；同时订阅相对话题以兼容 namespace。
            mcu_qos = QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            )
            self.create_subscription(McuState, 'mcu_state', self._on_mcu, mcu_qos)
            self.create_subscription(
                Twist, 'cmd_vel_nav', lambda m: self._on_cmd('cmd_nav', m), 5)
            self.create_subscription(
                Twist, 'cmd_vel_align', lambda m: self._on_cmd('cmd_align', m), 5)
            self.create_subscription(
                Twist, 'cmd_vel_manual', lambda m: self._on_cmd('cmd_manual', m), 5)

            # 兼容 FAST-LIO2 (/Odometry)、Point-LIO (/aft_mapped_to_init) 与 Gazebo 仿真话题
            self.create_subscription(
                Odometry, '/Odometry', lambda m: self._on_lio(m, '/Odometry'), 10)
            self.create_subscription(
                Odometry, '/aft_mapped_to_init',
                lambda m: self._on_lio(m, '/aft_mapped_to_init'), 10)
            self.create_subscription(Odometry, 'sim/chassis/odom', self._on_chassis_odom, 10)
            self.create_subscription(
                Odometry, '/sim/ground_truth/odometry', self._on_ground_truth, 10)

            self.create_subscription(DiagnosticArray, '/diagnostics', self._on_diagnostics, 10)
            self.create_subscription(Log, '/rosout', self._on_rosout, 50)

            if sub_imu and Imu is not None:
                self.create_subscription(
                    Imu, '/livox/imu', lambda _m: store.hit_imu(), qos_profile_sensor_data)
            if Detection2DArray is not None and yolo_topic:
                self.create_subscription(Detection2DArray, yolo_topic, self._on_yolo, 5)

            # 1 Hz 零负载巡检在线节点与全车话题目录；30 ms 极速同步前端选定的临时 echo 订阅
            self.create_timer(1.0, self._poll_graph)
            self.create_timer(0.03, self._reconcile_echo_subs)
            self._poll_graph()

        def _select_echo_qos(self, topic_name: str) -> QoSProfile:
            """根据当前发布者的实际 QoS 自动匹配可靠性与锁存策略（兼容传感器 BEST_EFFORT 与 /tf_static）。"""
            infos = self.get_publishers_info_by_topic(topic_name)
            if not infos:
                return QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
            has_reliable = any(
                info.qos_profile.reliability == ReliabilityPolicy.RELIABLE for info in infos
            )
            all_transient_local = has_reliable and all(
                info.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL
                for info in infos
                if info.qos_profile.reliability == ReliabilityPolicy.RELIABLE
            )
            return QoSProfile(
                depth=5,
                reliability=(ReliabilityPolicy.RELIABLE
                             if has_reliable else ReliabilityPolicy.BEST_EFFORT),
                durability=(DurabilityPolicy.TRANSIENT_LOCAL
                            if all_transient_local else DurabilityPolicy.VOLATILE),
            )

        def _reconcile_echo_subs(self):
            wanted = store.echo_hub.active_topics()
            # 1. 前端取消或关闭网页后，立即销毁闲置订阅，保持零背景开销
            for existing in list(self._echo_subs.keys()):
                if existing not in wanted:
                    sub = self._echo_subs.pop(existing, None)
                    self._echo_error_reported.discard(existing)
                    if sub is not None:
                        self.destroy_subscription(sub)

            if not wanted:
                return

            graph_types = dict(self.get_topic_names_and_types())
            for topic in wanted.keys():
                if topic in self._echo_subs:
                    continue
                types = graph_types.get(topic)
                if not types:
                    continue
                type_str = types[0]
                try:
                    msg_cls = get_message(type_str)
                except Exception as exc:
                    if topic not in self._echo_error_reported:
                        self._echo_error_reported.add(topic)
                        store.echo_hub.publish_formatted(
                            topic,
                            type_str,
                            f'# 无法加载消息类型 {type_str}: {exc}\n'
                            f'# 若为自定义消息（如 livox_ros_driver2），请通过 R2_UNDERLAYS 加载对应工作空间。',
                            raw_size_bytes=0,
                            record_tick=True,
                        )
                    continue

                qos = self._select_echo_qos(topic)

                def _make_raw_callback(t_name: str, t_type: str, cls):
                    def _on_raw(raw_bytes: bytes):
                        should_go, max_items = store.echo_hub.should_decode_now(
                            t_name, len(raw_bytes))
                        if not should_go:
                            return
                        try:
                            msg_obj = deserialize_message(raw_bytes, cls)
                            yaml_txt = format_msg_yaml(msg_obj, max_items=max_items)
                        except Exception as decode_exc:
                            yaml_txt = f'# 反序列化失败 ({t_type}): {decode_exc}'
                        store.echo_hub.publish_formatted(
                            t_name, t_type, yaml_txt,
                            raw_size_bytes=len(raw_bytes), record_tick=False,
                        )
                    return _on_raw

                self._echo_subs[topic] = self.create_subscription(
                    msg_cls, topic, _make_raw_callback(topic, type_str, msg_cls), qos, raw=True
                )

        def _on_mcu(self, msg: McuState):
            v = msg.commanded_velocity
            store.update_mcu(
                connected=msg.connected,
                simulated=msg.simulated,
                estop=msg.estop,
                team=msg.team,
                buttons=msg.buttons,
                block_detected=msg.block_detected,
                block_detected_valid=msg.block_detected_valid,
                action_id=msg.action_id,
                action_state=msg.action_state,
                control_mode=msg.control_mode,
                vx=v.linear.x,
                vy=v.linear.y,
                wz=v.angular.z,
                detail=msg.detail,
            )

        @staticmethod
        def _on_cmd(key: str, msg: Twist):
            store.update_cmd_vel(key, msg.linear.x, msg.linear.y, msg.angular.z)

        @staticmethod
        def _extract_pose(msg: Odometry):
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            yaw = quat_to_yaw(q.x, q.y, q.z, q.w)
            t = msg.twist.twist
            return stamp, p.x, p.y, p.z, yaw, t.linear.x, t.linear.y, t.angular.z

        def _on_lio(self, msg: Odometry, source: str):
            stamp, x, y, z, yaw, vx, vy, wz = self._extract_pose(msg)
            store.update_lio_odom(stamp, x, y, z, yaw, vx=vx, vy=vy, wz=wz, source=source)

        def _on_chassis_odom(self, msg: Odometry):
            _stamp, x, y, z, yaw, vx, vy, wz = self._extract_pose(msg)
            store.update_chassis_odom(x, y, z, yaw, vx=vx, vy=vy, wz=wz)

        def _on_ground_truth(self, msg: Odometry):
            stamp, x, y, z, yaw, *_ = self._extract_pose(msg)
            store.update_ground_truth(stamp, x, y, z, yaw)

        @staticmethod
        def _on_diagnostics(msg: DiagnosticArray):
            for status in msg.status:
                kv = {item.key: item.value for item in status.values}
                lvl = status.level[0] if isinstance(status.level, (bytes, bytearray)) else int(status.level)
                store.update_diagnostic(status.name, lvl, status.message, kv)

        @staticmethod
        def _on_rosout(msg: Log):
            lvl = msg.level[0] if isinstance(msg.level, (bytes, bytearray)) else int(msg.level)
            store.add_log(lvl, msg.name, msg.msg)

        @staticmethod
        def _on_yolo(msg):
            top = None
            if msg.detections and msg.detections[0].results:
                hyp = msg.detections[0].results[0].hypothesis
                top = f'{hyp.class_id} ({hyp.score:.2f})'
            store.update_yolo(len(msg.detections), top_label=top, frame_id=msg.header.frame_id)

        def _poll_graph(self):
            names = []
            for name, ns in self.get_node_names_and_namespaces():
                prefix = '' if ns == '/' else ns.rstrip('/')
                names.append(f'{prefix}/{name}')
            store.update_nodes(names)

            topic_entries = []
            for t_name, t_types in self.get_topic_names_and_types():
                # 排除本节点临时打开 echo 订阅时自身的 1 个订阅者计数，真实反映业务端订阅情况
                subs = self.count_subscribers(t_name)
                if t_name in self._echo_subs and subs > 0:
                    subs -= 1
                topic_entries.append({
                    'name': t_name,
                    'type': t_types[0] if t_types else 'unknown',
                    'pubs': self.count_publishers(t_name),
                    'subs': subs,
                })
            store.update_topics(topic_entries)

    context = rclpy.Context()
    rclpy.init(args=ros_argv, context=context, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    executor = None
    server = None
    try:
        node = R2MonitorRosNode(context)
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(node)
        server = create_http_server(
            node.http_host, node.http_port, store, html_path, stop_event, push_hz=node.push_hz)
        serve_thread = threading.Thread(
            target=server.serve_forever, kwargs={'poll_interval': 0.1},
            name='r2-monitor-http', daemon=True)
        serve_thread.start()

        def _shutdown_handler(_signum, _frame):
            stop_event.set()
            rclpy.try_shutdown(context=context)

        signal.signal(signal.SIGINT, _shutdown_handler)
        if hasattr(signal, 'SIGTERM'):
            signal.signal(signal.SIGTERM, _shutdown_handler)

        shown_host = '127.0.0.1' if node.http_host == '0.0.0.0' else node.http_host
        node.get_logger().info(
            f'R2 只读监控看板已启动: http://{shown_host}:{node.http_port} '
            f'(局域网可经上位机 IP:{node.http_port} 访问)')
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        stop_event.set()
        if server is not None:
            server.shutdown()
            server.server_close()
        if executor is not None:
            executor.shutdown()
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown(context=context)
    return 0


def main(argv: list[str] | None = None) -> int:
    raw_argv = list(sys.argv[1:] if argv is None else argv)
    parser = argparse.ArgumentParser(
        description='R2 轻量只读前端监控节点（零外部依赖，兼容实机域 81 / 仿真域 87 / 本机 --demo）')
    parser.add_argument('--demo', action='store_true', help='启动无 ROS 依赖的本机离线模拟演示流')
    parser.add_argument('--host', default='0.0.0.0', help='HTTP 监听地址 (默认 0.0.0.0)')
    parser.add_argument('--port', type=int, default=8080, help='HTTP 监听端口 (默认 8080)')
    parser.add_argument('--push-hz', type=float, default=5.0, help='SSE 推送频率 Hz (默认 5.0)')
    cli_args, unknown = parser.parse_known_args(raw_argv)

    html_path = RESOURCE_ROOT / 'web' / 'index.html'
    if not html_path.is_file():
        print(f'错误：未找到前端页面文件 {html_path}', file=sys.stderr)
        return 1

    if cli_args.demo:
        return _run_demo_mode(cli_args.host, cli_args.port, cli_args.push_hz, html_path)
    return _run_ros2_mode(cli_args, raw_argv, html_path)


if __name__ == '__main__':
    raise SystemExit(main())
