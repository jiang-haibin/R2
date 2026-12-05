"""检查 R2 轻量监控核心的频率统计、模式拦截诊断、定位对齐误差及 HTTP/SSE 服务。"""
import json
import math
from pathlib import Path
import sys
import threading
import time
import unittest
from urllib.request import urlopen

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from monitor.monitor_core import (  # noqa: E402
    ACTION_FAILED,
    ACTION_IDLE,
    LioAlignmentTracker,
    MODE_ALIGN,
    MODE_NAV,
    MODE_STOP,
    MonitorStateStore,
    TEAM_RED,
    TopicEchoHub,
    TopicTracker,
    create_http_server,
    format_msg_yaml,
)


class MonitorCoreTest(unittest.TestCase):
    def setUp(self):
        self.now = 10.0
        self.store = MonitorStateStore(clock=lambda: self.now, mode_label='test')

    def test_topic_tracker_rate_and_stale(self):
        tracker = TopicTracker(expected_hz=10.0, stale_ms=500, window_sec=2.0, clock=lambda: self.now)
        self.assertEqual(tracker.stats()['status'], 'idle')
        for i in range(20):
            self.now = 10.0 + i * 0.1
            tracker.tick()
        st = tracker.stats()
        self.assertEqual(st['status'], 'ok')
        self.assertAlmostEqual(st['hz'], 10.0, delta=0.6)
        self.now += 0.6
        self.assertEqual(tracker.stats()['status'], 'stale')

    def test_mcu_missing_and_stale_alerts(self):
        snap0 = self.store.snapshot()
        self.assertTrue(any('未收到 /mcu_state' in a['title'] for a in snap0['alerts']))

        self.store.update_mcu(
            connected=True, simulated=True, estop=False, team=TEAM_RED, buttons=0,
            block_detected=False, block_detected_valid=False, action_id=0,
            action_state=ACTION_IDLE, control_mode=MODE_STOP, vx=0.0, vy=0.0, wz=0.0,
        )
        snap1 = self.store.snapshot()
        self.assertEqual(snap1['alerts'], [])

        self.now += 0.6
        snap2 = self.store.snapshot()
        self.assertTrue(any('通信超时' in a['title'] for a in snap2['alerts']))

    def test_cross_topic_velocity_block_detection(self):
        self.store.update_mcu(
            connected=True, simulated=True, estop=False, team=TEAM_RED, buttons=0,
            block_detected=True, block_detected_valid=True, action_id=1,
            action_state=2, control_mode=MODE_STOP, vx=0.0, vy=0.0, wz=0.0,
        )
        # 在 MODE_STOP 下发送 /cmd_vel_nav 非零速度，应立即触发速度被拦截告警
        self.store.update_cmd_vel('cmd_nav', 0.2, 0.0, 0.0)
        snap_blocked = self.store.snapshot()
        self.assertTrue(any('速度指令被拦截' in a['title'] for a in snap_blocked['alerts']))

        # 切换到 MODE_NAV 后，告警应自动消失
        self.store.update_mcu(
            connected=True, simulated=True, estop=False, team=TEAM_RED, buttons=0,
            block_detected=True, block_detected_valid=True, action_id=1,
            action_state=2, control_mode=MODE_NAV, vx=0.2, vy=0.0, wz=0.0,
        )
        snap_ok = self.store.snapshot()
        self.assertEqual(snap_ok['alerts'], [])

        # 在 MODE_NAV 下若 /cmd_vel_align 又发来非零速度，也应报警
        self.store.update_cmd_vel('cmd_align', 0.08, 0.0, 0.0)
        snap_align_blocked = self.store.snapshot()
        self.assertTrue(any('/cmd_vel_align' in a['title'] for a in snap_align_blocked['alerts']))

    def test_estop_and_failed_action_alerts(self):
        self.store.update_mcu(
            connected=True, simulated=True, estop=True, team=TEAM_RED, buttons=0,
            block_detected=False, block_detected_valid=False, action_id=3,
            action_state=ACTION_FAILED, control_mode=MODE_ALIGN, vx=0.0, vy=0.0, wz=0.0,
        )
        titles = [a['title'] for a in self.store.snapshot()['alerts']]
        self.assertTrue(any('急停已触发' in t for t in titles))
        self.assertTrue(any('动作 #3' in t for t in titles))

    def test_lio_alignment_and_clock_rollback_reset(self):
        align = LioAlignmentTracker()
        # 真值沿场地 +Y 北向移动，而 LIO 局部系为绕 Z 旋转 -90° 后的 +X 移动
        align.add_truth(1.00, (-3.5, -2.0, 0.6, math.pi / 2.0))
        align.add_truth(1.10, (-3.5, -1.0, 0.6, math.pi / 2.0))
        align.add_estimate(1.00, (0.0, 0.0, 0.0, 0.0))
        align.add_estimate(1.05, (0.5, -0.02, 0.0, 0.0))  # 2 cm 横向偏差

        self.assertIsNotNone(align.latest_metrics)
        self.assertAlmostEqual(align.latest_metrics['xy_err_m'], 0.02, places=3)
        self.assertAlmostEqual(align.latest_aligned_pose['x'], -3.48, places=2)
        self.assertAlmostEqual(align.latest_aligned_pose['y'], -1.50, places=2)

        # 仿真重启导致时间戳回退时，清空旧锚点
        align.add_truth(0.20, (0.0, 0.0, 0.0, 0.0))
        self.assertIsNone(align.anchors)
        self.assertEqual(align.count, 0)

    def test_trail_jump_clears_ghost_points(self):
        self.store.update_chassis_odom(-4.0, -5.0, 0.0, 0.0)
        self.store.update_chassis_odom(-3.8, -5.0, 0.0, 0.0)
        self.assertEqual(len(self.store.snapshot()['pose']['trail']), 2)
        # 瞬移超过 2m 时清空旧轨迹
        self.store.update_chassis_odom(2.5, 2.5, 0.6, 0.0)
        self.assertEqual(len(self.store.snapshot()['pose']['trail']), 1)

    def test_http_snapshot_html_and_sse_clean_shutdown(self):
        html_path = ROOT / 'web' / 'index.html'
        self.assertTrue(html_path.is_file())
        stop_event = threading.Event()
        server = create_http_server('127.0.0.1', 0, self.store, html_path, stop_event, push_hz=10.0)
        port = server.server_address[1]
        thread = threading.Thread(target=server.serve_forever, kwargs={'poll_interval': 0.1}, daemon=True)
        thread.start()
        try:
            with urlopen(f'http://127.0.0.1:{port}/', timeout=2.0) as resp:
                html = resp.read().decode('utf-8')
                self.assertIn('RC26 R2 上位机监控看板', html)

            with urlopen(f'http://127.0.0.1:{port}/api/snapshot', timeout=2.0) as resp:
                snap = json.loads(resp.read().decode('utf-8'))
                self.assertEqual(snap['mode_label'], 'test')

            with urlopen(f'http://127.0.0.1:{port}/events', timeout=2.0) as resp:
                first_line = resp.readline().decode('utf-8')
                self.assertTrue(first_line.startswith('data: '))
                sse_payload = json.loads(first_line[len('data: '):])
                self.assertIn('preflight', sse_payload)
        finally:
            t0 = time.monotonic()
            stop_event.set()
            server.shutdown()
            server.server_close()
            thread.join(timeout=1.0)
            self.assertLess(time.monotonic() - t0, 0.5)

    def test_format_msg_yaml_and_truncation(self):
        sample = {
            'header': {'stamp': {'sec': 12, 'nanosec': 500}, 'frame_id': 'base_link'},
            'covariance': list(range(36)),
            'points': [{'x': float(i), 'y': 0.5} for i in range(10)],
        }
        yaml_out = format_msg_yaml(sample, max_items=6)
        self.assertIn('frame_id: base_link', yaml_out)
        self.assertIn('共 36 项，已截断', yaml_out)
        self.assertIn('其余 5 项结构体已折叠', yaml_out)

    def test_topic_echo_hub_throttling_and_cleanup(self):
        hub = TopicEchoHub(clock=lambda: self.now)
        wid = hub.register_watcher('/livox/imu', max_hz=5.0, max_items=8)
        self.assertIn('/livox/imu', hub.active_topics())

        decoded_count = 0
        # 模拟 2.5 秒内到达 250 帧 (100 Hz)，填满 2.0s 窗口后按 max_hz=5 抽样应只触发约 13~14 次反序列化
        for i in range(250):
            self.now = 10.0 + i * 0.01
            should_go, _ = hub.should_decode_now('/livox/imu', 304)
            if should_go:
                decoded_count += 1
                hub.publish_formatted('/livox/imu', 'sensor_msgs/msg/Imu', 'z: 9.8', 304)

        self.assertGreaterEqual(decoded_count, 12)
        self.assertLessEqual(decoded_count, 15)
        frame = hub.wait_next_frame('/livox/imu', 0, timeout=0.1)
        self.assertIsNotNone(frame)
        # 底层计数器仍准确反映约 100 Hz 的真实到达频率
        self.assertAlmostEqual(frame['hz'], 100.0, delta=2.0)

        hub.unregister_watcher('/livox/imu', wid)
        self.assertEqual(hub.active_topics(), {})

    def test_client_id_fast_switch_evicts_previous_watcher(self):
        hub = self.store.echo_hub
        w1 = hub.register_watcher('/mcu_state', max_hz=5.0, max_items=8, client_id='tab_a')
        self.assertTrue(hub.is_watcher_active('/mcu_state', w1))
        self.assertIn('/mcu_state', hub.active_topics())

        # 同一标签页切到新话题时，旧 watcher 立即被淘汰，不占浏览器连接池
        w2 = hub.register_watcher('/odom', max_hz=5.0, max_items=8, client_id='tab_a')
        self.assertFalse(hub.is_watcher_active('/mcu_state', w1))
        self.assertTrue(hub.is_watcher_active('/odom', w2))
        self.assertEqual(list(hub.active_topics().keys()), ['/odom'])
        # 被淘汰的旧 watcher 在 wait_next_frame 立即返回 None 退出
        self.assertIsNone(hub.wait_next_frame('/mcu_state', 0, timeout=0.5, watcher_id=w1))

        hub.unregister_watcher('/odom', w2)
        self.assertEqual(hub.active_topics(), {})

    def test_http_topic_echo_sse_stream(self):
        html_path = ROOT / 'web' / 'index.html'
        self.store.update_topics([{'name': '/mcu_state', 'type': 'r2_msgs/msg/McuState', 'pubs': 1, 'subs': 1}])
        stop_event = threading.Event()
        server = create_http_server('127.0.0.1', 0, self.store, html_path, stop_event, push_hz=10.0)
        port = server.server_address[1]
        thread = threading.Thread(target=server.serve_forever, kwargs={'poll_interval': 0.1}, daemon=True)
        thread.start()

        def _feeder():
            time.sleep(0.08)
            self.store.echo_hub.publish_formatted(
                '/mcu_state', 'r2_msgs/msg/McuState', 'connected: true\ncontrol_mode: 1', 96, record_tick=True
            )

        threading.Thread(target=_feeder, daemon=True).start()
        try:
            url = f'http://127.0.0.1:{port}/api/topic_echo?topic=/mcu_state&max_hz=10&max_items=8'
            with urlopen(url, timeout=2.0) as resp:
                hello_line = resp.readline().decode('utf-8')
                blank1 = resp.readline()
                msg_line = resp.readline().decode('utf-8')
                self.assertIn('"subscribed"', hello_line)
                self.assertTrue(msg_line.startswith('data: '))
                payload = json.loads(msg_line[len('data: '):])
                self.assertEqual(payload['event'], 'msg')
                self.assertIn('connected: true', payload['yaml'])
        finally:
            stop_event.set()
            server.shutdown()
            server.server_close()
            thread.join(timeout=1.0)


if __name__ == '__main__':
    unittest.main()
