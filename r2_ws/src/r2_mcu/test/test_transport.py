"""检查模拟通道的时效、取消和失效处理；不需要 ROS 或真实设备。"""
import math
import unittest

from r2_mcu.transport import MockTransport


class TransportTest(unittest.TestCase):
    def setUp(self):
        self.now = 0.0
        self.transport = MockTransport(clock=lambda: self.now)

    def test_planar_limit_and_stale_clear(self):
        self.transport.set_mode(MockTransport.MODE_NAV)
        self.transport.set_velocity(0.3, 0.3, 9.0, source=MockTransport.MODE_NAV)
        vx, vy, wz = self.transport.velocity
        self.assertAlmostEqual(math.hypot(vx, vy), 0.3)
        self.assertEqual(wz, 0.5)
        self.now = 0.25
        self.transport.tick()
        self.assertEqual(self.transport.velocity, (0.0, 0.0, 0.0))

    def test_bad_velocity_clears_previous_command(self):
        self.transport.set_mode(MockTransport.MODE_NAV)
        self.transport.set_velocity(0.2, 0.0, 0.0, source=MockTransport.MODE_NAV)
        with self.assertRaises(ValueError):
            self.transport.set_velocity(float('nan'), 0.0, 0.0, source=MockTransport.MODE_NAV)
        self.assertEqual(self.transport.velocity, (0.0, 0.0, 0.0))

    def test_action_stops_and_blocks_velocity(self):
        self.transport.set_mode(MockTransport.MODE_NAV)
        self.transport.set_velocity(0.2, 0.0, 0.0, source=MockTransport.MODE_NAV)
        self.assertEqual(self.transport.start_action(1), 1)
        self.assertEqual(self.transport.mode, MockTransport.MODE_STOP)
        self.assertFalse(self.transport.set_velocity(0.1, 0.0, 0.0, source=MockTransport.MODE_NAV))
        self.assertEqual(self.transport.velocity, (0.0, 0.0, 0.0))
        with self.assertRaises(RuntimeError):
            self.transport.start_action(2)
        with self.assertRaises(RuntimeError):
            self.transport.set_mode(MockTransport.MODE_ALIGN)
        self.now = 1.0
        self.assertEqual(self.transport.tick(), 'succeeded')
        self.assertEqual(self.transport.mode, MockTransport.MODE_STOP)
        self.assertFalse(self.transport.set_velocity(0.1, 0.0, 0.0, source=MockTransport.MODE_NAV))
        self.transport.set_mode(MockTransport.MODE_NAV)
        self.assertTrue(self.transport.set_velocity(0.1, 0.0, 0.0, source=MockTransport.MODE_NAV))
        self.assertEqual(self.transport.start_action(2), 2)

    def test_action_timeout_and_cancel(self):
        self.transport.start_action(1, 0.1)
        self.now = 1.0
        self.assertEqual(self.transport.tick(), 'timeout')
        self.assertEqual(self.transport.mode, MockTransport.MODE_STOP)
        self.transport.start_action(1)
        self.transport.cancel_action()
        self.now = 2.0
        self.assertEqual(self.transport.tick(), 'canceled')
        self.assertEqual(self.transport.mode, MockTransport.MODE_STOP)

    def test_estop_and_close_stop_action(self):
        self.transport.start_action(1)
        self.transport.set_estop(True)
        self.assertEqual(self.transport.action_state, 'fault')
        self.assertEqual(self.transport.mode, MockTransport.MODE_STOP)
        with self.assertRaises(RuntimeError):
            self.transport.start_action(1)
        self.transport.set_estop(False)
        self.transport.start_action(1)
        self.transport.close()
        self.assertTrue(self.transport.closed)
        self.assertEqual(self.transport.action_state, 'fault')
        self.assertFalse(self.transport.set_velocity(0.1, 0.0, 0.0, source=MockTransport.MODE_NAV))

    def test_default_stop_rejects_all_velocity_sources(self):
        self.assertEqual(self.transport.mode, MockTransport.MODE_STOP)
        for source in MockTransport.MODES:
            self.assertFalse(self.transport.set_velocity(0.1, 0.0, 0.0, source=source))
        self.assertEqual(self.transport.velocity, (0.0, 0.0, 0.0))

    def test_wrong_source_preserves_selected_velocity_and_watchdog(self):
        self.transport.set_mode(MockTransport.MODE_NAV)
        self.transport.set_velocity(0.2, 0.0, 0.0, source=MockTransport.MODE_NAV)
        self.now = 0.24
        self.assertFalse(self.transport.set_velocity(
            float('nan'), 0.0, 0.0, source=MockTransport.MODE_ALIGN))
        self.assertEqual(self.transport.velocity, (0.2, 0.0, 0.0))
        self.now = 0.25
        self.transport.tick()
        self.assertEqual(self.transport.velocity, (0.0, 0.0, 0.0))

    def test_switch_clears_previous_command_and_accepts_only_new_source(self):
        self.transport.set_mode(MockTransport.MODE_NAV)
        self.transport.set_velocity(0.2, 0.0, 0.0, source=MockTransport.MODE_NAV)
        self.transport.set_mode(MockTransport.MODE_ALIGN)
        self.assertEqual(self.transport.velocity, (0.0, 0.0, 0.0))
        self.assertIsNone(self.transport.velocity_received_at)
        self.assertFalse(self.transport.set_velocity(0.2, 0.0, 0.0, source=MockTransport.MODE_NAV))
        self.assertTrue(self.transport.set_velocity(0.0, 0.1, 0.0, source=MockTransport.MODE_ALIGN))
        self.transport.set_mode(MockTransport.MODE_STOP)
        self.assertEqual(self.transport.velocity, (0.0, 0.0, 0.0))

    def test_invalid_mode_preserves_current_selection(self):
        self.transport.set_mode(MockTransport.MODE_MANUAL)
        self.transport.set_velocity(0.1, 0.0, 0.0, source=MockTransport.MODE_MANUAL)
        with self.assertRaises(ValueError):
            self.transport.set_mode(255)
        self.assertEqual(self.transport.mode, MockTransport.MODE_MANUAL)
        self.assertEqual(self.transport.velocity, (0.1, 0.0, 0.0))

    def test_invalid_action_and_configuration(self):
        for command, timeout in ((0, 0), (1, -1), (1, float('inf'))):
            with self.assertRaises(ValueError):
                self.transport.start_action(command, timeout)
        with self.assertRaises(ValueError):
            MockTransport(cmd_timeout_sec=0)


if __name__ == '__main__':
    unittest.main()
