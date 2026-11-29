"""一期通信节点：只运行模拟通道，验证 ROS 状态、速度时效与 Action 流程。"""
import math
import threading

import rclpy
from geometry_msgs.msg import Twist
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from r2_msgs.action import McuAction
from r2_msgs.msg import McuState
from r2_msgs.srv import SetMode

from .transport import MockTransport, positive_number


class McuNode(Node):
    def __init__(self):
        super().__init__('mcu')
        defaults = {
            'transport': 'mock', 'state_rate_hz': 10.0, 'cmd_timeout_sec': 0.25,
            'action_timeout_sec': 3.0, 'mock_action_duration_sec': 0.2,
            'max_linear_speed': 0.3, 'max_angular_speed': 0.5,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value, ParameterDescriptor(read_only=True))
        config = {name: self.get_parameter(name).value for name in defaults}
        if config['transport'] != 'mock':
            raise ValueError('本期仅支持 transport=mock；RC 串口协议尚未确认，未打开任何串口')
        state_rate = positive_number('state_rate_hz', config['state_rate_hz'])
        self.transport = MockTransport(
            cmd_timeout_sec=config['cmd_timeout_sec'],
            action_timeout_sec=config['action_timeout_sec'],
            action_duration_sec=config['mock_action_duration_sec'],
            max_linear_speed=config['max_linear_speed'],
            max_angular_speed=config['max_angular_speed'],
        )
        self._lock = threading.RLock()
        self._closing = threading.Event()
        self._goal_reserved = False
        self._executing = False
        self._cancel_pending = False
        self._callbacks = ReentrantCallbackGroup()
        status_qos = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._state_pub = self.create_publisher(McuState, 'mcu_state', status_qos)
        self._velocity_subs = [
            self.create_subscription(
                Twist, topic, lambda message, source=mode: self._on_velocity(message, source),
                1, callback_group=self._callbacks)
            for topic, mode in (
                ('cmd_vel_nav', MockTransport.MODE_NAV),
                ('cmd_vel_align', MockTransport.MODE_ALIGN),
                ('cmd_vel_manual', MockTransport.MODE_MANUAL))
        ]
        self._mode_service = self.create_service(
            SetMode, 'set_mode', self._on_set_mode, callback_group=self._callbacks)
        # 看门狗独立于 /clock；仿真时间暂停或尚未到达时也要清除过期命令。
        self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self._timer = self.create_timer(
            1.0 / state_rate, self._publish_state, clock=self._steady_clock,
            callback_group=self._callbacks)
        self._action_server = ActionServer(
            self, McuAction, 'mcu_action', self._execute,
            goal_callback=self._on_goal, cancel_callback=self._on_cancel,
            callback_group=self._callbacks)
        self.get_logger().warning('模拟模式：不连接真实下位机，不打开串口；状态不代表实机反馈')
        self._publish_state()

    def _on_set_mode(self, request, response):
        with self._lock:
            try:
                if self._closing.is_set():
                    raise RuntimeError('节点正在关闭')
                if self._goal_reserved and request.mode != MockTransport.MODE_STOP:
                    raise RuntimeError('机构动作中只允许 STOP 模式')
                self.transport.set_mode(request.mode)
                response.success = True
                response.message = '控制模式已切换，旧速度已清零'
            except (ValueError, RuntimeError) as error:
                response.success = False
                response.message = str(error)
            response.mode = self.transport.mode
        return response

    def _on_velocity(self, message, source):
        with self._lock:
            if self._closing.is_set():
                return
            if source != self.transport.mode or self.transport.mode == MockTransport.MODE_STOP:
                return
            if self._goal_reserved:
                self.transport.stop_velocity()
                return
            components = (message.linear.x, message.linear.y, message.linear.z,
                          message.angular.x, message.angular.y, message.angular.z)
            if (not all(math.isfinite(value) for value in components)
                    or any(value != 0.0 for value in (components[2], components[3], components[4]))):
                self.transport.stop_velocity()
                self.get_logger().warning('拒绝非有限或非平面速度，模拟命令已清零', throttle_duration_sec=2.0)
                return
            self.transport.set_velocity(
                message.linear.x, message.linear.y, message.angular.z, source=source)

    def _on_goal(self, request):
        with self._lock:
            if (self._closing.is_set() or self._goal_reserved or self.transport.estop
                    or request.command not in MockTransport.COMMANDS
                    or not math.isfinite(request.timeout_sec) or request.timeout_sec < 0.0):
                return GoalResponse.REJECT
            # 在接收阶段预留唯一动作，防止并发目标都通过空闲检查。
            self._goal_reserved = True
            self._cancel_pending = False
            self.transport.set_mode(MockTransport.MODE_STOP)
            return GoalResponse.ACCEPT

    def _on_cancel(self, _goal_handle):
        with self._lock:
            if (self._closing.is_set() or not self._goal_reserved
                    or (self._executing and self.transport.action_state != 'running')):
                return CancelResponse.REJECT
            # 这里只冻结模拟进度；ROS 在回调返回后才把目标更新为 CANCELING。
            self._cancel_pending = True
            self.transport.stop_velocity()
            return CancelResponse.ACCEPT

    def _execute(self, goal_handle):
        result = McuAction.Result()
        try:
            with self._lock:
                self._executing = True
                result.action_id = self.transport.start_action(
                    goal_handle.request.command, goal_handle.request.timeout_sec)
            next_feedback = 0.0
            while rclpy.ok(context=self.context) and not self._closing.is_set():
                with self._lock:
                    if goal_handle.is_cancel_requested:
                        self.transport.cancel_action()
                    # 已接受取消但 ROS 尚未更新状态时，禁止模拟完成/超时抢先胜出。
                    # 下一轮在锁外等待；只有确认 CANCELING 后才能调用 goal_handle.canceled()。
                    state = (self.transport.action_state if self._cancel_pending
                             else self.transport.tick())
                    elapsed = self.transport.elapsed()
                if state != 'running':
                    break
                if elapsed >= next_feedback:
                    feedback = McuAction.Feedback()
                    feedback.action_id = result.action_id
                    feedback.elapsed_sec = elapsed
                    feedback.state = 'mock_running'
                    goal_handle.publish_feedback(feedback)
                    next_feedback = elapsed + 0.1
                self._closing.wait(0.02)
            with self._lock:
                if self._closing.is_set() or not rclpy.ok(context=self.context):
                    self.transport.close()
                state = self.transport.action_state
                result.message = self.transport.detail
                result.success = state == 'succeeded'
                result.code = {
                    'succeeded': McuAction.Result.OK,
                    'canceled': McuAction.Result.CANCELED,
                    'timeout': McuAction.Result.TIMEOUT,
                }.get(state, McuAction.Result.FAULT)
                self.transport.set_mode(MockTransport.MODE_STOP)
            if state == 'succeeded':
                goal_handle.succeed()
            elif state == 'canceled':
                goal_handle.canceled()
            else:
                goal_handle.abort()
        except Exception as error:
            with self._lock:
                self.transport.fail_action('模拟动作异常：' + str(error))
                result.success = False
                result.code = McuAction.Result.FAULT
                result.message = str(error)
            if goal_handle.is_active:
                goal_handle.abort()
            self.get_logger().error('模拟动作异常：' + str(error))
        finally:
            with self._lock:
                self._goal_reserved = False
                self._executing = False
                self._cancel_pending = False
                self.transport.set_mode(MockTransport.MODE_STOP)
        return result

    def _publish_state(self):
        with self._lock:
            if self._closing.is_set():
                return
            if not self._cancel_pending:
                self.transport.tick()
            state = McuState()
            state.header.stamp = self.get_clock().now().to_msg()
            state.header.frame_id = 'base_link'
            state.connected = not self.transport.closed
            state.simulated = True
            state.estop = self.transport.estop
            state.control_mode = self.transport.mode
            state.team = McuState.TEAM_UNKNOWN
            state.buttons = 0
            state.block_detected = False
            state.block_detected_valid = False
            state.action_id = self.transport.action_id
            state.action_state = {
                'idle': McuState.ACTION_IDLE, 'running': McuState.ACTION_RUNNING,
                'succeeded': McuState.ACTION_SUCCEEDED, 'canceled': McuState.ACTION_CANCELED,
            }.get(self.transport.action_state, McuState.ACTION_FAILED)
            state.commanded_velocity.linear.x, state.commanded_velocity.linear.y, \
                state.commanded_velocity.angular.z = self.transport.velocity
            state.detail = self.transport.detail
            self._state_pub.publish(state)

    def stop(self):
        self._closing.set()
        with self._lock:
            self.transport.close()

    def destroy_node(self):
        self._action_server.destroy()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    executor = MultiThreadedExecutor(num_threads=4)
    try:
        node = McuNode()
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.stop()
        executor.shutdown(timeout_sec=2.0)
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
