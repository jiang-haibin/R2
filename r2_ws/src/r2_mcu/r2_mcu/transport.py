"""不依赖 ROS 的模拟通道，时间使用单调时钟，速度单位为 m/s、rad/s。"""
import math
import time


def positive_number(name, value):
    value = float(value)
    if not math.isfinite(value) or value <= 0:
        raise ValueError(name + ' 必须为有限正数')
    return value


class MockTransport:
    """只模拟命令与动作生命周期，不访问串口，也不伪造传感器测量。"""

    COMMANDS = (1, 2, 3, 4)
    MODE_STOP, MODE_NAV, MODE_ALIGN, MODE_MANUAL = range(4)
    MODES = (MODE_STOP, MODE_NAV, MODE_ALIGN, MODE_MANUAL)

    def __init__(self, cmd_timeout_sec=0.25, action_timeout_sec=3.0,
                 action_duration_sec=0.2, max_linear_speed=0.3,
                 max_angular_speed=0.5, clock=time.monotonic):
        self.cmd_timeout_sec = positive_number('cmd_timeout_sec', cmd_timeout_sec)
        self.action_timeout_sec = positive_number('action_timeout_sec', action_timeout_sec)
        self.action_duration_sec = positive_number('action_duration_sec', action_duration_sec)
        self.max_linear_speed = positive_number('max_linear_speed', max_linear_speed)
        self.max_angular_speed = positive_number('max_angular_speed', max_angular_speed)
        self.clock = clock
        self.closed = False
        self.estop = False
        self.mode = self.MODE_STOP
        self.velocity = (0.0, 0.0, 0.0)
        self.velocity_received_at = None
        self.action_id = 0
        self.action_state = 'idle'
        self.action_started_at = None
        self.action_timeout = self.action_timeout_sec
        self.detail = '模拟通道就绪；真实下位机与串口未接入'

    def stop_velocity(self):
        self.velocity = (0.0, 0.0, 0.0)
        self.velocity_received_at = None

    def set_mode(self, mode):
        if mode not in self.MODES:
            raise ValueError('控制模式必须为 STOP/NAV/ALIGN/MANUAL')
        if mode != self.MODE_STOP and (self.closed or self.estop or self.action_state == 'running'):
            raise RuntimeError('通道不可用、急停或机构动作中，只允许 STOP 模式')
        # 每次显式选择模式都丢弃旧速度，不在模式恢复后重新播放残留命令。
        self.mode = mode
        self.stop_velocity()
        return self.mode

    def set_velocity(self, vx, vy, wz, source):
        # 非当前模式的输入完全忽略，既不覆盖正确来源，也不刷新其接收时刻。
        if source != self.mode or self.mode == self.MODE_STOP:
            return False
        values = tuple(float(value) for value in (vx, vy, wz))
        if not all(math.isfinite(value) for value in values):
            self.stop_velocity()
            raise ValueError('速度命令包含非有限值，已清零')
        if self.closed or self.estop or self.action_state == 'running':
            self.stop_velocity()
            return False
        # 限制平面速度向量的模，避免对 x/y 各限幅后斜向速度超过上限。
        vx, vy, wz = values
        magnitude = math.hypot(vx, vy)
        if magnitude > self.max_linear_speed:
            scale = self.max_linear_speed / magnitude
            vx, vy = vx * scale, vy * scale
        wz = max(-self.max_angular_speed, min(self.max_angular_speed, wz))
        self.velocity = (vx, vy, wz)
        self.velocity_received_at = self.clock()
        return True

    def start_action(self, command, timeout_sec=0.0):
        timeout_sec = float(timeout_sec)
        if command not in self.COMMANDS or not math.isfinite(timeout_sec) or timeout_sec < 0:
            raise ValueError('动作或超时时间无效')
        if self.closed or self.estop or self.action_state == 'running':
            raise RuntimeError('模拟通道不可用或动作正在执行')
        self.set_mode(self.MODE_STOP)
        self.action_id = self.action_id % 0xFFFFFFFF + 1
        self.action_state = 'running'
        self.action_started_at = self.clock()
        self.action_timeout = timeout_sec or self.action_timeout_sec
        self.detail = '模拟动作执行中，编号=' + str(self.action_id)
        return self.action_id

    def elapsed(self):
        if self.action_started_at is None:
            return 0.0
        return max(0.0, self.clock() - self.action_started_at)

    def tick(self):
        now = self.clock()
        if (self.velocity_received_at is not None
                and now - self.velocity_received_at >= self.cmd_timeout_sec):
            self.stop_velocity()
        if self.action_state == 'running':
            elapsed = self.elapsed()
            # 按计划的完成/截止时刻比较，避免线程调度晚到把已按时完成的动作误判超时。
            if self.action_duration_sec <= self.action_timeout and elapsed >= self.action_duration_sec:
                self.action_state = 'succeeded'
                self.detail = '模拟动作完成'
            elif elapsed >= self.action_timeout:
                self.action_state = 'timeout'
                self.detail = '模拟动作超时'
        return self.action_state

    def cancel_action(self):
        if self.action_state == 'running':
            self.action_state = 'canceled'
            self.detail = '模拟动作已取消'
        self.set_mode(self.MODE_STOP)

    def fail_action(self, detail):
        if self.action_state == 'running':
            self.action_state = 'fault'
        self.detail = str(detail)
        self.set_mode(self.MODE_STOP)

    def set_estop(self, value):
        self.estop = bool(value)
        if self.estop:
            self.set_mode(self.MODE_STOP)
            if self.action_state == 'running':
                self.action_state = 'fault'
                self.detail = '模拟急停使动作中止'

    def close(self):
        self.closed = True
        self.set_mode(self.MODE_STOP)
        if self.action_state == 'running':
            self.action_state = 'fault'
        self.detail = '模拟通道已关闭'
