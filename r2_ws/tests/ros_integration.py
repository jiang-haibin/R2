"""在独立 ROS 域启动模拟入口，检查速度模式、时效与 Action 生命周期。"""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from r2_msgs.action import McuAction
from r2_msgs.msg import McuState
from r2_msgs.srv import SetMode


def run(args):
    # 仅本检查进程及其子进程使用该域，不修改机器默认 DDS 设置。
    os.environ['ROS_DOMAIN_ID'] = str(args.domain)
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    namespace = 'r2_check_' + str(os.getpid())
    report_path = Path(args.report).expanduser().resolve()
    report_path.parent.mkdir(parents=True, exist_ok=True)
    report = {'domain': args.domain, 'namespace': namespace, 'mock_only': True,
              'internal_selection': True, 'paused_clock': args.paused_clock,
              'checks': [], 'passed': False}
    process = node = None
    rclpy.init()
    with tempfile.TemporaryDirectory(prefix='r2-check-') as temporary, \
            report_path.with_suffix('.launch.log').open('w', encoding='utf-8') as log:
        config = Path(temporary) / 'mcu.yaml'
        # 延长模拟动作，留出并发拒绝与取消的测试窗口；不改变正式默认配置。
        config.write_text('/**:\n  ros__parameters:\n    mock_action_duration_sec: 0.6\n', encoding='utf-8')
        try:
            process = subprocess.Popen([
                'ros2', 'launch', 'r2_start', 'comm.launch.py',
                'namespace:=' + namespace, 'mcu_config:=' + str(config),
                'use_sim_time:=' + ('true' if args.paused_clock else 'false')],
                stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            node = rclpy.create_node('integration_check', namespace=namespace)
            states = []
            feedback_messages = []
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
            subscription = node.create_subscription(McuState, 'mcu_state', states.append, qos)
            action = ActionClient(node, McuAction, 'mcu_action')
            mode_client = node.create_client(SetMode, 'set_mode')
            primary = node.create_publisher(Twist, 'cmd_vel_nav', 1)
            align = node.create_publisher(Twist, 'cmd_vel_align', 1)

            def wait(predicate, timeout=5.0, publish=None):
                deadline = time.monotonic() + timeout
                while time.monotonic() < deadline:
                    if process.poll() is not None:
                        raise AssertionError('launch 提前退出，请查看 launch 日志')
                    if predicate():
                        return
                    if publish is not None:
                        publish()
                    rclpy.spin_once(node, timeout_sec=0.02)
                raise AssertionError('等待检查条件超时')

            def future_result(future):
                wait(future.done)
                return future.result()

            def speed(publisher, value):
                message = Twist()
                message.linear.x = value
                publisher.publish(message)

            def hold(duration, publish):
                deadline = time.monotonic() + duration
                while time.monotonic() < deadline:
                    publish()
                    rclpy.spin_once(node, timeout_sec=0.02)

            def mode(value):
                return future_result(mode_client.call_async(SetMode.Request(mode=value)))

            def check(name):
                report['checks'].append(name)

            def send_goal(command=McuAction.Goal.GRAB, timeout=0.0):
                goal = McuAction.Goal(command=command, timeout_sec=timeout)
                return future_result(action.send_goal_async(
                    goal, feedback_callback=feedback_messages.append))

            wait(lambda: states and action.server_is_ready() and mode_client.service_is_ready()
                 and primary.get_subscription_count() > 0 and align.get_subscription_count() > 0)
            state = states[-1]
            assert state.connected and state.simulated and not state.block_detected_valid
            assert state.control_mode == McuState.MODE_STOP
            check('模拟标志、未知传感器状态与接口发现')

            hold(0.2, lambda: speed(primary, 0.12))
            assert states[-1].commanded_velocity.linear.x == 0.0
            check('默认停车模式拒绝速度输入')
            assert mode(SetMode.Request.NAV).success

            wait(lambda: abs(states[-1].commanded_velocity.linear.x - 0.12) < 1e-6,
                 publish=lambda: speed(primary, 0.12))
            check('导航模式接受导航输入')
            hold(0.2, lambda: (speed(primary, 0.12), speed(align, 0.04)))
            assert abs(states[-1].commanded_velocity.linear.x - 0.12) < 1e-6
            check('非当前模式的输入不会覆盖速度')
            assert mode(SetMode.Request.ALIGN).success
            wait(lambda: states[-1].control_mode == McuState.MODE_ALIGN
                 and states[-1].commanded_velocity.linear.x == 0.0)
            hold(0.15, lambda: speed(primary, 0.12))
            assert states[-1].commanded_velocity.linear.x == 0.0
            wait(lambda: abs(states[-1].commanded_velocity.linear.x - 0.04) < 1e-6,
                 publish=lambda: speed(align, 0.04))
            check('切换先清零，旧来源拒绝，新来源须提供新命令')
            wait(lambda: states[-1].commanded_velocity.linear.x == 0.0)
            check('停止发布后速度命令超时清零')

            assert not mode(255).success
            assert mode(SetMode.Request.NAV).success

            wait(lambda: states[-1].commanded_velocity.linear.x > 0.0,
                 publish=lambda: speed(primary, 0.1))
            wait(lambda: states[-1].commanded_velocity.linear.x == 0.0,
                 publish=lambda: speed(primary, float('nan')))
            check('非有限速度拒绝并清零')

            assert not send_goal(command=0).accepted
            assert not send_goal(timeout=float('nan')).accepted
            check('无效动作和非有限超时拒绝')

            goal = send_goal()
            assert goal.accepted
            assert not mode(SetMode.Request.NAV).success
            assert not send_goal(command=McuAction.Goal.RELEASE).accepted
            completed = future_result(goal.get_result_async())
            assert completed.status == GoalStatus.STATUS_SUCCEEDED
            assert completed.result.success and completed.result.code == McuAction.Result.OK
            assert completed.result.action_id > 0
            assert feedback_messages
            wait(lambda: states[-1].control_mode == McuState.MODE_STOP)
            check('并发动作拒绝、成功结果与动作编号')
            check('机构动作锁定速度模式，结束后仍保持停车')

            goal = send_goal()
            assert goal.accepted
            cancellation = future_result(goal.cancel_goal_async())
            assert cancellation.goals_canceling
            canceled = future_result(goal.get_result_async())
            assert canceled.status == GoalStatus.STATUS_CANCELED
            assert canceled.result.code == McuAction.Result.CANCELED
            assert not canceled.result.success
            check('Action 取消进入正确终态')

            # 重复即时取消，覆盖取消回调与执行线程的状态转换竞争。
            for _ in range(10):
                goal = send_goal()
                assert goal.accepted
                assert future_result(goal.cancel_goal_async()).goals_canceling
                canceled = future_result(goal.get_result_async())
                assert canceled.status == GoalStatus.STATUS_CANCELED
                assert canceled.result.code == McuAction.Result.CANCELED
            check('连续十次即时取消无非法终态')

            goal = send_goal(timeout=0.1)
            assert goal.accepted
            timed_out = future_result(goal.get_result_async())
            assert timed_out.status == GoalStatus.STATUS_ABORTED
            assert timed_out.result.code == McuAction.Result.TIMEOUT
            assert not timed_out.result.success
            check('Action 超时中止')
            report['passed'] = True
        except Exception as error:
            report['error'] = type(error).__name__ + ': ' + str(error)
        finally:
            if process is not None and process.poll() is None:
                # 先只通知 launch，让它转发信号，避免父子同时收到后再被重复打断。
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGTERM)
                    process.wait(timeout=5)
                    report['passed'] = False
                    report['shutdown_error'] = '正常退出超时，已终止本次测试进程组'
            if process is not None:
                log.flush()
                launch_output = report_path.with_suffix('.launch.log').read_text(encoding='utf-8')
                if process.returncode != 0 or 'Traceback (most recent call last)' in launch_output:
                    report['passed'] = False
                    report['shutdown_error'] = '测试入口未正常退出，请查看 launch 日志'
            if node is not None:
                node.destroy_node()
            rclpy.try_shutdown()
            report_path.write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--paused-clock', action='store_true',
                        help='不发布 /clock，检查通信节点看门狗仍按单调时间运行')
    parser.add_argument('--domain', type=int, default=81)
    parser.add_argument('--report', required=True)
    options = parser.parse_args()
    if not 0 <= options.domain <= 101:
        parser.error('测试域限定为 0～101，请选择与其它任务不同的域')
    raise SystemExit(run(options))
