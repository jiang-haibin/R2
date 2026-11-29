#!/usr/bin/env python3
"""限时验证本次相机启动，仅停止自己创建的进程组。"""
import argparse
import json
import os
import signal
import subprocess
import time
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', required=True)
    parser.add_argument('--duration', type=float, default=20)
    parser.add_argument('--expect-points', action='store_true')
    parser.add_argument('--check-reader', action='store_true')
    args = parser.parse_args()
    workspace = Path(__file__).resolve().parent.parent
    output = Path(args.output_dir).resolve()
    output.mkdir(parents=True, exist_ok=True)
    if (output / 'camera.log').exists():
        raise RuntimeError('输出目录已有相机日志，请使用新目录以保留验收记录')
    environment = dict(os.environ, ROS_DOMAIN_ID='91', ROS_LOCALHOST_ONLY='1')
    command = ['bash', str(workspace / 'scripts/start_camera.sh')]
    if args.expect_points:
        command.append('enable_point_cloud:=true')
    status = {'camera_command': command, 'ros_domain_id': 91,
              'ros_localhost_only': True, 'duration_s': args.duration,
              'forced_shutdown': False, 'passed': False}
    camera = None
    try:
        with (output / 'camera.log').open('w') as camera_log:
            camera = subprocess.Popen(command, env=environment, stdout=camera_log,
                                      stderr=subprocess.STDOUT, start_new_session=True)
            status['camera_pid'] = camera.pid
            time.sleep(8)
            if camera.poll() is not None:
                raise RuntimeError('相机启动进程在验收前退出')
            check = ['env', '-i', 'HOME=' + os.environ['HOME'], 'USER=rc',
                     'PATH=/usr/sbin:/usr/bin:/sbin:/bin', 'LANG=C.UTF-8',
                     'PYTHONNOUSERSITE=1', 'ROS_DOMAIN_ID=91', 'ROS_LOCALHOST_ONLY=1',
                     '/usr/bin/bash', '--noprofile', '--norc', '-c',
                     'source /opt/ros/humble/setup.bash && source "$1/install/local_setup.bash" && shift && exec "$@"',
                     '_', str(workspace), '/usr/bin/python3', str(workspace / 'scripts/smoke_test.py'),
                     '--duration', str(args.duration), '--output', str(output / 'streams.json')]
            if args.expect_points:
                check.append('--expect-points')
            with (output / 'subscriber.log').open('w') as subscriber_log:
                result = subprocess.run(check, stdout=subscriber_log,
                                        stderr=subprocess.STDOUT, timeout=args.duration + 20)
            status['subscriber_returncode'] = result.returncode
            status['camera_alive_after_check'] = camera.poll() is None
            status['passed'] = result.returncode == 0 and status['camera_alive_after_check']
            if args.check_reader and status['passed']:
                reader_command = check[:check.index('/usr/bin/python3')]
                reader_command.extend(['timeout', '--signal=INT', '--kill-after=3', '6',
                                       '/usr/bin/python3', str(workspace / 'scripts/depth_read.py')])
                with (output / 'depth_reader.log').open('w') as reader_log:
                    reader_result = subprocess.run(reader_command, stdout=reader_log,
                                                   stderr=subprocess.STDOUT, timeout=12)
                reader_text = (output / 'depth_reader.log').read_text(errors='replace')
                status['depth_reader_returncode'] = reader_result.returncode
                status['depth_reader_passed'] = (reader_result.returncode == 124
                                                and 'center(' in reader_text
                                                and 'Traceback' not in reader_text)
                status['passed'] = status['passed'] and status['depth_reader_passed']
    except Exception as error:
        status['error'] = str(error)
    finally:
        if camera is not None:
            try:
                os.killpg(camera.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
            try:
                status['camera_returncode'] = camera.wait(timeout=12)
            except subprocess.TimeoutExpired:
                status['forced_shutdown'] = True
                os.killpg(camera.pid, signal.SIGTERM)
                try:
                    status['camera_returncode'] = camera.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(camera.pid, signal.SIGKILL)
                    status['camera_returncode'] = camera.wait(timeout=5)
            remaining = subprocess.run(['ps', '-eo', 'pid,pgid,args'],
                                       text=True, capture_output=True, check=True)
            group = [line for line in remaining.stdout.splitlines()[1:]
                     if len(line.split()) >= 2 and line.split()[1] == str(camera.pid)]
            status['remaining_owned_processes'] = group
            if group:
                status['passed'] = False
                status['forced_shutdown'] = True
                try:
                    os.killpg(camera.pid, signal.SIGTERM)
                except ProcessLookupError:
                    pass
        log = (output / 'camera.log').read_text(errors='replace')
        status['fallback_intrinsics_warning'] = 'using fallback' in log.lower()
        status['process_crash_detected'] = ('exit code -11' in log or 'Segmentation fault' in log)
        if status['process_crash_detected']:
            status['passed'] = False
        (output / 'status.json').write_text(json.dumps(status, indent=2))
        print(json.dumps(status, indent=2))
    return 0 if status['passed'] else 2


if __name__ == '__main__':
    raise SystemExit(main())
