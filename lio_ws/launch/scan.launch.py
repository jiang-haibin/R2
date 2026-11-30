import atexit
from datetime import datetime
import errno
import json
import os
from pathlib import Path
import shutil
import socket
import subprocess
import time

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


ALGORITHMS = {
    "fast": ("fast_lio", "fastlio_mapping", "fastlio"),
    "point": ("point_lio", "pointlio_mapping", "pointlio"),
}


def reserve_scan(driver_share):
    # 同一用户连续启动时只允许一个 launch 持有雷达，进程退出即释放。
    lock = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    try:
        lock.bind(f"\0r2-mid360-scan-{os.getuid()}")
    except OSError as exc:
        lock.close()
        if exc.errno == errno.EADDRINUSE:
            raise RuntimeError("MID-360 扫描已启动，请先在原终端按 Ctrl+C。") from exc
        raise
    atexit.register(lock.close)

    # 检查先前手动启动的驱动和当前实机域里的定位节点。
    config = json.loads((driver_share / "config/MID360_config.json").read_text(encoding="utf-8"))
    host = config["MID360"]["host_net_info"]
    ports = {str(value) for key, value in host.items() if key.endswith("_port")}
    sockets = subprocess.run(
        ["ss", "-H", "-lun"], check=True, capture_output=True, text=True, timeout=3
    ).stdout
    listening = {row.split()[3].rsplit(":", 1)[-1] for row in sockets.splitlines()}
    if ports & listening:
        raise RuntimeError("MID-360 接收端口已被占用，请先停止原驱动或 Livox Viewer 2。")

    nodes = subprocess.run(
        ["ros2", "node", "list", "--no-daemon", "--spin-time", "1"],
        check=True,
        capture_output=True,
        text=True,
        timeout=6,
    ).stdout.splitlines()
    occupied = {"/livox_lidar_publisher", "/laser_mapping", "/laserMapping"}
    if occupied.intersection(nodes):
        raise RuntimeError("本 ROS 域已有雷达驱动或定位节点，请先停止旧进程。")


def resolve_pcd_path(algorithm, raw_path):
    # 解析建图 PCD 保存目标：未指定时自动存入 ~/robot_data/maps/{fastlio,pointlio}/。
    cleaned = raw_path.strip()
    if cleaned:
        target = Path(cleaned).expanduser().resolve()
        if target.exists() and target.is_dir():
            raise RuntimeError(f"pcd_path 需要填写 .pcd 文件路径而非目录：{target}")
        target.parent.mkdir(parents=True, exist_ok=True)
        return target

    subdir = "fastlio" if algorithm == "fast" else "pointlio"
    map_dir = Path.home() / "robot_data" / "maps" / subdir
    map_dir.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
    return map_dir / f"{subdir}-{stamp}.pcd"


def start_scan(context):
    if os.environ.get("R2_ENV_PROFILE") != "real" or os.environ.get("ROS_DOMAIN_ID") == "87":
        raise RuntimeError("请在新实机终端执行 source ~/lio_ws/scripts/activate_ros.sh。")

    algorithm = LaunchConfiguration("algorithm").perform(context)
    show_rviz = LaunchConfiguration("rviz").perform(context) == "true"
    save_pcd = LaunchConfiguration("save_pcd").perform(context) == "true"
    raw_pcd_path = LaunchConfiguration("pcd_path").perform(context)

    if not save_pcd and raw_pcd_path.strip():
        raise RuntimeError("指定 pcd_path 时请同时加上 save_pcd:=true。")
    if show_rviz and not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
        raise RuntimeError("RViz 需要上位机桌面终端。纯 SSH 启动请追加 rviz:=false。")

    workspace = Path(__file__).resolve().parents[1]
    package, executable, config_dir = ALGORITHMS[algorithm]
    driver_share = Path(get_package_share_directory("livox_ros_driver2"))
    driver_launch = driver_share / "launch_ROS2/msg_MID360_launch.py"
    algorithm_config = workspace / "config" / config_dir / "mid360.yaml"
    rviz_config = workspace / "config/scan.rviz"
    required = [driver_launch, algorithm_config]
    if show_rviz:
        required.append(rviz_config)
    for path in required:
        if not path.is_file():
            raise RuntimeError(f"找不到实机启动所需文件 {path}")

    node_params = [str(algorithm_config)]
    extra_handlers = []

    if save_pcd:
        target_pcd = resolve_pcd_path(algorithm, raw_pcd_path)
        if algorithm == "fast":
            node_params.append({
                "publish.map_en": True,
                "pcd_save.pcd_save_en": True,
                "map_file_path": str(target_pcd),
            })
            print(
                f"[scan] FAST-LIO2 建图模式已开启，按一次 Ctrl+C（或关闭 RViz）等待进程退出即自动保存至：{target_pcd}",
                flush=True,
            )
        else:
            point_pcd_dir = workspace / "src/Point-LIO/PCD"
            point_pcd_dir.mkdir(parents=True, exist_ok=True)
            raw_scans_pcd = point_pcd_dir / "scans.pcd"
            start_ns = time.time_ns()
            node_params.append({"pcd_save.pcd_save_en": True})
            print(
                f"[scan] Point-LIO 建图模式已开启，按一次 Ctrl+C 等待进程退出后自动归档至：{target_pcd}",
                flush=True,
            )

            archived = False

            def archive_point_pcd(*_args):
                nonlocal archived
                if archived or not raw_scans_pcd.is_file():
                    return []
                st = raw_scans_pcd.stat()
                if st.st_mtime_ns >= start_ns and st.st_size > 0:
                    if raw_scans_pcd.resolve() != target_pcd.resolve():
                        shutil.copy2(raw_scans_pcd, target_pcd)
                    archived = True
                    print(f"[scan] Point-LIO 地图已归档：{target_pcd} ({st.st_size} bytes)", flush=True)
                return []

            atexit.register(archive_point_pcd)
            extra_handlers.append(archive_point_pcd)

    reserve_scan(driver_share)
    lio_node = Node(
        package=package,
        executable=executable,
        parameters=node_params,
        output="screen",
        sigterm_timeout="20",
        sigkill_timeout="10",
    )

    actions = [
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(driver_launch))),
        lio_node,
    ]
    for handler in extra_handlers:
        actions.append(RegisterEventHandler(OnProcessExit(target_action=lio_node, on_exit=handler)))
    if show_rviz:
        actions.append(Node(package="rviz2", executable="rviz2", arguments=["-d", str(rviz_config)]))
    return actions


def stop_scan(event, context):
    if not context.is_shutdown:
        return [EmitEvent(event=Shutdown(reason=f"{event.process_name} 已退出，结束本次扫描"))]
    return []


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "algorithm",
            default_value="fast",
            choices=list(ALGORITHMS),
            description="fast 启动 FAST-LIO2，point 启动 Point-LIO。",
        ),
        DeclareLaunchArgument(
            "save_pcd",
            default_value="false",
            choices=["true", "false"],
            description="true 开启全局点云累积与 PCD 地图保存，false 仅跑实时里程计。",
        ),
        DeclareLaunchArgument(
            "pcd_path",
            default_value="",
            description="可选自定义 .pcd 保存路径（须配合 save_pcd:=true）；留空自动按时间戳存入 ~/robot_data/maps/。",
        ),
        DeclareLaunchArgument(
            "rviz",
            default_value="true",
            choices=["true", "false"],
            description="true 打开上位机 RViz，false 用于纯 SSH 无界面运行。",
        ),
        RegisterEventHandler(OnProcessExit(on_exit=stop_scan)),
        OpaqueFunction(function=start_scan),
    ])
