# R2 一期工作空间

目标设备：上位机3；Ubuntu 22.04 / ROS 2 Humble。当前实现 `r2_msgs`、`r2_start`、`r2_mcu` 三包，通信使用明确的模拟模式，不打开串口。真实协议、CRC、机构参数和实机联调尚未实现。

## Gazebo 通信

`transport=sim` 复用现有模式和机构 Action，把底盘速度送至 `/sim/chassis/cmd_vel`。仿真返回的实际速度在 `/sim/chassis/odom` 的 `twist.twist`。在新终端执行以下命令即可启动，默认模式为 STOP。

```bash
source ~/r2_sim_ws/scripts/activate_ros.sh
ros2 launch ~/r2_sim_ws/launch/field.launch.py mcu:=true lio:=false
```

操作步骤见仿真工作空间的 `README.md`。单独启动 `comm.launch.py` 默认使用 `mock`。

## 包与文件职责

- `r2_msgs`：生成 `McuState`、`McuAction` 和 `SetMode` 的 Python/C++ 接口。动作编号是当前模拟流程的关联号，不是已经约定的串口命令编号。
- `r2_start`：`comm.launch.py` 启动通信及显式配置的静态 TF。默认使用根命名空间（`namespace=''`，隔离检查可显式传 `namespace:=...`）；静态 TF 始终发布到标准 `/tf` 与 `/tf_static`，`static_tf.yaml` 默认空列表，不发布猜测外参。
- `r2_mcu`：`mcu_node.py` 处理 ROS 状态、速度与 Action；`transport.py` 只模拟命令时效和动作生命周期。`transport=serial` 会报错退出。
- `scripts/build_ros.sh`：清空继承环境，用系统 Python 和 `--symlink-install` 编译三个包。
- `scripts/activate_ros.sh`：加载 Humble 与本空间。额外依赖可用 `R2_UNDERLAYS=/路径/install:/另一条路径/install` 显式指定；一期不需要加载 YOLO、雷达、CUP 或推理 venv。
- `tests/ros_integration.py`：在独立域启动模拟入口，验证速度模式、时效、动作成功/拒绝/取消/超时并关闭测试进程；`r2_mcu/test/test_transport.py` 检查不依赖 ROS 的通道边界。

本机源码副本位于本任务的 `r2_ws/`，实际部署路径为 `/home/rc/r2_ws`。实测结果见外层任务记录；本机源码检查不等于上位机编译通过。

## 构建与启动

在上位机的系统 Bash 运行。先退出 Conda/venv；准备 Humble、colcon、ROS 接口生成工具，以及运行所需的 `tf2_ros` 和 Python YAML 依赖。速度来源在通信节点内选择，不需要安装 `twist_mux`。

```bash
bash ~/r2_ws/scripts/build_ros.sh
source ~/r2_ws/scripts/activate_ros.sh
ros2 launch r2_start comm.launch.py
```

模拟入口不加载相机或定位，不使用比赛服务。`--symlink-install` 不替代消息定义或打包规则变动后的重编译。

默认接口位于根命名空间（`/`）：

| 接口 | 类型和含义 |
| --- | --- |
| `/cmd_vel_nav` / `/cmd_vel_align` / `/cmd_vel_manual` | 分别为导航、对位和人工接管输入；只有当前模式对应的来源可更新速度，单位 m/s、rad/s |
| `/set_mode` | `r2_msgs/srv/SetMode`，STOP=0、NAV=1、ALIGN=2、MANUAL=3；切换清零旧速度，默认 STOP |
| `/mcu_state` | `r2_msgs/msg/McuState`；`simulated=true`，`connected` 仅指模拟通道。`commanded_velocity` 是命令，不是反馈车速 |
| `/mcu_action` | `r2_msgs/action/McuAction`；GRAB/RELEASE/LIFT/FLIP 四种模拟动作，支持反馈、结果和取消 |

模拟速度默认 0.25 秒过期；限幅为平面速度模 0.3 m/s、角速度 0.5 rad/s，均仅用于模拟检查。动作默认 0.2 秒完成、3 秒超时；接收机构动作即进入 STOP，执行期间拒绝非 STOP 模式切换，完成/取消/超时后也保持 STOP，任务层须显式重新接管。`block_detected_valid=false`，不伪造夹持传感器反馈。看门狗使用单调时钟，`/clock` 暂停也不会保留过期速度。

例如另开终端执行 `source ~/r2_ws/scripts/activate_ros.sh` 后，允许导航模式：

```bash
ros2 service call /set_mode r2_msgs/srv/SetMode '{mode: 1}'
```

任务层切换控制器时先取消旧控制并确认停止，再调用 `set_mode`，然后启动新控制。模式选择解决来源冲突，下位机本地急停与失联停车仍需实机协议和看门狗实现。

## 验证

```bash
source ~/r2_ws/scripts/activate_ros.sh
/usr/bin/python3 ~/r2_ws/src/r2_mcu/test/test_transport.py
/usr/bin/python3 ~/r2_ws/tests/ros_integration.py \
  --report ~/robot_data/deployment/r2-initial-20261101/ros-check.json
```

集成检查默认只对本进程及子进程设置 ROS 域 81、仅本机发现，使用独立命名空间；加 `--paused-clock` 可验证没有 `/clock` 时通信看门狗仍工作。检查保存 JSON 结果与相邻 launch 日志。继续接实机前，先与电控确定双向帧格式、CRC 参数、动作 ACK/状态/取消语义、下位机看门狗，再实现真实通道；当前不预建 `protocol.py` 或空服务模板。
