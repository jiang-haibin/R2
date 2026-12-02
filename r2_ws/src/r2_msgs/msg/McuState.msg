# 下位机通道状态快照，默认发布到 /mcu_state。
# mock 和 Gazebo sim 都使用模拟 MCU 状态，实体按钮、传感器及机构反馈待串口接入。
# stamp 为节点发布此状态时的 ROS 时间，不是 MCU 采样时间或看门狗单调时间；
# frame_id 当前固定为 base_link。使用模拟时间而未收到 /clock 时，stamp 可能为 0。
std_msgs/Header header

# 阵营枚举；未确认阵营时必须使用 UNKNOWN。
uint8 TEAM_UNKNOWN=0  # 未知或尚未确认
uint8 TEAM_RED=1      # 红方
uint8 TEAM_BLUE=2     # 蓝方

# 最近一次已受理动作的状态；终态会保留到下一次动作开始。
uint8 ACTION_IDLE=0       # 本进程尚未开始过动作
uint8 ACTION_RUNNING=1    # 动作执行中
uint8 ACTION_SUCCEEDED=2  # 动作成功完成；当前仅指模拟完成
uint8 ACTION_CANCELED=3   # 动作已取消
uint8 ACTION_FAILED=4     # 动作超时或故障，具体原因见 McuAction 的结果

# 当前允许的速度来源，数值与 SetMode 请求常量一致。
uint8 MODE_STOP=0    # 拒绝所有速度来源，运动命令保持为零
uint8 MODE_NAV=1     # 只接受 cmd_vel_nav
uint8 MODE_ALIGN=2   # 只接受 cmd_vel_align
uint8 MODE_MANUAL=3  # 只接受 cmd_vel_manual

# 当前通道是否可用；mock 中表示模拟通道未关闭，不表示真实 MCU 在线。
# 节点退出后无法继续发布 false，订阅方必须另外检查消息接收是否超时。
bool connected

# 是否为模拟状态；当前 mock 固定为 true。
bool simulated

# 通道内部的急停标志；mock 默认 false，尚未接入物理急停输入。
bool estop

# 阵营，取上方 TEAM_*；mock 当前固定为 TEAM_UNKNOWN。
uint8 team

# 按钮位掩码；各 bit 的实体按钮含义待电控协议确认。
# mock 当前固定为 0，不能据此认定真实按钮均未按下。
uint32 buttons

# 是否检测到夹持石块，仅在 block_detected_valid=true 时有判定意义。
bool block_detected

# 夹持检测是否有效；mock 当前固定为 false，未知不能当作确定没有石块。
bool block_detected_valid

# 最近动作的本进程内编号；0 表示尚未分配。
# 动作开始时递增，达到 uint32 上限后从 1 继续，节点重启后重新计数。
# 不是 ROS Goal UUID，也不是已经约定的串口协议序号。
uint32 action_id

# 与 action_id 对应的 ACTION_* 状态；被拒绝的目标不会开始新动作。
# 状态快照不替代 McuAction 的结果，尤其不能从 FAILED 区分超时与其它故障。
uint8 action_state

# 显式选定的 MODE_*，不是底盘实测运动状态；初始为 MODE_STOP。
# 机构动作开始及结束后均保持 MODE_STOP，需要任务层显式重新选择移动模式。
uint8 control_mode

# 当前接受且未过期的车体平面速度命令，不是实测车速或下位机收包确认。
# 按 base_link 约定：linear.x 向前、linear.y 向左，单位 m/s；
# angular.z 绕向上的 z 轴逆时针为正，单位 rad/s，其余分量为 0。
# STOP、模式切换、机构动作或命令过期时清零。
geometry_msgs/Twist commanded_velocity

# 供人阅读的状态说明；文本可能变化，业务判断应使用枚举和有效性字段。
string detail
