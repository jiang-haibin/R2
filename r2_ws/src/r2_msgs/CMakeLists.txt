cmake_minimum_required(VERSION 3.8)
project(r2_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(action_msgs REQUIRED)

# 一期只定义下位机状态、控制模式和机构动作；视觉接口按后续需求加入。
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/McuState.msg"
  "srv/SetMode.srv"
  "action/McuAction.action"
  DEPENDENCIES std_msgs geometry_msgs action_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
