cmake_minimum_required(VERSION 3.8)
project(mako_safety_msgs)

find_package(ament_cmake REQUIRED)
find_package(std_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/RiskScore.msg"
  "msg/WatchdogStatus.msg"
  DEPENDENCIES std_msgs builtin_interfaces
)

ament_package()
