cmake_minimum_required(VERSION 3.8)
project(uav_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
# builtin_interfaces llega transitivamente por std_msgs/Header, pero Target.msg lo
# usa directo (builtin_interfaces/Time). Apoyarse en la transitividad rompe en un
# build limpio, así que va explícito.
find_package(builtin_interfaces REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/MissionStatus.msg"
  "msg/Target.msg"
  "msg/TargetArray.msg"
  DEPENDENCIES std_msgs geometry_msgs builtin_interfaces
)

ament_package()
