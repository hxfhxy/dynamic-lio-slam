cmake_minimum_required(VERSION 3.16)
project(my_nav2_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
# Humble 的 adapter 用 file(STRINGS) 默认 ASCII 读取生成路径，会截断中文工作区。
# 仅在本构建目录生成 UTF-8 兼容副本，不修改系统 ROS 安装。
find_package(rosidl_adapter REQUIRED)
file(READ "${rosidl_adapter_DIR}/rosidl_adapt_interfaces.cmake" adapter_cmake)
string(REPLACE "file(STRINGS \"\${idl_output}\" idl_tuples)"
  "file(STRINGS \"\${idl_output}\" idl_tuples ENCODING UTF-8)"
  adapter_cmake "${adapter_cmake}")
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/rosidl_adapt_interfaces_utf8.cmake" "${adapter_cmake}")
include("${CMAKE_CURRENT_BINARY_DIR}/rosidl_adapt_interfaces_utf8.cmake")
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/MappingKeyframe.msg"
  "srv/MapFile.srv"
  DEPENDENCIES std_msgs geometry_msgs sensor_msgs)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
