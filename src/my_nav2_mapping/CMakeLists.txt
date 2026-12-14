cmake_minimum_required(VERSION 3.16)
project(my_nav2_mapping)
set(CMAKE_CXX_STANDARD 17)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(my_nav2_interfaces REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)

# 相机 SDK（例如 MVS）可能通过 LD_LIBRARY_PATH 注入旧版 libusb，缺少
# PCL IO 所需的 libusb_set_option。只给本包程序提供系统 USB 库优先路径，
# 不改用户环境；目录中只有这一项，不替换其他 SDK / ROS 依赖。
find_library(SYSTEM_USB_LIBRARY NAMES usb-1.0
  PATHS /usr/lib/${CMAKE_LIBRARY_ARCHITECTURE} /lib/${CMAKE_LIBRARY_ARCHITECTURE}
  NO_DEFAULT_PATH REQUIRED)
file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/system_usb")
file(CREATE_LINK "${SYSTEM_USB_LIBRARY}"
  "${CMAKE_CURRENT_BINARY_DIR}/system_usb/libusb-1.0.so.0" SYMBOLIC)
function(use_system_usb target)
  target_link_options(${target} PRIVATE "-Wl,--disable-new-dtags")
  set_property(TARGET ${target} APPEND PROPERTY BUILD_RPATH "${CMAKE_CURRENT_BINARY_DIR}/system_usb")
  set_property(TARGET ${target} APPEND PROPERTY INSTALL_RPATH "$ORIGIN/system_usb")
endfunction()

add_library(mapping_session STATIC src/mapping_session.cpp)
target_include_directories(mapping_session PUBLIC include)
target_include_directories(mapping_session SYSTEM PUBLIC ${PCL_INCLUDE_DIRS})
target_link_libraries(mapping_session ${PCL_LIBRARIES} yaml-cpp)
add_executable(cloud_mapper src/cloud_mapper.cpp)
ament_target_dependencies(cloud_mapper rclcpp sensor_msgs nav_msgs geometry_msgs
  tf2_eigen pcl_conversions my_nav2_interfaces)
target_link_libraries(cloud_mapper mapping_session)
use_system_usb(cloud_mapper)
install(TARGETS cloud_mapper DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/system_usb" DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch rviz DESTINATION share/${PROJECT_NAME})
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../../config/launch.json")
  install(FILES "${CMAKE_CURRENT_SOURCE_DIR}/../../config/launch.json"
    DESTINATION share/${PROJECT_NAME}/config)
endif()
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_test REQUIRED)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  ament_add_gtest(test_mapping_session test/test_mapping_session.cpp)
  target_link_libraries(test_mapping_session mapping_session)
  use_system_usb(test_mapping_session)
  ament_add_test(mapping_roundtrip
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_mapping_roundtrip.py
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO TIMEOUT 120
    ENV ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=174 ROS_LOG_DIR=/tmp/my_nav2_mapping_test_logs)
endif()
ament_package()
