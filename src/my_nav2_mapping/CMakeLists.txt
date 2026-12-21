cmake_minimum_required(VERSION 3.16)
project(my_nav2_mapping)
set(CMAKE_CXX_STANDARD 17)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)
find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenMP)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(std_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(my_nav2_interfaces REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)

# 复用 small_gicp v1.0.0（优先复用工作区已拉取的源码，免重复克隆）
set(_cached_small_gicp "${CMAKE_CURRENT_SOURCE_DIR}/../../build/my_nav2_frontend/_deps/small_gicp-src")
if(EXISTS "${_cached_small_gicp}/include/small_gicp/pcl/pcl_registration.hpp")
  set(small_gicp_SOURCE_DIR "${_cached_small_gicp}")
else()
  include(FetchContent)
  FetchContent_Declare(
    small_gicp
    GIT_REPOSITORY https://github.com/koide3/small_gicp.git
    GIT_TAG v1.0.0
    GIT_SHALLOW TRUE
  )
  FetchContent_GetProperties(small_gicp)
  if(NOT small_gicp_POPULATED)
    FetchContent_Populate(small_gicp)
  endif()
endif()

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

add_subdirectory(dynamic_voxel_mapping)

add_library(mapping_session STATIC
  src/pose_graph_optimizer.cpp
  src/loop_closure_detector.cpp
  src/mapping_session.cpp
  src/map_localizer.cpp
)
target_include_directories(mapping_session PUBLIC include)
target_include_directories(mapping_session SYSTEM PUBLIC
  ${PCL_INCLUDE_DIRS}
  ${small_gicp_SOURCE_DIR}/include
)
target_link_libraries(mapping_session dynamic_voxel_mapping ${PCL_LIBRARIES} Eigen3::Eigen yaml-cpp)
if(OpenMP_CXX_FOUND)
  target_link_libraries(mapping_session OpenMP::OpenMP_CXX)
endif()

add_executable(cloud_mapper src/cloud_mapper.cpp)
ament_target_dependencies(cloud_mapper rclcpp sensor_msgs nav_msgs geometry_msgs
  visualization_msgs tf2_eigen tf2_ros std_msgs pcl_conversions my_nav2_interfaces)
target_link_libraries(cloud_mapper mapping_session)
use_system_usb(cloud_mapper)
install(TARGETS cloud_mapper DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/system_usb" DESTINATION lib/${PROJECT_NAME})
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_test REQUIRED)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_executable(test_voxel_map dynamic_voxel_mapping/test/voxel_map_test.cpp)
  target_link_libraries(test_voxel_map dynamic_voxel_mapping)
  use_system_usb(test_voxel_map)
  ament_add_test(voxel_map_clearance
    COMMAND $<TARGET_FILE:test_voxel_map>
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO TIMEOUT 30)
  ament_add_gtest(test_mapping_session test/test_mapping_session.cpp)
  target_link_libraries(test_mapping_session mapping_session)
  use_system_usb(test_mapping_session)
  ament_add_gtest(test_keyframe_queue test/test_keyframe_queue.cpp)
  ament_target_dependencies(test_keyframe_queue my_nav2_interfaces)
  ament_add_gtest(test_pose_graph_optimizer test/test_pose_graph_optimizer.cpp)
  target_link_libraries(test_pose_graph_optimizer mapping_session)
  use_system_usb(test_pose_graph_optimizer)
  ament_add_gtest(test_loop_closure_detector test/test_loop_closure_detector.cpp)
  target_link_libraries(test_loop_closure_detector mapping_session)
  use_system_usb(test_loop_closure_detector)
  ament_add_test(mapping_roundtrip
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_mapping_roundtrip.py
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO TIMEOUT 120
    ENV ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=174 ROS_LOG_DIR=/tmp/my_nav2_mapping_test_logs)
  ament_add_test(map_localization
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_map_localization.py
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO TIMEOUT 90
    ENV ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=175 ROS_LOG_DIR=/tmp/my_nav2_localization_test_logs)
endif()
ament_package()
