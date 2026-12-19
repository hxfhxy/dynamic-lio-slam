cmake_minimum_required(VERSION 3.16)
project(my_nav2_frontend)

# small_gicp 的模板实现编译在本节点里；未指定构建类型时不能以 -O0 运行实时配准。
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(my_nav2_interfaces REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters)
find_package(OpenMP)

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

add_library(keyframe_submap STATIC src/keyframe_submap.cpp)
target_include_directories(keyframe_submap PUBLIC include)
target_include_directories(keyframe_submap SYSTEM PUBLIC ${PCL_INCLUDE_DIRS})
target_link_libraries(keyframe_submap ${PCL_LIBRARIES})

add_library(lio_filter STATIC src/lio_filter.cpp src/plane_matcher.cpp)
target_include_directories(lio_filter PUBLIC include)
target_include_directories(lio_filter SYSTEM PRIVATE ${small_gicp_SOURCE_DIR}/include)
target_link_libraries(lio_filter keyframe_submap Eigen3::Eigen)

add_executable(gicp_frontend src/gicp_frontend.cpp)
target_include_directories(gicp_frontend SYSTEM PRIVATE
  ${PCL_INCLUDE_DIRS}
  ${small_gicp_SOURCE_DIR}/include
)
ament_target_dependencies(gicp_frontend
  rclcpp
  sensor_msgs
  nav_msgs
  geometry_msgs
  tf2_ros
  tf2_eigen
  pcl_conversions
  my_nav2_interfaces
)
target_link_libraries(gicp_frontend keyframe_submap lio_filter Eigen3::Eigen)
if(OpenMP_CXX_FOUND)
  target_link_libraries(lio_filter OpenMP::OpenMP_CXX)
  target_link_libraries(gicp_frontend OpenMP::OpenMP_CXX)
endif()

install(TARGETS gicp_frontend
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_test REQUIRED)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  ament_add_gtest(test_keyframe_submap test/test_keyframe_submap.cpp)
  target_link_libraries(test_keyframe_submap keyframe_submap)
  ament_add_gtest(test_gyro_buffer test/test_gyro_buffer.cpp)
  target_include_directories(test_gyro_buffer PRIVATE include)
  target_link_libraries(test_gyro_buffer Eigen3::Eigen)
  ament_add_gtest(test_lio_filter test/test_lio_filter.cpp)
  target_link_libraries(test_lio_filter lio_filter)
  ament_add_test(gicp_odometry
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_gicp_odometry.py
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO
    TIMEOUT 120
    ENV ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=173 ROS_LOG_DIR=/tmp/my_nav2_frontend_test_logs)
endif()

ament_package()
