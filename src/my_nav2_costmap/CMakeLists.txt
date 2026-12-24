cmake_minimum_required(VERSION 3.8)
project(my_nav2_costmap)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)

add_library(static_dynamic_filter STATIC
  src/static_dynamic_filter.cpp
)
target_include_directories(static_dynamic_filter PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(static_dynamic_filter PUBLIC Eigen3::Eigen)
set_target_properties(static_dynamic_filter PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_executable(dynamic_point_filter
  src/dynamic_point_filter_node.cpp
)
target_link_libraries(dynamic_point_filter static_dynamic_filter)
ament_target_dependencies(dynamic_point_filter
  rclcpp
  sensor_msgs
  geometry_msgs
  visualization_msgs
  tf2_ros
  tf2_eigen
)

install(TARGETS dynamic_point_filter
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/
  DESTINATION include
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_test REQUIRED)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  ament_add_test(delayed_tf
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_delayed_tf.py
      $<TARGET_FILE:dynamic_point_filter>
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO TIMEOUT 30
    ENV ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=176 ROS_LOG_DIR=/tmp/my_nav2_delayed_tf_logs)
  ament_add_gtest(test_static_dynamic_filter test/test_static_dynamic_filter.cpp)
  target_link_libraries(test_static_dynamic_filter static_dynamic_filter)
endif()

ament_export_include_directories(include)
ament_package()
