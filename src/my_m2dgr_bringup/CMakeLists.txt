cmake_minimum_required(VERSION 3.8)
project(my_m2dgr_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch rviz
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/m2dgr_gt_eval.py
  scripts/convert_m2dgr_bag.py
  scripts/generate_m2dgr_smoke_bag.py
  scripts/download_kitti_07_bag.py
  scripts/resolve_launch_config.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_test REQUIRED)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  ament_add_test(keyframe_ate
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_keyframe_ate.py
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO TIMEOUT 30)
  ament_add_test(launch_config
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_launch_config.py
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO TIMEOUT 30)
endif()
ament_package()
