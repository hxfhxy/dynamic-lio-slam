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
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
