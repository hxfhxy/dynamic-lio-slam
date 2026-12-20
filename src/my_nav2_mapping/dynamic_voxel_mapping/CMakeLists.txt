cmake_minimum_required(VERSION 3.16)
project(dynamic_voxel_mapping LANGUAGES C CXX)

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  find_package(Eigen3 REQUIRED)
  # Only use the actual PCL components. This avoids loading the unrelated
  # VTK/MPI GUI dependencies of the distro's monolithic PCL CMake config.
  find_package(PkgConfig REQUIRED)
  pkg_search_module(PCL_CORE REQUIRED IMPORTED_TARGET pcl_common pcl_common-1.15
    pcl_common-1.14 pcl_common-1.13 pcl_common-1.12 pcl_common-1.11)
  pkg_search_module(PCL_IO REQUIRED IMPORTED_TARGET pcl_io pcl_io-1.15
    pcl_io-1.14 pcl_io-1.13 pcl_io-1.12 pcl_io-1.11)
  pkg_search_module(PCL_KDTREE REQUIRED IMPORTED_TARGET pcl_kdtree pcl_kdtree-1.15
    pcl_kdtree-1.14 pcl_kdtree-1.13 pcl_kdtree-1.12 pcl_kdtree-1.11)
  if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
  endif()
endif()

add_library(dynamic_voxel_mapping STATIC src/voxel_map.cpp)
target_compile_features(dynamic_voxel_mapping PUBLIC cxx_std_17)
target_include_directories(dynamic_voxel_mapping PUBLIC include)
target_link_libraries(dynamic_voxel_mapping PUBLIC Eigen3::Eigen)
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  target_link_libraries(dynamic_voxel_mapping PUBLIC PkgConfig::PCL_CORE)
else()
  target_include_directories(dynamic_voxel_mapping SYSTEM PUBLIC ${PCL_INCLUDE_DIRS})
  target_link_libraries(dynamic_voxel_mapping PUBLIC ${PCL_LIBRARIES})
endif()
target_compile_options(dynamic_voxel_mapping PRIVATE -Wall -Wextra -Wpedantic)

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  add_executable(dynamic_demo demo/main.cpp)
  target_link_libraries(dynamic_demo PRIVATE dynamic_voxel_mapping PkgConfig::PCL_IO PkgConfig::PCL_KDTREE)
  target_compile_options(dynamic_demo PRIVATE -Wall -Wextra -Wpedantic)
  # Some ROS developer machines prepend an older camera SDK libusb to the loader
  # path. Standalone binaries can be run with the system libraries by clearing
  # LD_LIBRARY_PATH when necessary.
  enable_testing()
  add_executable(voxel_map_test demo/voxel_map_test.cpp)
  target_link_libraries(voxel_map_test PRIVATE dynamic_voxel_mapping)
  add_test(NAME finite_return_clearance COMMAND voxel_map_test)
endif()
