cmake_minimum_required(VERSION 3.20)
project(igvc_bag_processing)
set(CMAKE_CXX_STANDARD 20)

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

ament_auto_add_executable(pinhole_geometry_example
  src/pinhole_geometry_example.cpp
  src/PinholeGeometry.cpp
)

ament_auto_add_executable(
    robot_localization_node
    src/robot_localization_node.cpp
)

# ament_auto_add_executable(gps_example
#   src/gps_example.cpp
# )

install(
  PROGRAMS
    scripts/hough_transform_node.py
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY
    launch
    rviz
    config
  DESTINATION share/${PROJECT_NAME}
)

ament_auto_package()