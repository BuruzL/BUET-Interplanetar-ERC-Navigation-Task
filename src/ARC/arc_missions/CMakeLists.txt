cmake_minimum_required(VERSION 3.8)
project(arc_missions)
find_package(ament_cmake REQUIRED)

# Empty so far. As ARC missions are added, install their folders here, e.g.
#   install(DIRECTORY launch config worlds models DESTINATION share/${PROJECT_NAME})
# and, for Gazebo worlds, add the GZ_SIM_RESOURCE_PATH hook as in ../ERC.

ament_package()
