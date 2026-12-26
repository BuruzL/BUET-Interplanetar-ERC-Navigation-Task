cmake_minimum_required(VERSION 3.8)
project(rover_simulation)
find_package(ament_cmake REQUIRED)

install(DIRECTORY models config launch scripts
        DESTINATION share/${PROJECT_NAME})

# PROGRAMS, not FILES: with --symlink-install the executable bit must already
# be set on the source file, or ros2 launch cannot find the executable.
install(PROGRAMS
  scripts/optical_frame_restamp.py
  DESTINATION lib/${PROJECT_NAME})

# Puts share/<pkg>/models on GZ_SIM_RESOURCE_PATH so model:// URIs resolve.
# The worlds live in the competition packages (src/ARCh, src/ERC, src/ARC),
# each with the same hook for its own worlds/ and models/.
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/hooks/gz_sim_resource_path.sh")
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/hooks/gz_sim_resource_path.dsv.in")

ament_package()
