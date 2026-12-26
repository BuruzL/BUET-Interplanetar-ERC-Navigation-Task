cmake_minimum_required(VERSION 3.8)
project(rover_exploration)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

# PROGRAMS, not FILES: with --symlink-install the executable bit must already
# be set on the source file, or ros2 launch cannot find the executable.
install(
  PROGRAMS
    scripts/frontier_explorer.py
    scripts/apriltag_localizer.py
    scripts/apriltag_overlay.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
