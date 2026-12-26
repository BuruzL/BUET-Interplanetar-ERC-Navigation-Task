cmake_minimum_required(VERSION 3.8)
project(rover_bringup)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch config rviz behavior_trees foxglove
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY web web_sim DESTINATION share/${PROJECT_NAME})
install(PROGRAMS
  scripts/swerve_web_gui.py
  scripts/sim_web_gui.py
  scripts/suspension_state_publisher.py
  scripts/odom_relay.py
  scripts/map_saver_3d.py
  scripts/aruco_follower.py
  scripts/tag_view.py
  scripts/body_mask.py
  scripts/lazy_throttle.py
  scripts/system_monitor.py
  scripts/sensor_gate.py
  DESTINATION lib/${PROJECT_NAME})

# interactive launcher: ros2 run rover_bringup rover_start
install(PROGRAMS scripts/rover_start.py DESTINATION lib/${PROJECT_NAME} RENAME rover_start)

ament_package()
