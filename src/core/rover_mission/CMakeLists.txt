cmake_minimum_required(VERSION 3.8)
project(rover_mission)

find_package(ament_cmake REQUIRED)

# General mission tools, used by every competition package:
#   bt_viewer.py   live behaviour-tree view in the browser (any BT publishing
#                  /mission/bt_tree + /mission/bt_status)
#   dense_map.py   dense ZED-coloured 3-D map on the loop-closed path
#   map_render.py  presentation renders of a saved dense map
install(DIRECTORY web DESTINATION share/${PROJECT_NAME})
install(PROGRAMS
  scripts/bt_viewer.py
  scripts/dense_map.py
  scripts/map_render.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
