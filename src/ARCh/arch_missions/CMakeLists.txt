cmake_minimum_required(VERSION 3.8)
project(arch_missions)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(rover_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(lifecycle_msgs REQUIRED)

# Task 12 mission behaviour tree executor
add_executable(mission_bt src/mission_bt.cpp)
target_compile_features(mission_bt PUBLIC cxx_std_17)
ament_target_dependencies(mission_bt rclcpp rclcpp_action behaviortree_cpp nav2_msgs
  rover_interfaces std_msgs std_srvs geometry_msgs tf2 tf2_ros ament_index_cpp lifecycle_msgs)
install(TARGETS mission_bt DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch config behavior_trees worlds models rviz foxglove
        DESTINATION share/${PROJECT_NAME})

# PROGRAMS, not FILES: with --symlink-install the executable bit must already
# be set on the source file, or ros2 launch cannot find the executable.
install(PROGRAMS
  scripts/cube_detector.py
  scripts/excavation_server.py
  scripts/map_report.py
  DESTINATION lib/${PROJECT_NAME})

# share/arch_missions/{worlds,models} on GZ_SIM_RESOURCE_PATH (model:// URIs)
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/hooks/gz_sim_resource_path.dsv.in")

ament_package()
