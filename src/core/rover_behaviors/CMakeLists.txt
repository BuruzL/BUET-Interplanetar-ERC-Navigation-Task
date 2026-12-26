cmake_minimum_required(VERSION 3.8)
project(rover_behaviors)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(pluginlib REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_behaviors REQUIRED)
find_package(nav2_behavior_tree REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav2_util REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(behaviortree_cpp REQUIRED)

set(dependencies
  rclcpp rclcpp_action pluginlib nav2_core nav2_behaviors nav2_behavior_tree
  nav2_msgs nav2_util geometry_msgs tf2 tf2_ros behaviortree_cpp)

# --- the behaviour plugin, loaded by behavior_server -----------------------
add_library(rover_crab_walk SHARED src/crab_walk.cpp)
target_include_directories(rover_crab_walk PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(rover_crab_walk ${dependencies})

# --- the behaviour-tree client node, loaded by bt_navigator ---------------
add_library(rover_crab_walk_bt_node SHARED src/crab_walk_action.cpp)
ament_target_dependencies(rover_crab_walk_bt_node ${dependencies})
target_compile_definitions(rover_crab_walk_bt_node PRIVATE BT_PLUGIN_EXPORT)

install(TARGETS rover_crab_walk rover_crab_walk_bt_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(FILES crab_walk_plugin.xml DESTINATION share/${PROJECT_NAME})

pluginlib_export_plugin_description_file(nav2_core crab_walk_plugin.xml)

ament_export_include_directories(include)
ament_export_libraries(rover_crab_walk)
ament_export_dependencies(${dependencies})
ament_package()
