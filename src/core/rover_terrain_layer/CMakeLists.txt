cmake_minimum_required(VERSION 3.8)
project(rover_terrain_layer)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(pluginlib REQUIRED)
find_package(grid_map_ros REQUIRED)
find_package(grid_map_core REQUIRED)
find_package(grid_map_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(rcl_interfaces REQUIRED)

set(dependencies
  rclcpp
  nav2_costmap_2d
  pluginlib
  grid_map_ros
  grid_map_core
  grid_map_msgs
  tf2
  tf2_ros
  rcl_interfaces
)

add_library(${PROJECT_NAME} SHARED src/terrain_layer.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(${PROJECT_NAME} ${dependencies})

install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(FILES terrain_layer_plugin.xml DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  # Header-only cost model: no ROS needed, so this runs fast and in isolation.
  ament_add_gtest(test_terrain_cost test/test_terrain_cost.cpp)
  target_include_directories(test_terrain_cost PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include)
endif()

pluginlib_export_plugin_description_file(nav2_costmap_2d terrain_layer_plugin.xml)

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_dependencies(${dependencies})
ament_package()
