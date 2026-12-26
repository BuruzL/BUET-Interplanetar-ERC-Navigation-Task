cmake_minimum_required(VERSION 3.16)
project(fastdem_ros2)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
  message(STATUS "Setting build type to '${CMAKE_BUILD_TYPE}' as none was specified.")
endif()

###############
## Dependencies
###############

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(grid_map_ros REQUIRED)
find_package(grid_map_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(nav_msgs REQUIRED)        

find_package(fastdem REQUIRED)

###########
## Build ##
###########

add_executable(fastdem_node
  src/fastdem_ros_node.cpp
)

add_executable(gridmap_to_costmap
  src/gridmap_to_costmap.cpp
)

target_compile_features(gridmap_to_costmap PUBLIC cxx_std_17)

target_include_directories(fastdem_node PRIVATE
  include
)

ament_target_dependencies(fastdem_node
  rclcpp
  tf2_ros
  tf2_eigen
  sensor_msgs
  std_srvs
  grid_map_ros
  grid_map_msgs
  visualization_msgs
)

ament_target_dependencies(gridmap_to_costmap
  rclcpp
  grid_map_ros
  grid_map_msgs
  nav_msgs
)

target_link_libraries(fastdem_node
  fastdem::fastdem
)

#############
## Install ##
#############

install(TARGETS fastdem_node gridmap_to_costmap
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()