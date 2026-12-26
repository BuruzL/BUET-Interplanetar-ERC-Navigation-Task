cmake_minimum_required(VERSION 3.16)
project(rover_control LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

# ---- ros2_control controller plugin -----------------------------------------
set(CTRL_DEPS
  controller_interface hardware_interface pluginlib rclcpp rclcpp_lifecycle
  realtime_tools geometry_msgs nav_msgs std_msgs std_srvs tf2_msgs urdf)
foreach(d ${CTRL_DEPS})
  find_package(${d} REQUIRED)
endforeach()

add_library(rover_control_plugins SHARED src/swerve_drive_controller.cpp)
target_compile_features(rover_control_plugins PUBLIC cxx_std_17)
target_include_directories(rover_control_plugins PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/rover_control>)
ament_target_dependencies(rover_control_plugins ${CTRL_DEPS})
pluginlib_export_plugin_description_file(controller_interface rover_control_plugin.xml)

install(DIRECTORY include/ DESTINATION include/rover_control)
install(TARGETS rover_control_plugins
  EXPORT export_rover_control
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)

# ---- configuration -----------------------------------------------------------
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_swerve_kinematics test/test_swerve_kinematics.cpp)
  target_include_directories(test_swerve_kinematics PRIVATE include)
  ament_target_dependencies(test_swerve_kinematics urdf)
endif()

ament_export_targets(export_rover_control HAS_LIBRARY_TARGET)
ament_export_dependencies(${CTRL_DEPS})
ament_package()
