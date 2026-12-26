cmake_minimum_required(VERSION 3.16)
project(steadywin_hardware LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(std_srvs REQUIRED)

add_library(steadywin_hardware SHARED src/steadywin_system.cpp)
target_compile_features(steadywin_hardware PUBLIC cxx_std_17)
target_include_directories(steadywin_hardware PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/steadywin_hardware>)
ament_target_dependencies(steadywin_hardware
  hardware_interface pluginlib rclcpp rclcpp_lifecycle diagnostic_msgs std_srvs)

pluginlib_export_plugin_description_file(hardware_interface steadywin_hardware_plugin.xml)

install(DIRECTORY include/ DESTINATION include/steadywin_hardware)
install(TARGETS steadywin_hardware
  EXPORT export_steadywin_hardware
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

ament_export_targets(export_steadywin_hardware HAS_LIBRARY_TARGET)
ament_export_dependencies(hardware_interface pluginlib rclcpp rclcpp_lifecycle diagnostic_msgs std_srvs)
ament_package()
