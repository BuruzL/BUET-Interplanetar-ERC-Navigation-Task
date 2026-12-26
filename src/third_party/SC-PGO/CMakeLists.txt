cmake_minimum_required(VERSION 3.8)
project(aloam_velodyne)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -O3 -g)
endif()

# ROS 2 requires C++17
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(image_transport REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)

find_package(PCL REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Ceres REQUIRED)
find_package(OpenMP REQUIRED)
find_package(GTSAM REQUIRED QUIET)

include_directories(
  include
  ${PCL_INCLUDE_DIRS}
  ${CERES_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
  ${GTSAM_INCLUDE_DIR}
)

add_executable(ascanRegistration src/scanRegistration.cpp)
ament_target_dependencies(ascanRegistration rclcpp std_msgs geometry_msgs nav_msgs sensor_msgs cv_bridge pcl_conversions tf2 tf2_ros tf2_geometry_msgs)
target_link_libraries(ascanRegistration ${PCL_LIBRARIES} ${OpenCV_LIBS})

add_executable(alaserOdometry src/laserOdometry.cpp)
ament_target_dependencies(alaserOdometry rclcpp std_msgs geometry_msgs nav_msgs sensor_msgs cv_bridge pcl_conversions tf2 tf2_ros tf2_geometry_msgs)
target_link_libraries(alaserOdometry ${PCL_LIBRARIES} ${CERES_LIBRARIES})

add_executable(alaserMapping src/laserMapping.cpp)
ament_target_dependencies(alaserMapping rclcpp std_msgs geometry_msgs nav_msgs sensor_msgs cv_bridge pcl_conversions tf2 tf2_ros tf2_geometry_msgs)
target_link_libraries(alaserMapping ${PCL_LIBRARIES} ${CERES_LIBRARIES})

add_executable(alaserPGO 
  src/laserPosegraphOptimization.cpp
  include/scancontext/Scancontext.cpp
)
ament_target_dependencies(alaserPGO rclcpp std_msgs geometry_msgs nav_msgs sensor_msgs cv_bridge pcl_conversions tf2 tf2_ros tf2_geometry_msgs)
target_compile_options(alaserPGO PRIVATE ${OpenMP_CXX_FLAGS})
target_link_libraries(alaserPGO 
  ${PCL_LIBRARIES} 
  ${CERES_LIBRARIES}
  ${OpenMP_CXX_FLAGS}
  gtsam
)

install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}
)

install(TARGETS
  ascanRegistration
  alaserOdometry
  alaserMapping
  alaserPGO
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()