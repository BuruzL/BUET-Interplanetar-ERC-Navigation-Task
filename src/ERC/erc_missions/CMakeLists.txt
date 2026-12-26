cmake_minimum_required(VERSION 3.8)
project(erc_missions)
find_package(ament_cmake REQUIRED)
install(DIRECTORY worlds models config launch examples DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/mesh_to_polygon.py scripts/generate_keepout_mask.py
  scripts/extract_landmarks.py scripts/nav_config.py scripts/aruco_localizer.py
  scripts/mission.py scripts/plot_routes.py scripts/generate_test_goals.py scripts/check_runs.py
  DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/erc_geometry.py scripts/aruco_math.py DESTINATION lib/${PROJECT_NAME})
install(FILES README_NAVIGATION.md DESTINATION share/${PROJECT_NAME})
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/hooks/gz_sim_resource_path.dsv.in")
ament_package()
