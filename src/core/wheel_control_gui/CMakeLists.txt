cmake_minimum_required(VERSION 3.8)
project(wheel_control_gui)

find_package(ament_cmake REQUIRED)

# The app is plain Python run from share/ (main.py + rover/ + web/), exactly
# as it runs standalone; the executable below is a thin launcher for it.
install(DIRECTORY app/ DESTINATION share/${PROJECT_NAME}/app
        PATTERN "__pycache__" EXCLUDE
        PATTERN "can_logs" EXCLUDE)
install(PROGRAMS scripts/wheel_control_gui DESTINATION lib/${PROJECT_NAME})

ament_package()
