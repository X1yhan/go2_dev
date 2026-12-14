cmake_minimum_required(VERSION 3.8)
project(go2_control)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(${PROJECT_NAME})

install(DIRECTORY config rviz launch worlds
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE)

install(PROGRAMS
  scripts/go2_teleop.py
  scripts/go2_trot.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
