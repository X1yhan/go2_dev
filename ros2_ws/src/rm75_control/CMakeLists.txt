cmake_minimum_required(VERSION 3.8)
project(rm75_control)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(${PROJECT_NAME})

install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE)

install(PROGRAMS
  scripts/arm_bench_home.py
  scripts/arm_bench_teleop.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
