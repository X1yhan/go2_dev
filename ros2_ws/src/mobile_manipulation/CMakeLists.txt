cmake_minimum_required(VERSION 3.8)
project(mobile_manipulation)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE)

install(PROGRAMS
  scripts/chase_grasp.py
  scripts/grasp_ball.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
