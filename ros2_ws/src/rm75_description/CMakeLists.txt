cmake_minimum_required(VERSION 3.8)
project(rm75_description)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(${PROJECT_NAME})

install(FILES LICENSE.rm_models LICENSE.ros2_rm_robot DESTINATION share/${PROJECT_NAME})
install(DIRECTORY urdf meshes
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE)

install(PROGRAMS
  scripts/build_arm_model.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
