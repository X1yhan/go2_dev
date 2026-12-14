cmake_minimum_required(VERSION 3.8)
project(rm75_manipulation)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(${PROJECT_NAME})

install(DIRECTORY rviz launch worlds
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE)

install(PROGRAMS
  scripts/arm_bench_language.py
  scripts/arm_bench_object_detector.py
  scripts/arm_bench_planning_scene.py
  scripts/arm_bench_record.py
  scripts/arm_bench_task.py
  scripts/arm_bench_visual_grasp.py
  scripts/arm_bench_vla.py
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY scripts/arm_bench DESTINATION lib/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE)

find_package(ignition-gazebo6 QUIET)
if(ignition-gazebo6_FOUND)
  find_package(ignition-transport11 REQUIRED)
  find_package(ignition-msgs8 REQUIRED)
  add_library(arm_bench_grasp_system SHARED src/arm_bench_grasp_system.cc)
  target_compile_features(arm_bench_grasp_system PRIVATE cxx_std_17)
  target_link_libraries(arm_bench_grasp_system PRIVATE
    ignition-gazebo6::ignition-gazebo6
    ignition-transport11::core
    ignition-msgs8::ignition-msgs8
  )
  install(TARGETS arm_bench_grasp_system LIBRARY DESTINATION lib)
endif()

ament_package()
