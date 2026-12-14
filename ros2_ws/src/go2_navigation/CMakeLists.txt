cmake_minimum_required(VERSION 3.8)
project(go2_navigation)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config rviz launch worlds
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE)

install(PROGRAMS
  scripts/go2_follow_route.py
  scripts/go2_patrol_node.py
  DESTINATION lib/${PROJECT_NAME})

install(FILES scripts/go2_patrol.py scripts/go2_waypoints.py DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY scripts/go2_navigation DESTINATION lib/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE)

ament_package()
