cmake_minimum_required(VERSION 3.8)
project(dddmr_coop_navigation)
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS
  scripts/coop_mission_coordinator scripts/peer_obstacle_bridge
  scripts/process_agent scripts/motion_guard
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
ament_package()
