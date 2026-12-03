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
if(BUILD_TESTING)
  set(mission_test "${CMAKE_CURRENT_SOURCE_DIR}/../../tests/${PROJECT_NAME}/test_mission.py")
  if(NOT EXISTS "${mission_test}")
    set(mission_test "${CMAKE_CURRENT_SOURCE_DIR}/test/test_mission.py")
  endif()
  if(EXISTS "${mission_test}")
    find_package(ament_cmake_pytest REQUIRED)
    ament_add_pytest_test(test_mission "${mission_test}"
      APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR})
  endif()
endif()
ament_package()
