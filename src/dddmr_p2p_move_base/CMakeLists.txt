cmake_minimum_required(VERSION 3.5)
project(p2p_move_base)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_gtest REQUIRED)
find_package(Threads REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(message_filters REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(angles REQUIRED)
find_package(pluginlib REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(local_planner REQUIRED)
find_package(recovery_behaviors REQUIRED)
find_package(dddmr_sys_core REQUIRED)

find_package(PCL REQUIRED)

set(dependencies
  rclcpp
  rclcpp_action
  rclcpp_lifecycle
  rclcpp_components
  std_msgs
  std_srvs
  sensor_msgs
  visualization_msgs
  nav_msgs
  geometry_msgs
  builtin_interfaces
  message_filters
  tf2_ros
  tf2
  tf2_geometry_msgs
  tf2_eigen
  pluginlib
  pcl_conversions
  angles
  local_planner
  recovery_behaviors
  dddmr_sys_core
)

include_directories(
  include
  ${PCL_INCLUDE_DIRS}
  ${dddmr_sys_core_INCLUDE_DIRS}
)

# p2p_fsm
add_library(p2p_fsm SHARED
  src/p2p_fsm.cpp
)
target_link_libraries(p2p_fsm
  ${PCL_LIBRARIES}
)
ament_target_dependencies(p2p_fsm
  ${dependencies}
)

# p2p_global_plan_manager
add_library(p2p_global_plan_manager SHARED
  src/p2p_global_plan_manager.cpp
)
target_link_libraries(p2p_global_plan_manager
  ${PCL_LIBRARIES}
)
ament_target_dependencies(p2p_global_plan_manager
  ${dependencies}
)

add_library(p2p_navigation_fault_policy SHARED
  src/navigation_fault_policy.cpp
)
ament_target_dependencies(p2p_navigation_fault_policy
  ${dependencies}
)

add_library(p2p_runtime_budget_monitor SHARED
  src/runtime_budget_monitor.cpp
)
ament_target_dependencies(p2p_runtime_budget_monitor
  rclcpp
)

# p2p_mov2_base
add_library(p2p_mov2_base SHARED
  src/p2p_move_base.cpp
  src/execution_worker.cpp
)
set_target_properties(p2p_mov2_base PROPERTIES
  CXX_STANDARD 17
  CXX_STANDARD_REQUIRED ON
)
target_link_libraries(p2p_mov2_base
  p2p_fsm
  p2p_global_plan_manager
  p2p_navigation_fault_policy
  p2p_runtime_budget_monitor
  Threads::Threads
)
ament_target_dependencies(p2p_mov2_base
  ${dependencies}
)

#p2p_move_base_node
add_executable(p2p_move_base_node
  src/p2p_move_base_node.cpp
)
target_link_libraries(p2p_move_base_node 
  p2p_mov2_base
)
ament_target_dependencies(p2p_move_base_node
  ${dependencies}
)

install(TARGETS
  p2p_fsm
  p2p_mov2_base
  p2p_global_plan_manager
  p2p_navigation_fault_policy
  p2p_runtime_budget_monitor
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

#install node
install(TARGETS
  p2p_move_base_node
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include/
)

install(DIRECTORY
  launch
  config
  rviz
  DESTINATION share/${PROJECT_NAME}/
)

# Install Python executables
install(PROGRAMS
  script/clicked2goal.py
  script/tare_to_p2p_bridge.py
  DESTINATION lib/${PROJECT_NAME}
)


ament_export_include_directories(include)
ament_export_libraries(
  p2p_fsm
  p2p_mov2_base
  p2p_global_plan_manager
  p2p_navigation_fault_policy
  p2p_runtime_budget_monitor
)
ament_export_dependencies(${dependencies})

if(BUILD_TESTING)
  set(local_test_dir "${CMAKE_CURRENT_SOURCE_DIR}/../../tests/dddmr_p2p_move_base")
  if(NOT IS_DIRECTORY "${local_test_dir}")
    set(local_test_dir "${CMAKE_CURRENT_SOURCE_DIR}/test")
  endif()

  if(EXISTS "${local_test_dir}/test_navigation_launch_parameters.py")
    find_package(ament_cmake_pytest REQUIRED)
    ament_add_pytest_test(test_navigation_launch_parameters
      "${local_test_dir}/test_navigation_launch_parameters.py"
      ENV PYTHONDONTWRITEBYTECODE=1
    )
  endif()

  if(EXISTS "${local_test_dir}/test_navigation_parameter_integration.py")
    find_package(ament_cmake_pytest REQUIRED)
    ament_add_pytest_test(test_navigation_parameter_integration
      "${local_test_dir}/test_navigation_parameter_integration.py"
      ENV PYTHONDONTWRITEBYTECODE=1
          ROS_DOMAIN_ID=187
          ROS_LOCALHOST_ONLY=1
          ROS_LOG_DIR=/tmp/dddmr_verify_ros_logs
      TIMEOUT 180
    )
    set_tests_properties(test_navigation_parameter_integration PROPERTIES RUN_SERIAL TRUE)
  endif()

  ament_add_gtest(test_parameter_utils
    "${local_test_dir}/test_parameter_utils.cpp"
  )
  ament_target_dependencies(test_parameter_utils
    rclcpp
  )

  ament_add_gtest(test_navigation_fault_policy
    "${local_test_dir}/test_navigation_fault_policy.cpp"
  )
  target_link_libraries(test_navigation_fault_policy
    p2p_navigation_fault_policy
  )
  ament_target_dependencies(test_navigation_fault_policy
    ${dependencies}
  )

  ament_add_gtest(test_runtime_budget_monitor
    "${local_test_dir}/test_runtime_budget_monitor.cpp"
  )
  target_link_libraries(test_runtime_budget_monitor
    p2p_runtime_budget_monitor
  )
  ament_target_dependencies(test_runtime_budget_monitor
    rclcpp
  )

  foreach(test_name IN ITEMS test_pause_aware_watchdog test_rpc_call_guard
      test_publish_feedback_if_active)
    if(EXISTS "${local_test_dir}/${test_name}.cpp")
      ament_add_gtest(${test_name} "${local_test_dir}/${test_name}.cpp")
    endif()
  endforeach()

  if(EXISTS "${local_test_dir}/test_p2p_move_base_config.cpp")
    ament_add_gtest(test_p2p_move_base_config
      "${local_test_dir}/test_p2p_move_base_config.cpp"
    )
    target_compile_definitions(test_p2p_move_base_config PRIVATE
      P2P_MOVE_BASE_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
    )
    ament_target_dependencies(test_p2p_move_base_config local_planner)
  endif()

  if(EXISTS "${local_test_dir}/test_execution_worker.cpp")
    ament_add_gtest(test_execution_worker
      "${local_test_dir}/test_execution_worker.cpp"
      src/execution_worker.cpp
    )
    set_target_properties(test_execution_worker PROPERTIES
      CXX_STANDARD 17
      CXX_STANDARD_REQUIRED ON
    )
    target_link_libraries(test_execution_worker Threads::Threads)
  endif()
endif()

ament_package()
