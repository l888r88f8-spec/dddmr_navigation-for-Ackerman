cmake_minimum_required(VERSION 3.5)
project(global_planner)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(std_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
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
find_package(pluginlib REQUIRED)
find_package(pcl_conversions REQUIRED)

find_package(PCL REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(perception_3d REQUIRED)
find_package(dddmr_sys_core REQUIRED)

set(dependencies
  rclcpp
  rclcpp_action
  rclcpp_lifecycle
  rclcpp_components
  std_msgs
  diagnostic_msgs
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
  perception_3d
  dddmr_sys_core
)

include_directories(
  include
  ${dddmr_sys_core_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)

# a_star_on_graph
add_library(a_star_on_graph SHARED
  src/a_star_on_pc.cpp
  src/a_star_on_pre_graph.cpp
  src/legacy_scene_adapter.cpp
  src/scene_pipeline.cpp
)
target_link_libraries(a_star_on_graph
  ${PCL_LIBRARIES}
)
ament_target_dependencies(a_star_on_graph
  ${dependencies}
)

# forward_hybrid_a_star
add_library(forward_hybrid_a_star SHARED
  src/forward_hybrid_a_star.cpp
)
target_link_libraries(forward_hybrid_a_star
  a_star_on_graph
  ${PCL_LIBRARIES}
)
ament_target_dependencies(forward_hybrid_a_star
  ${dependencies}
)

# global_planner
add_library(global_planner SHARED
  src/global_planner.cpp
)
target_link_libraries(global_planner
  a_star_on_graph
  forward_hybrid_a_star
)
ament_target_dependencies(global_planner
  ${dependencies}
)

# dynamic_window_aware_global_planner
add_library(dynamic_window_aware_global_planner SHARED
  src/dynamic_window_aware_global_planner.cpp
)
target_link_libraries(dynamic_window_aware_global_planner
  global_planner
)
ament_target_dependencies(dynamic_window_aware_global_planner
  ${dependencies}
)

#global_planner_node
add_executable(global_planner_node
  src/global_planner_node.cpp
)
target_link_libraries(global_planner_node 
  dynamic_window_aware_global_planner
)
ament_target_dependencies(global_planner_node
  ${dependencies}
)

#occupancy2ground
add_executable(occupancy2ground
  utils/occupancy2ground.cpp
)
target_link_libraries(occupancy2ground 
  ${PCL_LIBRARIES}
)
ament_target_dependencies(occupancy2ground
  ${dependencies}
)

set(planner_test_dir "${CMAKE_CURRENT_SOURCE_DIR}/../../tests/dddmr_global_planner")
if(NOT IS_DIRECTORY "${planner_test_dir}")
  set(planner_test_dir "${CMAKE_CURRENT_SOURCE_DIR}/test")
endif()

if(EXISTS "${planner_test_dir}/dummy_pc_pub.cpp")
  add_executable(dummy_pc_publisher "${planner_test_dir}/dummy_pc_pub.cpp")
  target_link_libraries(dummy_pc_publisher ${PCL_LIBRARIES})
  ament_target_dependencies(dummy_pc_publisher ${dependencies})
  install(TARGETS dummy_pc_publisher RUNTIME DESTINATION lib/${PROJECT_NAME})
endif()

install(TARGETS
  a_star_on_graph
  forward_hybrid_a_star
  global_planner
  dynamic_window_aware_global_planner
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

#install node
install(TARGETS
  global_planner_node
  occupancy2ground
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include/
)

install(DIRECTORY
  launch
  config
  rviz
  data
  DESTINATION share/${PROJECT_NAME}/
)

# Install Python executables
install(PROGRAMS
  script/example_client.py
  script/dwa_global_planner_client.py
  script/static_transform_from_params.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_export_include_directories(include)
ament_export_libraries(a_star_on_graph forward_hybrid_a_star global_planner dynamic_window_aware_global_planner)
ament_export_dependencies(${dependencies})

if(BUILD_TESTING AND EXISTS "${planner_test_dir}/test_legacy_scene_backends.cpp")
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_legacy_scene_backends
    "${planner_test_dir}/test_legacy_scene_backends.cpp"
    SKIP_LINKING_MAIN_LIBRARIES
  )
  target_link_libraries(test_legacy_scene_backends
    a_star_on_graph
    ${PCL_LIBRARIES}
  )
  ament_target_dependencies(test_legacy_scene_backends
    ${dependencies}
  )

  ament_add_gtest(test_scene_pipeline
    "${planner_test_dir}/test_scene_pipeline.cpp"
    SKIP_LINKING_MAIN_LIBRARIES
  )
  target_link_libraries(test_scene_pipeline
    a_star_on_graph
    forward_hybrid_a_star
    ${PCL_LIBRARIES}
  )
  ament_target_dependencies(test_scene_pipeline
    ${dependencies}
  )
endif()

ament_package()
