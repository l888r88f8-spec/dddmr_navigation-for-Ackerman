cmake_minimum_required(VERSION 3.5)
project(perception_3d)

# Default to Release only when the caller did not choose a build type and the
# generator supports a single configuration. Explicit user values (e.g. Debug)
# and multi-config generators are left untouched.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
  message(STATUS "perception_3d: CMAKE_BUILD_TYPE empty, defaulting to Release")
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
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
find_package(cv_bridge REQUIRED)
find_package(image_geometry REQUIRED)
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
endif()

find_package(PCL REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)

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
)

include_directories(
  include
  ${PCL_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)

# shared data
add_library(shared_data_sensor SHARED
  src/shared_data.cpp
  src/graph/dynamic_graph.cpp
  src/graph/static_graph.cpp
)
target_link_libraries(shared_data_sensor
  ${PCL_LIBRARIES}
)
ament_target_dependencies(shared_data_sensor
  ${dependencies}
)

# perception_sensor
add_library(perception_sensor SHARED
  src/sensor.cpp
)
target_link_libraries(perception_sensor
  shared_data_sensor
)
ament_target_dependencies(perception_sensor
  ${dependencies}
)

# perception snapshot (standard-library-only immutable compatibility export)
add_library(perception_snapshot SHARED
  src/perception_snapshot.cpp
)

# Immutable unified scene envelope and owned legacy static/cost views.
add_library(scene_snapshot SHARED
  src/scene_snapshot.cpp
)
target_link_libraries(scene_snapshot
  perception_snapshot
  ${PCL_LIBRARIES}
)

# stacked_perception
add_library(stacked_perception SHARED
  src/stacked_perception.cpp
)
target_link_libraries(stacked_perception
  perception_snapshot
  scene_snapshot
  perception_sensor
)
ament_target_dependencies(stacked_perception
  ${dependencies}
)

# stacked_perception_ros
add_library(stacked_perception_ros SHARED
  src/perception_3d_ros.cpp
)
target_link_libraries(stacked_perception_ros
  stacked_perception
)
ament_target_dependencies(stacked_perception_ros
  ${dependencies}
)

#perception 3d ros node 
add_executable(perception_3d_ros_node
  src/perception_3d_node.cpp
)
target_link_libraries(perception_3d_ros_node
  stacked_perception_ros
)
ament_target_dependencies(perception_3d_ros_node
  ${dependencies}
)

# perception_cluster_marking
add_library(cluster_marking SHARED
  plugins/cluster_marking.cpp
)
target_link_libraries(cluster_marking
  perception_sensor
)
ament_target_dependencies(cluster_marking
  ${dependencies}
)

# ground surface filtering
add_library(ground_surface_filter SHARED
  src/ground_surface_filter.cpp
)
target_link_libraries(ground_surface_filter
  ${PCL_LIBRARIES}
)
ament_target_dependencies(ground_surface_filter
  ${dependencies}
)

#depth_camera_lib
add_library(depth_camera_buffer SHARED
  plugins/depth_camera/depth_camera_observation.cpp
  plugins/depth_camera/depth_camera_observation_buffer.cpp
  plugins/depth_camera/frustum_utils.cpp
)
target_link_libraries(depth_camera_buffer
  ${PCL_LIBRARIES}
)
ament_target_dependencies(depth_camera_buffer
  ${dependencies}
)

# layers
add_library(cloud_preprocessor SHARED src/cloud_preprocessor.cpp)
target_link_libraries(cloud_preprocessor ${PCL_LIBRARIES})
ament_target_dependencies(cloud_preprocessor ${dependencies})
add_executable(shared_cloud_preprocessor_node src/shared_cloud_preprocessor_node.cpp)
target_link_libraries(shared_cloud_preprocessor_node cloud_preprocessor)
ament_target_dependencies(shared_cloud_preprocessor_node ${dependencies})

add_library(layers SHARED
  plugins/nothing_layer.cpp
  plugins/no_entry_layer.cpp
  plugins/speed_limit_layer.cpp
  plugins/static_layer.cpp
  plugins/path_blocked_strategy.cpp
  plugins/multilayer_spinning_lidar.cpp
  plugins/depth_camera/depth_camera_layer.cpp
)
target_link_libraries(layers
  cluster_marking depth_camera_buffer ground_surface_filter stacked_perception_ros cloud_preprocessor
)
ament_target_dependencies(layers
  ${dependencies}
)

# everything utils
set(utils_dependencies
  rclcpp
  sensor_msgs
  builtin_interfaces
  pcl_conversions
  cv_bridge
  image_geometry
)
add_executable(depthimg2pointcloud_node utils/depthimg2pointcloud_node.cpp)
target_link_libraries(depthimg2pointcloud_node
  ${PCL_LIBRARIES}
  ${OpenCV_LIBRARIES}
)
ament_target_dependencies(depthimg2pointcloud_node
  ${utils_dependencies}
)

install(TARGETS
  shared_data_sensor
  perception_sensor
  perception_snapshot
  scene_snapshot
  stacked_perception
  stacked_perception_ros
  depth_camera_buffer
  cluster_marking
  ground_surface_filter
  cloud_preprocessor
  layers
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

#install node
install(TARGETS
  perception_3d_ros_node
  shared_cloud_preprocessor_node
  depthimg2pointcloud_node
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include/
)

install(DIRECTORY
  launch
  config
  rviz
  map
  DESTINATION share/${PROJECT_NAME}/
)

install(FILES perception_3d_plugins.xml
  DESTINATION share/${PROJECT_NAME}
)

ament_export_include_directories(include)
ament_export_libraries(shared_data_sensor perception_sensor perception_snapshot scene_snapshot stacked_perception stacked_perception_ros cluster_marking ground_surface_filter cloud_preprocessor depth_camera_buffer layers)
ament_export_dependencies(${dependencies})
pluginlib_export_plugin_description_file(perception_3d perception_3d_plugins.xml)

if(BUILD_TESTING)
  set(perception_test_dir "${CMAKE_CURRENT_SOURCE_DIR}/../../tests/dddmr_perception_3d")
  if(NOT IS_DIRECTORY "${perception_test_dir}")
    set(perception_test_dir "${CMAKE_CURRENT_SOURCE_DIR}/test")
  endif()

  if(EXISTS "${perception_test_dir}/test_observation_cache.cpp")
    ament_add_gtest(test_observation_cache "${perception_test_dir}/test_observation_cache.cpp")
    target_link_libraries(test_observation_cache stacked_perception ${PCL_LIBRARIES})
    ament_target_dependencies(test_observation_cache ${dependencies})
  endif()

  if(EXISTS "${perception_test_dir}/test_perception_snapshot.cpp")
    ament_add_gtest(test_perception_snapshot "${perception_test_dir}/test_perception_snapshot.cpp")
    target_link_libraries(test_perception_snapshot perception_snapshot)
  endif()

  if(EXISTS "${perception_test_dir}/test_scene_snapshot.cpp")
    ament_add_gtest(test_scene_snapshot "${perception_test_dir}/test_scene_snapshot.cpp")
    target_link_libraries(test_scene_snapshot
      scene_snapshot
      stacked_perception
      perception_sensor
      perception_snapshot
      shared_data_sensor
      ${PCL_LIBRARIES})
    ament_target_dependencies(test_scene_snapshot ${dependencies})
  endif()

  if(EXISTS "${perception_test_dir}/test_static_snapshot_export.cpp")
    ament_add_gtest(test_static_snapshot_export "${perception_test_dir}/test_static_snapshot_export.cpp")
    target_link_libraries(test_static_snapshot_export
      stacked_perception
      perception_sensor
      perception_snapshot
      shared_data_sensor
      ${PCL_LIBRARIES})
    ament_target_dependencies(test_static_snapshot_export ${dependencies})
  endif()

  if(EXISTS "${perception_test_dir}/test_cloud_preprocessor.cpp")
    ament_add_gtest(test_cloud_preprocessor "${perception_test_dir}/test_cloud_preprocessor.cpp")
    target_link_libraries(test_cloud_preprocessor cloud_preprocessor ${PCL_LIBRARIES})
    ament_target_dependencies(test_cloud_preprocessor ${dependencies})
  endif()

  if(EXISTS "${perception_test_dir}/test_preprocessed_lidar.cpp")
    ament_add_gtest(test_preprocessed_lidar "${perception_test_dir}/test_preprocessed_lidar.cpp")
    target_link_libraries(test_preprocessed_lidar layers cloud_preprocessor ${PCL_LIBRARIES})
    ament_target_dependencies(test_preprocessed_lidar ${dependencies})
  endif()

  if(EXISTS "${perception_test_dir}/test_global_lidar_export.cpp")
    ament_add_gtest(test_global_lidar_export "${perception_test_dir}/test_global_lidar_export.cpp")
    target_link_libraries(test_global_lidar_export layers cloud_preprocessor ${PCL_LIBRARIES})
    ament_target_dependencies(test_global_lidar_export ${dependencies})
  endif()

  if(EXISTS "${perception_test_dir}/test_parameter_utils.cpp")
    ament_add_gtest(test_parameter_utils "${perception_test_dir}/test_parameter_utils.cpp")
    ament_target_dependencies(test_parameter_utils ${dependencies})
  endif()

  if(EXISTS "${perception_test_dir}/test_static_layer_parameters.cpp")
    ament_add_gtest(test_static_layer_parameters "${perception_test_dir}/test_static_layer_parameters.cpp")
    target_link_libraries(test_static_layer_parameters layers ${PCL_LIBRARIES})
    ament_target_dependencies(test_static_layer_parameters ${dependencies})
  endif()

  if(EXISTS "${perception_test_dir}/test_ground_surface_filter.cpp")
    ament_add_gtest(test_ground_surface_filter "${perception_test_dir}/test_ground_surface_filter.cpp")
    target_link_libraries(test_ground_surface_filter ground_surface_filter ${PCL_LIBRARIES})
    ament_target_dependencies(test_ground_surface_filter ${dependencies})
  endif()
endif()

ament_package()
