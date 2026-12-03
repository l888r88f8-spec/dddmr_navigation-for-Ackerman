#pragma once

#include <Eigen/Geometry>

#include <builtin_interfaces/msg/time.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/header.hpp>
#include <tf2_ros/buffer.hpp>

#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "local_planner/mppi_cuda_obstacles.h"
#include "local_planner/mppi_gpu_local_grid.h"

namespace local_planner
{

struct MppiGpuLocalGridRosConfig
{
  bool shadow_enabled = false;
  std::string cloud_topic = "localization/current_lidar";
  std::string cloud_qos = "sensor_data";
  std::string obstacle_cloud_topic = "local_grid/obstacle_cloud";
  std::string ground_cloud_topic = "local_grid/ground_cloud";
  std::string map_frame = "map";
  std::string base_frame = "base_link";
  std::string sensor_frame = "hesai_lidar";
  double max_stamp_age_sec = 0.8;
  double sensor_height_fallback = 0.40;
  bool publish_debug_clouds = true;
  double status_log_period_sec = 0.0;
  MppiGpuLocalGridConfig grid;
};

struct MppiGpuLocalGridPlanarSnapshot
{
  bool valid = false;
  bool perception_unavailable = false;
  std::uint64_t sequence = 0;
  double stamp_sec = 0.0;
  Eigen::Isometry3d map_from_base{Eigen::Isometry3d::Identity()};
  MppiPlanarObstacleGrid host_grid;
  std::size_t active_obstacle_voxels = 0;
  double gpu_total_ms = -1.0;
  double device_bind_ms = -1.0;
};

struct MppiGpuLocalGridShadowStatus
{
  bool ready = false;
  std::uint64_t frames_received = 0;
  std::uint64_t frames_processed = 0;
  std::uint64_t frames_dropped_stale = 0;
  std::uint64_t frames_dropped_tf = 0;
  std::uint64_t frames_dropped_error = 0;
  double last_stamp_sec = 0.0;
  std::string last_error;
  MppiGpuLocalGridStats last_stats;
};

bool extractPointCloud2ToMapPoints(
  const sensor_msgs::msg::PointCloud2 & msg,
  const Eigen::Isometry3d & map_from_cloud,
  bool cloud_already_in_map,
  std::vector<MppiGpuPoint3f> & out_points,
  std::string & error);

sensor_msgs::msg::PointCloud2 makePointCloud2FromGpuPoints(
  const std::vector<MppiGpuPoint3f> & points,
  const std_msgs::msg::Header & header);

MppiGpuPose3d toMppiGpuPose3d(const Eigen::Isometry3d & map_from_base);

bool isCloudStampAcceptable(
  const builtin_interfaces::msg::Time & stamp,
  const rclcpp::Time & now,
  double max_age_sec,
  std::string & reason);

void deriveDefaultGpuLocalGridWindow(
  double max_range,
  double voxel_size,
  double planar_min_z,
  double planar_max_z,
  int & out_window_xy,
  int & out_window_z);

class MppiGpuLocalGridRosAdapter
{
public:
  // Offline/test constructor: creates no ROS node, subscription, or publishers.
  explicit MppiGpuLocalGridRosAdapter(
    const MppiGpuLocalGridRosConfig & config,
    std::unique_ptr<MppiGpuLocalGrid> grid = nullptr);

  // Live ROS constructor: subscribes on a dedicated MutuallyExclusive callback
  // group and publishes gpu_local_grid/ground_cloud and
  // gpu_local_grid/obstacle_cloud only when subscribers exist.
  MppiGpuLocalGridRosAdapter(
    rclcpp::Node & node,
    tf2_ros::Buffer & tf_buffer,
    const MppiGpuLocalGridRosConfig & config,
    std::unique_ptr<MppiGpuLocalGrid> grid = nullptr);

  ~MppiGpuLocalGridRosAdapter() = default;
  MppiGpuLocalGridRosAdapter(const MppiGpuLocalGridRosAdapter &) = delete;
  MppiGpuLocalGridRosAdapter & operator=(const MppiGpuLocalGridRosAdapter &) = delete;

  bool initialized(std::string * error = nullptr) const;

  bool ingestCloudWithTransforms(
    const sensor_msgs::msg::PointCloud2 & msg,
    const Eigen::Isometry3d & map_from_cloud,
    const Eigen::Isometry3d & map_from_base,
    const Eigen::Vector3d & sensor_origin_map,
    double now_sec,
    std::string & error);

  bool downloadDebugClouds(
    std::vector<MppiGpuPoint3f> & ground_points,
    std::vector<MppiGpuPoint3f> & obstacle_points,
    std::string & error) const;

  bool acquirePlanarSnapshot(
    MppiCudaObstacles * cuda_obstacles,
    std::uint64_t last_bound_sequence,
    double now_ros_sec,
    MppiGpuLocalGridPlanarSnapshot & out_snapshot,
    std::string & error) const;

  MppiGpuLocalGridShadowStatus status() const;

private:
  void initGrid(std::unique_ptr<MppiGpuLocalGrid> grid);
  void cbCloud(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);

  MppiGpuLocalGridRosConfig config_;
  std::unique_ptr<MppiGpuLocalGrid> grid_;
  mutable std::mutex mutex_;
  bool initialized_ = false;
  std::string init_error_;
  MppiGpuLocalGridShadowStatus status_;
  Eigen::Isometry3d last_map_from_base_{Eigen::Isometry3d::Identity()};
  std::uint64_t scene_sequence_{0};
  mutable std::uint64_t cached_host_grid_sequence_{0};
  mutable MppiPlanarObstacleGrid cached_host_grid_;

  rclcpp::Node * node_ = nullptr;
  tf2_ros::Buffer * tf_buffer_ = nullptr;
  rclcpp::CallbackGroup::SharedPtr cb_group_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_cloud_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_ground_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_obstacle_;
};

}  // namespace local_planner
