#ifndef PERCEPTION_3D_CLOUD_PREPROCESSOR_H_
#define PERCEPTION_3D_CLOUD_PREPROCESSOR_H_

#include <Eigen/Geometry>
#include <cmath>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <rclcpp/time.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

namespace perception_3d
{

// True for finite points inside the inclusive vehicle-body XY radius.
inline bool IsWithinXYRadius(double x, double y, double radius)
{
  return std::isfinite(x) && std::isfinite(y) && std::isfinite(radius) &&
         radius >= 0.0 && x * x + y * y <= radius * radius;
}

struct CloudPreprocessorConfig
{
  double window = 6.0;
  double min_height = -0.12;
  double max_height = 2.0;
  double voxel_size = 0.1;
};

// Crop to a body-XY circle, filter height, and voxelize in body coordinates,
// then publish stable world coordinates.
pcl::PointCloud<pcl::PointXYZ> PreprocessCloud(
  const pcl::PointCloud<pcl::PointXYZ> & input,
  const Eigen::Affine3d & sensor_to_body,
  const Eigen::Affine3d & body_to_global,
  const CloudPreprocessorConfig & config);

// Filter a global-frame terrain cloud (intensity = height above local ground)
// by minimum obstacle intensity, body-XY radius, and body-Z bounds, then voxelize.
pcl::PointCloud<pcl::PointXYZ> PreprocessTerrainCloud(
  const pcl::PointCloud<pcl::PointXYZI> & input,
  const Eigen::Affine3d & body_to_global,
  const CloudPreprocessorConfig & config,
  double min_obstacle_intensity);

sensor_msgs::msg::PointCloud2 MakePreprocessedCloudMessage(
  const pcl::PointCloud<pcl::PointXYZ> & cloud,
  const std_msgs::msg::Header & acquisition_header,
  const std::string & global_frame);

bool IsCloudStampFresh(
  const builtin_interfaces::msg::Time & stamp,
  const rclcpp::Time & now, double max_age);

}  // namespace perception_3d
#endif
