#include <local_planner/local_planner.h>

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace local_planner
{

void Local_Planner::initializeCoopInputs(const std::string & global_frame)
{
  const auto topic = declare_parameter<std::string>("external_obstacle_cloud_topic", "");
  const auto safety = declare_parameter<std::string>("mppi_safety_scale_topic", "");
  coop_obstacle_timeout_ = declare_parameter<double>("external_obstacle_timeout_sec", 0.5);
  if(!std::isfinite(coop_obstacle_timeout_) || coop_obstacle_timeout_ <= 0.0){
    throw std::invalid_argument("external_obstacle_timeout_sec must be finite and positive");
  }
  if(!topic.empty()){
    coop_cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      topic, rclcpp::SensorDataQoS().keep_last(2),
      [this, global_frame](const sensor_msgs::msg::PointCloud2 & msg) {
        if(msg.header.stamp.sec < 0 || msg.header.stamp.nanosec >= 1000000000 ||
          msg.header.frame_id != global_frame || msg.width > 256 || msg.height != 1 ||
          msg.point_step < 12 || msg.point_step > 64 ||
          msg.row_step != msg.width * msg.point_step || msg.data.size() != msg.row_step)
        {
          return;
        }
        const double stamp = rclcpp::Time(msg.header.stamp).seconds();
        const double age = clock_->now().seconds() - stamp;
        if(stamp <= 0.0 || age < -0.15 || age > coop_obstacle_timeout_){
          return;
        }
        std::vector<MppiGpuPoint3f> points;
        std::string error;
        if(msg.width != 0 && !extractPointCloud2ToMapPoints(
            msg, Eigen::Isometry3d::Identity(), true, points, error)){
          return;
        }
        std::lock_guard<std::mutex> lock(coop_input_mutex_);
        if(!points.empty() && !coop_points_.empty() && stamp <= coop_cloud_stamp_){
          return;
        }
        coop_cloud_stamp_ = stamp;
        coop_cloud_received_ = std::chrono::steady_clock::now();
        coop_points_ = std::move(points);
      });
  }
  if(!safety.empty()){
    coop_scale_sub_ = create_subscription<dddmr_coop_msgs::msg::MppiSafetyScale>(
      safety, rclcpp::QoS(2),
      [this](const dddmr_coop_msgs::msg::MppiSafetyScale & msg) {
        if(msg.stamp.sec < 0 || msg.stamp.nanosec >= 1000000000){
          return;
        }
        const double stamp = rclcpp::Time(msg.stamp).seconds();
        const double age = clock_->now().seconds() - stamp;
        if(stamp <= 0.0 || age < -0.15 || age > 0.5 ||
          !std::isfinite(msg.speed_limit_scale) || !std::isfinite(msg.safety_margin_scale) ||
          !std::isfinite(msg.speed_penalty_scale))
        {
          return;
        }
        std::lock_guard<std::mutex> lock(coop_input_mutex_);
        if(rclcpp::Time(coop_scale_.stamp) > rclcpp::Time(msg.stamp)){
          return;
        }
        coop_scale_ = msg;
        coop_scale_received_ = std::chrono::steady_clock::now();
      });
  }
}

std::vector<MppiGpuPoint3f> Local_Planner::coopObstacles() const
{
  std::lock_guard<std::mutex> lock(coop_input_mutex_);
  const double age = clock_->now().seconds() - coop_cloud_stamp_;
  const double received_age =
    std::chrono::duration<double>(std::chrono::steady_clock::now() - coop_cloud_received_).count();
  return age >= -0.15 && age <= coop_obstacle_timeout_ && received_age <= coop_obstacle_timeout_ ?
    coop_points_ : std::vector<MppiGpuPoint3f>{};
}

bool Local_Planner::mergeCoopObstacles(
  const std::vector<MppiGpuPoint3f> & points, const MppiPlanarFrame & frame,
  MppiPlanarObstacleGrid & grid, std::string * reason) const
{
  if(points.empty()){
    return true;
  }
  pcl::PointCloud<pcl::PointXYZI> merged;
  merged.reserve(grid.point_count + points.size());
  const auto append = [&merged](double x, double y) {
      pcl::PointXYZI point;
      point.x = x;
      point.y = y;
      point.z = 0.0f;
      point.intensity = 0.0f;
      merged.push_back(point);
    };
  for(const auto & point : points){
    const Eigen::Vector3d plane = frame.toPlanePoint({point.x, point.y, point.z});
    if(plane.allFinite() && plane.head<2>().norm() <= mppi_gpu_local_grid_config_.grid.max_range &&
      plane.z() >= planar_min_obstacle_z_ && plane.z() <= planar_max_obstacle_z_)
    {
      append(plane.x(), plane.y());
    }
  }
  if(merged.empty()){
    return true;
  }
  for(std::size_t i = 0; i + 1 < grid.points_xy.size(); i += 2){
    append(grid.points_xy[i], grid.points_xy[i + 1]);
  }
  MppiPlanarObstacleGridConfig config;
  config.cell_size = grid.cell_size;
  config.min_obstacle_z = -1.0;
  config.max_obstacle_z = 1.0;
  return buildMppiPlanarObstacleGrid(merged, config, &grid, reason);
}

bool Local_Planner::applyCoopSafetyScale()
{
  dddmr_coop_msgs::msg::MppiSafetyScale scale;
  {
    std::lock_guard<std::mutex> lock(coop_input_mutex_);
    const double age = clock_->now().seconds() - rclcpp::Time(coop_scale_.stamp).seconds();
    const double received_age =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - coop_scale_received_).count();
    if(age >= -0.15 && age <= 0.5 && received_age <= 0.5){
      scale = coop_scale_;
    }
  }
  coop_speed_scale_ = std::clamp(static_cast<double>(scale.speed_limit_scale), 0.0, 1.0);
  const double margin = std::clamp(static_cast<double>(scale.safety_margin_scale), 0.25, 4.0);
  const double penalty = std::clamp(static_cast<double>(scale.speed_penalty_scale), 0.0, 4.0);
  if(margin != coop_margin_scale_ || penalty != coop_penalty_scale_){
    auto critics = nominal_critics_;
    critics.obstacles.collision_margin_distance *= margin;
    critics.prefer_forward.cost_weight *= penalty;
    mppi_critic_manager_.setConfig(critics);
    coop_margin_scale_ = margin;
    coop_penalty_scale_ = penalty;
  }
  return scale.force_stop || coop_speed_scale_ == 0.0 ||
    (coop_speed_scale_ < 1.0 &&
      mppi_controller_.config().vx_max * coop_speed_scale_ < mppi_controller_.config().vx_min);
}

}  // namespace local_planner
