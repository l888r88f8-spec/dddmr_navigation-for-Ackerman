#include "local_planner/mppi_gpu_local_grid_ros.h"
#include <cstdint>

#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2/exceptions.hpp>
#include <tf2_eigen/tf2_eigen.hpp>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <string>
#include <utility>
#include <vector>

namespace local_planner
{
namespace
{

bool hasFloat32Field(
  const sensor_msgs::msg::PointCloud2 & msg,
  const char * name)
{
  for(const auto & field : msg.fields){
    if(field.name == name){
      return field.datatype == sensor_msgs::msg::PointField::FLOAT32 &&
             field.count >= 1u;
    }
  }
  return false;
}

bool lookupTransformNonBlocking(
  tf2_ros::Buffer & tf_buffer,
  const std::string & target_frame,
  const std::string & source_frame,
  const rclcpp::Time & stamp,
  Eigen::Isometry3d & out_tf,
  std::string & error)
{
  try{
    const auto no_wait = tf2::durationFromSec(0.0);
    geometry_msgs::msg::TransformStamped tf_msg;
    try{
      tf_msg = tf_buffer.lookupTransform(target_frame, source_frame, stamp, no_wait);
    }
    catch(const tf2::ExtrapolationException &){
      tf_msg = tf_buffer.lookupTransform(
        target_frame, source_frame, tf2::TimePointZero);
    }
    out_tf = tf2::transformToEigen(tf_msg);
    if(!out_tf.matrix().allFinite()){
      error = "non-finite TF transform from " + source_frame + " to " + target_frame;
      return false;
    }
    return true;
  }
  catch(const tf2::TransformException & ex){
    error = ex.what();
    return false;
  }
}

}  // namespace

bool extractPointCloud2ToMapPoints(
  const sensor_msgs::msg::PointCloud2 & msg,
  const Eigen::Isometry3d & map_from_cloud,
  bool cloud_already_in_map,
  std::vector<MppiGpuPoint3f> & out_points,
  std::string & error)
{
  error.clear();
  out_points.clear();
  if(!cloud_already_in_map && !map_from_cloud.matrix().allFinite()){
    error = "non-finite map_from_cloud transform";
    return false;
  }
  if(!hasFloat32Field(msg, "x") ||
     !hasFloat32Field(msg, "y") ||
     !hasFloat32Field(msg, "z"))
  {
    error = "PointCloud2 is missing float32 x/y/z fields";
    return false;
  }
  const std::size_t total_points =
    static_cast<std::size_t>(msg.width) * static_cast<std::size_t>(msg.height);
  if(total_points == 0u || msg.data.empty()){
    return true;
  }

  out_points.reserve(total_points);
  sensor_msgs::PointCloud2ConstIterator<float> ix(msg, "x");
  sensor_msgs::PointCloud2ConstIterator<float> iy(msg, "y");
  sensor_msgs::PointCloud2ConstIterator<float> iz(msg, "z");

  if(cloud_already_in_map){
    for(; ix != ix.end(); ++ix, ++iy, ++iz){
      const float x = *ix;
      const float y = *iy;
      const float z = *iz;
      if(std::isfinite(x) && std::isfinite(y) && std::isfinite(z)){
        out_points.push_back(MppiGpuPoint3f{x, y, z});
      }
    }
  }
  else{
    for(; ix != ix.end(); ++ix, ++iy, ++iz){
      const float x = *ix;
      const float y = *iy;
      const float z = *iz;
      if(!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)){
        continue;
      }
      const Eigen::Vector3d p_map = map_from_cloud * Eigen::Vector3d(x, y, z);
      if(p_map.allFinite()){
        out_points.push_back(MppiGpuPoint3f{
          static_cast<float>(p_map.x()),
          static_cast<float>(p_map.y()),
          static_cast<float>(p_map.z())});
      }
    }
  }
  return true;
}

void deriveDefaultGpuLocalGridWindow(
  double max_range,
  double voxel_size,
  double planar_min_z,
  double planar_max_z,
  int & out_window_xy,
  int & out_window_z)
{
  const double safe_voxel =
    std::max(0.02, std::isfinite(voxel_size) ? voxel_size : 0.10);
  const double safe_range =
    std::max(0.5, std::isfinite(max_range) ? max_range : 8.0);
  int xy = static_cast<int>(std::ceil((2.0 * safe_range) / safe_voxel));
  if(xy % 2 != 0){
    ++xy;
  }
  out_window_xy = std::clamp(xy, 10, 512);

  double z_span = 4.0;
  if(std::isfinite(planar_min_z) && std::isfinite(planar_max_z) &&
     planar_max_z > planar_min_z)
  {
    z_span = std::max(4.0, (planar_max_z - planar_min_z) + 1.5);
  }
  int wz = static_cast<int>(std::ceil(z_span / safe_voxel));
  if(wz % 2 != 0){
    ++wz;
  }
  out_window_z = std::clamp(wz, 8, 256);
}

sensor_msgs::msg::PointCloud2 makePointCloud2FromGpuPoints(
  const std::vector<MppiGpuPoint3f> & points,
  const std_msgs::msg::Header & header)
{
  sensor_msgs::msg::PointCloud2 msg;
  msg.header = header;
  msg.height = 1u;
  msg.is_bigendian = false;
  msg.is_dense = true;
  sensor_msgs::PointCloud2Modifier mod(msg);
  mod.setPointCloud2FieldsByString(1, "xyz");
  mod.resize(points.size());

  if(!points.empty()){
    sensor_msgs::PointCloud2Iterator<float> ix(msg, "x");
    sensor_msgs::PointCloud2Iterator<float> iy(msg, "y");
    sensor_msgs::PointCloud2Iterator<float> iz(msg, "z");
    for(const auto & p : points){
      *ix = p.x;
      *iy = p.y;
      *iz = p.z;
      ++ix;
      ++iy;
      ++iz;
    }
  }
  return msg;
}

MppiGpuPose3d toMppiGpuPose3d(const Eigen::Isometry3d & map_from_base)
{
  MppiGpuPose3d pose;
  const auto & t = map_from_base.translation();
  const auto & r = map_from_base.linear();
  pose.translation[0] = t.x();
  pose.translation[1] = t.y();
  pose.translation[2] = t.z();
  pose.rotation[0] = r(0, 0);
  pose.rotation[1] = r(0, 1);
  pose.rotation[2] = r(0, 2);
  pose.rotation[3] = r(1, 0);
  pose.rotation[4] = r(1, 1);
  pose.rotation[5] = r(1, 2);
  pose.rotation[6] = r(2, 0);
  pose.rotation[7] = r(2, 1);
  pose.rotation[8] = r(2, 2);
  return pose;
}

bool isCloudStampAcceptable(
  const builtin_interfaces::msg::Time & stamp,
  const rclcpp::Time & now,
  double max_age_sec,
  std::string & reason)
{
  reason.clear();
  if(stamp.sec < 0 || stamp.nanosec >= 1000000000u ||
     (stamp.sec == 0 && stamp.nanosec == 0u))
  {
    reason = "zero or invalid cloud acquisition stamp";
    return false;
  }
  if(!std::isfinite(max_age_sec) || max_age_sec <= 0.0){
    reason = "invalid max_stamp_age_sec";
    return false;
  }
  if(now.nanoseconds() > 0){
    const rclcpp::Time msg_stamp(stamp, now.get_clock_type());
    const double age = (now - msg_stamp).seconds();
    if(!std::isfinite(age)){
      reason = "non-finite cloud stamp age";
      return false;
    }
    if(age < -0.25){
      reason = "cloud stamp is too far in the future";
      return false;
    }
    if(age > max_age_sec){
      reason = "stale cloud stamp";
      return false;
    }
  }
  return true;
}

MppiGpuLocalGridRosAdapter::MppiGpuLocalGridRosAdapter(
  const MppiGpuLocalGridRosConfig & config,
  std::unique_ptr<MppiGpuLocalGrid> grid)
: config_(config)
{
  initGrid(std::move(grid));
}

MppiGpuLocalGridRosAdapter::MppiGpuLocalGridRosAdapter(
  rclcpp::Node & node,
  tf2_ros::Buffer & tf_buffer,
  const MppiGpuLocalGridRosConfig & config,
  std::unique_ptr<MppiGpuLocalGrid> grid)
: config_(config), node_(&node), tf_buffer_(&tf_buffer)
{
  initGrid(std::move(grid));
  if(!initialized_){
    return;
  }
  cb_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  rclcpp::SubscriptionOptions sub_opts;
  sub_opts.callback_group = cb_group_;

  const auto qos = (config_.cloud_qos == "reliable") ?
    rclcpp::QoS(2).reliable() :
    rclcpp::SensorDataQoS().keep_last(1);

  const std::string ground_topic = config_.ground_cloud_topic.empty() ?
    std::string("local_grid/ground_cloud") : config_.ground_cloud_topic;
  const std::string obstacle_topic = config_.obstacle_cloud_topic.empty() ?
    std::string("local_grid/obstacle_cloud") : config_.obstacle_cloud_topic;
  pub_ground_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>(
    ground_topic, 2);
  pub_obstacle_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>(
    obstacle_topic, 2);

  sub_cloud_ = node_->create_subscription<sensor_msgs::msg::PointCloud2>(
    config_.cloud_topic, qos,
    std::bind(&MppiGpuLocalGridRosAdapter::cbCloud, this, std::placeholders::_1),
    sub_opts);
}

void MppiGpuLocalGridRosAdapter::initGrid(std::unique_ptr<MppiGpuLocalGrid> grid)
{
  std::lock_guard<std::mutex> lock(mutex_);
  grid_ = grid ? std::move(grid) : makeMppiGpuLocalGrid();
  initialized_ = false;
  init_error_.clear();

  if(config_.map_frame.empty() || config_.base_frame.empty()){
    init_error_ = "map_frame and base_frame must be non-empty";
    status_.last_error = init_error_;
    return;
  }
  if(!std::isfinite(config_.max_stamp_age_sec) || config_.max_stamp_age_sec <= 0.0){
    init_error_ = "max_stamp_age_sec must be finite and positive";
    status_.last_error = init_error_;
    return;
  }
  if(!grid_){
    init_error_ = "failed to allocate MppiGpuLocalGrid";
    status_.last_error = init_error_;
    return;
  }
  std::string avail_reason;
  if(!grid_->available(&avail_reason)){
    init_error_ = avail_reason.empty() ?
      std::string("GPU local grid unavailable") : avail_reason;
    status_.last_error = init_error_;
    return;
  }
  std::string cfg_error;
  if(!grid_->configure(config_.grid, cfg_error)){
    init_error_ = cfg_error.empty() ?
      std::string("GPU local grid configure failed") : cfg_error;
    status_.last_error = init_error_;
    return;
  }
  initialized_ = true;
  status_.ready = true;
}

bool MppiGpuLocalGridRosAdapter::initialized(std::string * error) const
{
  std::lock_guard<std::mutex> lock(mutex_);
  if(!initialized_ && error != nullptr){
    *error = init_error_;
  }
  return initialized_;
}

bool MppiGpuLocalGridRosAdapter::ingestCloudWithTransforms(
  const sensor_msgs::msg::PointCloud2 & msg,
  const Eigen::Isometry3d & map_from_cloud,
  const Eigen::Isometry3d & map_from_base,
  const Eigen::Vector3d & sensor_origin_map,
  double now_sec,
  std::string & error)
{
  error.clear();
  std::lock_guard<std::mutex> lock(mutex_);
  if(!initialized_ || !grid_){
    error = init_error_.empty() ?
      std::string("adapter is not initialized") : init_error_;
    ++status_.frames_dropped_error;
    status_.last_error = error;
    return false;
  }

  const auto clock_type = node_ ? node_->get_clock()->get_clock_type() : RCL_ROS_TIME;
  const rclcpp::Time now_time = (now_sec > 0.0 && std::isfinite(now_sec)) ?
    rclcpp::Time(static_cast<std::int64_t>(std::llround(now_sec * 1e9)), clock_type) :
    rclcpp::Time(0, 0, clock_type);

  if(!isCloudStampAcceptable(msg.header.stamp, now_time, config_.max_stamp_age_sec, error)){
    ++status_.frames_dropped_stale;
    status_.last_error = error;
    return false;
  }

  if(!map_from_base.matrix().allFinite() || !sensor_origin_map.allFinite()){
    error = "non-finite base or sensor transform";
    ++status_.frames_dropped_tf;
    status_.last_error = error;
    return false;
  }

  const bool already_in_map = (msg.header.frame_id == config_.map_frame);
  std::vector<MppiGpuPoint3f> map_points;
  if(!extractPointCloud2ToMapPoints(
      msg, map_from_cloud, already_in_map, map_points, error))
  {
    ++status_.frames_dropped_error;
    status_.last_error = error;
    return false;
  }

  const double stamp_sec =
    static_cast<double>(msg.header.stamp.sec) +
    static_cast<double>(msg.header.stamp.nanosec) * 1e-9;
  const MppiGpuPoint3f sensor_origin{
    static_cast<float>(sensor_origin_map.x()),
    static_cast<float>(sensor_origin_map.y()),
    static_cast<float>(sensor_origin_map.z())};
  const MppiGpuPose3d base_pose = toMppiGpuPose3d(map_from_base);

  if(!grid_->update(map_points, sensor_origin, base_pose, stamp_sec, error)){
    ++status_.frames_dropped_error;
    status_.last_error = error;
    return false;
  }

  last_map_from_base_ = map_from_base;
  ++scene_sequence_;
  ++status_.frames_processed;
  status_.last_stamp_sec = stamp_sec;
  status_.last_stats = grid_->lastStats();
  status_.last_error.clear();
  return true;
}

bool MppiGpuLocalGridRosAdapter::acquirePlanarSnapshot(
  MppiCudaObstacles * cuda_obstacles,
  std::uint64_t last_bound_sequence,
  double now_ros_sec,
  MppiGpuLocalGridPlanarSnapshot & out_snapshot,
  std::string & error) const
{
  error.clear();
  out_snapshot = MppiGpuLocalGridPlanarSnapshot{};
  std::lock_guard<std::mutex> lock(mutex_);
  if(!initialized_ || !grid_){
    error = init_error_.empty() ?
      std::string("adapter is not initialized") : init_error_;
    return false;
  }
  if(status_.frames_processed == 0 || scene_sequence_ == 0){
    out_snapshot.perception_unavailable = true;
    error = "GPU local grid has not processed a cloud frame yet";
    return false;
  }
  if(!std::isfinite(now_ros_sec) || now_ros_sec <= 0.0){
    out_snapshot.perception_unavailable = true;
    error = "ROS time is unavailable";
    return false;
  }
  const double age = now_ros_sec - status_.last_stamp_sec;
  if(!std::isfinite(age) || age > config_.max_stamp_age_sec || age < -0.25){
    out_snapshot.perception_unavailable = true;
    error = age < -0.25 ? "GPU local grid scene stamp is too far in the future" :
      "GPU local grid scene is stale";
    return false;
  }
  if(!last_map_from_base_.matrix().allFinite()){
    error = "GPU local grid base pose is non-finite";
    return false;
  }

  if(cuda_obstacles != nullptr){
    if(scene_sequence_ != last_bound_sequence){
      if(!cuda_obstacles->bindPlanarDeviceScene(grid_->devicePlanarView(), error)){
        return false;
      }
      out_snapshot.device_bind_ms = cuda_obstacles->lastPlanarStats().upload_ms;
    }
    else{
      out_snapshot.device_bind_ms = 0.0;
    }
  }

  if(cached_host_grid_sequence_ != scene_sequence_){
    MppiPlanarObstacleGrid downloaded;
    if(!grid_->downloadPlanarGrid(
        downloaded, error, /*include_distance_field=*/false))
    {
      return false;
    }
    cached_host_grid_ = std::move(downloaded);
    cached_host_grid_sequence_ = scene_sequence_;
  }

  out_snapshot.valid = true;
  out_snapshot.sequence = scene_sequence_;
  out_snapshot.stamp_sec = status_.last_stamp_sec;
  out_snapshot.map_from_base = last_map_from_base_;
  out_snapshot.host_grid = cached_host_grid_;
  out_snapshot.active_obstacle_voxels = status_.last_stats.obstacle_voxels;
  out_snapshot.gpu_total_ms = status_.last_stats.total_ms;
  return true;
}

bool MppiGpuLocalGridRosAdapter::downloadDebugClouds(
  std::vector<MppiGpuPoint3f> & ground_points,
  std::vector<MppiGpuPoint3f> & obstacle_points,
  std::string & error) const
{
  std::lock_guard<std::mutex> lock(mutex_);
  if(!initialized_ || !grid_){
    ground_points.clear();
    obstacle_points.clear();
    error = init_error_.empty() ?
      std::string("adapter is not initialized") : init_error_;
    return false;
  }
  return grid_->downloadDebugClouds(ground_points, obstacle_points, error);
}

MppiGpuLocalGridShadowStatus MppiGpuLocalGridRosAdapter::status() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return status_;
}

void MppiGpuLocalGridRosAdapter::cbCloud(
  sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
{
  if(!msg || !node_ || !tf_buffer_){
    return;
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ++status_.frames_received;
  }

  const auto now = node_->get_clock()->now();
  std::string stamp_reason;
  if(msg->header.frame_id.empty() ||
     !isCloudStampAcceptable(
       msg->header.stamp, now, config_.max_stamp_age_sec, stamp_reason))
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ++status_.frames_dropped_stale;
    status_.last_error = msg->header.frame_id.empty() ?
      std::string("empty cloud frame_id") : stamp_reason;
    RCLCPP_WARN_THROTTLE(
      node_->get_logger().get_child("gpu_local_grid_shadow"),
      *node_->get_clock(), 5000,
      "GPU local grid shadow dropped cloud: %s",
      status_.last_error.c_str());
    return;
  }

  const rclcpp::Time stamp(msg->header.stamp, now.get_clock_type());
  Eigen::Isometry3d map_from_base = Eigen::Isometry3d::Identity();
  std::string tf_error;
  if(!lookupTransformNonBlocking(
      *tf_buffer_, config_.map_frame, config_.base_frame, stamp,
      map_from_base, tf_error))
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ++status_.frames_dropped_tf;
    status_.last_error = "TF map<-base lookup failed: " + tf_error;
    RCLCPP_WARN_THROTTLE(
      node_->get_logger().get_child("gpu_local_grid_shadow"),
      *node_->get_clock(), 5000,
      "GPU local grid shadow waiting for TF (%s<-%s): %s",
      config_.map_frame.c_str(), config_.base_frame.c_str(), tf_error.c_str());
    return;
  }

  Eigen::Isometry3d map_from_cloud = Eigen::Isometry3d::Identity();
  if(msg->header.frame_id != config_.map_frame){
    if(!lookupTransformNonBlocking(
        *tf_buffer_, config_.map_frame, msg->header.frame_id, stamp,
        map_from_cloud, tf_error))
    {
      std::lock_guard<std::mutex> lock(mutex_);
      ++status_.frames_dropped_tf;
      status_.last_error = "TF map<-cloud lookup failed: " + tf_error;
      RCLCPP_WARN_THROTTLE(
        node_->get_logger().get_child("gpu_local_grid_shadow"),
        *node_->get_clock(), 5000,
        "GPU local grid shadow waiting for TF (%s<-%s): %s",
        config_.map_frame.c_str(), msg->header.frame_id.c_str(), tf_error.c_str());
      return;
    }
  }

  Eigen::Vector3d sensor_origin_map =
    map_from_base * Eigen::Vector3d(0.0, 0.0, config_.sensor_height_fallback);
  if(!config_.sensor_frame.empty()){
    Eigen::Isometry3d map_from_sensor = Eigen::Isometry3d::Identity();
    std::string sensor_tf_err;
    if(lookupTransformNonBlocking(
        *tf_buffer_, config_.map_frame, config_.sensor_frame, stamp,
        map_from_sensor, sensor_tf_err))
    {
      sensor_origin_map = map_from_sensor.translation();
    }
  }

  std::string ingest_error;
  if(!ingestCloudWithTransforms(
      *msg, map_from_cloud, map_from_base, sensor_origin_map,
      now.seconds(), ingest_error))
  {
    RCLCPP_WARN_THROTTLE(
      node_->get_logger().get_child("gpu_local_grid_shadow"),
      *node_->get_clock(), 5000,
      "GPU local grid shadow update failed: %s", ingest_error.c_str());
    return;
  }

  const bool want_ground =
    config_.publish_debug_clouds && pub_ground_ &&
    pub_ground_->get_subscription_count() > 0;
  const bool want_obstacle =
    pub_obstacle_ && pub_obstacle_->get_subscription_count() > 0;
  if(want_ground || want_obstacle){
    std::vector<MppiGpuPoint3f> ground_pts;
    std::vector<MppiGpuPoint3f> obstacle_pts;
    std::string dbg_error;
    if(downloadDebugClouds(ground_pts, obstacle_pts, dbg_error)){
      std_msgs::msg::Header out_header;
      out_header.stamp = msg->header.stamp;
      out_header.frame_id = config_.map_frame;
      if(want_ground){
        pub_ground_->publish(makePointCloud2FromGpuPoints(ground_pts, out_header));
      }
      if(want_obstacle){
        pub_obstacle_->publish(makePointCloud2FromGpuPoints(obstacle_pts, out_header));
      }
    }
  }

  if(config_.status_log_period_sec > 0.0){
    const auto st = status();
    const int throttle_ms = static_cast<int>(
      std::max(100.0, config_.status_log_period_sec * 1000.0));
    RCLCPP_INFO_THROTTLE(
      node_->get_logger().get_child("gpu_local_grid_shadow"),
      *node_->get_clock(), throttle_ms,
      "GPU local grid: %.2fms (ray=%.2f gnd=%.2f edt=%.2f) pts=%zu obs=%zu ok=%lu",
      st.last_stats.total_ms,
      st.last_stats.raycast_ms, st.last_stats.ground_ms,
      st.last_stats.planar_edt_ms, st.last_stats.input_points,
      st.last_stats.planar_obstacle_points,
      static_cast<unsigned long>(st.frames_processed));
  }
}

}  // namespace local_planner
