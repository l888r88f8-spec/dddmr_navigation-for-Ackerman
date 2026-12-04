/*
* BSD 3-Clause License

* Copyright (c) 2024, DDDMobileRobot

* Redistribution and use in source and binary forms, with or without
* modification, are permitted provided that the following conditions are met:

* 1. Redistributions of source code must retain the above copyright notice, this
*    list of conditions and the following disclaimer.

* 2. Redistributions in binary form must reproduce the above copyright notice,
*    this list of conditions and the following disclaimer in the documentation
*    and/or other materials provided with the distribution.

* 3. Neither the name of the copyright holder nor the names of its
*    contributors may be used to endorse or promote products derived from
*    this software without specific prior written permission.

* THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
* AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
* IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
* DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
* FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
* DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
* SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
* CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
* OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
* OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
*/
#include <local_planner/local_planner.h>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2/utils.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <utility>
#include <string>
#include <utility>

namespace local_planner {
namespace
{
// Thrown from an MPPI score callback when an explicitly selected CUDA
// critic/rollout path cannot execute. computeMppi* catches it around
// optimizeBatch and takes the existing fail-closed stop/reset path. It must
// never be swallowed into an empty candidate batch, because that would let the
// controller recover onto stale CPU-scored/control state.
class MppiCudaScoringError : public std::runtime_error
{
public:
  explicit MppiCudaScoringError(const std::string & what)
  : std::runtime_error(what) {}
};

std::string normalizeControllerBackend(const std::string & backend)
{
  if(backend == "regulated_pure_pursuit" || backend == "rpp"){
    return "regulated_pure_pursuit";
  }
  if(backend == "legacy_rollout" || backend == "legacy"){
    return "legacy_rollout";
  }
  if(backend == "mppi" || backend == "mppi_controller" || backend == "nav2_mppi"){
    return "mppi";
  }
  return backend;
}
}

Local_Planner::Local_Planner(const std::string& name): Node(name)
{
  name_ = name;
  clock_ = this->get_clock();
  got_odom_ = false;
  last_valid_prune_plan_ = clock_->now();
  cached_local_pruned_path_stamp_ = clock_->now();
  route_version_ = 0;
  goal_seq_ = 0;
  route_source_label_ = "planner_result";
  local_route_progress_index_ = 0;
  last_robot_to_route_distance_ = std::numeric_limits<double>::infinity();
  consecutive_prune_failure_cycles_ = 0;
  last_prune_used_cache_ = false;
  cached_local_pruned_path_valid_ = false;
  controller_backend_ = "legacy_rollout";
  mppi_last_command_ = MppiControl{0.05, 0.0};
  rpp_nominal_linear_speed_ = 1.0;
  rpp_min_linear_speed_ = 0.15;
  rpp_alignment_linear_speed_ = 0.25;
  rpp_goal_slowdown_distance_ = 1.5;
  rpp_use_velocity_scaled_lookahead_dist_ = false;
  rpp_lookahead_dist_ = 1.0;
  rpp_min_lookahead_distance_ = 1.0;
  rpp_max_lookahead_distance_ = 3.0;
  rpp_lookahead_time_ = 1.5;
  rpp_alignment_lookahead_distance_ = 1.0;
  rpp_max_lateral_accel_ = 1.5;
  rpp_prediction_horizon_sec_ = 1.5;
  rpp_prediction_step_sec_ = 0.1;
  rpp_wheelbase_ = 0.550;
  rpp_max_steer_ = 0.3270520925102273;
  rpp_max_angular_velocity_ = 1.2;
  rpp_collision_check_enabled_ = true;
  rpp_collision_search_radius_ = 2.5;
  rpp_collision_margin_distance_ = 0.15;
  rpp_collision_trajectory_point_step_ = 1;
  mppi_use_perception_blocked_preemption_ = false;
  allow_offroute_anchor_recovery_ = false;
}

bool Local_Planner::requiresLocalPerception(){
  if(!this->has_parameter("controller_backend")){
    declare_parameter("controller_backend", rclcpp::ParameterValue("legacy_rollout"));
  }
  std::string backend = "legacy_rollout";
  this->get_parameter("controller_backend", backend);
  return normalizeControllerBackend(backend) != "mppi";
}

void Local_Planner::initial(
      const std::shared_ptr<perception_3d::Perception3D_ROS>& perception_3d,
      const std::shared_ptr<mpc_critics::MPC_Critics_ROS>& mpc_critics,
      const std::shared_ptr<trajectory_generators::Trajectory_Generators_ROS>& trajectory_generators){

  declare_parameter("odom_topic", rclcpp::ParameterValue("odom"));
  this->get_parameter("odom_topic", odom_topic_);
  RCLCPP_DEBUG(this->get_logger(), "odom_topic: %s", odom_topic_.c_str());

  declare_parameter("odom_topic_qos", rclcpp::ParameterValue("reliable"));
  this->get_parameter("odom_topic_qos", odom_topic_qos_);
  RCLCPP_DEBUG(this->get_logger(), "odom_topic_qos: %s", odom_topic_qos_.c_str());

  declare_parameter(
    "local_reference.forward_distance",
    rclcpp::ParameterValue(std::numeric_limits<double>::quiet_NaN()));
  double configured_forward_reference_distance = std::numeric_limits<double>::quiet_NaN();
  this->get_parameter(
    "local_reference.forward_distance",
    configured_forward_reference_distance);
  declare_parameter("forward_prune", rclcpp::ParameterValue(1.0));
  this->get_parameter("forward_prune", forward_prune_);
  if(std::isfinite(configured_forward_reference_distance)){
    forward_prune_ = configured_forward_reference_distance;
    RCLCPP_DEBUG(this->get_logger(), "local_reference.forward_distance: %.2f", forward_prune_);
  }
  else{
    RCLCPP_DEBUG(
      this->get_logger(),
      "forward_prune (legacy local reference alias): %.2f",
      forward_prune_);
  }

  declare_parameter(
    "local_reference.backward_distance",
    rclcpp::ParameterValue(std::numeric_limits<double>::quiet_NaN()));
  double configured_backward_reference_distance = std::numeric_limits<double>::quiet_NaN();
  this->get_parameter(
    "local_reference.backward_distance",
    configured_backward_reference_distance);
  declare_parameter("backward_prune", rclcpp::ParameterValue(0.5));
  this->get_parameter("backward_prune", backward_prune_);
  if(std::isfinite(configured_backward_reference_distance)){
    backward_prune_ = configured_backward_reference_distance;
    RCLCPP_DEBUG(this->get_logger(), "local_reference.backward_distance: %.2f", backward_prune_);
  }
  else{
    RCLCPP_DEBUG(
      this->get_logger(),
      "backward_prune (legacy local reference alias): %.2f",
      backward_prune_);
  }

  declare_parameter("causal_prune_search_window", rclcpp::ParameterValue(40));
  this->get_parameter("causal_prune_search_window", causal_prune_search_window_);
  RCLCPP_DEBUG(this->get_logger(), "causal_prune_search_window: %zu", causal_prune_search_window_);

  declare_parameter("causal_prune_max_index_jump", rclcpp::ParameterValue(15));
  this->get_parameter("causal_prune_max_index_jump", causal_prune_max_index_jump_);
  RCLCPP_DEBUG(this->get_logger(), "causal_prune_max_index_jump: %zu", causal_prune_max_index_jump_);

  declare_parameter("causal_prune_max_arc_jump", rclcpp::ParameterValue(2.0));
  this->get_parameter("causal_prune_max_arc_jump", causal_prune_max_arc_jump_);
  RCLCPP_DEBUG(this->get_logger(), "causal_prune_max_arc_jump: %.2f", causal_prune_max_arc_jump_);

  declare_parameter("causal_prune_max_lateral_distance", rclcpp::ParameterValue(1.0));
  this->get_parameter("causal_prune_max_lateral_distance", causal_prune_max_lateral_distance_);
  RCLCPP_DEBUG(this->get_logger(), "causal_prune_max_lateral_distance: %.2f", causal_prune_max_lateral_distance_);

  declare_parameter("causal_prune_max_heading_error", rclcpp::ParameterValue(1.75));
  this->get_parameter("causal_prune_max_heading_error", causal_prune_max_heading_error_);
  RCLCPP_DEBUG(this->get_logger(), "causal_prune_max_heading_error: %.2f", causal_prune_max_heading_error_);

  declare_parameter("max_prune_failure_cycles", rclcpp::ParameterValue(10));
  this->get_parameter("max_prune_failure_cycles", max_prune_failure_cycles_);
  RCLCPP_DEBUG(this->get_logger(), "max_prune_failure_cycles: %zu", max_prune_failure_cycles_);

  declare_parameter("allow_offroute_anchor_recovery", rclcpp::ParameterValue(false));
  this->get_parameter("allow_offroute_anchor_recovery", allow_offroute_anchor_recovery_);
  RCLCPP_DEBUG(
    this->get_logger(),
    "allow_offroute_anchor_recovery: %d",
    allow_offroute_anchor_recovery_ ? 1 : 0);

  declare_parameter("cached_pruned_path_timeout_sec", rclcpp::ParameterValue(0.8));
  this->get_parameter("cached_pruned_path_timeout_sec", cached_pruned_path_timeout_sec_);
  RCLCPP_DEBUG(this->get_logger(), "cached_pruned_path_timeout_sec: %.2f", cached_pruned_path_timeout_sec_);

  declare_parameter("prune_plane_timeout", rclcpp::ParameterValue(3.0));
  this->get_parameter("prune_plane_timeout", prune_plane_timeout_);
  RCLCPP_DEBUG(this->get_logger(), "prune_plane_timeout: %.2f", prune_plane_timeout_);

  declare_parameter("xy_goal_tolerance", rclcpp::ParameterValue(0.3));
  this->get_parameter("xy_goal_tolerance", xy_goal_tolerance_);
  RCLCPP_DEBUG(this->get_logger(), "xy_goal_tolerance: %.2f", xy_goal_tolerance_);

  declare_parameter(
    "goal_alignment.heading_tolerance",
    rclcpp::ParameterValue(std::numeric_limits<double>::quiet_NaN()));
  double configured_goal_alignment_tolerance = std::numeric_limits<double>::quiet_NaN();
  this->get_parameter(
    "goal_alignment.heading_tolerance",
    configured_goal_alignment_tolerance);
  declare_parameter("yaw_goal_tolerance", rclcpp::ParameterValue(0.3));
  this->get_parameter("yaw_goal_tolerance", yaw_goal_tolerance_);
  if(std::isfinite(configured_goal_alignment_tolerance)){
    yaw_goal_tolerance_ = configured_goal_alignment_tolerance;
    RCLCPP_DEBUG(
      this->get_logger(),
      "goal_alignment.heading_tolerance: %.2f",
      yaw_goal_tolerance_);
  }
  else{
    RCLCPP_DEBUG(
      this->get_logger(),
      "yaw_goal_tolerance (legacy goal alignment alias): %.2f",
      yaw_goal_tolerance_);
  }

  declare_parameter("controller_frequency", rclcpp::ParameterValue(10.0));
  this->get_parameter("controller_frequency", controller_frequency_);
  RCLCPP_DEBUG(this->get_logger(), "controller_frequency: %.2f", controller_frequency_);

  if(!this->has_parameter("controller_backend")){
    declare_parameter("controller_backend", rclcpp::ParameterValue("legacy_rollout"));
  }
  this->get_parameter("controller_backend", controller_backend_);
  controller_backend_ = normalizeControllerBackend(controller_backend_);
  if(controller_backend_ != "legacy_rollout" &&
     controller_backend_ != "regulated_pure_pursuit" &&
     controller_backend_ != "mppi")
  {
    RCLCPP_WARN(
      this->get_logger(),
      "unknown controller_backend '%s', fallback to legacy_rollout",
      controller_backend_.c_str());
    controller_backend_ = "legacy_rollout";
  }
  RCLCPP_DEBUG(this->get_logger(), "controller_backend: %s", controller_backend_.c_str());

  declare_parameter(
    "regulated_pure_pursuit.collision_check.enabled",
    rclcpp::ParameterValue(true));
  this->get_parameter(
    "regulated_pure_pursuit.collision_check.enabled",
    rpp_collision_check_enabled_);
  declare_parameter(
    "regulated_pure_pursuit.collision_check.search_radius",
    rclcpp::ParameterValue(2.5));
  this->get_parameter(
    "regulated_pure_pursuit.collision_check.search_radius",
    rpp_collision_search_radius_);
  rpp_collision_search_radius_ = std::max(0.1, rpp_collision_search_radius_);
  declare_parameter(
    "regulated_pure_pursuit.collision_check.collision_margin_distance",
    rclcpp::ParameterValue(0.15));
  this->get_parameter(
    "regulated_pure_pursuit.collision_check.collision_margin_distance",
    rpp_collision_margin_distance_);
  rpp_collision_margin_distance_ = std::max(0.0, rpp_collision_margin_distance_);
  declare_parameter(
    "regulated_pure_pursuit.collision_check.trajectory_point_step",
    rclcpp::ParameterValue(1));
  this->get_parameter(
    "regulated_pure_pursuit.collision_check.trajectory_point_step",
    rpp_collision_trajectory_point_step_);
  rpp_collision_trajectory_point_step_ = std::max(1, rpp_collision_trajectory_point_step_);
  declare_parameter(
    "regulated_pure_pursuit.nominal_linear_speed",
    rclcpp::ParameterValue(1.0));
  this->get_parameter(
    "regulated_pure_pursuit.nominal_linear_speed",
    rpp_nominal_linear_speed_);
  declare_parameter(
    "regulated_pure_pursuit.min_linear_speed",
    rclcpp::ParameterValue(0.15));
  this->get_parameter(
    "regulated_pure_pursuit.min_linear_speed",
    rpp_min_linear_speed_);
  declare_parameter(
    "regulated_pure_pursuit.alignment_linear_speed",
    rclcpp::ParameterValue(0.25));
  this->get_parameter(
    "regulated_pure_pursuit.alignment_linear_speed",
    rpp_alignment_linear_speed_);
  declare_parameter(
    "regulated_pure_pursuit.goal_slowdown_distance",
    rclcpp::ParameterValue(1.5));
  this->get_parameter(
    "regulated_pure_pursuit.goal_slowdown_distance",
    rpp_goal_slowdown_distance_);
  declare_parameter(
    "regulated_pure_pursuit.use_velocity_scaled_lookahead_dist",
    rclcpp::ParameterValue(false));
  this->get_parameter(
    "regulated_pure_pursuit.use_velocity_scaled_lookahead_dist",
    rpp_use_velocity_scaled_lookahead_dist_);
  declare_parameter(
    "regulated_pure_pursuit.lookahead_dist",
    rclcpp::ParameterValue(1.0));
  this->get_parameter(
    "regulated_pure_pursuit.lookahead_dist",
    rpp_lookahead_dist_);
  declare_parameter(
    "regulated_pure_pursuit.min_lookahead_distance",
    rclcpp::ParameterValue(1.0));
  this->get_parameter(
    "regulated_pure_pursuit.min_lookahead_distance",
    rpp_min_lookahead_distance_);
  declare_parameter(
    "regulated_pure_pursuit.max_lookahead_distance",
    rclcpp::ParameterValue(3.0));
  this->get_parameter(
    "regulated_pure_pursuit.max_lookahead_distance",
    rpp_max_lookahead_distance_);
  declare_parameter(
    "regulated_pure_pursuit.lookahead_time",
    rclcpp::ParameterValue(1.5));
  this->get_parameter(
    "regulated_pure_pursuit.lookahead_time",
    rpp_lookahead_time_);
  declare_parameter(
    "regulated_pure_pursuit.alignment_lookahead_distance",
    rclcpp::ParameterValue(1.0));
  this->get_parameter(
    "regulated_pure_pursuit.alignment_lookahead_distance",
    rpp_alignment_lookahead_distance_);
  declare_parameter(
    "regulated_pure_pursuit.max_lateral_accel",
    rclcpp::ParameterValue(1.5));
  this->get_parameter(
    "regulated_pure_pursuit.max_lateral_accel",
    rpp_max_lateral_accel_);
  declare_parameter(
    "regulated_pure_pursuit.prediction_horizon_sec",
    rclcpp::ParameterValue(1.5));
  this->get_parameter(
    "regulated_pure_pursuit.prediction_horizon_sec",
    rpp_prediction_horizon_sec_);
  declare_parameter(
    "regulated_pure_pursuit.prediction_step_sec",
    rclcpp::ParameterValue(0.1));
  this->get_parameter(
    "regulated_pure_pursuit.prediction_step_sec",
    rpp_prediction_step_sec_);
  declare_parameter(
    "regulated_pure_pursuit.wheelbase",
    rclcpp::ParameterValue(0.550));
  this->get_parameter(
    "regulated_pure_pursuit.wheelbase",
    rpp_wheelbase_);
  declare_parameter(
    "regulated_pure_pursuit.max_steer",
    rclcpp::ParameterValue(0.3270520925102273));
  this->get_parameter(
    "regulated_pure_pursuit.max_steer",
    rpp_max_steer_);
  declare_parameter(
    "regulated_pure_pursuit.max_angular_velocity",
    rclcpp::ParameterValue(1.2));
  this->get_parameter(
    "regulated_pure_pursuit.max_angular_velocity",
    rpp_max_angular_velocity_);
  if(controller_backend_ == "regulated_pure_pursuit"){
    RCLCPP_DEBUG(
      this->get_logger(),
      "regulated_pure_pursuit.collision_check: enabled=%d, search_radius=%.2f, margin=%.2f, step=%d",
      rpp_collision_check_enabled_ ? 1 : 0,
      rpp_collision_search_radius_,
      rpp_collision_margin_distance_,
      rpp_collision_trajectory_point_step_);
    RCLCPP_DEBUG(
      this->get_logger(),
      "regulated_pure_pursuit.nominal_linear_speed: %.2f",
      rpp_nominal_linear_speed_);
    RCLCPP_DEBUG(
      this->get_logger(),
      "regulated_pure_pursuit.min_linear_speed: %.2f",
      rpp_min_linear_speed_);
    RCLCPP_DEBUG(
      this->get_logger(),
      "regulated_pure_pursuit.alignment_linear_speed: %.2f",
      rpp_alignment_linear_speed_);
    RCLCPP_DEBUG(
      this->get_logger(),
      "regulated_pure_pursuit.goal_slowdown_distance: %.2f",
      rpp_goal_slowdown_distance_);
    RCLCPP_DEBUG(
      this->get_logger(),
      "regulated_pure_pursuit.use_velocity_scaled_lookahead_dist: %d",
      rpp_use_velocity_scaled_lookahead_dist_);
    RCLCPP_DEBUG(
      this->get_logger(),
      "regulated_pure_pursuit.lookahead_dist: %.2f",
      rpp_lookahead_dist_);
    RCLCPP_DEBUG(
      this->get_logger(),
      "regulated_pure_pursuit.min_lookahead_distance: %.2f",
      rpp_min_lookahead_distance_);
    RCLCPP_DEBUG(
      this->get_logger(),
      "regulated_pure_pursuit.max_lookahead_distance: %.2f",
      rpp_max_lookahead_distance_);
    RCLCPP_DEBUG(
      this->get_logger(),
      "regulated_pure_pursuit.lookahead_time: %.2f",
      rpp_lookahead_time_);
    RCLCPP_DEBUG(
      this->get_logger(),
      "regulated_pure_pursuit.alignment_lookahead_distance: %.2f",
      rpp_alignment_lookahead_distance_);
    RCLCPP_DEBUG(
      this->get_logger(),
      "regulated_pure_pursuit.max_lateral_accel: %.2f",
      rpp_max_lateral_accel_);
    RCLCPP_DEBUG(
      this->get_logger(),
      "regulated_pure_pursuit.prediction_horizon_sec: %.2f",
      rpp_prediction_horizon_sec_);
    RCLCPP_DEBUG(
      this->get_logger(),
      "regulated_pure_pursuit.prediction_step_sec: %.2f",
      rpp_prediction_step_sec_);
    RCLCPP_DEBUG(
      this->get_logger(),
      "regulated_pure_pursuit.wheelbase: %.2f",
      rpp_wheelbase_);
    RCLCPP_DEBUG(
      this->get_logger(),
      "regulated_pure_pursuit.max_steer: %.2f",
      rpp_max_steer_);
    RCLCPP_DEBUG(
      this->get_logger(),
      "regulated_pure_pursuit.max_angular_velocity: %.2f",
      rpp_max_angular_velocity_);
  }

  MppiConfig mppi_config;
  MppiCriticConfig mppi_critic_config;
  double mppi_prediction_horizon_sec = 2.5;
  declare_parameter("mppi.prediction_horizon_sec", rclcpp::ParameterValue(2.5));
  declare_parameter("mppi.model_dt", rclcpp::ParameterValue(0.1));
  declare_parameter("mppi.batch_size", rclcpp::ParameterValue(384));
  declare_parameter("mppi.structured_candidate_count", rclcpp::ParameterValue(8));
  declare_parameter("mppi.structured_min_vx", rclcpp::ParameterValue(0.20));
  declare_parameter("mppi.departure_lateral_offset", rclcpp::ParameterValue(0.42));
  declare_parameter("mppi.iteration_count", rclcpp::ParameterValue(1));
  declare_parameter("mppi.temperature", rclcpp::ParameterValue(0.3));
  declare_parameter("mppi.gamma", rclcpp::ParameterValue(0.015));
  declare_parameter("mppi.vx_std", rclcpp::ParameterValue(0.18));
  declare_parameter("mppi.wz_std", rclcpp::ParameterValue(0.25));
  declare_parameter("mppi.vx_min", rclcpp::ParameterValue(0.05));
  declare_parameter("mppi.vx_max", rclcpp::ParameterValue(0.8));
  declare_parameter("mppi.reverse_recovery_enabled", rclcpp::ParameterValue(false));
  declare_parameter("mppi.reverse_max_speed", rclcpp::ParameterValue(0.15));
  declare_parameter("mppi.reverse_bypass_max_speed", rclcpp::ParameterValue(0.70));
  declare_parameter("mppi.reverse_early_handoff_enabled", rclcpp::ParameterValue(true));
  declare_parameter("mppi.reverse_early_handoff_min_forward_travel", rclcpp::ParameterValue(0.30));
  declare_parameter("mppi.reverse_early_handoff_cycles", rclcpp::ParameterValue(3));
  declare_parameter("mppi.reverse_revalidate_near_distance", rclcpp::ParameterValue(2.0));
  declare_parameter("mppi.reverse_far_invalid_cycles", rclcpp::ParameterValue(3));
  declare_parameter("mppi.reverse_episode_distance", rclcpp::ParameterValue(0.5));
  declare_parameter("mppi.wz_max", rclcpp::ParameterValue(1.2));
  declare_parameter("mppi.ax_min", rclcpp::ParameterValue(-0.8));
  declare_parameter("mppi.ax_max", rclcpp::ParameterValue(0.8));
  declare_parameter("mppi.az_max", rclcpp::ParameterValue(1.5));
  declare_parameter("mppi.wheelbase", rclcpp::ParameterValue(0.550));
  declare_parameter("mppi.max_steer", rclcpp::ParameterValue(0.3270520925102273));
  declare_parameter("mppi.seed", rclcpp::ParameterValue(7));
  declare_parameter("mppi.regenerate_noises", rclcpp::ParameterValue(false));
  declare_parameter("mppi.compute_backend", rclcpp::ParameterValue("cpu"));
  declare_parameter("mppi.motion_model", rclcpp::ParameterValue("ackermann"));
  declare_parameter("mppi.use_perception_blocked_preemption", rclcpp::ParameterValue(false));
  declare_parameter("mppi.avoidance_geometry_enabled", rclcpp::ParameterValue(true));
  declare_parameter("mppi.preferred_side_min_offset", rclcpp::ParameterValue(0.15));
  declare_parameter("mppi.bypass_width_margin", rclcpp::ParameterValue(0.10));
  // Cost per metre of lateral travel needed to reach the usable bypass band on
  // a side. Only applied while the blocking geometry does not force a side.
  // 0 disables the detour preference and restores pure cost comparison.
  declare_parameter("mppi.bypass_detour_weight", rclcpp::ParameterValue(1.0));
  // Linear approach slowdown shared with the RPP backend: full speed at this
  // distance from the goal, vx_min at the goal. 0 disables it.
  declare_parameter("mppi.goal_slowdown_distance", rclcpp::ParameterValue(2.5));
  declare_parameter("mppi.curvature_lookahead_distance", rclcpp::ParameterValue(3.5));
  declare_parameter("mppi.curvature_min_radius", rclcpp::ParameterValue(2.6));
  declare_parameter("mppi.curvature_min_speed", rclcpp::ParameterValue(0.45));
  declare_parameter("mppi.lateral_probe_max_offset", rclcpp::ParameterValue(1.5));
  declare_parameter("mppi.lateral_probe_step", rclcpp::ParameterValue(0.15));
  // Extra probes along the route direction so an obstacle that only blocks the
  // front of the footprint is still seen by the point-cloud probe band.
  declare_parameter("mppi.lateral_probe_longitudinal_offset", rclcpp::ParameterValue(0.7));
  declare_parameter("mppi.lateral_probe_longitudinal_step", rclcpp::ParameterValue(0.35));
  declare_parameter("mppi.debug_blocked_diagnostics", rclcpp::ParameterValue(false));
  declare_parameter("mppi.debug_blocked_diagnostics_period", rclcpp::ParameterValue(0.1));
  declare_parameter("mppi.critics", rclcpp::ParameterValue(mppi_critic_config.critics));

  auto get_double_param = [&](const std::string & param_name, const double default_value) {
    declare_parameter(param_name, rclcpp::ParameterValue(default_value));
    return this->get_parameter(param_name).as_double();
  };
  auto get_int_param = [&](const std::string & param_name, const int default_value) {
    declare_parameter(param_name, rclcpp::ParameterValue(default_value));
    return static_cast<int>(this->get_parameter(param_name).as_int());
  };
  auto get_bool_param = [&](const std::string & param_name, const bool default_value) {
    declare_parameter(param_name, rclcpp::ParameterValue(default_value));
    return this->get_parameter(param_name).as_bool();
  };

  // Declared here so the value is visible even before the first optimization.
  this->declare_parameter("mppi.evaluation_distance", rclcpp::ParameterValue(6.5));
  this->declare_parameter("mppi.evaluation_step", rclcpp::ParameterValue(0.15));
  this->declare_parameter("mppi.evaluation_max_points", rclcpp::ParameterValue(64));
  mppi_config.evaluation_distance =
    std::max(0.0, this->get_parameter("mppi.evaluation_distance").as_double());
  mppi_config.evaluation_step =
    std::max(0.02, this->get_parameter("mppi.evaluation_step").as_double());
  mppi_config.evaluation_max_points = static_cast<std::size_t>(
    std::max<int64_t>(1, this->get_parameter("mppi.evaluation_max_points").as_int()));
  RCLCPP_INFO(
    this->get_logger().get_child(name_),
    "mppi distance probe: range=%.2f m step=%.2f m max_points=%zu",
    mppi_config.evaluation_distance, mppi_config.evaluation_step,
    mppi_config.evaluation_max_points);

  this->get_parameter("mppi.prediction_horizon_sec", mppi_prediction_horizon_sec);
  this->get_parameter("mppi.model_dt", mppi_config.model_dt);
  mppi_config.controller_period = 1.0 / std::max(1e-3, controller_frequency_);
  mppi_config.time_steps = static_cast<std::size_t>(
    std::max(1.0, std::ceil(mppi_prediction_horizon_sec / std::max(1e-3, mppi_config.model_dt))));
  mppi_config.batch_size = static_cast<std::size_t>(
    std::max<int64_t>(1, this->get_parameter("mppi.batch_size").as_int()));
  mppi_config.structured_candidate_count = static_cast<std::size_t>(
    std::max<int64_t>(0, this->get_parameter("mppi.structured_candidate_count").as_int()));
  mppi_config.structured_min_vx =
    this->get_parameter("mppi.structured_min_vx").as_double();
  mppi_config.departure_lateral_offset =
    this->get_parameter("mppi.departure_lateral_offset").as_double();
  mppi_config.bypass_detour_weight =
    std::max(0.0, this->get_parameter("mppi.bypass_detour_weight").as_double());
  mppi_config.iteration_count = static_cast<std::size_t>(
    std::max<int64_t>(1, this->get_parameter("mppi.iteration_count").as_int()));
  mppi_config.temperature = this->get_parameter("mppi.temperature").as_double();
  mppi_config.gamma = this->get_parameter("mppi.gamma").as_double();
  mppi_config.vx_std = this->get_parameter("mppi.vx_std").as_double();
  mppi_config.wz_std = this->get_parameter("mppi.wz_std").as_double();
  mppi_config.vx_min = this->get_parameter("mppi.vx_min").as_double();
  mppi_config.vx_max = this->get_parameter("mppi.vx_max").as_double();
  mppi_config.reverse_recovery_enabled =
    this->get_parameter("mppi.reverse_recovery_enabled").as_bool();
  mppi_config.reverse_max_speed =
    this->get_parameter("mppi.reverse_max_speed").as_double();
  mppi_config.reverse_bypass_max_speed =
    this->get_parameter("mppi.reverse_bypass_max_speed").as_double();
  mppi_config.reverse_early_handoff_enabled =
    this->get_parameter("mppi.reverse_early_handoff_enabled").as_bool();
  mppi_config.reverse_early_handoff_min_forward_travel =
    std::max(0.0, this->get_parameter("mppi.reverse_early_handoff_min_forward_travel").as_double());
  mppi_config.reverse_early_handoff_cycles = static_cast<std::size_t>(
    std::max<int64_t>(1, this->get_parameter("mppi.reverse_early_handoff_cycles").as_int()));
  mppi_config.reverse_revalidate_near_distance =
    std::max(0.0, this->get_parameter("mppi.reverse_revalidate_near_distance").as_double());
  mppi_config.reverse_far_invalid_cycles = static_cast<std::size_t>(
    std::max<int64_t>(1, this->get_parameter("mppi.reverse_far_invalid_cycles").as_int()));
  mppi_config.reverse_episode_distance =
    this->get_parameter("mppi.reverse_episode_distance").as_double();
  RCLCPP_INFO(this->get_logger().get_child(name_),
    "mppi.reverse_episode_distance is deprecated and ignored; directed retreat has no accumulated distance cap");
  mppi_config.wz_max = this->get_parameter("mppi.wz_max").as_double();
  mppi_config.ax_min = this->get_parameter("mppi.ax_min").as_double();
  mppi_config.ax_max = this->get_parameter("mppi.ax_max").as_double();
  mppi_config.az_max = this->get_parameter("mppi.az_max").as_double();
  mppi_config.wheelbase = this->get_parameter("mppi.wheelbase").as_double();
  mppi_config.max_steer = this->get_parameter("mppi.max_steer").as_double();
  mppi_config.seed = static_cast<std::uint32_t>(
    std::max<int64_t>(0, this->get_parameter("mppi.seed").as_int()));
  mppi_config.regenerate_noises =
    this->get_parameter("mppi.regenerate_noises").as_bool();
  const std::string compute_backend_value =
    this->get_parameter("mppi.compute_backend").as_string();
  if(!parseMppiComputeBackend(compute_backend_value, mppi_config.compute_backend)){
    RCLCPP_ERROR(
      this->get_logger().get_child(name_),
      "mppi.compute_backend='%s' is invalid; expected exactly 'cpu' or 'cuda'",
      compute_backend_value.c_str());
    throw std::invalid_argument(
      "mppi.compute_backend must be exactly 'cpu' or 'cuda', got '" +
      compute_backend_value + "'");
  }
  const std::string motion_model_value =
    this->get_parameter("mppi.motion_model").as_string();
  if(!parseMppiMotionModel(motion_model_value, mppi_config.motion_model)){
    RCLCPP_ERROR(
      this->get_logger().get_child(name_),
      "mppi.motion_model='%s' is invalid; expected exactly 'ackermann' or 'diff_drive'",
      motion_model_value.c_str());
    throw std::invalid_argument(
      "mppi.motion_model must be exactly 'ackermann' or 'diff_drive', got '" +
      motion_model_value + "'");
  }
  RCLCPP_INFO(
    this->get_logger().get_child(name_),
    "mppi.motion_model: %s",
    toString(mppi_config.motion_model));
  mppi_environment_backend_error_.clear();
  if(mppi_config.compute_backend == MppiComputeBackend::Cuda){
    mppi_environment_backend_ = MppiEnvironmentBackend::kGpuLocalGrid;
    mppi_environment_backend_name_ = "gpu_local_grid";
  }
  else{
    mppi_environment_backend_ = MppiEnvironmentBackend::kTiltedPlane2D;
    mppi_environment_backend_name_ = "tilted_plane_2d";
  }
  mppi_use_perception_blocked_preemption_ =
    this->get_parameter("mppi.use_perception_blocked_preemption").as_bool();
  mppi_bypass_geometry_enabled_ =
    this->get_parameter("mppi.avoidance_geometry_enabled").as_bool();
  mppi_preferred_side_min_offset_ =
    std::max(0.0, this->get_parameter("mppi.preferred_side_min_offset").as_double());
  mppi_bypass_width_margin_ =
    std::max(0.0, this->get_parameter("mppi.bypass_width_margin").as_double());
  mppi_goal_slowdown_distance_ =
    std::max(0.0, this->get_parameter("mppi.goal_slowdown_distance").as_double());
  mppi_curvature_lookahead_distance_ =
    std::max(0.0, this->get_parameter("mppi.curvature_lookahead_distance").as_double());
  mppi_curvature_min_radius_ =
    std::max(0.0, this->get_parameter("mppi.curvature_min_radius").as_double());
  mppi_curvature_min_speed_ =
    std::max(0.0, this->get_parameter("mppi.curvature_min_speed").as_double());
  mppi_lateral_profile_config_.max_lateral_offset =
    std::max(0.1, this->get_parameter("mppi.lateral_probe_max_offset").as_double());
  mppi_lateral_profile_config_.lateral_step =
    std::max(0.01, this->get_parameter("mppi.lateral_probe_step").as_double());
  mppi_lateral_profile_config_.max_longitudinal_offset =
    std::max(0.0, this->get_parameter("mppi.lateral_probe_longitudinal_offset").as_double());
  mppi_lateral_profile_config_.longitudinal_step =
    std::max(0.01, this->get_parameter("mppi.lateral_probe_longitudinal_step").as_double());
  mppi_debug_blocked_diagnostics_ =
    this->get_parameter("mppi.debug_blocked_diagnostics").as_bool();
  mppi_debug_blocked_diagnostics_period_ =
    std::max(0.0, this->get_parameter("mppi.debug_blocked_diagnostics_period").as_double());

  auto declare_or_get_double = [&](const std::string & param_name, const double default_value) {
    if(!this->has_parameter(param_name)){
      this->declare_parameter(param_name, rclcpp::ParameterValue(default_value));
    }
    return this->get_parameter(param_name).as_double();
  };
  auto declare_or_get_string = [&](const std::string & param_name, const std::string & default_value) {
    if(!this->has_parameter(param_name)){
      this->declare_parameter(param_name, rclcpp::ParameterValue(default_value));
    }
    return this->get_parameter(param_name).as_string();
  };

  sensor_frame_ = declare_or_get_string("sensor_frame", "hesai_lidar");
  // Declared so /local_planner/get_parameters serves all four perception-window
  // fields queried by web_control (together with perception_window_size,
  // min_obstacle_height, and marking_height).
  const std::string configured_robot_frame =
    declare_or_get_string("robot_base_frame", "base_link");
  const std::string configured_global_frame =
    declare_or_get_string("global_frame", "map");
  const std::string shared_input_cloud_topic =
    declare_or_get_string("input_cloud_topic", "localization/current_lidar");
  const std::string shared_preprocessed_topic =
    declare_or_get_string("preprocessed_cloud_topic", "local_grid/obstacle_cloud");
  mppi_obstacle_cloud_topic_ = shared_preprocessed_topic.empty() ?
    std::string("local_grid/obstacle_cloud") : shared_preprocessed_topic;
  const std::string shared_ground_topic =
    declare_or_get_string("local_grid_ground_topic", "local_grid/ground_cloud");
  mppi_ground_cloud_topic_ = shared_ground_topic.empty() ?
    std::string("local_grid/ground_cloud") : shared_ground_topic;
  const double expected_sensor_time =
    std::max(0.05, declare_or_get_double("expected_sensor_time", 0.8));
  const double perception_window_size =
    std::max(0.5, declare_or_get_double("perception_window_size", 10.0));
  const double configured_min_z =
    declare_or_get_double("min_obstacle_height", kMppiPlanarMinObstacleZ);
  const double configured_max_z =
    declare_or_get_double("marking_height", kMppiPlanarMaxObstacleZ);
  if(std::isfinite(configured_min_z) && std::isfinite(configured_max_z) &&
     configured_min_z <= configured_max_z)
  {
    planar_min_obstacle_z_ = configured_min_z;
    planar_max_obstacle_z_ = configured_max_z;
  }
  else{
    RCLCPP_WARN(
      this->get_logger().get_child(name_),
      "invalid min_obstacle_height=%.3f / marking_height=%.3f; falling back to [%.2f, %.2f]",
      configured_min_z, configured_max_z, kMppiPlanarMinObstacleZ, kMppiPlanarMaxObstacleZ);
    planar_min_obstacle_z_ = kMppiPlanarMinObstacleZ;
    planar_max_obstacle_z_ = kMppiPlanarMaxObstacleZ;
  }

  mppi_gpu_local_grid_config_.shadow_enabled =
    get_bool_param("mppi.gpu_local_grid.shadow_enabled", false);
  const std::string configured_gpu_cloud_topic =
    declare_or_get_string("mppi.gpu_local_grid.cloud_topic", shared_input_cloud_topic);
  mppi_gpu_local_grid_config_.cloud_topic = configured_gpu_cloud_topic.empty() ?
    shared_input_cloud_topic : configured_gpu_cloud_topic;
  mppi_gpu_local_grid_config_.cloud_qos =
    declare_or_get_string("mppi.gpu_local_grid.cloud_qos", "sensor_data");
  mppi_gpu_local_grid_config_.max_stamp_age_sec =
    std::max(0.05, get_double_param("mppi.gpu_local_grid.max_stamp_age_sec", expected_sensor_time));
  mppi_gpu_local_grid_config_.sensor_height_fallback =
    get_double_param("mppi.gpu_local_grid.sensor_height_fallback", 0.40);
  mppi_gpu_local_grid_config_.publish_debug_clouds =
    get_bool_param("mppi.gpu_local_grid.publish_debug_clouds", true);
  mppi_gpu_local_grid_config_.status_log_period_sec =
    std::max(0.0, get_double_param("mppi.gpu_local_grid.status_log_period_sec", 0.0));
  mppi_gpu_local_grid_config_.grid.voxel_size =
    std::max(0.02, get_double_param("mppi.gpu_local_grid.voxel_size", 0.10));
  mppi_gpu_local_grid_config_.grid.max_range =
    std::max(0.5, get_double_param("mppi.gpu_local_grid.max_range", perception_window_size));
  mppi_gpu_local_grid_config_.grid.planar_min_z =
    get_double_param("mppi.gpu_local_grid.planar_min_z", planar_min_obstacle_z_);
  mppi_gpu_local_grid_config_.grid.planar_max_z =
    get_double_param("mppi.gpu_local_grid.planar_max_z", planar_max_obstacle_z_);

  int default_window_xy = 160;
  int default_window_z = 40;
  deriveDefaultGpuLocalGridWindow(
    mppi_gpu_local_grid_config_.grid.max_range,
    mppi_gpu_local_grid_config_.grid.voxel_size,
    mppi_gpu_local_grid_config_.grid.planar_min_z,
    mppi_gpu_local_grid_config_.grid.planar_max_z,
    default_window_xy,
    default_window_z);

  mppi_gpu_local_grid_config_.grid.window_x =
    std::max(10, get_int_param("mppi.gpu_local_grid.window_x", default_window_xy));
  mppi_gpu_local_grid_config_.grid.window_y =
    std::max(10, get_int_param("mppi.gpu_local_grid.window_y", default_window_xy));
  mppi_gpu_local_grid_config_.grid.window_z =
    std::max(8, get_int_param("mppi.gpu_local_grid.window_z", default_window_z));
  mppi_gpu_local_grid_config_.grid.blind_zone_radius =
    std::max(0.0, get_double_param("mppi.gpu_local_grid.blind_zone_radius", 2.0));
  mppi_gpu_local_grid_config_.grid.visible_ttl =
    std::max(0.0, get_double_param("mppi.gpu_local_grid.visible_ttl", 0.8));
  mppi_gpu_local_grid_config_.grid.blind_ttl =
    std::max(0.0, get_double_param("mppi.gpu_local_grid.blind_ttl", 3.5));
  mppi_gpu_local_grid_config_.grid.base_contact_height =
    get_double_param("mppi.gpu_local_grid.base_contact_height", 0.22);
  mppi_gpu_local_grid_config_.grid.max_ground_slope_deg =
    get_double_param("mppi.gpu_local_grid.max_ground_slope_deg", 38.0);
  mppi_gpu_local_grid_config_.grid.obstacle_min_height =
    get_double_param("mppi.gpu_local_grid.obstacle_min_height", 0.15);
  const double derived_obstacle_max_height = std::max(
    mppi_gpu_local_grid_config_.grid.obstacle_min_height + 0.05,
    mppi_gpu_local_grid_config_.grid.planar_max_z +
      mppi_gpu_local_grid_config_.grid.base_contact_height + 0.50);
  mppi_gpu_local_grid_config_.grid.obstacle_max_height =
    get_double_param("mppi.gpu_local_grid.obstacle_max_height", derived_obstacle_max_height);
  mppi_gpu_local_grid_config_.grid.min_obstacle_neighbors =
    std::max(0, get_int_param("mppi.gpu_local_grid.min_obstacle_neighbors", 1));
  mppi_gpu_local_grid_config_.grid.polar_num_sectors = std::clamp(
    get_int_param("mppi.gpu_local_grid.polar_num_sectors", 180), 16, 1440);
  mppi_gpu_local_grid_config_.grid.polar_bin_size =
    std::max(0.02, get_double_param("mppi.gpu_local_grid.polar_bin_size", 0.10));
  mppi_gpu_local_grid_config_.grid.planar_cell_size =
    mppi_gpu_local_grid_config_.grid.voxel_size;
  mppi_gpu_local_grid_config_.grid.planar_cells_x =
    mppi_gpu_local_grid_config_.grid.window_x;
  mppi_gpu_local_grid_config_.grid.planar_cells_y =
    mppi_gpu_local_grid_config_.grid.window_y;
  mppi_gpu_local_grid_config_.obstacle_cloud_topic = mppi_obstacle_cloud_topic_;
  mppi_gpu_local_grid_config_.ground_cloud_topic = mppi_ground_cloud_topic_;
  mppi_cpu_cloud_topic_ = shared_input_cloud_topic;
  mppi_cpu_cloud_qos_ = mppi_gpu_local_grid_config_.cloud_qos;
  mppi_cpu_cloud_max_age_sec_ = expected_sensor_time;
  mppi_cpu_cloud_max_range_ = perception_window_size;

  mppi_config.shift_control_sequence =
    std::fabs(mppi_config.controller_period - mppi_config.model_dt) < 1e-6;
  mppi_controller_.setConfig(mppi_config);
  mppi_last_command_ = MppiControl{std::max(0.0, mppi_config.vx_min), 0.0};

  MppiAckermannReorientationConfig reorient_config;
  reorient_config.enabled =
    get_bool_param("mppi.reorientation.enabled", reorient_config.enabled);
  reorient_config.prefer_three_point =
    get_bool_param("mppi.reorientation.prefer_three_point", reorient_config.prefer_three_point);
  reorient_config.enter_heading_error_rad =
    get_double_param("mppi.reorientation.enter_heading_error_rad", reorient_config.enter_heading_error_rad);
  reorient_config.exit_heading_error_rad =
    get_double_param("mppi.reorientation.exit_heading_error_rad", reorient_config.exit_heading_error_rad);
  reorient_config.reverse_handoff_heading_rad =
    get_double_param("mppi.reorientation.reverse_handoff_heading_rad", reorient_config.reverse_handoff_heading_rad);
  reorient_config.reverse_speed =
    get_double_param("mppi.reorientation.reverse_speed", reorient_config.reverse_speed);
  reorient_config.forward_speed =
    get_double_param("mppi.reorientation.forward_speed", reorient_config.forward_speed);
  reorient_config.uturn_forward_speed =
    get_double_param("mppi.reorientation.uturn_forward_speed", reorient_config.uturn_forward_speed);
  reorient_config.steer_fraction =
    get_double_param("mppi.reorientation.steer_fraction", reorient_config.steer_fraction);
  reorient_config.safety_margin =
    get_double_param("mppi.reorientation.safety_margin", reorient_config.safety_margin);
  reorient_config.min_leg_free_arc =
    get_double_param("mppi.reorientation.min_leg_free_arc", reorient_config.min_leg_free_arc);
  reorient_config.max_reverse_leg_arc =
    get_double_param("mppi.reorientation.max_reverse_leg_arc", reorient_config.max_reverse_leg_arc);
  reorient_config.max_reverse_leg_yaw_rad =
    get_double_param("mppi.reorientation.max_reverse_leg_yaw_rad", reorient_config.max_reverse_leg_yaw_rad);
  reorient_config.max_forward_leg_arc =
    get_double_param("mppi.reorientation.max_forward_leg_arc", reorient_config.max_forward_leg_arc);
  reorient_config.max_uturn_arc =
    get_double_param("mppi.reorientation.max_uturn_arc", reorient_config.max_uturn_arc);
  reorient_config.max_leg_switches =
    get_int_param("mppi.reorientation.max_leg_switches", reorient_config.max_leg_switches);
  reorient_config.max_duration_sec =
    get_double_param("mppi.reorientation.max_duration_sec", reorient_config.max_duration_sec);
  reorient_config.cooldown_sec =
    get_double_param("mppi.reorientation.cooldown_sec", reorient_config.cooldown_sec);
  mppi_ackermann_reorientation_.setConfig(reorient_config);

  this->get_parameter("mppi.critics", mppi_critic_config.critics);
  mppi_critic_config.constraint.cost_weight =
    get_double_param("mppi.ConstraintCritic.cost_weight", mppi_critic_config.constraint.cost_weight);
  mppi_critic_config.constraint.cost_power =
    get_int_param("mppi.ConstraintCritic.cost_power", mppi_critic_config.constraint.cost_power);

  mppi_critic_config.obstacles.cost_power =
    get_int_param("mppi.ObstaclesCritic.cost_power", mppi_critic_config.obstacles.cost_power);
  mppi_critic_config.obstacles.critical_weight =
    get_double_param("mppi.ObstaclesCritic.critical_weight", mppi_critic_config.obstacles.critical_weight);
  mppi_critic_config.obstacles.repulsion_weight =
    get_double_param("mppi.ObstaclesCritic.repulsion_weight", mppi_critic_config.obstacles.repulsion_weight);
  mppi_critic_config.obstacles.collision_cost =
    get_double_param("mppi.ObstaclesCritic.collision_cost", mppi_critic_config.obstacles.collision_cost);
  mppi_critic_config.obstacles.collision_margin_distance =
    get_double_param("mppi.ObstaclesCritic.collision_margin_distance", mppi_critic_config.obstacles.collision_margin_distance);
  mppi_critic_config.obstacles.near_goal_distance =
    get_double_param("mppi.ObstaclesCritic.near_goal_distance", mppi_critic_config.obstacles.near_goal_distance);
  mppi_critic_config.obstacles.inflation_radius =
    get_double_param("mppi.ObstaclesCritic.inflation_radius", mppi_critic_config.obstacles.inflation_radius);
  mppi_critic_config.obstacles.trajectory_point_step = static_cast<std::size_t>(
    std::max(1, get_int_param("mppi.ObstaclesCritic.trajectory_point_step", static_cast<int>(mppi_critic_config.obstacles.trajectory_point_step))));

  mppi_critic_config.goal.cost_weight =
    get_double_param("mppi.GoalCritic.cost_weight", mppi_critic_config.goal.cost_weight);
  mppi_critic_config.goal.cost_power =
    get_int_param("mppi.GoalCritic.cost_power", mppi_critic_config.goal.cost_power);
  mppi_critic_config.goal.threshold_to_consider =
    get_double_param("mppi.GoalCritic.threshold_to_consider", mppi_critic_config.goal.threshold_to_consider);

  mppi_critic_config.goal_angle.cost_weight =
    get_double_param("mppi.GoalAngleCritic.cost_weight", mppi_critic_config.goal_angle.cost_weight);
  mppi_critic_config.goal_angle.cost_power =
    get_int_param("mppi.GoalAngleCritic.cost_power", mppi_critic_config.goal_angle.cost_power);
  mppi_critic_config.goal_angle.threshold_to_consider =
    get_double_param("mppi.GoalAngleCritic.threshold_to_consider", mppi_critic_config.goal_angle.threshold_to_consider);
  mppi_critic_config.goal_angle.symmetric_yaw_tolerance =
    get_bool_param("mppi.GoalAngleCritic.symmetric_yaw_tolerance", mppi_critic_config.goal_angle.symmetric_yaw_tolerance);

  mppi_critic_config.path_align.cost_weight =
    get_double_param("mppi.PathAlignCritic.cost_weight", mppi_critic_config.path_align.cost_weight);
  mppi_critic_config.path_align.cost_power =
    get_int_param("mppi.PathAlignCritic.cost_power", mppi_critic_config.path_align.cost_power);
  mppi_critic_config.path_align.threshold_to_consider =
    get_double_param("mppi.PathAlignCritic.threshold_to_consider", mppi_critic_config.path_align.threshold_to_consider);
  mppi_critic_config.path_align.max_path_occupancy_ratio =
    get_double_param("mppi.PathAlignCritic.max_path_occupancy_ratio", mppi_critic_config.path_align.max_path_occupancy_ratio);
  mppi_critic_config.path_align.offset_from_furthest = static_cast<std::size_t>(
    std::max(0, get_int_param("mppi.PathAlignCritic.offset_from_furthest", static_cast<int>(mppi_critic_config.path_align.offset_from_furthest))));
  mppi_critic_config.path_align.trajectory_point_step = static_cast<std::size_t>(
    std::max(1, get_int_param("mppi.PathAlignCritic.trajectory_point_step", static_cast<int>(mppi_critic_config.path_align.trajectory_point_step))));
  mppi_critic_config.path_align.use_path_orientations =
    get_bool_param("mppi.PathAlignCritic.use_path_orientations", mppi_critic_config.path_align.use_path_orientations);

  mppi_critic_config.path_follow.cost_weight =
    get_double_param("mppi.PathFollowCritic.cost_weight", mppi_critic_config.path_follow.cost_weight);
  mppi_critic_config.path_follow.cost_power =
    get_int_param("mppi.PathFollowCritic.cost_power", mppi_critic_config.path_follow.cost_power);
  mppi_critic_config.path_follow.threshold_to_consider =
    get_double_param("mppi.PathFollowCritic.threshold_to_consider", mppi_critic_config.path_follow.threshold_to_consider);
  mppi_critic_config.path_follow.offset_from_furthest = static_cast<std::size_t>(
    std::max(0, get_int_param("mppi.PathFollowCritic.offset_from_furthest", static_cast<int>(mppi_critic_config.path_follow.offset_from_furthest))));

  mppi_critic_config.path_angle.cost_weight =
    get_double_param("mppi.PathAngleCritic.cost_weight", mppi_critic_config.path_angle.cost_weight);
  mppi_critic_config.path_angle.cost_power =
    get_int_param("mppi.PathAngleCritic.cost_power", mppi_critic_config.path_angle.cost_power);
  mppi_critic_config.path_angle.threshold_to_consider =
    get_double_param("mppi.PathAngleCritic.threshold_to_consider", mppi_critic_config.path_angle.threshold_to_consider);
  mppi_critic_config.path_angle.max_angle_to_furthest =
    get_double_param("mppi.PathAngleCritic.max_angle_to_furthest", mppi_critic_config.path_angle.max_angle_to_furthest);
  mppi_critic_config.path_angle.offset_from_furthest = static_cast<std::size_t>(
    std::max(0, get_int_param("mppi.PathAngleCritic.offset_from_furthest", static_cast<int>(mppi_critic_config.path_angle.offset_from_furthest))));
  mppi_critic_config.path_angle.mode =
    get_int_param("mppi.PathAngleCritic.mode", mppi_critic_config.path_angle.mode);

  mppi_critic_config.prefer_forward.cost_weight =
    get_double_param("mppi.PreferForwardCritic.cost_weight", mppi_critic_config.prefer_forward.cost_weight);
  mppi_critic_config.prefer_forward.cost_power =
    get_int_param("mppi.PreferForwardCritic.cost_power", mppi_critic_config.prefer_forward.cost_power);
  mppi_critic_config.prefer_forward.threshold_to_consider =
    get_double_param("mppi.PreferForwardCritic.threshold_to_consider", mppi_critic_config.prefer_forward.threshold_to_consider);
  mppi_critic_manager_.setConfig(mppi_critic_config);
  nominal_critics_ = mppi_critic_config;
  initializeCoopInputs(configured_global_frame);

  if(controller_backend_ == "mppi"){
    RCLCPP_DEBUG(
      this->get_logger(),
      "mppi.batch_size: %zu, time_steps: %zu, model_dt: %.3f, temperature: %.3f, gamma: %.3f",
      mppi_controller_.config().batch_size,
      mppi_controller_.config().time_steps,
      mppi_controller_.config().model_dt,
      mppi_controller_.config().temperature,
      mppi_controller_.config().gamma);
  }

  declare_parameter("debug_publish.robot_cuboid", rclcpp::ParameterValue(false));
  this->get_parameter("debug_publish.robot_cuboid", debug_publish_robot_cuboid_);
  RCLCPP_DEBUG(this->get_logger(), "debug_publish.robot_cuboid: %d", debug_publish_robot_cuboid_);

  declare_parameter("debug_publish.aggregated_pc", rclcpp::ParameterValue(false));
  this->get_parameter("debug_publish.aggregated_pc", debug_publish_aggregated_pc_);
  RCLCPP_DEBUG(this->get_logger(), "debug_publish.aggregated_pc: %d", debug_publish_aggregated_pc_);

  declare_parameter("debug_publish.prune_plan", rclcpp::ParameterValue(false));
  this->get_parameter("debug_publish.prune_plan", debug_publish_prune_plan_);
  RCLCPP_DEBUG(this->get_logger(), "debug_publish.prune_plan: %d", debug_publish_prune_plan_);

  declare_parameter("debug_publish.accepted_trajectory", rclcpp::ParameterValue(false));
  this->get_parameter("debug_publish.accepted_trajectory", debug_publish_accepted_trajectory_);
  RCLCPP_DEBUG(this->get_logger(), "debug_publish.accepted_trajectory: %d", debug_publish_accepted_trajectory_);

  declare_parameter("debug_publish.best_trajectory", rclcpp::ParameterValue(false));
  this->get_parameter("debug_publish.best_trajectory", debug_publish_best_trajectory_);
  RCLCPP_DEBUG(this->get_logger(), "debug_publish.best_trajectory: %d", debug_publish_best_trajectory_);

  declare_parameter("debug_publish.all_trajectories", rclcpp::ParameterValue(false));
  this->get_parameter("debug_publish.all_trajectories", debug_publish_all_trajectories_);
  RCLCPP_DEBUG(this->get_logger(), "debug_publish.all_trajectories: %d", debug_publish_all_trajectories_);

  // Independent wall-timer rate for the diagnostic aggregated_pc topic, in Hz.
  // It is deliberately not tied to the controller frequency: the perception
  // cache refreshes on its own sensor timer, so publishing faster only
  // re-serializes identical data. Values <= 0 disable the timer entirely.
  declare_parameter("debug_publish.aggregated_pc_frequency", rclcpp::ParameterValue(10.0));
  this->get_parameter("debug_publish.aggregated_pc_frequency", debug_publish_aggregated_pc_frequency_);
  RCLCPP_DEBUG(
    this->get_logger(), "debug_publish.aggregated_pc_frequency: %.2f",
    debug_publish_aggregated_pc_frequency_);


  //@Initialize transform listener and broadcaster
  tf_listener_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  tf2Buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  auto timer_interface = std::make_shared<tf2_ros::CreateTimerROS>(
    this->get_node_base_interface(),
    this->get_node_timers_interface(),
    tf_listener_group_);
  tf2Buffer_->setCreateTimerInterface(timer_interface);
  tfl_ = std::make_shared<tf2_ros::TransformListener>(*tf2Buffer_);

  perception_3d_ros_ = perception_3d;
  mpc_critics_ros_ = mpc_critics;
  trajectory_generators_ros_ = trajectory_generators;

  robot_frame_ = perception_3d_ros_ ?
    perception_3d_ros_->getGlobalUtils()->getRobotFrame() : configured_robot_frame;
  global_frame_ = perception_3d_ros_ ?
    perception_3d_ros_->getGlobalUtils()->getGblFrame() : configured_global_frame;
  parseCuboid(); //after robot_frame is got

  // The tilted-plane and GPU local-grid 2-D environments need a valid
  // configured body envelope. A broken envelope must fail the mode at startup:
  // scoring with a degenerate 2-D body would silently certify every candidate.
  if(isMppiTiltedPlaneBackendSelected() || isMppiGpuLocalGridBackendSelected()){
    std::string envelope_error;
    if(!validateMppiPlanarBodyEnvelope(robot_cuboid_vertices_, &envelope_error)){
      const std::string msg =
        "invalid planar body envelope: " + envelope_error;
      if(isMppiTiltedPlaneBackendSelected()){
        mppi_tilted_plane_init_error_ = msg;
      }
      if(isMppiGpuLocalGridBackendSelected()){
        mppi_gpu_local_grid_init_error_ = msg;
      }
    }
    if(isMppiTiltedPlaneBackendSelected()){
      if(!mppi_tilted_plane_init_error_.empty()){
        RCLCPP_ERROR(
          this->get_logger().get_child(name_),
          "MPPI tilted-plane backend unavailable, commands will be stopped: %s",
          mppi_tilted_plane_init_error_.c_str());
      }
      else{
        RCLCPP_INFO(
          this->get_logger().get_child(name_),
          "MPPI tilted-plane 2D backend enabled: obstacle band z=[%.2f, %.2f] m in the frozen base_link plane, compute_backend=%s",
          planar_min_obstacle_z_, planar_max_obstacle_z_,
          toString(mppi_controller_.config().compute_backend));
      }
    }
  }
  if(controller_backend_ == "mppi" && isMppiGpuLocalGridBackendSelected())
  {
    mppi_gpu_local_grid_config_.map_frame = global_frame_;
    mppi_gpu_local_grid_config_.base_frame = robot_frame_;
    mppi_gpu_local_grid_config_.sensor_frame = sensor_frame_;
    mppi_gpu_local_grid_shadow_ = std::make_unique<MppiGpuLocalGridRosAdapter>(
      *this, *tf2Buffer_, mppi_gpu_local_grid_config_);
    std::string grid_err;
    if(mppi_gpu_local_grid_shadow_->initialized(&grid_err)){
      if(isMppiGpuLocalGridBackendSelected()){
        if(!mppi_gpu_local_grid_init_error_.empty()){
          RCLCPP_ERROR(
            this->get_logger().get_child(name_),
            "MPPI gpu_local_grid backend unavailable, commands will be stopped: %s",
            mppi_gpu_local_grid_init_error_.c_str());
        }
        else{
          RCLCPP_INFO(
            this->get_logger().get_child(name_),
            "MPPI gpu_local_grid backend ACTIVE (control-driving): topic=%s qos=%s voxel=%.2f m window=%dx%dx%d max_slope=%.1f deg obs_min_h=%.2f m publish_debug=%d",
            mppi_gpu_local_grid_config_.cloud_topic.c_str(),
            mppi_gpu_local_grid_config_.cloud_qos.c_str(),
            mppi_gpu_local_grid_config_.grid.voxel_size,
            mppi_gpu_local_grid_config_.grid.window_x,
            mppi_gpu_local_grid_config_.grid.window_y,
            mppi_gpu_local_grid_config_.grid.window_z,
            mppi_gpu_local_grid_config_.grid.max_ground_slope_deg,
            mppi_gpu_local_grid_config_.grid.obstacle_min_height,
            mppi_gpu_local_grid_config_.publish_debug_clouds ? 1 : 0);
        }
      }
      else{
        RCLCPP_INFO(
          this->get_logger().get_child(name_),
          "MPPI GPU local grid shadow enabled (diagnostic only): topic=%s qos=%s voxel=%.2f m window=%dx%dx%d max_slope=%.1f deg obs_min_h=%.2f m publish_debug=%d",
          mppi_gpu_local_grid_config_.cloud_topic.c_str(),
          mppi_gpu_local_grid_config_.cloud_qos.c_str(),
          mppi_gpu_local_grid_config_.grid.voxel_size,
          mppi_gpu_local_grid_config_.grid.window_x,
          mppi_gpu_local_grid_config_.grid.window_y,
          mppi_gpu_local_grid_config_.grid.window_z,
          mppi_gpu_local_grid_config_.grid.max_ground_slope_deg,
          mppi_gpu_local_grid_config_.grid.obstacle_min_height,
          mppi_gpu_local_grid_config_.publish_debug_clouds ? 1 : 0);
      }
    }
    else{
      if(isMppiGpuLocalGridBackendSelected()){
        mppi_gpu_local_grid_init_error_ =
          "GPU local grid adapter failed to initialize: " + grid_err;
        RCLCPP_ERROR(
          this->get_logger().get_child(name_),
          "MPPI gpu_local_grid backend unavailable, commands will be stopped: %s",
          mppi_gpu_local_grid_init_error_.c_str());
      }
      else{
        RCLCPP_WARN(
          this->get_logger().get_child(name_),
          "MPPI GPU local grid shadow failed to initialize (control unaffected): %s",
          grid_err.c_str());
      }
    }
  }

  const auto debug_path_qos =
    rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
  pub_robot_cuboid_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("robot_cuboid", 1);  
  pub_aggregate_observation_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("aggregated_pc", 1);  
  pub_prune_plan_ = this->create_publisher<nav_msgs::msg::Path>("prune_plan", 1);
  pub_route_sent_to_local_ =
    this->create_publisher<nav_msgs::msg::Path>("debug/route_sent_to_local", debug_path_qos);
  pub_local_pruned_path_ =
    this->create_publisher<nav_msgs::msg::Path>("debug/local_pruned_path", debug_path_qos);
  pub_best_trajectory_path_ =
    this->create_publisher<nav_msgs::msg::Path>("debug/best_trajectory", debug_path_qos);
  pub_best_trajectory_markers_ =
    this->create_publisher<visualization_msgs::msg::MarkerArray>(
    "debug/best_trajectory_markers", debug_path_qos);
  pub_best_trajectory_probe_pose_ =
    this->create_publisher<geometry_msgs::msg::PoseArray>(
    "best_trajectory_probe", debug_path_qos);
  pub_accepted_trajectory_pose_array_ = this->create_publisher<geometry_msgs::msg::PoseArray>("accepted_trajectory", 1);
  pub_best_trajectory_pose_ = this->create_publisher<geometry_msgs::msg::PoseArray>("best_trajectory", 2);
  pub_trajectory_pose_array_ = this->create_publisher<geometry_msgs::msg::PoseArray>("trajectory", 2);
  // Diagnostic cloud publishing runs in its own callback group so a slow
  // conversion never sits in the control callback.
  if(debug_publish_aggregated_pc_ && debug_publish_aggregated_pc_frequency_ > 0.0){
    aggregate_cloud_callback_group_ =
      this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    aggregate_cloud_timer_ = this->create_wall_timer(
      std::chrono::duration<double>(1.0 / debug_publish_aggregated_pc_frequency_),
      std::bind(&Local_Planner::publishAggregatedCloud, this),
      aggregate_cloud_callback_group_);
  }


  cbs_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  rclcpp::SubscriptionOptions sub_options;
  sub_options.callback_group = cbs_group_;
  
  if(odom_topic_qos_=="reliable" || odom_topic_qos_=="Reliable"){
    odom_ros_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_, rclcpp::QoS(rclcpp::KeepLast(1)).durability_volatile().reliable(),
      std::bind(&Local_Planner::cbOdom, this, std::placeholders::_1), sub_options);
  }
  else{
    odom_ros_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_, rclcpp::QoS(rclcpp::KeepLast(1)).durability_volatile().best_effort(),
      std::bind(&Local_Planner::cbOdom, this, std::placeholders::_1), sub_options);
  }

  if(controller_backend_ == "mppi" && isMppiTiltedPlaneBackendSelected()){
    mppi_cpu_cloud_callback_group_ =
      this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions cpu_cloud_sub_options;
    cpu_cloud_sub_options.callback_group = mppi_cpu_cloud_callback_group_;
    const rclcpp::QoS cloud_qos =
      (mppi_cpu_cloud_qos_ == "reliable" || mppi_cpu_cloud_qos_ == "Reliable") ?
      rclcpp::QoS(rclcpp::KeepLast(5)).reliable().durability_volatile() :
      rclcpp::SensorDataQoS();
    mppi_cpu_cloud_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      mppi_cpu_cloud_topic_, cloud_qos,
      std::bind(&Local_Planner::cbMppiCpuCloud, this, std::placeholders::_1),
      cpu_cloud_sub_options);
    pub_mppi_cpu_obstacle_cloud_ =
      this->create_publisher<sensor_msgs::msg::PointCloud2>(
      mppi_obstacle_cloud_topic_, 2);
    pub_mppi_cpu_ground_cloud_ =
      this->create_publisher<sensor_msgs::msg::PointCloud2>(
      mppi_ground_cloud_topic_, 2);
    RCLCPP_INFO(
      this->get_logger().get_child(name_),
      "MPPI CPU mode ACTIVE (tilted_plane_2d): in=%s out=%s qos=%s window=%.1f m obs_h=[%.2f, %.2f] m",
      mppi_cpu_cloud_topic_.c_str(),
      mppi_obstacle_cloud_topic_.c_str(),
      mppi_cpu_cloud_qos_.c_str(),
      mppi_cpu_cloud_max_range_,
      mppi_gpu_local_grid_config_.grid.obstacle_min_height,
      mppi_gpu_local_grid_config_.grid.obstacle_max_height);
  }
  
  //@Initial pcl ptr
}

Local_Planner::~Local_Planner(){

  mppi_cpu_cloud_sub_.reset();
  pub_mppi_cpu_obstacle_cloud_.reset();
  pub_mppi_cpu_ground_cloud_.reset();
  mppi_gpu_local_grid_shadow_.reset();
  perception_3d_ros_.reset();
  mpc_critics_ros_.reset();
  trajectory_generators_ros_.reset();
  trajectories_.reset();
  tf2Buffer_.reset();

}

void Local_Planner::publishAggregatedCloud(){

  if(!debug_publish_aggregated_pc_ || !pub_aggregate_observation_){
    return;
  }

  if(pub_aggregate_observation_->get_subscription_count() == 0){
    return;
  }

  auto * stacked_perception =
    perception_3d_ros_ ? perception_3d_ros_->getStackedPerception() : nullptr;
  auto perception_shared_data =
    perception_3d_ros_ ? perception_3d_ros_->getSharedDataPtr() : nullptr;

  if(!stacked_perception || !perception_shared_data){
    return;
  }

  pcl::PointCloud<pcl::PointXYZI>::ConstPtr aggregate_observation;
  {
    // Only the shared_ptr copy happens under the perception lock; converting
    // and publishing keep running outside it, on this timer's thread.
    std::unique_lock<perception_3d::StackedPerception::mutex_t> lock(
      *(stacked_perception->getMutex()));
    aggregate_observation = perception_shared_data->aggregate_observation_;
  }

  // The perception cache allocates a new cloud on every refresh, so an
  // unchanged pointer means no new sensor data arrived since the last publish.
  if(!aggregate_cloud_cache_.shouldPublish(aggregate_observation)){
    return;
  }

  sensor_msgs::msg::PointCloud2 ros2_aggregate_observation;
  pcl::toROSMsg(*aggregate_observation, ros2_aggregate_observation);
  pub_aggregate_observation_->publish(ros2_aggregate_observation);
  aggregate_cloud_cache_.remember(aggregate_observation);

}

bool Local_Planner::isMppiTiltedPlaneBackendSelected() const
{
  return controller_backend_ == "mppi" &&
         mppi_environment_backend_ == MppiEnvironmentBackend::kTiltedPlane2D;
}

bool Local_Planner::isMppiGpuLocalGridBackendSelected() const
{
  return controller_backend_ == "mppi" &&
         mppi_environment_backend_ == MppiEnvironmentBackend::kGpuLocalGrid;
}

void Local_Planner::populateMppiPlanarPathOccupancy(
  local_planner::MppiPlanarScene * scene) const
{
  if(scene == nullptr || scene->grid.point_count == 0){
    return;
  }
  const double collision_margin =
    mppi_critic_manager_.config().obstacles.collision_margin_distance;
  auto & counts = scene->path_query_counts;
  for(auto & point : scene->path){
    const auto query = queryMppiPlanarObstacleGrid(
      scene->grid, scene->body, point.x, point.y, point.yaw, collision_margin);
    counts.collision_cell_checks += query.collision_cell_checks;
    counts.collision_point_checks += query.collision_point_checks;
    counts.clearance_cell_checks += query.clearance_cell_checks;
    counts.clearance_point_checks += query.clearance_point_checks;
    point.obstacle_free = query.evaluated && !query.in_collision &&
      (!std::isfinite(query.clearance) || query.clearance >= collision_margin);
    if(!point.obstacle_free){
      ++scene->blocked_path_points;
    }
  }
}

void Local_Planner::cbMppiCpuCloud(
  sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
{
  if(!msg || msg->header.frame_id.empty() || !tf2Buffer_ || !clock_){
    return;
  }

  const auto now = clock_->now();
  const bool has_stamp = msg->header.stamp.sec != 0 || msg->header.stamp.nanosec != 0;
  if(has_stamp){
    const rclcpp::Time msg_stamp(msg->header.stamp, now.get_clock_type());
    const double age = now.seconds() - msg_stamp.seconds();
    if(!std::isfinite(age) || age > mppi_cpu_cloud_max_age_sec_ || age < -0.25){
      RCLCPP_WARN_THROTTLE(
        this->get_logger().get_child(name_), *clock_, 5000,
        "MPPI CPU cloud dropped stale/future scan (age=%.2f s)", age);
      return;
    }
  }

  const auto to_isometry = [](const geometry_msgs::msg::TransformStamped & tf, Eigen::Isometry3d & out) {
    const auto & qmsg = tf.transform.rotation;
    const auto & tmsg = tf.transform.translation;
    const Eigen::Quaterniond q(qmsg.w, qmsg.x, qmsg.y, qmsg.z);
    if(!q.coeffs().allFinite() || q.norm() < 1e-9 ||
       !std::isfinite(tmsg.x) || !std::isfinite(tmsg.y) || !std::isfinite(tmsg.z))
    {
      return false;
    }
    out = Eigen::Isometry3d::Identity();
    out.linear() = q.normalized().toRotationMatrix();
    out.translation() = Eigen::Vector3d(tmsg.x, tmsg.y, tmsg.z);
    return true;
  };

  const auto lookup_tf = [&](const std::string & target_frame,
                             const std::string & source_frame,
                             Eigen::Isometry3d & out) -> bool {
    if(target_frame == source_frame){
      out = Eigen::Isometry3d::Identity();
      return true;
    }
    if(has_stamp){
      try{
        const rclcpp::Time msg_stamp(msg->header.stamp, now.get_clock_type());
        const auto tf = tf2Buffer_->lookupTransform(
          target_frame, source_frame, msg_stamp, tf2::durationFromSec(0.0));
        if(to_isometry(tf, out)){
          return true;
        }
      }
      catch(const tf2::TransformException &){
      }
    }
    try{
      const auto tf = tf2Buffer_->lookupTransform(
        target_frame, source_frame, tf2::TimePointZero);
      return to_isometry(tf, out);
    }
    catch(const tf2::TransformException & ex){
      RCLCPP_WARN_THROTTLE(
        this->get_logger().get_child(name_), *clock_, 5000,
        "MPPI CPU cloud waiting for TF (%s<-%s): %s",
        target_frame.c_str(), source_frame.c_str(), ex.what());
      return false;
    }
  };

  Eigen::Isometry3d map_from_base = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d map_from_cloud = Eigen::Isometry3d::Identity();
  if(!lookup_tf(global_frame_, robot_frame_, map_from_base) ||
     !lookup_tf(global_frame_, msg->header.frame_id, map_from_cloud))
  {
    return;
  }

  const Eigen::Isometry3d base_from_map = map_from_base.inverse();
  const auto & grid_cfg = mppi_gpu_local_grid_config_.grid;
  const double max_range = std::max(0.5, grid_cfg.max_range);
  const double bin_size = std::max(0.02, grid_cfg.polar_bin_size);
  const int num_sectors = std::max(1, grid_cfg.polar_num_sectors);
  const int num_bins = std::max(1, static_cast<int>(std::ceil(max_range / bin_size)));
  const double inf = std::numeric_limits<double>::infinity();
  std::vector<double> min_z_grid(static_cast<std::size_t>(num_sectors * num_bins), inf);
  std::vector<double> ground_z_grid(
    static_cast<std::size_t>(num_sectors * num_bins),
    -grid_cfg.base_contact_height);
  struct PolarCandidatePoint
  {
    pcl::PointXYZI map_pt;
    int cell;
    double z;
  };
  const std::size_t total_points = static_cast<std::size_t>(msg->width) * msg->height;
  std::vector<PolarCandidatePoint> candidates;
  candidates.reserve(total_points);
  constexpr double kTwoPi = 2.0 * M_PI;
  try{
    sensor_msgs::PointCloud2ConstIterator<float> iter_x(*msg, "x");
    sensor_msgs::PointCloud2ConstIterator<float> iter_y(*msg, "y");
    sensor_msgs::PointCloud2ConstIterator<float> iter_z(*msg, "z");
    for(; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z){
      const float x = *iter_x;
      const float y = *iter_y;
      const float z = *iter_z;
      if(!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)){
        continue;
      }
      const Eigen::Vector3d p_map = map_from_cloud * Eigen::Vector3d(x, y, z);
      const Eigen::Vector3d p_base = base_from_map * p_map;
      const double r = std::hypot(p_base.x(), p_base.y());
      if(r > max_range || p_base.z() < planar_min_obstacle_z_ || p_base.z() > planar_max_obstacle_z_){
        continue;
      }
      int s = static_cast<int>(std::floor((std::atan2(p_base.y(), p_base.x()) + M_PI) / kTwoPi * num_sectors));
      s = std::clamp(s, 0, num_sectors - 1);
      int b = static_cast<int>(std::floor(r / bin_size));
      b = std::clamp(b, 0, num_bins - 1);
      const int cell = s * num_bins + b;
      min_z_grid[cell] = std::min(min_z_grid[cell], p_base.z());
      pcl::PointXYZI map_pt;
      map_pt.x = static_cast<float>(p_map.x());
      map_pt.y = static_cast<float>(p_map.y());
      map_pt.z = static_cast<float>(p_map.z());
      map_pt.intensity = 1.0f;
      candidates.push_back(PolarCandidatePoint{map_pt, cell, p_base.z()});
    }
  }
  catch(const std::runtime_error & ex){
    RCLCPP_WARN_THROTTLE(
      this->get_logger().get_child(name_), *clock_, 5000,
      "MPPI CPU cloud missing xyz fields: %s", ex.what());
    return;
  }

  const double max_slope = std::tan(grid_cfg.max_ground_slope_deg * M_PI / 180.0);
  for(int s = 0; s < num_sectors; ++s){
    double prev_z = -grid_cfg.base_contact_height;
    double prev_r = 0.0;
    for(int b = 0; b < num_bins; ++b){
      const int cell = s * num_bins + b;
      const double bin_z = min_z_grid[cell];
      const double r_mid = (static_cast<double>(b) + 0.5) * bin_size;
      if(std::isfinite(bin_z) &&
         std::fabs(bin_z - prev_z) <= max_slope * std::max(0.0, r_mid - prev_r) + 0.08)
      {
        prev_z = bin_z;
        prev_r = r_mid;
      }
      ground_z_grid[cell] = prev_z;
    }
  }

  const bool want_obs =
    pub_mppi_cpu_obstacle_cloud_ && pub_mppi_cpu_obstacle_cloud_->get_subscription_count() > 0;
  const bool want_gnd =
    mppi_gpu_local_grid_config_.publish_debug_clouds &&
    pub_mppi_cpu_ground_cloud_ && pub_mppi_cpu_ground_cloud_->get_subscription_count() > 0;
  auto filtered_obstacles = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
  filtered_obstacles->reserve(candidates.size());
  pcl::PointCloud<pcl::PointXYZI> filtered_ground;
  if(want_gnd){
    filtered_ground.reserve(candidates.size());
  }
  for(const auto & item : candidates){
    const double h = item.z - ground_z_grid[item.cell];
    if(h >= grid_cfg.obstacle_min_height && h <= grid_cfg.obstacle_max_height){
      filtered_obstacles->push_back(item.map_pt);
    }
    else if(want_gnd && h < grid_cfg.obstacle_min_height){
      filtered_ground.push_back(item.map_pt);
    }
  }

  {
    std::lock_guard<std::mutex> lock(mppi_cpu_cloud_mutex_);
    mppi_cpu_cloud_ = filtered_obstacles;
    mppi_cpu_cloud_stamp_sec_ = now.seconds();
    mppi_cpu_cloud_received_ = true;
  }

  const builtin_interfaces::msg::Time publish_stamp =
    has_stamp ? msg->header.stamp : builtin_interfaces::msg::Time(now);
  if(want_obs){
    sensor_msgs::msg::PointCloud2 out_msg;
    pcl::toROSMsg(*filtered_obstacles, out_msg);
    out_msg.header.frame_id = global_frame_;
    out_msg.header.stamp = publish_stamp;
    pub_mppi_cpu_obstacle_cloud_->publish(out_msg);
  }
  if(want_gnd){
    sensor_msgs::msg::PointCloud2 gnd_msg;
    pcl::toROSMsg(filtered_ground, gnd_msg);
    gnd_msg.header.frame_id = global_frame_;
    gnd_msg.header.stamp = publish_stamp;
    pub_mppi_cpu_ground_cloud_->publish(gnd_msg);
  }
}

bool Local_Planner::composeMppiTiltedPlaneScene(
  const ControllerContext & context,
  MppiPlanarScene * scene,
  std::string * reason) const
{
  if(reason != nullptr){
    reason->clear();
  }
  if(scene == nullptr){
    if(reason != nullptr){
      *reason = "tilted-plane scene output is null";
    }
    return false;
  }
  *scene = MppiPlanarScene{};

  pcl::PointCloud<pcl::PointXYZI>::ConstPtr cpu_cloud;
  const bool use_direct_cpu_cloud = (mppi_cpu_cloud_sub_ != nullptr);
  if(use_direct_cpu_cloud){
    double stamp_sec = 0.0;
    bool received = false;
    {
      std::lock_guard<std::mutex> lock(mppi_cpu_cloud_mutex_);
      cpu_cloud = mppi_cpu_cloud_;
      stamp_sec = mppi_cpu_cloud_stamp_sec_;
      received = mppi_cpu_cloud_received_;
    }
    if(!received || !cpu_cloud){
      if(reason != nullptr){
        *reason = "CPU planar cloud has not been received yet";
      }
      return false;
    }
    if(clock_){
      const double age = clock_->now().seconds() - stamp_sec;
      if(!std::isfinite(age) || age > mppi_cpu_cloud_max_age_sec_ || age < -0.25){
        if(reason != nullptr){
          *reason = "CPU planar cloud is stale";
        }
        return false;
      }
    }
  }
  else if(!context.aggregate_observation){
    // prepareControllerContext already mapped a missing/stale perception
    // snapshot onto its own state; reaching here means the bundle is unusable.
    if(reason != nullptr){
      *reason = "tilted-plane backend has no obstacle snapshot";
    }
    return false;
  }

  // trans_gbl2b_ is the map<-base_link transform that prepared this control
  // cycle. Freezing it here (and only here) is what makes every candidate, the
  // final check and the published poses share one plane.
  const auto & translation = trans_gbl2b_.transform.translation;
  const auto & rotation = trans_gbl2b_.transform.rotation;
  Eigen::Isometry3d planner_to_base = Eigen::Isometry3d::Identity();
  planner_to_base.translation() =
    Eigen::Vector3d(translation.x, translation.y, translation.z);
  const Eigen::Quaterniond orientation(
    rotation.w, rotation.x, rotation.y, rotation.z);
  if(!orientation.coeffs().allFinite() || orientation.norm() < 1e-9){
    if(reason != nullptr){
      *reason = "tilted-plane base orientation is invalid";
    }
    return false;
  }
  planner_to_base.linear() = orientation.normalized().toRotationMatrix();

  const auto frame = makeMppiPlanarFrame(planner_to_base);
  if(!frame.valid){
    if(reason != nullptr){
      *reason = "tilted-plane frozen transform is not a finite rigid transform";
    }
    return false;
  }
  if(!validateMppiPlanarBodyEnvelope(robot_cuboid_vertices_, reason)){
    return false;
  }

  MppiPlanarObstacleGridConfig planar_grid_config;
  if(use_direct_cpu_cloud){
    planar_grid_config.min_obstacle_z = -1e6;
    planar_grid_config.max_obstacle_z = 1e6;
    if(!buildMppiTiltedPlaneScene(
        *cpu_cloud,
        prune_plan_.poses,
        robot_cuboid_vertices_,
        frame,
        planar_grid_config,
        scene,
        reason))
    {
      return false;
    }
  }
  else{
    planar_grid_config.min_obstacle_z = planar_min_obstacle_z_;
    planar_grid_config.max_obstacle_z = planar_max_obstacle_z_;
    if(!buildMppiTiltedPlaneScene(
        *context.aggregate_observation,
        prune_plan_.poses,
        robot_cuboid_vertices_,
        frame,
        planar_grid_config,
        scene,
        reason))
    {
      return false;
    }
  }
  if(!mergeCoopObstacles(coopObstacles(), frame, scene->grid, reason)){
    return false;
  }
  if(mppi_controller_.config().compute_backend == MppiComputeBackend::Cuda){
    const auto started = std::chrono::steady_clock::now();
    buildMppiPlanarDistanceField(
      scene->grid, mppi_critic_manager_.config().obstacles.inflation_radius);
    scene->distance_field_build_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - started).count();
  }
  scene->filtered_obstacle_points = scene->grid.point_count;
  populateMppiPlanarPathOccupancy(scene);
  // A fresh identity per successfully composed cycle. The CUDA planar upload
  // cache keys on this, so an attitude-only change still refreshes the device
  // grid while repeated scoring/retries within one cycle reuse it.
  scene->identity = ++mppi_tilted_plane_scene_sequence_;
  return true;
}

dddmr_sys_core::PlannerState Local_Planner::composeMppiGpuLocalGridScene(
  MppiPlanarScene * scene,
  std::string * reason) const
{
  if(reason != nullptr){
    reason->clear();
  }
  if(scene == nullptr){
    if(reason != nullptr){
      *reason = "gpu_local_grid scene output is null";
    }
    return dddmr_sys_core::ALL_TRAJECTORIES_FAIL;
  }
  *scene = MppiPlanarScene{};
  if(!mppi_gpu_local_grid_shadow_){
    if(reason != nullptr){
      *reason = "gpu_local_grid adapter is not created";
    }
    return dddmr_sys_core::ALL_TRAJECTORIES_FAIL;
  }

  MppiCudaObstacles * cuda_obs_ptr = nullptr;
  if(mppi_controller_.config().compute_backend == MppiComputeBackend::Cuda){
    if(!mppi_cuda_obstacles_){
      mppi_cuda_obstacles_ = makeMppiCudaObstacles();
    }
    std::string cuda_reason;
    if(!mppi_cuda_obstacles_ || !mppi_cuda_obstacles_->available(&cuda_reason)){
      if(reason != nullptr){
        *reason = "CUDA obstacle backend unavailable: " +
          (cuda_reason.empty() ? std::string("unknown reason") : cuda_reason);
      }
      return dddmr_sys_core::ALL_TRAJECTORIES_FAIL;
    }
    cuda_obs_ptr = mppi_cuda_obstacles_.get();
  }

  const auto external = coopObstacles();
  bool has_near_external = !external.empty();
  if(has_near_external && !global_frame_.empty() && trans_gbl2b_.header.frame_id == global_frame_){
    const auto & pos = trans_gbl2b_.transform.translation;
    if(std::isfinite(pos.x) && std::isfinite(pos.y)){
      const double gate_radius = mppi_gpu_local_grid_config_.grid.max_range + 2.0;
      const double gate_sq = gate_radius * gate_radius;
      has_near_external = std::any_of(external.begin(), external.end(),
        [&](const MppiGpuPoint3f & pt) {
          const double dx = pt.x - pos.x;
          const double dy = pt.y - pos.y;
          return std::isfinite(dx) && std::isfinite(dy) && (dx * dx + dy * dy <= gate_sq);
        });
    }
  }
  auto * native_device_grid = has_near_external ? nullptr : cuda_obs_ptr;
  MppiGpuLocalGridPlanarSnapshot snapshot;
  std::string snap_error;
  const double now_sec = clock_ ? clock_->now().seconds() : 0.0;
  if(!mppi_gpu_local_grid_shadow_->acquirePlanarSnapshot(
      native_device_grid, mppi_cuda_gpu_grid_sequence_, now_sec, snapshot, snap_error))
  {
    if(reason != nullptr){
      *reason = snap_error.empty() ?
        std::string("failed to acquire gpu_local_grid snapshot") : snap_error;
    }
    return snapshot.perception_unavailable ? dddmr_sys_core::PERCEPTION_MALFUNCTION :
      dddmr_sys_core::ALL_TRAJECTORIES_FAIL;
  }

  const auto frame = makeMppiPlanarFrame(snapshot.map_from_base);
  if(!frame.valid){
    if(reason != nullptr){
      *reason = "gpu_local_grid frozen transform is not a finite rigid transform";
    }
    return dddmr_sys_core::TF_FAIL;
  }
  if(!validateMppiPlanarBodyEnvelope(robot_cuboid_vertices_, reason)){
    return dddmr_sys_core::ALL_TRAJECTORIES_FAIL;
  }
  if(has_near_external && !mergeCoopObstacles(external, frame, snapshot.host_grid, reason)){
    return dddmr_sys_core::ALL_TRAJECTORIES_FAIL;
  }

  if(!buildMppiTiltedPlaneSceneFromGrid(
      std::move(snapshot.host_grid),
      snapshot.active_obstacle_voxels,
      prune_plan_.poses,
      robot_cuboid_vertices_,
      frame,
      scene,
      reason))
  {
    return dddmr_sys_core::ALL_TRAJECTORIES_FAIL;
  }
  scene->distance_field_build_ms = 0.0;
  if(native_device_grid == nullptr &&
    mppi_controller_.config().compute_backend == MppiComputeBackend::Cuda)
  {
    const auto started = std::chrono::steady_clock::now();
    buildMppiPlanarDistanceField(
      scene->grid, mppi_critic_manager_.config().obstacles.inflation_radius);
    scene->distance_field_build_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - started).count();
  }
  populateMppiPlanarPathOccupancy(scene);
  scene->identity = ++mppi_tilted_plane_scene_sequence_;
  scene->device_scene_prebound = (native_device_grid != nullptr);
  if(native_device_grid != nullptr){
    mppi_cuda_planar_scene_identity_ = scene->identity;
    mppi_cuda_gpu_grid_sequence_ = snapshot.sequence;
  }
  else{
    mppi_cuda_gpu_grid_sequence_ = 0;
  }
  return dddmr_sys_core::TRAJECTORY_FOUND;
}

nav_msgs::msg::Path Local_Planner::buildPathFromPlan(
  const std::vector<geometry_msgs::msg::PoseStamped> & poses) const
{
  nav_msgs::msg::Path path;
  path.header.frame_id = global_frame_;
  path.header.stamp = clock_->now();
  path.poses.reserve(poses.size());
  for(const auto & pose : poses){
    geometry_msgs::msg::PoseStamped pose_stamped = pose;
    pose_stamped.header = path.header;
    path.poses.push_back(pose_stamped);
  }
  return path;
}

nav_msgs::msg::Path Local_Planner::buildPathFromTrajectory(
  const base_trajectory::Trajectory & traj) const
{
  nav_msgs::msg::Path path;
  path.header.frame_id = global_frame_;
  path.header.stamp = clock_->now();
  path.poses.reserve(traj.getPointsSize());
  for(unsigned int i = 0; i < traj.getPointsSize(); ++i){
    geometry_msgs::msg::PoseStamped pose_stamped;
    pose_stamped.header = path.header;
    pose_stamped.pose = traj.getPoint(i).pose;
    path.poses.push_back(pose_stamped);
  }
  return path;
}

void Local_Planner::publishDebugPath(
  const nav_msgs::msg::Path & path,
  const rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr & publisher,
  const std::string & stage_label,
  std::size_t route_version,
  std::size_t goal_seq,
  const std::string & source_label,
  bool throttle_log) const
{
  if(!publisher){
    return;
  }
  if(!lp::shouldPublishDebug(true, publisher->get_subscription_count())){
    return;
  }

  nav_msgs::msg::Path output = path;
  output.header.frame_id = global_frame_;
  output.header.stamp = clock_->now();
  for(auto & pose : output.poses){
    pose.header = output.header;
  }
  publisher->publish(output);

  if(throttle_log){
    RCLCPP_DEBUG_THROTTLE(
      this->get_logger().get_child(name_), *clock_, 2000,
      "%s published, route_version=%zu, goal_seq=%zu, source=%s, local_route_progress_index=%zu, poses=%zu",
      stage_label.c_str(),
      route_version,
      goal_seq,
      source_label.c_str(),
      local_route_progress_index_,
      output.poses.size());
  }
  else{
    RCLCPP_DEBUG(
      this->get_logger().get_child(name_),
      "%s published, route_version=%zu, goal_seq=%zu, source=%s, local_route_progress_index=%zu, poses=%zu",
      stage_label.c_str(),
      route_version,
      goal_seq,
      source_label.c_str(),
      local_route_progress_index_,
      output.poses.size());
  }
}

dddmr_sys_core::PlannerState Local_Planner::prepareControllerContext(
  ControllerContext * context)
{
  if(context == nullptr){
    return dddmr_sys_core::ALL_TRAJECTORIES_FAIL;
  }

  auto * stacked_perception = perception_3d_ros_ ? perception_3d_ros_->getStackedPerception() : nullptr;
  auto perception_shared_data = perception_3d_ros_ ? perception_3d_ros_->getSharedDataPtr() : nullptr;

  if(!got_odom_){
    RCLCPP_ERROR(
      this->get_logger().get_child(name_),
      "local planner trigger: state=TF_FAIL, action=stop_wait, reason=odom_not_received, route_version=%zu, goal_seq=%zu, source=%s",
      route_version_,
      goal_seq_,
      route_source_label_.c_str());
    return dddmr_sys_core::TF_FAIL;
  }

  const bool mppi_direct_cloud_backend =
    isMppiGpuLocalGridBackendSelected() || isMppiTiltedPlaneBackendSelected();

  if(!stacked_perception || !perception_shared_data){
    if(!mppi_direct_cloud_backend){
      RCLCPP_ERROR(
        this->get_logger().get_child(name_),
        "local planner trigger: state=PERCEPTION_MALFUNCTION, action=stop_wait, reason=perception_shared_data_unavailable, route_version=%zu, goal_seq=%zu, source=%s",
        route_version_,
        goal_seq_,
        route_source_label_.c_str());
      return dddmr_sys_core::PERCEPTION_MALFUNCTION;
    }
    control_loop_time_ = clock_->now();
    const bool have_usable_prune_plan = prunePlan(forward_prune_, backward_prune_);
    context->aggregate_observation = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
    context->current_allowed_max_linear_speed = -1.0;

    if((clock_->now()-trans_gbl2b_.header.stamp).seconds() > 2.0){
      RCLCPP_ERROR(
        this->get_logger().get_child(name_),
        "local planner trigger: state=TF_FAIL, action=stop_wait, reason=tf_out_of_date, route_version=%zu, goal_seq=%zu, source=%s, tf_age=%.2f",
        route_version_,
        goal_seq_,
        route_source_label_.c_str(),
        (clock_->now()-trans_gbl2b_.header.stamp).seconds());
      return dddmr_sys_core::TF_FAIL;
    }

    if(!have_usable_prune_plan){
      const bool deviation_timeout =
        (clock_->now() - last_valid_prune_plan_).seconds() >= prune_plane_timeout_;
      const bool deviation_distance =
        last_robot_to_route_distance_ > causal_prune_max_lateral_distance_;
      const bool deviation_confirmed =
        consecutive_prune_failure_cycles_ > max_prune_failure_cycles_ &&
        deviation_timeout &&
        deviation_distance;

      if(deviation_confirmed){
        RCLCPP_WARN(
          this->get_logger().get_child(name_),
          "local planner trigger: state=PRUNE_PLAN_FAIL, action=route_replan, reason=route_deviation_confirmed, route_version=%zu, goal_seq=%zu, source=%s, local_route_progress_index=%zu, failure_cycles=%zu, robot_to_route_distance=%.2f, tolerance=%.2f",
          route_version_,
          goal_seq_,
          route_source_label_.c_str(),
          local_route_progress_index_,
          consecutive_prune_failure_cycles_,
          last_robot_to_route_distance_,
          causal_prune_max_lateral_distance_);
        return dddmr_sys_core::PRUNE_PLAN_FAIL;
      }

      RCLCPP_WARN_THROTTLE(
        this->get_logger().get_child(name_), *clock_, 2000,
        "local planner trigger: state=ALL_TRAJECTORIES_FAIL, action=stop_wait, reason=transient_prune_failure, route_version=%zu, goal_seq=%zu, source=%s, local_route_progress_index=%zu, failure_cycles=%zu, robot_to_route_distance=%.2f",
        route_version_,
        goal_seq_,
        route_source_label_.c_str(),
        local_route_progress_index_,
        consecutive_prune_failure_cycles_,
        last_robot_to_route_distance_);
      return dddmr_sys_core::ALL_TRAJECTORIES_FAIL;
    }

    return dddmr_sys_core::TRAJECTORY_FOUND;
  }

  if(!mppi_direct_cloud_backend &&
     !stacked_perception->isSensorOK())
  {
    RCLCPP_ERROR(
      this->get_logger().get_child(name_),
      "local planner trigger: state=PERCEPTION_MALFUNCTION, action=stop_wait, reason=perception_sensor_not_ok, route_version=%zu, goal_seq=%zu, source=%s",
      route_version_,
      goal_seq_,
      route_source_label_.c_str());
    return dddmr_sys_core::PERCEPTION_MALFUNCTION;
  }
  if(mppi_direct_cloud_backend &&
     !stacked_perception->isSensorOK())
  {
    RCLCPP_DEBUG_THROTTLE(
      this->get_logger().get_child(name_), *clock_, 2000,
      "MPPI direct cloud backend bypasses the legacy nonground sensor-health gate; scene freshness is checked per cycle");
  }

  control_loop_time_ = clock_->now();
  bool have_usable_prune_plan = false;

  {
    std::unique_lock<perception_3d::StackedPerception::mutex_t> pct_lock(*(stacked_perception->getMutex()));
    const bool aggregate_observation_stale =
      perception_shared_data->aggregate_observation_stale_;
    if(!mppi_direct_cloud_backend &&
       aggregate_observation_stale)
    {
      RCLCPP_ERROR(
        this->get_logger().get_child(name_),
        "local planner trigger: state=PERCEPTION_MALFUNCTION, action=stop_wait, reason=perception_cache_stale, route_version=%zu, goal_seq=%zu, source=%s",
        route_version_,
        goal_seq_,
        route_source_label_.c_str());
      return dddmr_sys_core::PERCEPTION_MALFUNCTION;
    }
    have_usable_prune_plan = prunePlan(forward_prune_, backward_prune_);
    perception_shared_data->pcl_prune_plan_ = pcl_prune_plan_;
    context->aggregate_observation = perception_shared_data->aggregate_observation_;
    context->aggregate_observation_kdtree = perception_shared_data->aggregate_observation_kdtree_;
    context->current_allowed_max_linear_speed = perception_shared_data->current_allowed_max_linear_speed_;
    context->opinions = stacked_perception->getOpinions();
  }

  if(!context->aggregate_observation){
    context->aggregate_observation = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
  }

  if((clock_->now()-trans_gbl2b_.header.stamp).seconds() > 2.0){
    RCLCPP_ERROR(
      this->get_logger().get_child(name_),
      "local planner trigger: state=TF_FAIL, action=stop_wait, reason=tf_out_of_date, route_version=%zu, goal_seq=%zu, source=%s, tf_age=%.2f",
      route_version_,
      goal_seq_,
      route_source_label_.c_str(),
      (clock_->now()-trans_gbl2b_.header.stamp).seconds());
    return dddmr_sys_core::TF_FAIL;
  }

  if(!have_usable_prune_plan){
    const bool deviation_timeout =
      (clock_->now() - last_valid_prune_plan_).seconds() >= prune_plane_timeout_;
    const bool deviation_distance =
      last_robot_to_route_distance_ > causal_prune_max_lateral_distance_;
    const bool deviation_confirmed =
      consecutive_prune_failure_cycles_ > max_prune_failure_cycles_ &&
      deviation_timeout &&
      deviation_distance;

    if(deviation_confirmed){
      RCLCPP_WARN(
        this->get_logger().get_child(name_),
        "local planner trigger: state=PRUNE_PLAN_FAIL, action=route_replan, reason=route_deviation_confirmed, route_version=%zu, goal_seq=%zu, source=%s, local_route_progress_index=%zu, failure_cycles=%zu, robot_to_route_distance=%.2f, tolerance=%.2f",
        route_version_,
        goal_seq_,
        route_source_label_.c_str(),
        local_route_progress_index_,
        consecutive_prune_failure_cycles_,
        last_robot_to_route_distance_,
        causal_prune_max_lateral_distance_);
      return dddmr_sys_core::PRUNE_PLAN_FAIL;
    }

    RCLCPP_WARN_THROTTLE(
      this->get_logger().get_child(name_), *clock_, 2000,
      "local planner trigger: state=ALL_TRAJECTORIES_FAIL, action=stop_wait, reason=transient_prune_failure, route_version=%zu, goal_seq=%zu, source=%s, local_route_progress_index=%zu, failure_cycles=%zu, robot_to_route_distance=%.2f",
      route_version_,
      goal_seq_,
      route_source_label_.c_str(),
      local_route_progress_index_,
      consecutive_prune_failure_cycles_,
      last_robot_to_route_distance_);
    return dddmr_sys_core::ALL_TRAJECTORIES_FAIL;
  }

  return dddmr_sys_core::TRAJECTORY_FOUND;
}

dddmr_sys_core::PlannerState Local_Planner::evaluatePerceptionOpinions(
  const std::vector<perception_3d::PerceptionOpinion> & opinions) const
{
  for(auto opinion_it = opinions.begin(); opinion_it != opinions.end(); ++opinion_it){
    if((*opinion_it) == perception_3d::PATH_BLOCKED_WAIT){
      RCLCPP_WARN_THROTTLE(
        this->get_logger().get_child(name_), *clock_, 5000,
        "local planner trigger: state=PATH_BLOCKED_WAIT, action=blocked_wait, reason=perception_opinion_path_blocked_wait, route_version=%zu, goal_seq=%zu, source=%s",
        route_version_,
        goal_seq_,
        route_source_label_.c_str());
      return dddmr_sys_core::PATH_BLOCKED_WAIT;
    }
    if((*opinion_it) == perception_3d::PATH_BLOCKED_REPLANNING){
      RCLCPP_WARN_THROTTLE(
        this->get_logger().get_child(name_), *clock_, 5000,
        "local planner trigger: state=PATH_BLOCKED_REPLANNING, action=route_replan, reason=perception_opinion_path_blocked_replanning, route_version=%zu, goal_seq=%zu, source=%s",
        route_version_,
        goal_seq_,
        route_source_label_.c_str());
      return dddmr_sys_core::PATH_BLOCKED_REPLANNING;
    }
  }
  return dddmr_sys_core::TRAJECTORY_FOUND;
}

void Local_Planner::updateCriticSharedData(
  const pcl::PointCloud<pcl::PointXYZI>::Ptr & aggregate_observation,
  const pcl::KdTreeFLANN<pcl::PointXYZI>::Ptr & aggregate_observation_kdtree)
{
  mpc_critics_ros_->getSharedDataPtr()->robot_pose_ = trans_gbl2b_;
  mpc_critics_ros_->getSharedDataPtr()->robot_state_ = robot_state_;
  mpc_critics_ros_->getSharedDataPtr()->pcl_perception_ = aggregate_observation;
  mpc_critics_ros_->getSharedDataPtr()->pcl_perception_kdtree_ = aggregate_observation_kdtree;
  mpc_critics_ros_->getSharedDataPtr()->prune_plan_ = prune_plan_;
  mpc_critics_ros_->updateSharedData();
}

bool Local_Planner::selectLookaheadPose(
  double lookahead_distance,
  geometry_msgs::msg::PoseStamped * lookahead_pose) const
{
  if(lookahead_pose == nullptr || prune_plan_.poses.empty()){
    return false;
  }

  const double robot_x = trans_gbl2b_.transform.translation.x;
  const double robot_y = trans_gbl2b_.transform.translation.y;
  std::size_t closest_index = 0;
  double closest_distance = std::numeric_limits<double>::infinity();

  for(std::size_t i = 0; i < prune_plan_.poses.size(); ++i){
    const double dx = prune_plan_.poses[i].pose.position.x - robot_x;
    const double dy = prune_plan_.poses[i].pose.position.y - robot_y;
    const double distance = std::sqrt(dx * dx + dy * dy);
    if(distance < closest_distance){
      closest_distance = distance;
      closest_index = i;
    }
  }

  double accumulated_distance = 0.0;
  geometry_msgs::msg::PoseStamped previous_pose = prune_plan_.poses[closest_index];
  for(std::size_t i = closest_index; i < prune_plan_.poses.size(); ++i){
    if(i > closest_index){
      accumulated_distance += getDistanceBTWPoseStamp(previous_pose, prune_plan_.poses[i]);
      previous_pose = prune_plan_.poses[i];
    }

    if(accumulated_distance + 1e-6 < lookahead_distance && i + 1 < prune_plan_.poses.size()){
      continue;
    }

    const double robot_yaw = getRobotYaw();
    const double dx = prune_plan_.poses[i].pose.position.x - robot_x;
    const double dy = prune_plan_.poses[i].pose.position.y - robot_y;
    const double x_local =
      std::cos(robot_yaw) * dx + std::sin(robot_yaw) * dy;
    if(x_local > 0.05 || i + 1 == prune_plan_.poses.size()){
      *lookahead_pose = prune_plan_.poses[i];
      return true;
    }
  }

  *lookahead_pose = prune_plan_.poses.back();
  return true;
}

bool Local_Planner::buildGoalAlignmentReference(tf2::Transform * reference_pose) const
{
  if(reference_pose == nullptr || global_plan_.empty()){
    return false;
  }

  return buildHeadingReferenceFromPoseOrientation(global_plan_.back(), reference_pose);
}

double Local_Planner::getDistanceToGoal() const
{
  if(global_plan_.empty()){
    return std::numeric_limits<double>::infinity();
  }

  const auto & goal_pose = global_plan_.back();
  const double dx = trans_gbl2b_.transform.translation.x - goal_pose.pose.position.x;
  const double dy = trans_gbl2b_.transform.translation.y - goal_pose.pose.position.y;
  const double dz = trans_gbl2b_.transform.translation.z - goal_pose.pose.position.z;
  return std::sqrt(dx * dx + dy * dy + dz * dz);
}

double Local_Planner::getMaxAckermannCurvature() const
{
  return std::tan(rpp_max_steer_) / std::max(rpp_wheelbase_, 1e-6);
}

pcl::PointCloud<pcl::PointXYZ> Local_Planner::transformCuboidVertices(
  const geometry_msgs::msg::PoseStamped & pose,
  const std::vector<pcl::PointXYZ> & vertices) const
{
  pcl::PointCloud<pcl::PointXYZ> cuboid;
  cuboid.reserve(vertices.size());

  tf2::Quaternion q;
  tf2::fromMsg(pose.pose.orientation, q);
  q.normalize();
  // Full 3-D rotation: ramps and mixed roll/pitch trajectories must use the
  // same oriented rigid body as the MPPI local-map terrain checks.
  const tf2::Matrix3x3 rotation(q);

  for(const auto & vertex : vertices){
    const tf2::Vector3 rotated = rotation * tf2::Vector3(vertex.x, vertex.y, vertex.z);
    pcl::PointXYZ transformed_point;
    transformed_point.x = pose.pose.position.x + rotated.x();
    transformed_point.y = pose.pose.position.y + rotated.y();
    transformed_point.z = pose.pose.position.z + rotated.z();
    cuboid.push_back(transformed_point);
  }

  return cuboid;
}

pcl::PointCloud<pcl::PointXYZ> Local_Planner::transformRobotCuboid(
  const geometry_msgs::msg::PoseStamped & pose) const
{
  return transformCuboidVertices(pose, robot_cuboid_vertices_);
}

base_trajectory::cuboid_min_max_t Local_Planner::computeCuboidMinMax(
  const pcl::PointCloud<pcl::PointXYZ> & cuboid) const
{
  pcl::PointXYZ min_pt;
  pcl::PointXYZ max_pt;
  min_pt.x = min_pt.y = min_pt.z = std::numeric_limits<float>::max();
  max_pt.x = max_pt.y = max_pt.z = -std::numeric_limits<float>::max();

  for(const auto & point : cuboid.points){
    min_pt.x = std::min(min_pt.x, point.x);
    min_pt.y = std::min(min_pt.y, point.y);
    min_pt.z = std::min(min_pt.z, point.z);
    max_pt.x = std::max(max_pt.x, point.x);
    max_pt.y = std::max(max_pt.y, point.y);
    max_pt.z = std::max(max_pt.z, point.z);
  }

  return {min_pt, max_pt};
}

base_trajectory::Trajectory Local_Planner::buildPredictedTrajectory(
  double linear_velocity,
  double angular_velocity) const
{
  const double time_step = std::max(0.02, rpp_prediction_step_sec_);
  const double horizon = std::max(time_step, rpp_prediction_horizon_sec_);
  const unsigned int steps =
    std::max<unsigned int>(2, static_cast<unsigned int>(std::ceil(horizon / time_step)) + 1);

  base_trajectory::Trajectory trajectory(
    linear_velocity,
    0.0,
    angular_velocity,
    time_step,
    steps);
  trajectory.cost_ = 0.0;

  double x = trans_gbl2b_.transform.translation.x;
  double y = trans_gbl2b_.transform.translation.y;
  double z = trans_gbl2b_.transform.translation.z;
  double yaw = getRobotYaw();

  for(unsigned int i = 0; i < steps; ++i){
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = global_frame_;
    pose.header.stamp = clock_->now();
    pose.pose.position.x = x;
    pose.pose.position.y = y;
    pose.pose.position.z = z;
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, yaw);
    q.normalize();
    pose.pose.orientation = tf2::toMsg(q);

    auto cuboid = transformRobotCuboid(pose);
    trajectory.addPoint(pose, cuboid, computeCuboidMinMax(cuboid));

    if(i + 1 >= steps){
      break;
    }

    x += linear_velocity * std::cos(yaw + angular_velocity * time_step * 0.5) * time_step;
    y += linear_velocity * std::sin(yaw + angular_velocity * time_step * 0.5) * time_step;
    yaw += angular_velocity * time_step;
  }

  return trajectory;
}

bool Local_Planner::isRppTrajectoryInCollision(
  const base_trajectory::Trajectory & trajectory,
  const pcl::PointCloud<pcl::PointXYZI>::Ptr & observation,
  const pcl::KdTreeFLANN<pcl::PointXYZI>::Ptr & observation_kdtree) const
{
  if(!rpp_collision_check_enabled_ || !observation || observation->empty()){
    return false;
  }

  const unsigned int points_size = trajectory.getPointsSize();
  if(points_size == 0){
    return false;
  }

  const unsigned int step =
    static_cast<unsigned int>(std::max(1, rpp_collision_trajectory_point_step_));
  std::vector<unsigned int> check_indices;
  check_indices.reserve(points_size / step + 2);
  for(unsigned int i = 0; i < points_size; i += step){
    check_indices.push_back(i);
  }
  if(check_indices.back() != points_size - 1){
    check_indices.push_back(points_size - 1);
  }

  std::vector<int> kdtree_indices;
  std::vector<float> kdtree_sq_dists;
  const double margin = std::max(0.0, rpp_collision_margin_distance_);

  for(const unsigned int idx : check_indices){
    const pcl::PointCloud<pcl::PointXYZ> cuboid = trajectory.getCuboid(idx);
    if(cuboid.points.size() < 4){
      continue;
    }

    pcl::PointXYZ cuboid_center(0.0f, 0.0f, 0.0f);
    for(const auto & pt : cuboid.points){
      cuboid_center.x += pt.x;
      cuboid_center.y += pt.y;
      cuboid_center.z += pt.z;
    }
    const float inv_n = 1.0f / static_cast<float>(cuboid.points.size());
    cuboid_center.x *= inv_n;
    cuboid_center.y *= inv_n;
    cuboid_center.z *= inv_n;

    // collision_model_order places blb=0, brb=1, blt=2, flb=3.
    double dx_x = static_cast<double>(cuboid.points[3].x) - static_cast<double>(cuboid.points[0].x);
    double dx_y = static_cast<double>(cuboid.points[3].y) - static_cast<double>(cuboid.points[0].y);
    double dx_z = static_cast<double>(cuboid.points[3].z) - static_cast<double>(cuboid.points[0].z);

    double dy_x = static_cast<double>(cuboid.points[1].x) - static_cast<double>(cuboid.points[0].x);
    double dy_y = static_cast<double>(cuboid.points[1].y) - static_cast<double>(cuboid.points[0].y);
    double dy_z = static_cast<double>(cuboid.points[1].z) - static_cast<double>(cuboid.points[0].z);

    double dz_x = static_cast<double>(cuboid.points[2].x) - static_cast<double>(cuboid.points[0].x);
    double dz_y = static_cast<double>(cuboid.points[2].y) - static_cast<double>(cuboid.points[0].y);
    double dz_z = static_cast<double>(cuboid.points[2].z) - static_cast<double>(cuboid.points[0].z);

    const double len_x = std::sqrt(dx_x * dx_x + dx_y * dx_y + dx_z * dx_z);
    const double len_y = std::sqrt(dy_x * dy_x + dy_y * dy_y + dy_z * dy_z);
    const double len_z = std::sqrt(dz_x * dz_x + dz_y * dz_y + dz_z * dz_z);
    if(len_x < 1e-6 || len_y < 1e-6 || len_z < 1e-6){
      continue;
    }

    dx_x /= len_x; dx_y /= len_x; dx_z /= len_x;
    dy_x /= len_y; dy_y /= len_y; dy_z /= len_y;
    dz_x /= len_z; dz_y /= len_z; dz_z /= len_z;

    const double check_half_x = 0.5 * len_x + margin;
    const double check_half_y = 0.5 * len_y + margin;
    const double check_half_z = 0.5 * len_z;

    const double bounding_radius = std::sqrt(
      check_half_x * check_half_x +
      check_half_y * check_half_y +
      check_half_z * check_half_z) + 0.05;
    const double query_radius = std::max(rpp_collision_search_radius_, bounding_radius);

    auto point_collides = [&](const pcl::PointXYZI & pt) -> bool {
      if(!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)){
        return false;
      }
      const double dpx = static_cast<double>(pt.x) - static_cast<double>(cuboid_center.x);
      const double dpy = static_cast<double>(pt.y) - static_cast<double>(cuboid_center.y);
      const double dpz = static_cast<double>(pt.z) - static_cast<double>(cuboid_center.z);
      const double x_val = std::fabs(dpx * dx_x + dpy * dx_y + dpz * dx_z);
      const double y_val = std::fabs(dpx * dy_x + dpy * dy_y + dpz * dy_z);
      const double z_val = std::fabs(dpx * dz_x + dpy * dz_y + dpz * dz_z);
      return x_val <= check_half_x && y_val <= check_half_y && z_val <= check_half_z;
    };

    if(observation_kdtree){
      pcl::PointXYZI query_center;
      query_center.x = cuboid_center.x;
      query_center.y = cuboid_center.y;
      query_center.z = cuboid_center.z;
      query_center.intensity = 0.0f;
      kdtree_indices.clear();
      kdtree_sq_dists.clear();
      observation_kdtree->radiusSearch(
        query_center, query_radius, kdtree_indices, kdtree_sq_dists);
      for(const int pt_idx : kdtree_indices){
        if(pt_idx >= 0 && static_cast<std::size_t>(pt_idx) < observation->points.size() &&
           point_collides(observation->points[static_cast<std::size_t>(pt_idx)]))
        {
          return true;
        }
      }
    }
    else{
      for(const auto & pt : observation->points){
        if(point_collides(pt)){
          return true;
        }
      }
    }
  }

  return false;
}

base_trajectory::Trajectory Local_Planner::buildPredictedTrajectoryFromMppiControls(
  const std::vector<MppiControl> & controls,
  const MppiPlanarScene * planar_scene) const
{
  const double time_step = std::max(0.02, mppi_controller_.config().model_dt);
  const unsigned int steps = static_cast<unsigned int>(std::max<std::size_t>(1, controls.size()));
  const double initial_vx = controls.empty() ? 0.0 : controls.front().vx;
  const double initial_wz = controls.empty() ? 0.0 : controls.front().wz;

  base_trajectory::Trajectory trajectory(
    initial_vx,
    0.0,
    initial_wz,
    time_step,
    steps);
  trajectory.cost_ = 0.0;

  // In tilted-plane mode the rollout starts at the plane origin and every
  // published pose is that plane point plus the frozen full attitude.
  const bool planar = planar_scene != nullptr && planar_scene->frame.valid;
  double x = planar ? 0.0 : trans_gbl2b_.transform.translation.x;
  double y = planar ? 0.0 : trans_gbl2b_.transform.translation.y;
  double z = planar ? 0.0 : trans_gbl2b_.transform.translation.z;
  double yaw = planar ? 0.0 : getRobotYaw();

  for(const auto & control : controls){
    x += control.vx * std::cos(yaw + control.wz * time_step * 0.5) * time_step;
    y += control.vx * std::sin(yaw + control.wz * time_step * 0.5) * time_step;
    yaw = angles::normalize_angle(yaw + control.wz * time_step);

    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = global_frame_;
    pose.header.stamp = clock_->now();
    if(planar){
      const Eigen::Vector3d position =
        mppiPlanarPointToPlanner(planar_scene->frame, x, y, 0.0);
      const Eigen::Quaterniond orientation =
        mppiPlanarYawToPlanner(planar_scene->frame, yaw);
      pose.pose.position.x = position.x();
      pose.pose.position.y = position.y();
      pose.pose.position.z = position.z();
      pose.pose.orientation.x = orientation.x();
      pose.pose.orientation.y = orientation.y();
      pose.pose.orientation.z = orientation.z();
      pose.pose.orientation.w = orientation.w();
    }
    else{
      pose.pose.position.x = x;
      pose.pose.position.y = y;
      pose.pose.position.z = z;
      tf2::Quaternion q;
      q.setRPY(0.0, 0.0, yaw);
      q.normalize();
      pose.pose.orientation = tf2::toMsg(q);
    }

    auto cuboid = transformRobotCuboid(pose);
    trajectory.addPoint(pose, cuboid, computeCuboidMinMax(cuboid));
  }

  return trajectory;
}

MppiScoredTrajectory Local_Planner::buildMppiScoredTrajectory(
  const std::vector<MppiControl> & controls,
  const MppiObstacleSnapshot & obstacle_snapshot,
  const bool collision_only,
  const MppiPlanarScene * planar_scene) const
{
  MppiScoredTrajectory trajectory;
  trajectory.controls = controls;
  trajectory.points.reserve(controls.size());

  const double time_step = std::max(0.02, mppi_controller_.config().model_dt);
  // Tilted-plane mode rolls out from the plane origin; legacy mode keeps the
  // map-frame base pose it always used.
  const bool planar = planar_scene != nullptr && planar_scene->frame.valid;
  double x = planar ? 0.0 : trans_gbl2b_.transform.translation.x;
  double y = planar ? 0.0 : trans_gbl2b_.transform.translation.y;
  double z = planar ? 0.0 : trans_gbl2b_.transform.translation.z;
  double yaw = planar ? 0.0 : getRobotYaw();
  const std::size_t obstacle_point_step =
    std::max<std::size_t>(1, mppi_critic_manager_.config().obstacles.trajectory_point_step);
  std::size_t point_index = 0;
  bool time_channel_collided = false;
  std::vector<int> obstacle_ids;
  std::vector<float> squared_distances;

  for(const auto & control : controls){
    x += control.vx * std::cos(yaw + control.wz * time_step * 0.5) * time_step;
    y += control.vx * std::sin(yaw + control.wz * time_step * 0.5) * time_step;
    yaw = angles::normalize_angle(yaw + control.wz * time_step);

    const bool evaluate_clearance = !collision_only &&
      (point_index % obstacle_point_step == 0 || point_index + 1 == controls.size());

    if(planar){
      // One grid query serves the whole point: collision is always evaluated;
      // a non-positive radius disables the clearance refinement on the points
      // skipped by trajectory_point_step.
      const auto query = queryMppiPlanarObstacleGrid(
        planar_scene->grid, planar_scene->body, x, y, yaw,
        evaluate_clearance ?
        mppi_critic_manager_.config().obstacles.inflation_radius : -1.0);
      if(query.in_collision){
        time_channel_collided = true;
      }
      // The query separates the collision and clearance scans, so each
      // diagnostic channel reports only the work its own pass performed.
      trajectory.points.push_back(
        MppiTrajectoryPoint{
          x,
          y,
          yaw,
          query.in_collision,
          evaluate_clearance ? query.clearance :
          std::numeric_limits<double>::infinity(),
          query.evaluated,
          query.collision_cell_checks,
          query.collision_point_checks,
          query.clearance_cell_checks,
          query.clearance_point_checks});
      ++point_index;
      continue;
    }

    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = global_frame_;
    pose.header.stamp = clock_->now();
    pose.pose.position.x = x;
    pose.pose.position.y = y;
    pose.pose.position.z = z;
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, yaw);
    q.normalize();
    pose.pose.orientation = tf2::toMsg(q);

    const auto cuboid = transformRobotCuboid(pose);
    const auto collision = evaluateMppiObstacleCollisionForCuboid(
      cuboid, obstacle_snapshot, &obstacle_ids);
    if(collision.in_collision){
      time_channel_collided = true;
    }
    double obstacle_clearance = std::numeric_limits<double>::infinity();
    MppiObstacleClearanceResult clearance_result;
    if(evaluate_clearance){
      if(collision.in_collision){
        obstacle_clearance = 0.0;
      }
      else{
        pcl::PointXYZ pose_center;
        pose_center.x = pose.pose.position.x;
        pose_center.y = pose.pose.position.y;
        pose_center.z = pose.pose.position.z;
        clearance_result = computeAdaptiveObstacleClearanceForCuboid(
          cuboid,
          obstacle_snapshot,
          pose_center,
          mppi_critic_manager_.config().obstacles.inflation_radius,
          &obstacle_ids,
          &squared_distances);
        obstacle_clearance = clearance_result.clearance;
      }
    }
    trajectory.points.push_back(
      MppiTrajectoryPoint{
        x,
        y,
        yaw,
        collision.in_collision,
        obstacle_clearance,
        collision.evaluated,
        collision.node_checks,
        collision.point_checks,
        clearance_result.node_checks,
        clearance_result.point_checks});
    ++point_index;
  }

  // Distance-parameterized collision probe: continue the terminal command as
  // an arc so a creeping candidate still reaches the obstacle its time
  // rollout never approached. Shared with the debug publisher, which appends
  // the same tail to /debug/best_trajectory.
  if(!collision_only && !controls.empty() && !time_channel_collided){
    geometry_msgs::msg::Pose terminal_pose;
    terminal_pose.position.x = x;
    terminal_pose.position.y = y;
    terminal_pose.position.z = z;
    tf2::Quaternion terminal_q;
    terminal_q.setRPY(0.0, 0.0, yaw);
    terminal_pose.orientation = tf2::toMsg(terminal_q);
    trajectory.probe_points = buildMppiDistanceProbe(
      terminal_pose, controls.back(), obstacle_snapshot,
      &trajectory.probe_first_block_m, planar_scene);
  }

  return trajectory;
}

std::vector<MppiTrajectoryPoint> Local_Planner::buildMppiDistanceProbe(
  const geometry_msgs::msg::Pose & terminal_pose,
  const MppiControl & terminal,
  const MppiObstacleSnapshot & obstacle_snapshot,
  double * first_block_m,
  const MppiPlanarScene * planar_scene) const
{
  std::vector<MppiTrajectoryPoint> probe;
  if(first_block_m != nullptr){
    *first_block_m = -1.0;
  }
  const bool planar = planar_scene != nullptr && planar_scene->frame.valid;
  const auto & probe_config = mppi_controller_.config();
  if(probe_config.motion_model == MppiMotionModel::DiffDrive &&
     std::fabs(terminal.vx) < 0.05 && std::fabs(terminal.wz) > 1e-3)
  {
    return probe;
  }
  if(probe_config.evaluation_distance <= 1e-3 ||
    probe_config.evaluation_step <= 1e-3 ||
    (planar ? planar_scene->grid.point_count == 0 :
    (!obstacle_snapshot.cloud || obstacle_snapshot.cloud->points.empty())))
  {
    return probe;
  }

  double x = terminal_pose.position.x;
  double y = terminal_pose.position.y;
  const double z = terminal_pose.position.z;
  double yaw = tf2::getYaw(terminal_pose.orientation);
  // The arc geometry depends only on the curvature ratio, so the probe stays
  // meaningful at near-zero speed where the time rollout covers almost nothing.
  const double direction = terminal.vx >= 0.0 ? 1.0 : -1.0;
  const double curvature =
    std::fabs(terminal.vx) > 1e-6 ? terminal.wz / terminal.vx : 0.0;
  const double step = std::max(0.02, probe_config.evaluation_step);
  const std::size_t limit = std::max<std::size_t>(
    1, probe_config.evaluation_max_points);
  probe.reserve(std::min(
      limit, static_cast<std::size_t>(
        std::ceil(probe_config.evaluation_distance / step))));

  std::vector<int> obstacle_ids;
  double arc = 0.0;
  while(arc < probe_config.evaluation_distance && probe.size() < limit){
    const double next_arc = std::min(
      arc + step, probe_config.evaluation_distance);
    const double ds_signed = direction * (next_arc - arc);
    arc = next_arc;
    const double dtheta = curvature * ds_signed;
    if(std::fabs(curvature) > 1e-9){
      x += (std::sin(yaw + dtheta) - std::sin(yaw)) / curvature;
      y -= (std::cos(yaw + dtheta) - std::cos(yaw)) / curvature;
    }
    else{
      x += ds_signed * std::cos(yaw);
      y += ds_signed * std::sin(yaw);
    }
    yaw = angles::normalize_angle(yaw + dtheta);

    MppiTrajectoryPoint probe_point;
    probe_point.x = x;
    probe_point.y = y;
    probe_point.yaw = yaw;
    probe_point.obstacle_clearance = std::numeric_limits<double>::infinity();
    if(planar){
      // Collision-only: the probe never feeds the repulsion term, so the
      // clearance refinement is deliberately disabled.
      const auto query = queryMppiPlanarObstacleGrid(
        planar_scene->grid, planar_scene->body, x, y, yaw, -1.0);
      probe_point.in_collision = query.in_collision;
      probe_point.collision_evaluated = query.evaluated;
      probe_point.collision_node_checks = query.collision_cell_checks;
      probe_point.collision_point_checks = query.collision_point_checks;
    }
    else{
      // Only the legacy 3-D path needs a frames-carrying PoseStamped; the
      // planar branch must never wrap plane coordinates in a global_frame_
      // header, not even transiently.
      geometry_msgs::msg::PoseStamped probe_pose;
      probe_pose.header.frame_id = global_frame_;
      probe_pose.header.stamp = clock_->now();
      probe_pose.pose.position.x = x;
      probe_pose.pose.position.y = y;
      probe_pose.pose.position.z = z;
      tf2::Quaternion probe_q;
      probe_q.setRPY(0.0, 0.0, yaw);
      probe_q.normalize();
      probe_pose.pose.orientation = tf2::toMsg(probe_q);
      const auto collision = evaluateMppiObstacleCollisionForCuboid(
        transformRobotCuboid(probe_pose), obstacle_snapshot, &obstacle_ids);
      probe_point.in_collision = collision.in_collision;
      probe_point.collision_evaluated = collision.evaluated;
      probe_point.collision_node_checks = collision.node_checks;
      probe_point.collision_point_checks = collision.point_checks;
    }
    probe.push_back(probe_point);
    if(probe_point.in_collision){
      if(first_block_m != nullptr){
        *first_block_m = arc;
      }
      break;
    }
  }
  return probe;
}

MppiCriticData Local_Planner::buildMppiCriticData(
  const std::vector<MppiCandidate> & candidates,
  const MppiObstacleSnapshot & obstacle_snapshot,
  const MppiPlanarScene * planar_scene,
  MppiCudaTrajectoryBatchView * device_batch,
  const bool skip_host_readback) const
{
  MppiCriticData data;
  const bool planar = planar_scene != nullptr && planar_scene->frame.valid;
  const bool cuda =
    mppi_controller_.config().compute_backend == MppiComputeBackend::Cuda;
  const bool skip_readback = skip_host_readback && cuda && planar && device_batch != nullptr;
  if(!skip_readback){
    data.trajectories.reserve(candidates.size());
  }
  if(cuda){
    if(!mppi_cuda_obstacles_){
      mppi_cuda_obstacles_ = makeMppiCudaObstacles();
    }
    std::string reason;
    if(!mppi_cuda_obstacles_ || !mppi_cuda_obstacles_->available(&reason)){
      throw MppiCudaScoringError(
        "CUDA obstacle backend unavailable: " +
        (reason.empty() ? std::string("unknown reason") : reason));
    }

    MppiCudaObstacleConfig obstacle_config;
    const auto & controller_config = mppi_controller_.config();
    const auto & critic_config = mppi_critic_manager_.config().obstacles;
    obstacle_config.model_dt = controller_config.model_dt;
    obstacle_config.trajectory_point_step = critic_config.trajectory_point_step;
    obstacle_config.inflation_radius = critic_config.inflation_radius;
    obstacle_config.evaluation_distance = controller_config.evaluation_distance;
    obstacle_config.evaluation_step = controller_config.evaluation_step;
    obstacle_config.evaluation_max_points = controller_config.evaluation_max_points;
    obstacle_config.check_every_obstacle_point = false;
    obstacle_config.skip_host_readback = skip_readback;
    obstacle_config.skip_inplace_rotation_probe =
      controller_config.motion_model == MppiMotionModel::DiffDrive;

    if(planar){
      // Upload the 2-D grid once per composed scene. The monotonic scene
      // identity changes with every control cycle, so a new obstacle cloud or
      // frozen attitude always forces a fresh upload, while repeated scoring
      // and retries within the same cycle reuse the device copy. An
      // unassigned identity (0) is never cached.
      const bool scene_cached =
        planar_scene->device_scene_prebound ||
        (planar_scene->identity != 0 &&
         mppi_cuda_planar_scene_identity_ == planar_scene->identity);
      if(!scene_cached){
        std::string upload_error;
        if(!mppi_cuda_obstacles_->uploadPlanar(
            planar_scene->grid, upload_error))
        {
          throw MppiCudaScoringError(
            "CUDA planar obstacle scene upload failed: " +
            (upload_error.empty() ? std::string("unknown error") :
             upload_error));
        }
        mppi_cuda_planar_scene_identity_ = planar_scene->identity;
      }
      std::vector<MppiScoredTrajectory> trajectories;
      std::string rollout_error;
      if(!mppi_cuda_obstacles_->rolloutPlanarBatch(
          planar_scene->body, candidates, obstacle_config, trajectories,
          rollout_error, device_batch))
      {
        throw MppiCudaScoringError(
          "CUDA planar obstacle rollout failed: " +
          (rollout_error.empty() ? std::string("unknown error") :
           rollout_error));
      }
      if(!skip_readback){
        if(trajectories.size() != candidates.size()){
          throw MppiCudaScoringError(
            "CUDA planar obstacle rollout returned " +
            std::to_string(trajectories.size()) + " trajectories for " +
            std::to_string(candidates.size()) + " candidates");
        }
        for(auto & trajectory : trajectories){
          for(const auto & point : trajectory.points){
            data.obstacle_collision_node_checks += point.collision_node_checks;
            data.obstacle_collision_point_checks += point.collision_point_checks;
            data.obstacle_clearance_node_checks += point.clearance_node_checks;
            data.obstacle_clearance_point_checks += point.clearance_point_checks;
          }
          data.trajectories.push_back(std::move(trajectory));
        }
      }
    }
    else{
      // One scene upload per obstacle owner. The cache holds the shared
      // owners, so a recycled heap address can never be mistaken for the same
      // scene.
      if(mppi_cuda_obstacle_scene_cloud_.get() !=
           obstacle_snapshot.cloud.get() ||
         mppi_cuda_obstacle_scene_index_.get() !=
           obstacle_snapshot.obstacle_index.get())
      {
        std::string upload_error;
        if(!mppi_cuda_obstacles_->upload(obstacle_snapshot, upload_error)){
          throw MppiCudaScoringError(
            "CUDA obstacle scene upload failed: " +
            (upload_error.empty() ? std::string("unknown error") : upload_error));
        }
        // Keep the owners alive for as long as the device scene is cached.
        mppi_cuda_obstacle_scene_cloud_ = obstacle_snapshot.cloud;
        mppi_cuda_obstacle_scene_index_ = obstacle_snapshot.obstacle_index;
      }

      MppiCudaObstaclePose initial_pose;
      initial_pose.x = trans_gbl2b_.transform.translation.x;
      initial_pose.y = trans_gbl2b_.transform.translation.y;
      initial_pose.z = trans_gbl2b_.transform.translation.z;
      initial_pose.yaw = getRobotYaw();

      pcl::PointCloud<pcl::PointXYZ> local_cuboid;
      local_cuboid.reserve(robot_cuboid_vertices_.size());
      for(const auto & vertex : robot_cuboid_vertices_){
        local_cuboid.push_back(vertex);
      }
      std::vector<MppiScoredTrajectory> trajectories;
      std::string rollout_error;
      if(!mppi_cuda_obstacles_->rolloutBatch(
          initial_pose, local_cuboid, candidates, obstacle_config,
          trajectories, rollout_error))
      {
        throw MppiCudaScoringError(
          "CUDA obstacle rollout failed: " +
          (rollout_error.empty() ? std::string("unknown error") : rollout_error));
      }
      if(trajectories.size() != candidates.size()){
        throw MppiCudaScoringError(
          "CUDA obstacle rollout returned " + std::to_string(trajectories.size()) +
          " trajectories for " + std::to_string(candidates.size()) + " candidates");
      }
      for(auto & trajectory : trajectories){
        for(const auto & point : trajectory.points){
          data.obstacle_collision_node_checks += point.collision_node_checks;
          data.obstacle_collision_point_checks += point.collision_point_checks;
          data.obstacle_clearance_node_checks += point.clearance_node_checks;
          data.obstacle_clearance_point_checks += point.clearance_point_checks;
        }
        data.trajectories.push_back(std::move(trajectory));
      }
    }
  }
  else{
    for(const auto & candidate : candidates){
      auto trajectory = buildMppiScoredTrajectory(
        candidate.controls, obstacle_snapshot, false, planar_scene);
      for(const auto & point : trajectory.points){
        data.obstacle_collision_node_checks += point.collision_node_checks;
        data.obstacle_collision_point_checks += point.collision_point_checks;
        data.obstacle_clearance_node_checks += point.clearance_node_checks;
        data.obstacle_clearance_point_checks += point.clearance_point_checks;
      }
      data.trajectories.push_back(std::move(trajectory));
    }
  }

  data.local_path_length = 0.0;
  if(planar){
    // The reference was already projected into the frozen plane, exactly once,
    // when the cycle scene was built. Arc length, occupancy, lateral offsets
    // and heading all use that single projection.
    data.path = planar_scene->path;
    data.local_path_length = planar_scene->path_length;
    data.blocked_path_points = planar_scene->blocked_path_points;
  }
  else{
    data.path.reserve(prune_plan_.poses.size());
    for(std::size_t i = 0; i < prune_plan_.poses.size(); ++i){
      const auto & pose = prune_plan_.poses[i];
      tf2::Quaternion q;
      tf2::fromMsg(pose.pose.orientation, q);
      double roll = 0.0;
      double pitch = 0.0;
      double yaw = 0.0;
      tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
      MppiPathPoint path_point;
      path_point.x = pose.pose.position.x;
      path_point.y = pose.pose.position.y;
      path_point.yaw = yaw;
      path_point.z = pose.pose.position.z;
      data.path.push_back(path_point);
      if(i > 0){
        const auto & previous = prune_plan_.poses[i - 1];
        data.local_path_length += getDistanceBTWPoseStamp(previous, pose);
      }
    }
  }

  const double collision_margin =
    mppi_critic_manager_.config().obstacles.collision_margin_distance;
  const bool has_path_obstacles = !planar && obstacle_snapshot.cloud &&
    !obstacle_snapshot.cloud->points.empty();
  if(has_path_obstacles && !data.path.empty())
  {
    std::vector<int> ids;
    std::vector<float> squared_distances;
    for(std::size_t path_index = 0; path_index < data.path.size(); ++path_index){
      auto & point = data.path[path_index];
      geometry_msgs::msg::PoseStamped path_pose;
      path_pose.pose.position.x = point.x;
      path_pose.pose.position.y = point.y;
      path_pose.pose.position.z = prune_plan_.poses[path_index].pose.position.z;
      tf2::Quaternion path_orientation;
      path_orientation.setRPY(0.0, 0.0, point.yaw);
      path_orientation.normalize();
      path_pose.pose.orientation = tf2::toMsg(path_orientation);
      const auto path_cuboid = transformRobotCuboid(path_pose);

      const auto path_collision = evaluateMppiObstacleCollisionForCuboid(
        path_cuboid, obstacle_snapshot, &ids);
      pcl::PointXYZ path_center;
      path_center.x = point.x;
      path_center.y = point.y;
      path_center.z = path_pose.pose.position.z;
      MppiObstacleClearanceResult path_clearance_result;
      double path_clearance = 0.0;
      if(!path_collision.in_collision){
        path_clearance_result = computeAdaptiveObstacleClearanceForCuboid(
          path_cuboid,
          obstacle_snapshot,
          path_center,
          collision_margin,
          &ids,
          &squared_distances);
        path_clearance = path_clearance_result.clearance;
      }
      data.obstacle_collision_node_checks += path_collision.node_checks;
      data.obstacle_collision_point_checks += path_collision.point_checks;
      data.obstacle_clearance_node_checks += path_clearance_result.node_checks;
      data.obstacle_clearance_point_checks += path_clearance_result.point_checks;
      point.obstacle_free =
        path_collision.evaluated && !path_collision.in_collision &&
        (!std::isfinite(path_clearance) || path_clearance >= collision_margin);
      if(!point.obstacle_free){
        ++data.blocked_path_points;
      }
    }
  }
  if(!data.path.empty()){
    data.path_obstacle_occupancy_ratio =
      static_cast<double>(data.blocked_path_points) / static_cast<double>(data.path.size());
  }

  data.robot_x = planar ? 0.0 : trans_gbl2b_.transform.translation.x;
  data.robot_y = planar ? 0.0 : trans_gbl2b_.transform.translation.y;
  data.robot_yaw = planar ? 0.0 : getRobotYaw();
  const auto robot_path_projection = projectPointOntoMppiPath(
    data.path, data.robot_x, data.robot_y);
  data.robot_path_offset = robot_path_projection.signed_offset;
  data.robot_path_offset_valid = robot_path_projection.valid;
  data.vx_min = mppi_controller_.config().vx_min;
  data.vx_max = mppi_controller_.config().vx_max;
  data.min_turning_radius =
    mppi_controller_.config().motion_model == MppiMotionModel::DiffDrive ? 0.0 :
    mppi_controller_.config().wheelbase /
    std::max(1e-6, std::tan(mppi_controller_.config().max_steer));
  data.model_dt = mppi_controller_.config().model_dt;
  return data;
}

void Local_Planner::invalidateMppiDirectedRetreat()
{
  mppi_directed_retreat_.invalidate();
  // invalidate() latches braking, so the retreat stays active and the
  // inactive branch in computeMppiDirectedRetreat() cannot clear the anchor.
  // Clear it here so the next planar search re-anchors to the current plane.
  mppi_retreat_anchor_valid_ = false;
}

MppiResult Local_Planner::computeMppiDirectedRetreat(
  const MppiControl & measured, const std::vector<MppiPathPoint> & path,
  const double runtime_speed_limit,
  const MppiDirectedRetreat::PoseValidator & validator,
  const std::uint64_t environment_id,
  const MppiPlanarScene * planar_scene)
{
  if(mppi_retreat_route_version_ != route_version_ ||
     mppi_retreat_goal_seq_ != goal_seq_)
  {
    const bool goal_changed = mppi_retreat_goal_seq_ != goal_seq_;
    mppi_retreat_route_version_ = route_version_;
    mppi_retreat_goal_seq_ = goal_seq_;
    mppi_retreat_anchor_valid_ = false;
    if(goal_changed){
      mppi_directed_retreat_.reset();
      return MppiResult{};
    }
    if(mppi_directed_retreat_.active()){
      mppi_directed_retreat_.invalidate();
    }
  }

  if(planar_scene != nullptr && planar_scene->frame.valid){
    // The search state must survive cycle-to-cycle attitude changes, so it is
    // kept in a map-anchored frame frozen when the searches starts. Only the
    // per-cycle query pose is converted into the current B_k plane.
    const Eigen::Isometry3d & planner_to_base =
      planar_scene->frame.planner_to_base;
    if(!mppi_retreat_anchor_valid_){
      if(mppi_directed_retreat_.active()){
        // A retained route from an older anchor cannot be reinterpreted.
        mppi_directed_retreat_.invalidate();
      }
      mppi_retreat_anchor_to_planner_ = planner_to_base;
      mppi_retreat_anchor_valid_ = true;
    }
    const MppiPlanarAnchorTransfer anchor_transfer =
      makeMppiPlanarAnchorTransfer(
      mppi_retreat_anchor_to_planner_, planar_scene->frame);
    if(!anchor_transfer.valid){
      // The anchor was frozen from an already validated plane, so this is a
      // defensive failure only: drop the retained route rather than search in
      // a frame that cannot be related to the current plane.
      mppi_directed_retreat_.invalidate();
      mppi_retreat_anchor_valid_ = false;
      RCLCPP_ERROR_THROTTLE(
        this->get_logger().get_child(name_), *clock_, 2000,
        "MPPI directed retreat: anchor transfer is invalid; dropping the retained route");
      return MppiResult{};
    }

    // The search state lives in the anchor frame: the robot pose is
    // anchor_from_base, and every path point is transferred with the same
    // anchor_from_base transform.
    MppiRetreatPose pose;
    pose.x = anchor_transfer.anchor_from_base.translation().x();
    pose.y = anchor_transfer.anchor_from_base.translation().y();
    pose.z = anchor_transfer.anchor_from_base.translation().z();
    {
      const Eigen::Quaterniond anchor_orientation(
        anchor_transfer.anchor_from_base.linear());
      tf2::Quaternion orientation(
        anchor_orientation.x(), anchor_orientation.y(),
        anchor_orientation.z(), anchor_orientation.w());
      tf2::Matrix3x3(orientation).getRPY(pose.roll, pose.pitch, pose.yaw);
    }

    const std::vector<MppiPathPoint> anchored_path =
      anchor_transfer.planePathToAnchor(path);

    const MppiDirectedRetreat::PoseValidator plane_validator =
      [&](MppiRetreatPose & anchored_pose) {
        // anchorPoseToPlane produces B_k coordinates, so the proposal is
        // tested as a 2-D oriented rectangle exactly like a forward candidate.
        const Eigen::Vector3d plane_pose = anchor_transfer.anchorPoseToPlane(
          anchored_pose.x, anchored_pose.y, anchored_pose.yaw);
        const auto query = queryMppiPlanarObstacleGrid(
          planar_scene->grid, planar_scene->body,
          plane_pose.x(), plane_pose.y(), plane_pose.z(), -1.0);
        return query.evaluated && !query.in_collision;
      };

    auto result = mppi_directed_retreat_.compute(
      pose, measured, anchored_path, mppi_controller_.config(),
      runtime_speed_limit, plane_validator, environment_id);
    result.reverse_recovery_active = mppi_directed_retreat_.active();
    if(!result.reverse_recovery_active){
      // No retained route or search owns the next cycle: re-anchor then.
      mppi_retreat_anchor_valid_ = false;
    }
    RCLCPP_DEBUG_THROTTLE(
      this->get_logger().get_child(name_), *clock_, 2000,
      "MPPI directed retreat: backend=%s, frame=map_anchored, reason=%s, active=%d, reverse=%d, direction=%d, route_points=%zu, validation_calls=%zu, cycle_ms=%.2f, search_restarts=%zu, expansions=%zu, routes_selected=%zu, cmd_vx=%.3f, cmd_wz=%.3f; tilted_plane_2d checks the retained route in the current plane",
      mppi_environment_backend_name_.c_str(), mppi_directed_retreat_.reason().c_str(),
      result.reverse_recovery_active ? 1 : 0, result.reverse_motion_active ? 1 : 0,
      mppi_directed_retreat_.direction(), mppi_directed_retreat_.route().size(),
      mppi_directed_retreat_.lastValidationCalls(), mppi_directed_retreat_.lastCycleMs(),
      mppi_directed_retreat_.searchRestartCount(),
      mppi_directed_retreat_.lastSearchExpansions(),
      mppi_directed_retreat_.routesSelectedCount(),
      result.command.vx, result.command.wz);
    return result;
  }

  tf2::Quaternion orientation;
  tf2::fromMsg(trans_gbl2b_.transform.rotation, orientation);
  MppiRetreatPose pose;
  pose.x = trans_gbl2b_.transform.translation.x;
  pose.y = trans_gbl2b_.transform.translation.y;
  pose.z = trans_gbl2b_.transform.translation.z;
  tf2::Matrix3x3(orientation).getRPY(pose.roll, pose.pitch, pose.yaw);
  auto result = mppi_directed_retreat_.compute(
    pose, measured, path, mppi_controller_.config(), runtime_speed_limit, validator,
    environment_id);
  result.reverse_recovery_active = mppi_directed_retreat_.active();
  RCLCPP_DEBUG_THROTTLE(
    this->get_logger().get_child(name_), *clock_, 2000,
    "MPPI directed retreat: backend=%s, reason=%s, active=%d, reverse=%d, direction=%d, route_points=%zu, validation_calls=%zu, cycle_ms=%.2f, search_restarts=%zu, expansions=%zu, routes_selected=%zu, cmd_vx=%.3f, cmd_wz=%.3f%s",
    mppi_environment_backend_name_.c_str(), mppi_directed_retreat_.reason().c_str(),
    result.reverse_recovery_active ? 1 : 0, result.reverse_motion_active ? 1 : 0,
    mppi_directed_retreat_.direction(), mppi_directed_retreat_.route().size(),
    mppi_directed_retreat_.lastValidationCalls(), mppi_directed_retreat_.lastCycleMs(),
    mppi_directed_retreat_.searchRestartCount(),
    mppi_directed_retreat_.lastSearchExpansions(),
    mppi_directed_retreat_.routesSelectedCount(),
    result.command.vx, result.command.wz,
    mppi_environment_backend_ == MppiEnvironmentBackend::kLegacyPoints ?
      "; legacy validates supplied obstacle points only; unseen space is not certified free" : "");
  return result;
}

void Local_Planner::updateMppiMeasuredTravelFromOdom(
  const nav_msgs::msg::Odometry & msg)
{
  local_planner::OdometryTravelSample sample;
  sample.time_sec =
    static_cast<double>(msg.header.stamp.sec) +
    1e-9 * static_cast<double>(msg.header.stamp.nanosec);
  sample.x = msg.pose.pose.position.x;
  sample.y = msg.pose.pose.position.y;
  sample.yaw = tf2::getYaw(msg.pose.pose.orientation);
  sample.frame_id = msg.header.frame_id;

  const local_planner::MeasuredTravelIncrement increment =
    mppi_measured_travel_tracker_.update(sample);

  // Keep the odometry baseline current for every backend, but only charge the
  // MPPI reverse episode while this planner is actually driving and that
  // episode is active. This prevents pre-activation or unrelated-controller
  // motion from consuming the reverse budget.
  if(controller_backend_ != "mppi" ||
     !mppi_controller_.config().reverse_recovery_enabled)
  {
    return;
  }
  if(!increment.integrated ||
     !mppi_controller_.reverseRecoveryActive())
  {
    return;
  }

  // Report the real measured displacement exactly once per accepted odometry
  // observation. Zero is reported as zero; it never gets converted into a
  // nominal control-period's worth of synthetic travel.
  mppi_controller_.noteMeasuredReverseTravel(increment.reverse_distance);
  mppi_controller_.noteMeasuredForwardTravel(increment.forward_distance);
}

MppiLateralOccupancyProfile Local_Planner::measureMppiLateralOccupancyForObstacleCloud(
  const std::vector<MppiPathPoint> & path,
  const MppiObstacleSnapshot & obstacle_snapshot) const
{
  MppiLateralOccupancyProfile profile;
  if(!mppi_bypass_geometry_enabled_ || path.empty() ||
    !obstacle_snapshot.cloud || obstacle_snapshot.cloud->points.empty())
  {
    return profile;
  }
  const double probe_radius = std::max(
    0.05, mppi_critic_manager_.config().obstacles.collision_margin_distance);
  const auto probe_blocked = [&](const MppiPathPoint & probe) {
      pcl::PointXYZI centre;
      centre.x = static_cast<float>(probe.x);
      centre.y = static_cast<float>(probe.y);
      centre.z = static_cast<float>(probe.z);
      centre.intensity = 0.0f;
      return mppiObstacleSnapshotHasPointWithin(
        obstacle_snapshot, centre, probe_radius);
    };
  return measureMppiLateralOccupancyProfile(
    path, probe_blocked, mppi_lateral_profile_config_);
}

MppiLateralOccupancyProfile Local_Planner::measureMppiLateralOccupancyForTiltedPlane(
  const std::vector<MppiPathPoint> & path,
  const MppiPlanarScene & planar_scene) const
{
  MppiLateralOccupancyProfile profile;
  if(!mppi_bypass_geometry_enabled_ || path.empty() ||
    !planar_scene.frame.valid || planar_scene.grid.point_count == 0)
  {
    return profile;
  }
  const double probe_radius = std::max(
    0.05, mppi_critic_manager_.config().obstacles.collision_margin_distance);
  // The probe predicate is the whole oriented body rectangle's clearance from
  // the projected obstacle points, not the legacy 3-D point-radius test around
  // the path point. A blocked probe therefore means the footprint (not one
  // centre point) is within the collision margin, which is the stricter and
  // geometrically correct criterion here. The grid span itself is bounded by
  // the upstream perception window, so free space outside that window is not
  // claimed as observed.
  const auto probe_blocked = [&](const MppiPathPoint & probe) {
      // A positive inflation radius turns the query into collision plus a
      // clearance scan; a finite clearance means at least one grid point lies
      // within the footprint expansion.
      const auto query = queryMppiPlanarObstacleGrid(
        planar_scene.grid, planar_scene.body, probe.x, probe.y, probe.yaw,
        probe_radius);
      return !query.evaluated || std::isfinite(query.clearance);
    };
  return measureMppiLateralOccupancyProfile(
    path, probe_blocked, mppi_lateral_profile_config_);
}

MppiBypassSide Local_Planner::preferredMppiBypassSide(
  const MppiLateralOccupancyProfile & profile) const
{
  if(!mppi_bypass_geometry_enabled_){
    return MppiBypassSide::Neutral;
  }
  const double required_width = robot_half_width_ +
    mppi_critic_manager_.config().obstacles.collision_margin_distance +
    mppi_bypass_width_margin_;
  return selectMppiGeometricBypassSide(
    profile, mppi_preferred_side_min_offset_, required_width);
}

double Local_Planner::mppiCurvatureSpeedCap() const
{
  const auto & config = mppi_controller_.config();
  if(config.motion_model != MppiMotionModel::Ackermann ||
    mppi_curvature_lookahead_distance_ <= 0.0 ||
    mppi_curvature_min_radius_ <= 0.0 ||
    mppi_curvature_min_speed_ <= 0.0 ||
    prune_plan_.poses.size() < 3)
  {
    return -1.0;
  }

  const double robot_x = trans_gbl2b_.transform.translation.x;
  const double robot_y = trans_gbl2b_.transform.translation.y;
  const double robot_yaw = tf2::getYaw(trans_gbl2b_.transform.rotation);

  std::size_t start_idx = 0;
  double best_dist_sq = std::numeric_limits<double>::infinity();
  double search_arc = 0.0;
  for(std::size_t i = 0; i < prune_plan_.poses.size(); ++i){
    if(i > 0){
      const auto & prev = prune_plan_.poses[i - 1].pose.position;
      const auto & cur = prune_plan_.poses[i].pose.position;
      search_arc += std::hypot(cur.x - prev.x, cur.y - prev.y);
      if(search_arc > 3.5 && i >= 2){
        break;
      }
    }
    const auto & p = prune_plan_.poses[i].pose.position;
    const double dx = p.x - robot_x;
    const double dy = p.y - robot_y;
    const double d_sq = dx * dx + dy * dy;
    if(d_sq < best_dist_sq){
      best_dist_sq = d_sq;
      start_idx = i;
    }
  }

  const double vx_max = config.vx_max;
  const double min_speed = std::min(vx_max, mppi_curvature_min_speed_);
  double heading_cap = vx_max;
  double curvature_cap = vx_max;

  std::size_t end_idx = start_idx;
  double window_arc = 0.0;
  std::size_t heading_target_idx = start_idx;
  bool found_heading_target = false;
  for(std::size_t i = start_idx + 1; i < prune_plan_.poses.size(); ++i){
    const auto & prev = prune_plan_.poses[i - 1].pose.position;
    const auto & cur = prune_plan_.poses[i].pose.position;
    window_arc += std::hypot(cur.x - prev.x, cur.y - prev.y);
    end_idx = i;
    if(!found_heading_target && window_arc >= 0.8){
      heading_target_idx = i;
      found_heading_target = true;
    }
    if(window_arc >= mppi_curvature_lookahead_distance_){
      break;
    }
  }
  if(!found_heading_target){
    heading_target_idx = end_idx;
  }

  if(heading_target_idx > start_idx){
    const auto & tp = prune_plan_.poses[heading_target_idx].pose.position;
    const double dx = tp.x - robot_x;
    const double dy = tp.y - robot_y;
    if(std::hypot(dx, dy) > 0.25){
      const double target_yaw = std::atan2(dy, dx);
      const double heading_err =
        std::fabs(angles::shortest_angular_distance(robot_yaw, target_yaw));
      if(heading_err > 0.45){
        const double ratio = std::min(1.0, (heading_err - 0.45) / (1.20 - 0.45));
        const double heading_min_speed = std::min(vx_max, std::max(min_speed, 0.65));
        heading_cap = vx_max - ratio * (vx_max - heading_min_speed);
      }
    }
  }

  // Subsample chord points >= 0.55 m apart inside the lookahead window to
  // suppress grid discretization jitter while capturing sharp turns.
  std::vector<geometry_msgs::msg::Point> chords;
  chords.push_back(prune_plan_.poses[start_idx].pose.position);
  for(std::size_t i = start_idx + 1; i <= end_idx; ++i){
    const auto & cur = prune_plan_.poses[i].pose.position;
    const auto & last = chords.back();
    if(std::hypot(cur.x - last.x, cur.y - last.y) >= 0.55 || i == end_idx){
      chords.push_back(cur);
    }
  }

  double max_kappa = 0.0;
  for(std::size_t i = 1; i + 1 < chords.size(); ++i){
    const double v1x = chords[i].x - chords[i - 1].x;
    const double v1y = chords[i].y - chords[i - 1].y;
    const double v2x = chords[i + 1].x - chords[i].x;
    const double v2y = chords[i + 1].y - chords[i].y;
    const double l1 = std::hypot(v1x, v1y);
    const double l2 = std::hypot(v2x, v2y);
    if(l1 < 0.1 || l2 < 0.1){
      continue;
    }
    const double cross = v1x * v2y - v1y * v2x;
    const double dot = v1x * v2x + v1y * v2y;
    const double dtheta = std::fabs(std::atan2(cross, dot));
    const double avg_len = 0.5 * (l1 + l2);
    const double kappa = 2.0 * std::sin(0.5 * dtheta) / avg_len;
    if(std::isfinite(kappa) && kappa > max_kappa){
      max_kappa = kappa;
    }
  }

  if(max_kappa > 1e-4){
    const double min_radius = 1.0 / max_kappa;
    if(min_radius < mppi_curvature_min_radius_){
      const double scaled = std::min(
        vx_max * (min_radius / mppi_curvature_min_radius_),
        std::sqrt(0.55 * min_radius));
      curvature_cap = std::max(min_speed, std::min(vx_max, scaled));
    }
  }

  return std::max(min_speed, std::min(heading_cap, curvature_cap));
}

double Local_Planner::mppiSpeedCap(const double allowed_max_linear_speed) const
{
  const auto & config = mppi_controller_.config();
  double cruise_cap = config.vx_max * coop_speed_scale_;
  if(allowed_max_linear_speed > 0.0){
    cruise_cap = std::min(cruise_cap, allowed_max_linear_speed);
  }
  const double curvature_cap = mppiCurvatureSpeedCap();
  if(curvature_cap > 0.0){
    cruise_cap = std::min(cruise_cap, curvature_cap);
  }
  return mppiGoalApproachSpeedCap(
    getDistanceToGoal(), cruise_cap, mppi_goal_slowdown_distance_,
    std::max(0.05, config.vx_min));
}

bool Local_Planner::computeReorientationHeadingError(
  double * signed_heading_error) const
{
  if(signed_heading_error == nullptr || global_plan_.size() < 2){
    return false;
  }

  const double robot_x = trans_gbl2b_.transform.translation.x;
  const double robot_y = trans_gbl2b_.transform.translation.y;
  const double robot_yaw = getRobotYaw();

  const std::size_t anchor_idx = std::min(
    local_route_progress_index_, global_plan_.size() - 1);
  std::size_t target_idx = anchor_idx;
  double arc = 0.0;
  constexpr double kLookaheadArcM = 1.8;
  for(std::size_t i = anchor_idx + 1; i < global_plan_.size(); ++i){
    const auto & prev = global_plan_[i - 1].pose.position;
    const auto & cur = global_plan_[i].pose.position;
    arc += std::hypot(cur.x - prev.x, cur.y - prev.y);
    target_idx = i;
    if(arc >= kLookaheadArcM){
      break;
    }
  }

  const auto & target_pt = global_plan_[target_idx].pose.position;
  double dx = target_pt.x - robot_x;
  double dy = target_pt.y - robot_y;
  if(std::hypot(dx, dy) < 0.55){
    const auto & anchor_pt = global_plan_[anchor_idx].pose.position;
    dx = target_pt.x - anchor_pt.x;
    dy = target_pt.y - anchor_pt.y;
    if(std::hypot(dx, dy) < 1e-4){
      return false;
    }
  }

  const double desired_yaw = std::atan2(dy, dx);
  *signed_heading_error = angles::shortest_angular_distance(robot_yaw, desired_yaw);
  return std::isfinite(*signed_heading_error);
}

void Local_Planner::maybeLogMppiBlockedDiagnostics(
  const MppiObstacleSnapshot & obstacle_snapshot,
  const MppiResult & result,
  const MppiControl & best_sample_command,
  const MppiLateralOccupancyProfile & profile,
  const double path_offset,
  const bool path_offset_valid,
  const bool optimal_sequence_collision_free,
  const bool has_optimal_collision_pose,
  const double optimal_collision_x,
  const double optimal_collision_y,
  const double optimal_collision_yaw,
  const std::size_t blocked_path_points,
  const MppiPlanarScene * planar_scene)
{
  if(!mppi_debug_blocked_diagnostics_){
    mppi_blocked_diagnostics_state_.clear();
    return;
  }
  const bool planar = planar_scene != nullptr && planar_scene->frame.valid;
  const bool no_obstacles = planar ?
    planar_scene->grid.point_count == 0 :
    (!obstacle_snapshot.cloud || obstacle_snapshot.cloud->points.empty());
  if(blocked_path_points < 3 || mppi_diagnostic_path_.size() < 2 ||
    no_obstacles)
  {
    mppi_blocked_diagnostics_state_.clear();
    return;
  }

  // Emit when the decision state changes, and otherwise at the configured
  // period. A fixed 2 s throttle would miss the sub-second infeasibility that
  // abandons a passable side.
  const std::string state =
    std::string(toString(result.selected_bypass_side)) + "/" +
    std::string(toString(result.avoidance_stage)) + "/" +
    (result.feasible_left_candidates > 0 ? "L" : "l") +
    (result.feasible_right_candidates > 0 ? "R" : "r") +
    (result.feasible_neutral_candidates > 0 ? "N" : "n") + "/" +
    (optimal_sequence_collision_free ? "1" : "0") + "/" +
    (result.has_valid_control ? "1" : "0");
  const auto now = std::chrono::steady_clock::now();
  const bool first_trace =
    mppi_blocked_diagnostics_last_.time_since_epoch().count() == 0;
  const bool period_elapsed = first_trace ||
    now - mppi_blocked_diagnostics_last_ >=
    std::chrono::duration_cast<std::chrono::steady_clock::duration>(
    std::chrono::duration<double>(mppi_debug_blocked_diagnostics_period_));
  if(state == mppi_blocked_diagnostics_state_ &&
    !period_elapsed && !first_trace)
  {
    return;
  }
  mppi_blocked_diagnostics_state_ = state;
  mppi_blocked_diagnostics_last_ = now;

  std::vector<std::size_t> blocked_indices;
  blocked_indices.reserve(mppi_diagnostic_path_.size());
  for(std::size_t i = 0; i < mppi_diagnostic_path_.size(); ++i){
    if(!mppi_diagnostic_path_[i].obstacle_free){
      blocked_indices.push_back(i);
    }
  }
  if(blocked_indices.empty()){
    return;
  }
  std::vector<std::size_t> anchors;
  anchors.push_back(blocked_indices.front());
  if(blocked_indices.size() > 2){
    anchors.push_back(blocked_indices[blocked_indices.size() / 2]);
  }
  if(blocked_indices.size() > 1){
    anchors.push_back(blocked_indices.back());
  }

  const double probe_step =
    std::max(0.01, mppi_lateral_profile_config_.lateral_step);
  const double probe_max =
    std::max(probe_step, mppi_lateral_profile_config_.max_lateral_offset);
  std::vector<int> obstacle_ids;
  std::ostringstream corridor;
  for(const std::size_t anchor_index : anchors){
    const auto & anchor = mppi_diagnostic_path_[anchor_index];
    const double normal_x = -std::sin(anchor.yaw);
    const double normal_y = std::cos(anchor.yaw);
    geometry_msgs::msg::PoseStamped probe_pose;
    probe_pose.pose.position.x = anchor.x;
    probe_pose.pose.position.y = anchor.y;
    probe_pose.pose.position.z = anchor.z;
    tf2::Quaternion probe_orientation;
    probe_orientation.setRPY(0.0, 0.0, anchor.yaw);
    probe_pose.pose.orientation = tf2::toMsg(probe_orientation);
    const auto probe_band = [&](const double lateral) {
        const double probe_x = probe_pose.pose.position.x + normal_x * lateral;
        const double probe_y = probe_pose.pose.position.y + normal_y * lateral;
        if(planar){
          const auto query = queryMppiPlanarObstacleGrid(
            planar_scene->grid, planar_scene->body, probe_x, probe_y,
            anchor.yaw, -1.0);
          if(!query.evaluated){
            return '?';
          }
          return query.in_collision ? 'B' : 'F';
        }
        geometry_msgs::msg::PoseStamped pose = probe_pose;
        pose.pose.position.x = probe_x;
        pose.pose.position.y = probe_y;
        const auto collision = evaluateMppiObstacleCollisionForCuboid(
          transformRobotCuboid(pose), obstacle_snapshot, &obstacle_ids);
        if(!collision.evaluated){
          return '?';
        }
        return collision.in_collision ? 'B' : 'F';
      };
    std::string left_band;
    std::string right_band;
    for(double offset = probe_step;
      offset <= probe_max + 1e-9; offset += probe_step)
    {
      left_band.push_back(probe_band(offset));
      right_band.push_back(probe_band(-offset));
    }

    // Three nearest returns at this anchor, not just the closest one: the
    // blocking decision is taken from the nearest point, so its height and
    // lateral position are what separates a real obstacle from a stray ground
    // or vegetation return.
    struct NearestPoint
    {
      double squared = std::numeric_limits<double>::infinity();
      double lateral = 0.0;
      double along = 0.0;
      double z = 0.0;
    };
    NearestPoint nearest_points[3];
    std::size_t band_points = 0;
    double band_lateral_min = std::numeric_limits<double>::infinity();
    double band_lateral_max = -std::numeric_limits<double>::infinity();
    double band_z_min = std::numeric_limits<double>::infinity();
    double band_z_max = -std::numeric_limits<double>::infinity();
    const double cos_yaw = std::cos(anchor.yaw);
    const double sin_yaw = std::sin(anchor.yaw);
    const auto consider_obstacle_point = [&](const double point_x,
        const double point_y, const double point_z) {
        const double dx = point_x - anchor.x;
        const double dy = point_y - anchor.y;
        const double squared = dx * dx + dy * dy;
        if(squared > 4.0){
          // Only a 2 m neighbourhood is reported; farther points are noise for
          // a corridor-width decision.
          return;
        }
        const double lateral = normal_x * dx + normal_y * dy;
        const double along = cos_yaw * dx + sin_yaw * dy;
        ++band_points;
        band_lateral_min = std::min(band_lateral_min, lateral);
        band_lateral_max = std::max(band_lateral_max, lateral);
        band_z_min = std::min(band_z_min, point_z);
        band_z_max = std::max(band_z_max, point_z);
        NearestPoint candidate;
        candidate.squared = squared;
        candidate.lateral = lateral;
        candidate.along = along;
        candidate.z = point_z;
        for(auto & slot : nearest_points){
          if(candidate.squared < slot.squared){
            std::swap(slot, candidate);
          }
        }
      };
    if(planar){
      // Grid points are already flattened into the plane, so their reported
      // height is the plane's z == 0.
      const auto & grid_points = planar_scene->grid.points_xy;
      for(std::size_t index = 0; index + 1 < grid_points.size(); index += 2){
        consider_obstacle_point(grid_points[index], grid_points[index + 1], 0.0);
      }
    }
    else{
      for(const auto & point : obstacle_snapshot.cloud->points){
        if(!std::isfinite(point.x) || !std::isfinite(point.y) ||
          !std::isfinite(point.z))
        {
          continue;
        }
        consider_obstacle_point(point.x, point.y, point.z);
      }
    }
    corridor << " [i=" << anchor_index <<
      " L=" << left_band << " R=" << right_band;
    corridor << " near3=[";
    bool first_nearest = true;
    for(const auto & nearest : nearest_points){
      if(!std::isfinite(nearest.squared)){
        continue;
      }
      if(!first_nearest){
        corridor << " ";
      }
      first_nearest = false;
      corridor << "(d=" << std::sqrt(nearest.squared) <<
        ",lat=" << nearest.lateral <<
        ",along=" << nearest.along <<
        ",z=" << nearest.z << ")";
    }
    corridor << "]";
    corridor << " band(n=" << band_points;
    if(band_points > 0){
      corridor << ",lat=[" << band_lateral_min << "," << band_lateral_max <<
        "],z=[" << band_z_min << "," << band_z_max << "]";
    }
    corridor << "]";
  }

  std::ostringstream optimal_collision;
  if(has_optimal_collision_pose){
    double nearest_squared = std::numeric_limits<double>::infinity();
    double nearest_z = 0.0;
    const auto consider_optimal_point = [&](const double point_x,
        const double point_y, const double point_z) {
        const double dx = point_x - optimal_collision_x;
        const double dy = point_y - optimal_collision_y;
        const double squared = dx * dx + dy * dy;
        if(squared < nearest_squared){
          nearest_squared = squared;
          nearest_z = point_z;
        }
      };
    if(planar){
      const auto & grid_points = planar_scene->grid.points_xy;
      for(std::size_t index = 0; index + 1 < grid_points.size(); index += 2){
        consider_optimal_point(grid_points[index], grid_points[index + 1], 0.0);
      }
    }
    else{
      for(const auto & point : obstacle_snapshot.cloud->points){
        if(!std::isfinite(point.x) || !std::isfinite(point.y)){
          continue;
        }
        consider_optimal_point(point.x, point.y, point.z);
      }
    }
    optimal_collision << "(x=" << optimal_collision_x <<
      ",y=" << optimal_collision_y << ",yaw=" << optimal_collision_yaw;
    if(std::isfinite(nearest_squared)){
      optimal_collision << ",nearest=" << std::sqrt(nearest_squared) <<
        ",z=" << nearest_z;
    }
    optimal_collision << ")";
  }
  else{
    optimal_collision << "none";
  }

  // In planar mode path_offset and opt_collision coordinates are expressed in
  // the frozen plane (x/y of the flattened base_link plane), not in the map;
  // the frame label keeps the trace from being read as map coordinates.
  RCLCPP_INFO(this->get_logger().get_child(name_),
    "MPPI blocked diagnostics: stage=%s, selected=%s, side_failures=%zu, quality_adv=%zu, feasible=L%zu/R%zu/N%zu, profile=(valid=%d,offset=%.3f), path_offset=%.3f(valid=%d), cmd=(%.3f,%.3f), best_sample=(%.3f,%.3f), optimal_valid=%d, frame=%s, valid_control=%d, blocked=%zu, opt_collision=%s, corridor=%s",
    toString(result.avoidance_stage),
    toString(result.selected_bypass_side),
    result.side_infeasible_cycles,
    result.side_quality_advantage_cycles,
    result.feasible_left_candidates,
    result.feasible_right_candidates,
    result.feasible_neutral_candidates,
    profile.valid ? 1 : 0,
    profile.obstacle_offset,
    path_offset,
    path_offset_valid ? 1 : 0,
    result.command.vx,
    result.command.wz,
    best_sample_command.vx,
    best_sample_command.wz,
    optimal_sequence_collision_free ? 1 : 0,
    planar ? "plane" : "map",
    result.has_valid_control ? 1 : 0,
    blocked_path_points,
    optimal_collision.str().c_str(),
    corridor.str().c_str());
}

void Local_Planner::resetLocalRouteTrackingState()
{
  local_route_progress_index_ = 0;
  last_robot_to_route_distance_ = std::numeric_limits<double>::infinity();
  consecutive_prune_failure_cycles_ = 0;
  last_prune_used_cache_ = false;
  cached_local_pruned_path_valid_ = false;
  cached_local_pruned_path_.poses.clear();
  cached_local_pruned_path_.header.frame_id = global_frame_;
  cached_local_pruned_path_.header.stamp = clock_->now();
  cached_local_pruned_path_stamp_ = clock_->now();
  cached_pcl_prune_plan_.clear();
  prune_plan_.poses.clear();
  prune_plan_.header.frame_id = global_frame_;
  prune_plan_.header.stamp = clock_->now();
  pcl_prune_plan_.clear();
  global_plan_arc_lengths_.clear();
  last_valid_prune_plan_ = clock_->now();
}

void Local_Planner::rebuildGlobalPlanArcLengths()
{
  global_plan_arc_lengths_.clear();
  global_plan_arc_lengths_.reserve(global_plan_.size());
  double accumulated_distance = 0.0;
  for(std::size_t i = 0; i < global_plan_.size(); ++i){
    if(i > 0){
      accumulated_distance += getDistanceBTWPoseStamp(global_plan_[i - 1], global_plan_[i]);
    }
    global_plan_arc_lengths_.push_back(accumulated_distance);
  }
}

double Local_Planner::getGlobalPlanArcDistance(std::size_t start_index, std::size_t end_index) const
{
  if(global_plan_arc_lengths_.empty()){
    return 0.0;
  }
  start_index = std::min(start_index, global_plan_arc_lengths_.size() - 1);
  end_index = std::min(end_index, global_plan_arc_lengths_.size() - 1);
  const double start_arc = global_plan_arc_lengths_[start_index];
  const double end_arc = global_plan_arc_lengths_[end_index];
  return std::fabs(end_arc - start_arc);
}

double Local_Planner::getRobotYaw() const
{
  tf2::Quaternion q;
  tf2::fromMsg(trans_gbl2b_.transform.rotation, q);
  double roll = 0.0;
  double pitch = 0.0;
  double yaw = 0.0;
  tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
  return yaw;
}

double Local_Planner::getRouteSegmentLateralDistance(std::size_t index) const
{
  if(global_plan_.empty()){
    return std::numeric_limits<double>::infinity();
  }

  index = std::min(index, global_plan_.size() - 1);
  const double robot_x = trans_gbl2b_.transform.translation.x;
  const double robot_y = trans_gbl2b_.transform.translation.y;

  const auto distance_to_point =
    [&](const geometry_msgs::msg::PoseStamped & pose) {
      const double dx = robot_x - pose.pose.position.x;
      const double dy = robot_y - pose.pose.position.y;
      return std::sqrt(dx * dx + dy * dy);
    };

  const auto distance_to_segment =
    [&](const geometry_msgs::msg::PoseStamped & start_pose,
        const geometry_msgs::msg::PoseStamped & end_pose) {
      const double start_x = start_pose.pose.position.x;
      const double start_y = start_pose.pose.position.y;
      const double end_x = end_pose.pose.position.x;
      const double end_y = end_pose.pose.position.y;
      const double seg_x = end_x - start_x;
      const double seg_y = end_y - start_y;
      const double seg_len_sq = seg_x * seg_x + seg_y * seg_y;
      if(seg_len_sq < 1e-6){
        return distance_to_point(start_pose);
      }
      const double projection =
        ((robot_x - start_x) * seg_x + (robot_y - start_y) * seg_y) / seg_len_sq;
      const double clamped_projection = std::max(0.0, std::min(1.0, projection));
      const double closest_x = start_x + clamped_projection * seg_x;
      const double closest_y = start_y + clamped_projection * seg_y;
      const double dx = robot_x - closest_x;
      const double dy = robot_y - closest_y;
      return std::sqrt(dx * dx + dy * dy);
    };

  double best_distance = distance_to_point(global_plan_[index]);
  if(index > 0){
    best_distance = std::min(best_distance, distance_to_segment(global_plan_[index - 1], global_plan_[index]));
  }
  if(index + 1 < global_plan_.size()){
    best_distance = std::min(best_distance, distance_to_segment(global_plan_[index], global_plan_[index + 1]));
  }
  return best_distance;
}

double Local_Planner::getRouteHeadingError(std::size_t index) const
{
  if(global_plan_.size() < 2){
    return 0.0;
  }

  index = std::min(index, global_plan_.size() - 1);
  std::size_t first_index = index;
  std::size_t last_index = index;
  if(index + 1 < global_plan_.size()){
    last_index = index + 1;
  }
  else if(index > 0){
    first_index = index - 1;
  }

  const double dx =
    global_plan_[last_index].pose.position.x - global_plan_[first_index].pose.position.x;
  const double dy =
    global_plan_[last_index].pose.position.y - global_plan_[first_index].pose.position.y;
  if(std::hypot(dx, dy) < 1e-6){
    return 0.0;
  }

  const double route_yaw = std::atan2(dy, dx);
  return std::fabs(angles::shortest_angular_distance(getRobotYaw(), route_yaw));
}

bool Local_Planner::selectCausalPruneAnchor(
  std::size_t * anchor_index,
  double * robot_to_route_distance)
{
  if(anchor_index == nullptr || robot_to_route_distance == nullptr || global_plan_.empty()){
    return false;
  }

  const std::size_t current_index = std::min(local_route_progress_index_, global_plan_.size() - 1);
  const std::size_t search_window =
    std::max<std::size_t>(1, causal_prune_search_window_);
  const std::size_t search_end =
    std::min(current_index + search_window, global_plan_.size() - 1);

  bool have_candidate = false;
  std::size_t best_index = current_index;
  double best_lateral_distance = std::numeric_limits<double>::infinity();

  for(std::size_t idx = current_index; idx <= search_end; ++idx){
    const std::size_t index_jump = idx - current_index;
    const double arc_jump = getGlobalPlanArcDistance(current_index, idx);
    const double lateral_distance = getRouteSegmentLateralDistance(idx);
    const double heading_error = getRouteHeadingError(idx);

    // Local causal prune must follow route order. It must not jump to a later
    // segment that is only Euclidean-close.
    const bool heading_ok =
      heading_error <= causal_prune_max_heading_error_ || index_jump <= 1;
    const bool accept_candidate =
      index_jump <= causal_prune_max_index_jump_ &&
      arc_jump <= causal_prune_max_arc_jump_ &&
      lateral_distance <= causal_prune_max_lateral_distance_ &&
      heading_ok;

    if(!accept_candidate){
      continue;
    }

    if(!have_candidate || lateral_distance + 1e-6 < best_lateral_distance ||
       (std::fabs(lateral_distance - best_lateral_distance) <= 1e-6 && idx < best_index)){
      have_candidate = true;
      best_index = idx;
      best_lateral_distance = lateral_distance;
    }
  }

  if(have_candidate){
    *anchor_index = best_index;
    *robot_to_route_distance = best_lateral_distance;
    return true;
  }

  const double fallback_distance = getRouteSegmentLateralDistance(current_index);
  if(fallback_distance <= causal_prune_max_lateral_distance_ * 1.5){
    *anchor_index = current_index;
    *robot_to_route_distance = fallback_distance;
    RCLCPP_DEBUG_THROTTLE(
      this->get_logger().get_child(name_), *clock_, 2000,
      "causal prune rejected jump, keeping current progress index, route_version=%zu, goal_seq=%zu, source=%s, local_route_progress_index=%zu",
      route_version_,
      goal_seq_,
      route_source_label_.c_str(),
      local_route_progress_index_);
    return true;
  }

  const std::size_t relaxed_step_end = std::min(
    current_index + std::min<std::size_t>(causal_prune_max_index_jump_, 3),
    global_plan_.size() - 1);
  for(std::size_t idx = current_index + 1; idx <= relaxed_step_end; ++idx){
    const double lateral_distance = getRouteSegmentLateralDistance(idx);
    if(lateral_distance <= causal_prune_max_lateral_distance_ * 1.25){
      *anchor_index = idx;
      *robot_to_route_distance = lateral_distance;
      RCLCPP_DEBUG_THROTTLE(
        this->get_logger().get_child(name_), *clock_, 2000,
        "causal prune accepted only a small progress step, route_version=%zu, goal_seq=%zu, source=%s, local_route_progress_index=%zu, next_index=%zu",
        route_version_,
        goal_seq_,
        route_source_label_.c_str(),
        local_route_progress_index_,
        idx);
      return true;
    }
  }

  if(allow_offroute_anchor_recovery_){
    bool have_relaxed_anchor = false;
    std::size_t relaxed_anchor_index = current_index;
    double relaxed_anchor_distance = std::numeric_limits<double>::infinity();
    for(std::size_t idx = current_index; idx <= search_end; ++idx){
      const std::size_t index_jump = idx - current_index;
      const double arc_jump = getGlobalPlanArcDistance(current_index, idx);
      if(index_jump > causal_prune_max_index_jump_ || arc_jump > causal_prune_max_arc_jump_){
        continue;
      }
      const double lateral_distance = getRouteSegmentLateralDistance(idx);
      if(!std::isfinite(lateral_distance)){
        continue;
      }
      if(!have_relaxed_anchor || lateral_distance < relaxed_anchor_distance){
        relaxed_anchor_distance = lateral_distance;
        relaxed_anchor_index = idx;
        have_relaxed_anchor = true;
      }
    }

    if(have_relaxed_anchor){
      *anchor_index = relaxed_anchor_index;
      *robot_to_route_distance = relaxed_anchor_distance;
      RCLCPP_WARN_THROTTLE(
        this->get_logger().get_child(name_), *clock_, 2000,
        "off-route anchor recovery engaged, route_version=%zu, goal_seq=%zu, source=%s, local_route_progress_index=%zu, anchor_index=%zu, robot_to_route_distance=%.2f",
        route_version_,
        goal_seq_,
        route_source_label_.c_str(),
        local_route_progress_index_,
        relaxed_anchor_index,
        relaxed_anchor_distance);
      return true;
    }
  }

  *robot_to_route_distance = fallback_distance;
  return false;
}

bool Local_Planner::buildPrunedPlanAroundIndex(
  std::size_t anchor_index,
  double forward_distance,
  double backward_distance,
  nav_msgs::msg::Path * prune_plan,
  pcl::PointCloud<pcl::PointXYZI> * pcl_prune_plan) const
{
  if(prune_plan == nullptr || pcl_prune_plan == nullptr || global_plan_.empty()){
    return false;
  }

  anchor_index = std::min(anchor_index, global_plan_.size() - 1);
  prune_plan->poses.clear();
  pcl_prune_plan->clear();
  prune_plan->header.frame_id = global_frame_;
  prune_plan->header.stamp = clock_->now();

  geometry_msgs::msg::PoseStamped last_pose = global_plan_[anchor_index];
  for(std::size_t offset = 0; offset <= anchor_index; ++offset){
    const std::size_t i = anchor_index - offset;
    prune_plan->poses.push_back(global_plan_[i]);
    pcl::PointXYZI pt;
    pt.x = global_plan_[i].pose.position.x;
    pt.y = global_plan_[i].pose.position.y;
    pt.z = global_plan_[i].pose.position.z;
    pt.intensity = -1.0;
    pcl_prune_plan->points.push_back(pt);
    if(i < anchor_index){
      backward_distance -= getDistanceBTWPoseStamp(last_pose, global_plan_[i]);
    }
    last_pose = global_plan_[i];
    if(backward_distance < 0.0 || i == 0){
      break;
    }
  }

  std::reverse(prune_plan->poses.begin(), prune_plan->poses.end());

  last_pose = global_plan_[anchor_index];
  for(std::size_t i = anchor_index; i < global_plan_.size(); ++i){
    prune_plan->poses.push_back(global_plan_[i]);
    pcl::PointXYZI pt;
    pt.x = global_plan_[i].pose.position.x;
    pt.y = global_plan_[i].pose.position.y;
    pt.z = global_plan_[i].pose.position.z;
    pt.intensity = (i == 0) ? 0.0 : 1.0;
    pcl_prune_plan->points.push_back(pt);
    if(i > anchor_index){
      forward_distance -= getDistanceBTWPoseStamp(last_pose, global_plan_[i]);
    }
    last_pose = global_plan_[i];
    if(forward_distance < 0.0){
      break;
    }
  }

  for(auto & pose : prune_plan->poses){
    pose.header = prune_plan->header;
  }

  return !prune_plan->poses.empty();
}

bool Local_Planner::tryReuseCachedPrunedPath()
{
  if(!cached_local_pruned_path_valid_){
    return false;
  }

  const double cached_age = (clock_->now() - cached_local_pruned_path_stamp_).seconds();
  if(cached_age > cached_pruned_path_timeout_sec_){
    return false;
  }

  prune_plan_ = cached_local_pruned_path_;
  prune_plan_.header.frame_id = global_frame_;
  prune_plan_.header.stamp = clock_->now();
  for(auto & pose : prune_plan_.poses){
    pose.header = prune_plan_.header;
  }
  pcl_prune_plan_ = cached_pcl_prune_plan_;
  last_prune_used_cache_ = true;
  last_valid_prune_plan_ = clock_->now();
  publishDebugPath(
    prune_plan_,
    pub_local_pruned_path_,
    "local_reference_path",
    route_version_,
    goal_seq_,
    route_source_label_,
    true);
  RCLCPP_WARN_THROTTLE(
    this->get_logger().get_child(name_), *clock_, 2000,
    "reuse cached local pruned path due to transient prune failure, route_version=%zu, goal_seq=%zu, source=%s, local_route_progress_index=%zu, failure_cycles=%zu",
    route_version_,
    goal_seq_,
    route_source_label_.c_str(),
    local_route_progress_index_,
    consecutive_prune_failure_cycles_);
  return true;
}

bool Local_Planner::buildHeadingReferenceFromPoseOrientation(
  const geometry_msgs::msg::PoseStamped & pose,
  tf2::Transform * reference_pose) const
{
  if(reference_pose == nullptr){
    return false;
  }

  const auto & q_msg = pose.pose.orientation;
  const double quat_norm =
    q_msg.x * q_msg.x + q_msg.y * q_msg.y + q_msg.z * q_msg.z + q_msg.w * q_msg.w;
  if(quat_norm < 1e-6){
    return false;
  }

  tf2::Quaternion q;
  tf2::fromMsg(q_msg, q);
  q.normalize();
  reference_pose->setRotation(q);
  reference_pose->setOrigin(tf2::Vector3(
    pose.pose.position.x,
    pose.pose.position.y,
    pose.pose.position.z));
  return true;
}

void Local_Planner::parseCuboid(){
  marker_edge_.header.frame_id = robot_frame_;
  marker_edge_.header.stamp = clock_->now();
  marker_edge_.action = visualization_msgs::msg::Marker::ADD;
  marker_edge_.type = visualization_msgs::msg::Marker::LINE_LIST;
  marker_edge_.pose.orientation.w = 1.0;
  marker_edge_.ns = "edges";
  marker_edge_.id = 3; marker_edge_.scale.x = 0.03;
  marker_edge_.color.r = 0.9; marker_edge_.color.g = 1; marker_edge_.color.b = 0; marker_edge_.color.a = 0.8;
  //@ parse cuboid, currently the cuboid in local planner is just for visualization
  RCLCPP_DEBUG(this->get_logger().get_child(name_), "Start to parse cuboid.");
  std::vector<std::string> cuboid_vertex_queue = {"cuboid.flb", "cuboid.frb", "cuboid.flt", "cuboid.frt", "cuboid.blb", "cuboid.brb", "cuboid.blt", "cuboid.brt"};
  std::map<std::string, std::vector<double>> cuboid_vertex_parameter_map;

  for(auto it=cuboid_vertex_queue.begin(); it!=cuboid_vertex_queue.end();it++){
    std::vector<double> p;
    geometry_msgs::msg::Point pt;
    this->declare_parameter(*it, rclcpp::PARAMETER_DOUBLE_ARRAY);
    rclcpp::Parameter cuboid_param= this->get_parameter(*it);
    p = cuboid_param.as_double_array();
    pt.x = p[0];pt.y = p[1];pt.z = p[2];
    marker_edge_.points.push_back(pt);
    cuboid_vertex_parameter_map[*it] = p;
  }
  RCLCPP_DEBUG(this->get_logger().get_child(name_), "Cuboid vertex are loaded, start to connect edges.");
  std::vector<std::string> cuboid_vertex_connect = {"cuboid.flb", "cuboid.blb", "cuboid.flt", "cuboid.blt", "cuboid.frb", "cuboid.brb", "cuboid.frt", "cuboid.brt",
                                                      "cuboid.flt", "cuboid.flb", "cuboid.frt", "cuboid.frb", "cuboid.blt", "cuboid.blb", "cuboid.brt", "cuboid.brb"};
  for(auto it=cuboid_vertex_connect.begin(); it!=cuboid_vertex_connect.end();it++){
    auto p = cuboid_vertex_parameter_map[*it];
    geometry_msgs::msg::Point pt;
    pt.x = p[0];pt.y = p[1];pt.z = p[2];
    marker_edge_.points.push_back(pt);
  }

  robot_cuboid_vertices_.clear();
  const std::vector<std::string> collision_model_order = {
    "cuboid.blb", "cuboid.brb", "cuboid.blt", "cuboid.flb",
    "cuboid.brt", "cuboid.frt", "cuboid.flt", "cuboid.frb"};
  robot_cuboid_vertices_.reserve(collision_model_order.size());
  for(const auto & name : collision_model_order){
    const auto & p = cuboid_vertex_parameter_map[name];
    pcl::PointXYZ pt;
    pt.x = p[0];
    pt.y = p[1];
    pt.z = p[2];
    robot_cuboid_vertices_.push_back(pt);
  }
  double half_width = 0.0;
  for(const auto & vertex : robot_cuboid_vertices_){
    if(std::isfinite(vertex.y)){
      half_width = std::max(half_width, std::fabs(static_cast<double>(vertex.y)));
    }
  }
  if(half_width > 1e-6){
    robot_half_width_ = half_width;
  }
}

void Local_Planner::cbOdom(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  robot_state_ = *msg;
  // Account measured travel before any readiness/TF/preview early-return so
  // pauses, stop transitions, and failed readiness waits keep the real
  // episode budget. Repeated optimization retries consume no extra distance.
  updateMppiMeasuredTravelFromOdom(*msg);
  if(!updateGlobalPose()){
    got_odom_ = false;
    return;
  }
  got_odom_ = true;
}


double Local_Planner::getShortestAngleFromPose2RobotHeading(tf2::Transform m_pose){

  //@Transform trans_gbl2b_ to tf2; Get baselink to global, so that we later can get base_link2gbl * gbl2lastpose
  tf2::Stamped<tf2::Transform> tf2_trans_gbl2b;
  tf2::fromMsg(trans_gbl2b_, tf2_trans_gbl2b);
  auto tf2_trans_gbl2b_inverse = tf2_trans_gbl2b.inverse();
  //@Get baselink to last pose
  tf2::Transform tf2_baselink2prunelastpose;
  tf2_baselink2prunelastpose.mult(tf2_trans_gbl2b_inverse, m_pose);
  //@Get RPY
  tf2::Matrix3x3 m(tf2_baselink2prunelastpose.getRotation());
  double roll, pitch, yaw;
  m.getRPY(roll, pitch, yaw);
  //@Although the test shows that yaw is already the shortest, we will use shortest_angular_distance anyway.
  yaw = angles::shortest_angular_distance(0.0, yaw);
  
  return yaw;

}

bool Local_Planner::isGoalHeadingAligned(){

  if(global_plan_.empty()){
    return false;
  }

  geometry_msgs::msg::PoseStamped final_pose;
  final_pose = global_plan_.back();

  geometry_msgs::msg::TransformStamped final_pose_ts;
  final_pose_ts.header = final_pose.header;
  final_pose_ts.transform.translation.x = final_pose.pose.position.x;
  final_pose_ts.transform.translation.y = final_pose.pose.position.y;
  final_pose_ts.transform.translation.z = final_pose.pose.position.z;
  final_pose_ts.transform.rotation.x = final_pose.pose.orientation.x;
  final_pose_ts.transform.rotation.y = final_pose.pose.orientation.y;
  final_pose_ts.transform.rotation.z = final_pose.pose.orientation.z;
  final_pose_ts.transform.rotation.w = final_pose.pose.orientation.w;
  tf2::Stamped<tf2::Transform> tf2_trans_gbl2goal;
  tf2::fromMsg(final_pose_ts, tf2_trans_gbl2goal);  

  //@Update the value to critics that allow the robot to turn by shortest angle
  double yaw = getShortestAngleFromPose2RobotHeading(tf2_trans_gbl2goal);
  if(mpc_critics_ros_ && mpc_critics_ros_->getSharedDataPtr()){
    mpc_critics_ros_->getSharedDataPtr()->heading_deviation_ = yaw;
  }
  
  RCLCPP_DEBUG(this->get_logger().get_child(name_), "Heading difference to goal is %.2f", yaw);

  if(fabs(yaw) < yaw_goal_tolerance_)
    return true;
  else
    return false;
}

bool Local_Planner::isGoalReached(){
  if(global_plan_.empty()){
    return false;
  }
  geometry_msgs::msg::PoseStamped final_pose;
  final_pose = global_plan_.back();
  double dx = trans_gbl2b_.transform.translation.x - final_pose.pose.position.x;
  double dy = trans_gbl2b_.transform.translation.y - final_pose.pose.position.y;
  double distance = sqrt(dx*dx + dy*dy);
  if(distance <= xy_goal_tolerance_)
    return true;
  else
    return false;
}

bool Local_Planner::isGoalPositionReached()
{
  return isGoalReached();
}

bool Local_Planner::isGoalHeadingSatisfied()
{
  return isGoalHeadingAligned();
}

void Local_Planner::setRoute(
  const std::vector<geometry_msgs::msg::PoseStamped>& orig_global_plan,
  std::size_t route_version,
  std::size_t goal_seq,
  const std::string & source_label)
{
  if(
    !global_plan_.empty() &&
    route_version_ == route_version &&
    goal_seq_ == goal_seq &&
    route_source_label_ == source_label)
  {
    RCLCPP_DEBUG_THROTTLE(
      this->get_logger().get_child(name_), *clock_, 5000,
      "reuse delivered route in route controller, route_version=%zu, goal_seq=%zu, source=%s, local_route_progress_index=%zu",
      route_version,
      goal_seq,
      source_label.c_str(),
      local_route_progress_index_);
    return;
  }

  publishDebugPath(
    buildPathFromPlan(orig_global_plan),
    pub_route_sent_to_local_,
    "controller_route_reference",
    route_version,
    goal_seq,
    source_label,
    false);

  if(orig_global_plan.size()<3){
    RCLCPP_ERROR(
      this->get_logger().get_child(name_),
      "route has fewer than 3 poses, route_version=%zu, goal_seq=%zu, source=%s",
      route_version,
      goal_seq,
      source_label.c_str());
    return;
  }

  const bool goal_changed = goal_seq_ != goal_seq;
  global_plan_.clear();
  global_plan_ = orig_global_plan;
  route_version_ = route_version;
  goal_seq_ = goal_seq;
  route_source_label_ = source_label;
  resetLocalRouteTrackingState();
  if(goal_changed){
    mppi_ackermann_reorientation_.reset();
  }
  const MppiControl route_measured_speed{
    robot_state_.twist.twist.linear.x,
    robot_state_.twist.twist.angular.z};
  mppi_controller_.resetControlSequence(route_measured_speed);
  mppi_last_command_ = route_measured_speed;

  rebuildGlobalPlanArcLengths();
  RCLCPP_DEBUG(
    this->get_logger().get_child(name_),
    "receive new route reference, route_version=%zu, goal_seq=%zu, source=%s, poses=%zu, local_route_progress_index=%zu",
    route_version_,
    goal_seq_,
    route_source_label_.c_str(),
    global_plan_.size(),
    local_route_progress_index_);
}

void Local_Planner::setPlan(
  const std::vector<geometry_msgs::msg::PoseStamped>& orig_global_plan,
  std::size_t route_version,
  std::size_t goal_seq,
  const std::string & source_label)
{
  setRoute(orig_global_plan, route_version, goal_seq, source_label);
}

double Local_Planner::getDistanceBTWPoseStamp(
  const geometry_msgs::msg::PoseStamped& a,
  const geometry_msgs::msg::PoseStamped& b) const
{

  double dx = a.pose.position.x-b.pose.position.x;
  double dy = a.pose.position.y-b.pose.position.y;
  double dz = a.pose.position.z-b.pose.position.z;
  return sqrt(dx*dx + dy*dy + dz*dz);
}

bool Local_Planner::updateGlobalPose(){
  try
  {
    trans_gbl2b_ = tf2Buffer_->lookupTransform(
        global_frame_, robot_frame_, tf2::TimePointZero);
  }
  catch (tf2::TransformException& e)
  {
    RCLCPP_DEBUG(this->get_logger().get_child(name_), "%s: %s", name_.c_str(), e.what());
    return false;
  }

  if(debug_publish_robot_cuboid_ && pub_robot_cuboid_->get_subscription_count() > 0){
    robot_cuboid_.markers.clear();
    marker_edge_.header.stamp = rclcpp::Time(0);
    robot_cuboid_.markers.push_back(marker_edge_);
    pub_robot_cuboid_->publish(robot_cuboid_);
  }
  return true;
}

geometry_msgs::msg::TransformStamped Local_Planner::getGlobalPose(){
  return trans_gbl2b_;
}

bool Local_Planner::prunePlan(double forward_distance, double backward_distance){

  prune_plan_.poses.clear();
  pcl_prune_plan_.clear();
  prune_plan_.header.frame_id = global_frame_;
  prune_plan_.header.stamp = clock_->now();
  last_prune_used_cache_ = false;

  if(global_plan_.size() < 3){
    ++consecutive_prune_failure_cycles_;
    last_robot_to_route_distance_ = std::numeric_limits<double>::infinity();
    if(tryReuseCachedPrunedPath()){
      return true;
    }
    publishDebugPath(
      prune_plan_,
      pub_local_pruned_path_,
      "local_reference_path",
      route_version_,
      goal_seq_,
      route_source_label_,
      true);
    return false;
  }

  std::size_t anchor_index = local_route_progress_index_;
  double robot_to_route_distance = std::numeric_limits<double>::infinity();
  const bool have_anchor = selectCausalPruneAnchor(&anchor_index, &robot_to_route_distance);
  last_robot_to_route_distance_ = robot_to_route_distance;
  const bool within_route_deviation_tolerance =
    robot_to_route_distance <= causal_prune_max_lateral_distance_;

  if(have_anchor &&
     within_route_deviation_tolerance &&
     buildPrunedPlanAroundIndex(anchor_index, forward_distance, backward_distance, &prune_plan_, &pcl_prune_plan_)){
    local_route_progress_index_ = std::max(local_route_progress_index_, anchor_index);
    consecutive_prune_failure_cycles_ = 0;
    cached_local_pruned_path_valid_ = true;
    cached_local_pruned_path_ = prune_plan_;
    cached_local_pruned_path_stamp_ = clock_->now();
    cached_pcl_prune_plan_ = pcl_prune_plan_;
    last_valid_prune_plan_ = clock_->now();
  }
  else{
    ++consecutive_prune_failure_cycles_;
    if(tryReuseCachedPrunedPath()){
      return true;
    }
    if(have_anchor && !within_route_deviation_tolerance){
      RCLCPP_WARN_THROTTLE(
        this->get_logger().get_child(name_), *clock_, 2000,
        "local route reference rejected because robot is off route, route_version=%zu, goal_seq=%zu, source=%s, local_route_progress_index=%zu, anchor_index=%zu, robot_to_route_distance=%.2f, tolerance=%.2f, failure_cycles=%zu",
        route_version_,
        goal_seq_,
        route_source_label_.c_str(),
        local_route_progress_index_,
        anchor_index,
        last_robot_to_route_distance_,
        causal_prune_max_lateral_distance_,
        consecutive_prune_failure_cycles_);
    }
    RCLCPP_WARN_THROTTLE(
      this->get_logger().get_child(name_), *clock_, 2000,
      "transient prune failure, not treating as deviation yet, route_version=%zu, goal_seq=%zu, source=%s, local_route_progress_index=%zu, failure_cycles=%zu, robot_to_route_distance=%.2f",
      route_version_,
      goal_seq_,
      route_source_label_.c_str(),
      local_route_progress_index_,
      consecutive_prune_failure_cycles_,
      last_robot_to_route_distance_);
    publishDebugPath(
      prune_plan_,
      pub_local_pruned_path_,
      "local_reference_path",
      route_version_,
      goal_seq_,
      route_source_label_,
      true);
    return false;
  }

  if(debug_publish_prune_plan_ && pub_prune_plan_->get_subscription_count() > 0){
    pub_prune_plan_->publish(prune_plan_);
  }
  publishDebugPath(
    prune_plan_,
    pub_local_pruned_path_,
    "local_reference_path",
    route_version_,
    goal_seq_,
    route_source_label_,
    true);
  return true;
}

void Local_Planner::getBestTrajectory(std::string traj_gen_name, base_trajectory::Trajectory& best_traj){

  //@ in case we have collision
  best_traj.cost_ = -1;

  double minimum_cost = 9999999;
  const bool publish_accepted_trajectory =
    debug_publish_accepted_trajectory_ &&
    pub_accepted_trajectory_pose_array_->get_subscription_count() > 0;
  const bool publish_best_trajectory =
    debug_publish_best_trajectory_ &&
    pub_best_trajectory_pose_->get_subscription_count() > 0;
  geometry_msgs::msg::PoseArray accepted_pose_arr;

  for(auto traj_it=trajectories_->begin();traj_it!=trajectories_->end();traj_it++){

    mpc_critics_ros_->scoreTrajectory(traj_gen_name, (*traj_it));

    if((*traj_it).cost_>=0){
      constexpr double kCostTieEpsilon = 1e-6;
      bool strictly_better = (*traj_it).cost_ + kCostTieEpsilon < minimum_cost;
      bool cost_tie = std::fabs((*traj_it).cost_ - minimum_cost) <= kCostTieEpsilon;
      bool straighter_tie_break =
        best_traj.cost_ >= 0 &&
        std::fabs((*traj_it).thetav_) + kCostTieEpsilon < std::fabs(best_traj.thetav_);
      bool faster_tie_break =
        best_traj.cost_ >= 0 &&
        std::fabs(std::fabs((*traj_it).thetav_) - std::fabs(best_traj.thetav_)) <= kCostTieEpsilon &&
        (*traj_it).xv_ > best_traj.xv_ + kCostTieEpsilon;

      // Trajectory samples are iterated from negative yaw rate to positive yaw
      // rate. Using <= here makes equal-cost ties drift toward the last sample,
      // which biases the robot to the left. Prefer straighter, then faster
      // trajectories when the critic score is effectively tied.
      if(strictly_better || (cost_tie && (straighter_tie_break || faster_tie_break))){
        best_traj = (*traj_it);
        minimum_cost = (*traj_it).cost_;
      }
    }

    if(publish_accepted_trajectory && (*traj_it).cost_>=0){
      trajectory2posearray_cuboids((*traj_it), accepted_pose_arr);
    }

  }

  if(best_traj.cost_ < 0 && !trajectories_->empty()){
    size_t rejected_collision = 0;
    size_t rejected_pure_pursuit = 0;
    size_t rejected_toward_global_plan = 0;
    size_t rejected_other = 0;

    for(const auto& traj : *trajectories_){
      if(traj.cost_ == -1.0){
        rejected_collision++;
      }
      else if(traj.cost_ == -4.0){
        rejected_pure_pursuit++;
      }
      else if(traj.cost_ == -12.0){
        rejected_toward_global_plan++;
      }
      else if(traj.cost_ < 0.0){
        rejected_other++;
      }
    }

    RCLCPP_WARN_THROTTLE(this->get_logger().get_child(name_), *clock_, 2000,
      "Trajectory rejection summary: collision=%zu, pure_pursuit=%zu, toward_global_plan=%zu, other=%zu, total=%zu",
      rejected_collision, rejected_pure_pursuit, rejected_toward_global_plan, rejected_other, trajectories_->size());
  }

  if(publish_accepted_trajectory){
    accepted_pose_arr.header.frame_id = global_frame_;
    accepted_pose_arr.header.stamp = clock_->now();
    pub_accepted_trajectory_pose_array_->publish(accepted_pose_arr);
  }

  if(publish_best_trajectory){
    geometry_msgs::msg::PoseArray best_pose_arr;
    trajectory2posearray_cuboids(best_traj, best_pose_arr);
    best_pose_arr.header.frame_id = global_frame_;
    best_pose_arr.header.stamp = clock_->now();
    pub_best_trajectory_pose_->publish(best_pose_arr);
  }

  nav_msgs::msg::Path best_trajectory_path;
  if(best_traj.cost_ >= 0){
    best_trajectory_path = buildPathFromTrajectory(best_traj);
  }
  else{
    best_trajectory_path.header.frame_id = global_frame_;
    best_trajectory_path.header.stamp = clock_->now();
  }
  publishDebugPath(
    best_trajectory_path,
    pub_best_trajectory_path_,
    "best_control_trajectory",
    route_version_,
    goal_seq_,
    route_source_label_,
    true);

}

dddmr_sys_core::PlannerState Local_Planner::computeVelocityCommand(std::string traj_gen_name, base_trajectory::Trajectory& best_traj){
  ControllerContext context;
  const auto context_state = prepareControllerContext(&context);
  if(context_state != dddmr_sys_core::TRAJECTORY_FOUND){
    return context_state;
  }

  //Do not create a function to set the parameters unless a nice structure is found
  //Below assignment of variables is useful when migrate to ROS2
  trajectory_generators_ros_->getSharedDataPtr()->robot_pose_ = trans_gbl2b_;
  trajectory_generators_ros_->getSharedDataPtr()->robot_state_ = robot_state_;
  trajectory_generators_ros_->getSharedDataPtr()->prune_plan_ = prune_plan_;
  //@ change max speed from perception shared data framework
  trajectory_generators_ros_->getSharedDataPtr()->current_allowed_max_linear_speed_ 
                  = context.current_allowed_max_linear_speed;

  trajectory_generators_ros_->initializeTheories_wi_Shared_data();

  const bool publish_all_trajectories =
    debug_publish_all_trajectories_ &&
    pub_trajectory_pose_array_->get_subscription_count() > 0;
  geometry_msgs::msg::PoseArray pose_arr;

  trajectories_ = std::make_shared<std::vector<base_trajectory::Trajectory>>();

  #ifdef HAVE_SYS_TIME_H
  struct timeval start, end;
  double start_t, end_t, t_diff;
  gettimeofday(&start, NULL);
  #endif

  //@ We queue all trajectories in trajectories_, then score them one by one in getBestTrajectory()
  while(trajectory_generators_ros_->hasMoreTrajectories(traj_gen_name)){
    base_trajectory::Trajectory a_traj;
    if(trajectory_generators_ros_->nextTrajectory(traj_gen_name, a_traj)){
      //@ collected all trajectories here, for later scoring
      trajectories_->push_back(a_traj);
      if(publish_all_trajectories){
        trajectory2posearray_cuboids(a_traj, pose_arr);
      }
    }

  }

  #ifdef HAVE_SYS_TIME_H
  gettimeofday(&end, NULL);
  start_t = start.tv_sec + double(start.tv_usec) / 1e6;
  end_t = end.tv_sec + double(end.tv_usec) / 1e6;
  t_diff = end_t - start_t;
  RCLCPP_DEBUG(this->get_logger(), "Trajectory generation time: %.9f", t_diff);
  #endif

  if(publish_all_trajectories){
    pose_arr.header.frame_id = global_frame_;
    pose_arr.header.stamp = clock_->now();
    pub_trajectory_pose_array_->publish(pose_arr);
  }

  
  

  //@Update data for critics
  {
    std::unique_lock<mpc_critics::StackedScoringModel::model_mutex_t> critics_lock(
      *(mpc_critics_ros_->getStackedScoringModelPtr()->getMutex()));
    updateCriticSharedData(
      context.aggregate_observation,
      context.aggregate_observation_kdtree);
    getBestTrajectory(traj_gen_name, best_traj);
  }

  auto t_diff = clock_->now() - control_loop_time_;
  RCLCPP_DEBUG(this->get_logger().get_child(name_), "Full control cycle time: %.9f", t_diff.seconds());

  // if(t_diff.seconds() > 1./controller_frequency_){
  //   RCLCPP_WARN(this->get_logger().get_child(name_), "Local planner control time exceed expect time: %.2f but is %.2f", 1./controller_frequency_, t_diff.seconds());
  // }
  
  const auto opinion_state = evaluatePerceptionOpinions(context.opinions);
  if(opinion_state != dddmr_sys_core::TRAJECTORY_FOUND){
    return opinion_state;
  }

  if(best_traj.cost_<0){
    RCLCPP_WARN_THROTTLE(this->get_logger().get_child(name_), *clock_, 5000, "All trajectories are rejected by critics.");
    return dddmr_sys_core::ALL_TRAJECTORIES_FAIL;
  }
  return dddmr_sys_core::TRAJECTORY_FOUND;
}

dddmr_sys_core::PlannerState Local_Planner::computeRppControlCommand(
  const std::string & controller_name,
  geometry_msgs::msg::Twist * cmd_vel)
{
  ControllerContext context;
  const auto context_state = prepareControllerContext(&context);
  if(context_state != dddmr_sys_core::TRAJECTORY_FOUND){
    return context_state;
  }

  const bool goal_alignment_mode = isGoalReached();
  const double distance_to_goal = getDistanceToGoal();
  double linear_speed_cap = rpp_nominal_linear_speed_;
  if(context.current_allowed_max_linear_speed > 0.0){
    linear_speed_cap = std::min(linear_speed_cap, context.current_allowed_max_linear_speed);
  }

  if(goal_alignment_mode){
    linear_speed_cap = std::min(linear_speed_cap, rpp_alignment_linear_speed_);
  }
  else if(distance_to_goal < rpp_goal_slowdown_distance_ && rpp_goal_slowdown_distance_ > 1e-3){
    const double ratio = std::max(0.0, std::min(1.0, distance_to_goal / rpp_goal_slowdown_distance_));
    const double slowdown_floor = std::min(rpp_min_linear_speed_, linear_speed_cap);
    linear_speed_cap = slowdown_floor + (linear_speed_cap - slowdown_floor) * ratio;
  }

  if(linear_speed_cap <= 1e-3){
    RCLCPP_WARN_THROTTLE(
      this->get_logger().get_child(name_), *clock_, 2000,
      "RPP trigger: state=ALL_TRAJECTORIES_FAIL, action=stop_wait, reason=speed_cap_zero, controller=%s, route_version=%zu, goal_seq=%zu, source=%s, distance_to_goal=%.2f, allowed_max_speed=%.2f",
      controller_name.c_str(),
      route_version_,
      goal_seq_,
      route_source_label_.c_str(),
      distance_to_goal,
      context.current_allowed_max_linear_speed);
    return dddmr_sys_core::ALL_TRAJECTORIES_FAIL;
  }

  const double max_curvature = getMaxAckermannCurvature();
  double curvature = 0.0;
  if(goal_alignment_mode){
    tf2::Transform reference_pose;
    if(!buildGoalAlignmentReference(&reference_pose)){
      RCLCPP_WARN_THROTTLE(
        this->get_logger().get_child(name_), *clock_, 2000,
        "RPP trigger: state=ALL_TRAJECTORIES_FAIL, action=stop_wait, reason=goal_alignment_reference_unavailable, controller=%s, route_version=%zu, goal_seq=%zu, source=%s, distance_to_goal=%.2f",
        controller_name.c_str(),
        route_version_,
        goal_seq_,
        route_source_label_.c_str(),
        distance_to_goal);
      return dddmr_sys_core::ALL_TRAJECTORIES_FAIL;
    }

    const double heading_error = getShortestAngleFromPose2RobotHeading(reference_pose);
    curvature =
      2.0 * std::sin(heading_error) / std::max(0.05, rpp_alignment_lookahead_distance_);
  }
  else{
    double lookahead_distance = std::max(0.05, rpp_lookahead_dist_);
    if(rpp_use_velocity_scaled_lookahead_dist_){
      const double current_speed = std::fabs(robot_state_.twist.twist.linear.x);
      lookahead_distance = std::max(
        rpp_min_lookahead_distance_,
        current_speed * rpp_lookahead_time_);
      lookahead_distance = std::min(lookahead_distance, rpp_max_lookahead_distance_);
    }

    geometry_msgs::msg::PoseStamped lookahead_pose;
    if(!selectLookaheadPose(lookahead_distance, &lookahead_pose)){
      RCLCPP_WARN_THROTTLE(
        this->get_logger().get_child(name_), *clock_, 2000,
        "RPP trigger: state=ALL_TRAJECTORIES_FAIL, action=stop_wait, reason=lookahead_target_unavailable, controller=%s, route_version=%zu, goal_seq=%zu, source=%s, lookahead_distance=%.2f, velocity_scaled=%d",
        controller_name.c_str(),
        route_version_,
        goal_seq_,
        route_source_label_.c_str(),
        lookahead_distance,
        rpp_use_velocity_scaled_lookahead_dist_ ? 1 : 0);
      return dddmr_sys_core::ALL_TRAJECTORIES_FAIL;
    }

    const double robot_yaw = getRobotYaw();
    const double dx = lookahead_pose.pose.position.x - trans_gbl2b_.transform.translation.x;
    const double dy = lookahead_pose.pose.position.y - trans_gbl2b_.transform.translation.y;
    const double x_local = std::cos(robot_yaw) * dx + std::sin(robot_yaw) * dy;
    const double y_local = -std::sin(robot_yaw) * dx + std::cos(robot_yaw) * dy;
    const double distance_sq = x_local * x_local + y_local * y_local;

    if(distance_sq < 1e-6){
      RCLCPP_WARN_THROTTLE(
        this->get_logger().get_child(name_), *clock_, 2000,
        "RPP trigger: state=ALL_TRAJECTORIES_FAIL, action=stop_wait, reason=lookahead_target_too_close, controller=%s, route_version=%zu, goal_seq=%zu, source=%s, lookahead_distance=%.2f, x_local=%.3f, y_local=%.3f",
        controller_name.c_str(),
        route_version_,
        goal_seq_,
        route_source_label_.c_str(),
        lookahead_distance,
        x_local,
        y_local);
      return dddmr_sys_core::ALL_TRAJECTORIES_FAIL;
    }

    curvature = (2.0 * y_local) / distance_sq;
  }

  curvature = std::max(-max_curvature, std::min(max_curvature, curvature));
  const double min_linear_speed =
    std::min(goal_alignment_mode ? rpp_alignment_linear_speed_ : rpp_min_linear_speed_, linear_speed_cap);

  double linear_velocity = linear_speed_cap;
  if(std::fabs(curvature) > 1e-6 && rpp_max_lateral_accel_ > 0.0){
    linear_velocity = std::min(
      linear_velocity,
      std::sqrt(rpp_max_lateral_accel_ / std::fabs(curvature)));
  }
  if(std::fabs(curvature) > 1e-6 && rpp_max_angular_velocity_ > 0.0){
    linear_velocity = std::min(
      linear_velocity,
      rpp_max_angular_velocity_ / std::fabs(curvature));
  }

  linear_velocity = std::max(min_linear_speed, std::min(linear_velocity, linear_speed_cap));
  const double angular_velocity =
    std::max(-rpp_max_angular_velocity_,
      std::min(rpp_max_angular_velocity_, linear_velocity * curvature));
  auto predicted_traj = buildPredictedTrajectory(linear_velocity, angular_velocity);
  if(isRppTrajectoryInCollision(
      predicted_traj,
      context.aggregate_observation,
      context.aggregate_observation_kdtree))
  {
    predicted_traj.cost_ = -1.0;
  }

  publishDebugPath(
    buildPathFromTrajectory(predicted_traj),
    pub_best_trajectory_path_,
    "best_control_trajectory",
    route_version_,
    goal_seq_,
    route_source_label_,
    true);

  if(debug_publish_best_trajectory_ && pub_best_trajectory_pose_->get_subscription_count() > 0){
    geometry_msgs::msg::PoseArray best_pose_arr;
    trajectory2posearray_cuboids(predicted_traj, best_pose_arr);
    best_pose_arr.header.frame_id = global_frame_;
    best_pose_arr.header.stamp = clock_->now();
    pub_best_trajectory_pose_->publish(best_pose_arr);
  }

  const auto opinion_state = evaluatePerceptionOpinions(context.opinions);
  if(opinion_state != dddmr_sys_core::TRAJECTORY_FOUND){
    return opinion_state;
  }

  if(predicted_traj.cost_ < 0.0){
    const bool is_collision = std::fabs(predicted_traj.cost_ + 1.0) < 1e-6;
    RCLCPP_WARN_THROTTLE(
      this->get_logger().get_child(name_), *clock_, 2000,
      "RPP trigger: state=%s, action=%s, reason=%s, controller=%s, route_version=%zu, goal_seq=%zu, source=%s, cost=%.2f, linear_velocity=%.2f, angular_velocity=%.3f, curvature=%.3f, prediction_horizon=%.2f",
      is_collision ? "PATH_BLOCKED_REPLANNING" : "ALL_TRAJECTORIES_FAIL",
      is_collision ? "route_replan" : "stop_wait",
      is_collision ? "rpp_collision" : "rpp_rejected",
      controller_name.c_str(),
      route_version_,
      goal_seq_,
      route_source_label_.c_str(),
      predicted_traj.cost_,
      linear_velocity,
      angular_velocity,
      curvature,
      rpp_prediction_horizon_sec_);

    if(is_collision){
      return dddmr_sys_core::PATH_BLOCKED_REPLANNING;
    }

    return dddmr_sys_core::ALL_TRAJECTORIES_FAIL;
  }

  if(cmd_vel != nullptr){
    cmd_vel->linear.x = linear_velocity;
    cmd_vel->linear.y = 0.0;
    cmd_vel->linear.z = 0.0;
    cmd_vel->angular.x = 0.0;
    cmd_vel->angular.y = 0.0;
    cmd_vel->angular.z = angular_velocity;
  }

  return dddmr_sys_core::TRAJECTORY_FOUND;
}

dddmr_sys_core::PlannerState Local_Planner::computeMppiControlCommand(
  const std::string & controller_name,
  geometry_msgs::msg::Twist * cmd_vel)
{
  const auto mppi_cycle_start = std::chrono::steady_clock::now();
  if(applyCoopSafetyScale()){
    if(cmd_vel != nullptr){
      *cmd_vel = geometry_msgs::msg::Twist{};
    }
    RCLCPP_WARN_THROTTLE(get_logger(), *clock_, 2000, "Cooperative safety stop requested");
    return dddmr_sys_core::PERCEPTION_MALFUNCTION;
  }
  // Fail closed: an invalid environment selector must never silently continue
  // with the legacy point cloud backend.
  if(!mppi_environment_backend_error_.empty()){
    RCLCPP_ERROR_THROTTLE(
      this->get_logger().get_child(name_), *clock_, 2000,
      "MPPI environment backend selector is invalid, stopping: %s",
      mppi_environment_backend_error_.c_str());
    if(cmd_vel != nullptr){
      cmd_vel->linear.x = 0.0;
      cmd_vel->linear.y = 0.0;
      cmd_vel->linear.z = 0.0;
      cmd_vel->angular.x = 0.0;
      cmd_vel->angular.y = 0.0;
      cmd_vel->angular.z = 0.0;
    }
    return dddmr_sys_core::ALL_TRAJECTORIES_FAIL;
  }
  if(mppi_environment_backend_ == MppiEnvironmentBackend::kTiltedPlane2D &&
     !mppi_tilted_plane_init_error_.empty())
  {
    RCLCPP_ERROR_THROTTLE(
      this->get_logger().get_child(name_), *clock_, 2000,
      "MPPI tilted-plane backend is not initialized, stopping: %s",
      mppi_tilted_plane_init_error_.c_str());
    if(cmd_vel != nullptr){
      cmd_vel->linear.x = 0.0;
      cmd_vel->linear.y = 0.0;
      cmd_vel->linear.z = 0.0;
      cmd_vel->angular.x = 0.0;
      cmd_vel->angular.y = 0.0;
      cmd_vel->angular.z = 0.0;
    }
    return dddmr_sys_core::ALL_TRAJECTORIES_FAIL;
  }
  if(mppi_environment_backend_ == MppiEnvironmentBackend::kGpuLocalGrid &&
     !mppi_gpu_local_grid_init_error_.empty())
  {
    RCLCPP_ERROR_THROTTLE(
      this->get_logger().get_child(name_), *clock_, 2000,
      "MPPI gpu_local_grid backend is not initialized, stopping: %s",
      mppi_gpu_local_grid_init_error_.c_str());
    if(cmd_vel != nullptr){
      cmd_vel->linear.x = 0.0;
      cmd_vel->linear.y = 0.0;
      cmd_vel->linear.z = 0.0;
      cmd_vel->angular.x = 0.0;
      cmd_vel->angular.y = 0.0;
      cmd_vel->angular.z = 0.0;
    }
    return dddmr_sys_core::ALL_TRAJECTORIES_FAIL;
  }

  ControllerContext context;
  const auto context_state = prepareControllerContext(&context);
  if(context_state != dddmr_sys_core::TRAJECTORY_FOUND){
    return context_state;
  }

  // Forward speed cap for this cycle: the external allowed speed combined with
  // the linear goal-approach slowdown.
  const double mppi_cycle_speed_cap =
    mppiSpeedCap(context.current_allowed_max_linear_speed);

  if(mppi_use_perception_blocked_preemption_){
    const auto opinion_state = evaluatePerceptionOpinions(context.opinions);
    if(opinion_state != dddmr_sys_core::TRAJECTORY_FOUND){
      return opinion_state;
    }
  }
  else{
    for(const auto & opinion : context.opinions){
      if(opinion == perception_3d::PATH_BLOCKED_WAIT ||
         opinion == perception_3d::PATH_BLOCKED_REPLANNING)
      {
        RCLCPP_DEBUG_THROTTLE(
          this->get_logger().get_child(name_), *clock_, 2000,
          "MPPI debug: ignoring perception blocked opinion and deferring obstacle handling to MPPI critics, controller=%s, route_version=%zu, goal_seq=%zu, source=%s",
          controller_name.c_str(),
          route_version_,
          goal_seq_,
          route_source_label_.c_str());
        break;
      }
    }
  }

  if(context.current_allowed_max_linear_speed > 0.0 &&
     context.current_allowed_max_linear_speed < mppi_controller_.config().vx_min)
  {
    RCLCPP_WARN_THROTTLE(
      this->get_logger().get_child(name_), *clock_, 2000,
      "MPPI trigger: state=ALL_TRAJECTORIES_FAIL, action=stop_wait, reason=speed_cap_below_minimum, controller=%s, route_version=%zu, goal_seq=%zu, source=%s, allowed_max_speed=%.2f, vx_min=%.2f",
      controller_name.c_str(),
      route_version_,
      goal_seq_,
      route_source_label_.c_str(),
      context.current_allowed_max_linear_speed,
      mppi_controller_.config().vx_min);
    return dddmr_sys_core::ALL_TRAJECTORIES_FAIL;
  }

  MppiControl measured_speed;
  measured_speed.vx = robot_state_.twist.twist.linear.x;
  measured_speed.wz = robot_state_.twist.twist.angular.z;

  // One immutable plane cycle: frozen map<-base_link, height-filtered and
  // flattened obstacle grid, planar reference and planar body envelope. Every
  // candidate, retry, final check and published pose below shares it. Built
  // only after the early-stop checks, so a cycle that will stop does not pay
  // for the grid.
  MppiPlanarScene planar_scene;
  const MppiPlanarScene * planar = nullptr;
  // Scene composition (frozen transform, height filtering, grid build and
  // planar reference) is host work outside scoring_ms; -1 in legacy mode.
  double mppi_plane_build_ms = -1.0;
  if(mppi_environment_backend_ == MppiEnvironmentBackend::kTiltedPlane2D ||
     mppi_environment_backend_ == MppiEnvironmentBackend::kGpuLocalGrid)
  {
    const auto stop_plane_cycle = [&](
      dddmr_sys_core::PlannerState state, const std::string & reason) {
        if(mppi_directed_retreat_.active()){
          invalidateMppiDirectedRetreat();
        }
        mppi_ackermann_reorientation_.reset();
        mppi_controller_.resetControlSequence(measured_speed);
        mppi_last_command_ = measured_speed;
        if(cmd_vel != nullptr){
          cmd_vel->linear.x = 0.0;
          cmd_vel->linear.y = 0.0;
          cmd_vel->linear.z = 0.0;
          cmd_vel->angular.x = 0.0;
          cmd_vel->angular.y = 0.0;
          cmd_vel->angular.z = 0.0;
        }
        RCLCPP_ERROR_THROTTLE(
          this->get_logger().get_child(name_), *clock_, 2000,
          "MPPI %s cycle rejected, stopping: %s",
          toString(mppi_environment_backend_), reason.c_str());
        return state;
      };
    std::string plane_reason;
    const auto plane_build_start = std::chrono::steady_clock::now();
    auto scene_state = dddmr_sys_core::TRAJECTORY_FOUND;
    if(mppi_environment_backend_ == MppiEnvironmentBackend::kGpuLocalGrid){
      scene_state = composeMppiGpuLocalGridScene(&planar_scene, &plane_reason);
    }
    else if(!composeMppiTiltedPlaneScene(context, &planar_scene, &plane_reason)){
      scene_state = dddmr_sys_core::ALL_TRAJECTORIES_FAIL;
    }
    if(scene_state != dddmr_sys_core::TRAJECTORY_FOUND){
      return stop_plane_cycle(scene_state, plane_reason);
    }
    mppi_plane_build_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - plane_build_start).count();
    planar = &planar_scene;
  }

  const auto mppi_scoring_start = std::chrono::steady_clock::now();
  const auto & mppi_config = mppi_controller_.config();
  const auto bypass_target = planar != nullptr ?
    makeMppiPlanarBypassProgressTarget(*planar) : MppiPlanarBypassProgressTarget{};
  const auto & critic_config = mppi_critic_manager_.config();
  const double goal_approach_weight = critic_config.goal.cost_weight;
  const double goal_approach_range = xy_goal_tolerance_ + 0.35;
  Eigen::Vector2d goal_offset_map_xy = Eigen::Vector2d::Zero();
  double goal_approach_distance = -1.0;
  bool goal_approach_active = false;
  if(planar != nullptr && !global_plan_.empty()){
    const auto & goal = global_plan_.back();
    goal_offset_map_xy = Eigen::Vector2d(goal.pose.position.x, goal.pose.position.y) -
      planar->frame.planner_to_base.translation().head<2>();
    goal_approach_distance = goal_offset_map_xy.norm();
    // Only apply the arrival cost on the final, unobstructed route section.
    // The cropped path can contain points behind the vehicle.
    goal_approach_active = goal_approach_distance > xy_goal_tolerance_ &&
      goal_approach_distance <= goal_approach_range && planar->blocked_path_points == 0 &&
      !prune_plan_.poses.empty() && getDistanceBTWPoseStamp(prune_plan_.poses.back(), goal) < 1e-6 &&
      getGlobalPlanArcDistance(local_route_progress_index_, global_plan_.size() - 1) <=
      goal_approach_range + 0.15 && std::isfinite(goal_approach_weight) &&
      goal_approach_weight > 0.0 && std::find(
        critic_config.critics.begin(), critic_config.critics.end(), "GoalCritic") !=
      critic_config.critics.end();
  }
  const auto bypass_progress = [&](const MppiScoredTrajectory & trajectory, MppiBypassSide side) {
      const std::size_t command_index =
        mppi_config.shift_control_sequence && trajectory.controls.size() > 1 ? 1 : 0;
      return evaluateMppiPlanarBypassProgress(
        bypass_target, trajectory, side, std::max(0.02, mppi_config.model_dt), command_index);
    };
  // Tilted-plane mode never builds a PCL snapshot: the frozen 2-D grid is the
  // only obstacle representation. Every planar branch below is snapshot-free,
  // so the legacy object stays empty instead of aliasing an unrelated cloud.
  MppiObstacleSnapshot obstacle_snapshot;
  if(planar == nullptr){
    obstacle_snapshot = makeMppiObstacleSnapshot(context.aggregate_observation, false);
  }

  // Deterministic Ackermann rear-path reorientation (3-point turn priority,
  // forward U-turn fallback). Runs when the local route is behind the vehicle
  // so short-horizon MPPI symmetry cancellation and vx~0 dead-zones cannot
  // trap the vehicle in slow creeping.
  if(mppi_config.motion_model == MppiMotionModel::Ackermann &&
     !mppi_directed_retreat_.active())
  {
    double reorient_heading_err = 0.0;
    if(computeReorientationHeadingError(&reorient_heading_err)){
      MppiAckermannReorientationInput reorient_input;
      reorient_input.now_sec = clock_->now().seconds();
      reorient_input.route_version = route_version_;
      reorient_input.goal_seq = goal_seq_;
      reorient_input.robot_x = trans_gbl2b_.transform.translation.x;
      reorient_input.robot_y = trans_gbl2b_.transform.translation.y;
      reorient_input.robot_yaw = getRobotYaw();
      reorient_input.measured_speed = measured_speed;
      reorient_input.target_heading_error = reorient_heading_err;
      reorient_input.distance_to_goal = getDistanceToGoal();
      reorient_input.goal_tolerance = xy_goal_tolerance_;
      reorient_input.runtime_speed_limit =
        context.current_allowed_max_linear_speed > 0.0 ?
        std::min(context.current_allowed_max_linear_speed, mppi_config.vx_max * coop_speed_scale_) :
        mppi_config.vx_max * coop_speed_scale_;
      reorient_input.mppi_config = mppi_config;
      const double check_inflation = std::max(
        0.5, mppi_critic_manager_.config().obstacles.inflation_radius);
      std::vector<int> reorient_legacy_obstacle_ids;
      reorient_input.pose_clearance_checker =
        [&](const double local_x, const double local_y, const double local_yaw) -> double {
          if(planar != nullptr){
            const auto query = queryMppiPlanarObstacleGrid(
              planar->grid, planar->body, local_x, local_y, local_yaw, check_inflation);
            if(!query.evaluated || query.in_collision){
              return -1.0;
            }
            return query.clearance;
          }
          const double cy = std::cos(reorient_input.robot_yaw);
          const double sy = std::sin(reorient_input.robot_yaw);
          geometry_msgs::msg::PoseStamped pose;
          pose.pose.position.x = reorient_input.robot_x + cy * local_x - sy * local_y;
          pose.pose.position.y = reorient_input.robot_y + sy * local_x + cy * local_y;
          pose.pose.position.z = trans_gbl2b_.transform.translation.z;
          tf2::Quaternion q;
          q.setRPY(0.0, 0.0, reorient_input.robot_yaw + local_yaw);
          pose.pose.orientation = tf2::toMsg(q);
          const auto col = evaluateMppiObstacleCollisionForCuboid(
            transformRobotCuboid(pose), obstacle_snapshot, &reorient_legacy_obstacle_ids);
          if(!col.evaluated || col.in_collision){
            return -1.0;
          }
          return std::numeric_limits<double>::infinity();
        };

      const auto reorient_result = mppi_ackermann_reorientation_.update(reorient_input);
      if(reorient_result.just_exited){
        RCLCPP_INFO(
          this->get_logger().get_child(name_),
          "MPPI Ackermann reorientation exited: reason=%s, heading_err=%.1f deg, measured_vx=%.2f",
          reorient_result.reason.c_str(),
          reorient_heading_err * 180.0 / M_PI,
          measured_speed.vx);
        mppi_controller_.resetControlSequence(
          MppiControl{
            std::max(mppi_config.vx_min, measured_speed.vx),
            measured_speed.wz});
      }
      if(reorient_result.active && reorient_result.has_valid_control){
        RCLCPP_INFO_THROTTLE(
          this->get_logger().get_child(name_), *clock_, 1000,
          "MPPI Ackermann reorientation active: mode=%s, phase=%s, turn_sign=%+d, heading_err=%.1f deg, cmd_vx=%.2f, cmd_wz=%.2f, reason=%s",
          reorient_result.three_point_mode ? "3point" : "uturn",
          reorient_result.phase_name.c_str(),
          reorient_result.turn_sign,
          reorient_heading_err * 180.0 / M_PI,
          reorient_result.command.vx,
          reorient_result.command.wz,
          reorient_result.reason.c_str());
        mppi_last_command_ = reorient_result.command;
        if(cmd_vel != nullptr){
          cmd_vel->linear.x = reorient_result.command.vx;
          cmd_vel->linear.y = 0.0;
          cmd_vel->linear.z = 0.0;
          cmd_vel->angular.x = 0.0;
          cmd_vel->angular.y = 0.0;
          cmd_vel->angular.z = reorient_result.command.wz;
        }
        if(!reorient_result.predicted_sequence.empty()){
          auto best_traj = buildPredictedTrajectoryFromMppiControls(
            reorient_result.predicted_sequence, planar);
          publishDebugPath(
            buildPathFromTrajectory(best_traj),
            pub_best_trajectory_path_,
            "mppi_ackermann_reorientation",
            route_version_,
            goal_seq_,
            route_source_label_,
            true);
        }
        return dddmr_sys_core::TRAJECTORY_FOUND;
      }
    }
  }
  // Tilted-plane mode has no snapshot; report the height-filtered count that
  // actually entered the grid, plus the grid's own point_count.
  const std::size_t mppi_obstacle_points = planar != nullptr ?
    planar_scene.filtered_obstacle_points :
    (obstacle_snapshot.cloud ? obstacle_snapshot.cloud->points.size() : 0u);
  const std::size_t mppi_planar_grid_points =
    planar != nullptr ? planar_scene.grid.point_count : 0u;
  std::size_t mppi_scored_trajectories = 0;
  std::size_t mppi_scored_points = 0;
  std::size_t mppi_finite_clearance_points = 0;
  std::size_t mppi_collision_trajectories = 0;
  std::size_t mppi_collision_node_checks = planar_scene.path_query_counts.collision_cell_checks;
  std::size_t mppi_collision_candidate_checks = planar_scene.path_query_counts.collision_point_checks;
  std::size_t mppi_clearance_node_checks = planar_scene.path_query_counts.clearance_cell_checks;
  std::size_t mppi_clearance_candidate_checks = planar_scene.path_query_counts.clearance_point_checks;
  std::size_t mppi_valid_scores = 0;
  bool mppi_critic_fail_flag = false;
  double mppi_min_clearance = std::numeric_limits<double>::infinity();
  double mppi_path_occupancy_ratio = 0.0;
  std::size_t mppi_blocked_path_points = 0;
  double mppi_robot_path_offset = 0.0;
  bool mppi_robot_path_offset_valid = false;
  MppiLateralOccupancyProfile mppi_lateral_profile;
  bool planar_lateral_profile_ready = false;
  MppiBypassSide mppi_preferred_bypass_side = MppiBypassSide::Neutral;
  double mppi_left_detour = 0.0;
  double mppi_right_detour = 0.0;
  bool mppi_detour_valid = false;

  // Instrumentation for decision reach. These are measurements, not controls:
  // lookahead_m is the along-track distance the batch actually predicts,
  // end_lat/end_along bound the spread of collision-free trajectory endpoints,
  // and clear_* quantify how much of the obstacle field can influence cost.
  double mppi_lookahead_m = 0.0;
  std::size_t mppi_clear_capped_points = 0;
  std::size_t mppi_clear_evaluated_points = 0;
  double mppi_clear_sum = 0.0;
  double mppi_end_lateral_min = std::numeric_limits<double>::infinity();
  double mppi_end_lateral_max = -std::numeric_limits<double>::infinity();
  double mppi_end_along_max = -std::numeric_limits<double>::infinity();
  std::size_t mppi_struct_total = 0;
  std::size_t mppi_struct_free = 0;
  double mppi_struct_best_cost = std::numeric_limits<double>::infinity();
  double mppi_noise_best_cost = std::numeric_limits<double>::infinity();
  bool mppi_path_align_applied = false;
  bool mppi_path_align_skipped_blocked = false;
  bool mppi_path_follow_applied = false;
  bool mppi_path_follow_skipped_blocked = false;
  double mppi_path_follow_target_m = -1.0;
  std::vector<MppiCriticTermCosts> mppi_term_costs;
  std::vector<MppiCandidateScore> mppi_last_scores;
  std::size_t mppi_probe_points = 0;
  double mppi_probe_block_m = -1.0;

  MppiResult result;
  auto score_function =
    [&](const std::vector<MppiCandidate> & candidates) -> std::vector<MppiCandidateScore> {
      mppi_term_costs.clear();
      mppi_last_scores.clear();
      const bool use_gpu_zero_readback =
        planar != nullptr &&
        mppi_controller_.config().compute_backend == MppiComputeBackend::Cuda;
      MppiCudaTrajectoryBatchView device_batch;
      auto critic_data = buildMppiCriticData(
        candidates,
        obstacle_snapshot,
        planar,
        &device_batch,
        use_gpu_zero_readback);
      MppiCriticResult critic_result;
      if(mppi_controller_.config().compute_backend ==
         MppiComputeBackend::Cuda)
      {
        if(!mppi_cuda_critics_){
          mppi_cuda_critics_ = makeMppiCudaCritics();
        }
        std::string critic_reason;
        if(!mppi_cuda_critics_ || !mppi_cuda_critics_->available(&critic_reason)){
          throw MppiCudaScoringError(
            "CUDA critics unavailable: " +
            (critic_reason.empty() ? std::string("unknown reason") :
             critic_reason));
        }
        std::string critic_error;
        const auto & critic_config = mppi_critic_manager_.config();
        MppiCudaDevicePostProcess post_process;
        if(use_gpu_zero_readback){
          post_process.enabled = true;
          post_process.use_fp32_path_search = true;
          post_process.bypass_target_valid = bypass_target.valid;
          post_process.bypass_exit_observed = bypass_target.exit_observed;
          post_process.bypass_entry_x = bypass_target.entry.x();
          post_process.bypass_entry_y = bypass_target.entry.y();
          post_process.bypass_entry_dir_x = bypass_target.entry_direction.x();
          post_process.bypass_entry_dir_y = bypass_target.entry_direction.y();
          post_process.bypass_exit_x = bypass_target.exit.x();
          post_process.bypass_exit_y = bypass_target.exit.y();
          post_process.bypass_exit_dir_x = bypass_target.exit_direction.x();
          post_process.bypass_exit_dir_y = bypass_target.exit_direction.y();
          post_process.bypass_body_radius = bypass_target.body_radius;
          post_process.bypass_command_index =
            mppi_config.shift_control_sequence &&
            !candidates.empty() &&
            candidates.front().controls.size() > 1 ? 1u : 0u;
          post_process.goal_approach_active =
            goal_approach_active && !mppi_directed_retreat_.active() &&
            !mppi_controller_.reverseRecoveryActive();
          if(post_process.goal_approach_active){
            post_process.goal_approach_weight = goal_approach_weight;
            post_process.goal_offset_map_x = goal_offset_map_xy.x();
            post_process.goal_offset_map_y = goal_offset_map_xy.y();
            post_process.goal_tolerance = xy_goal_tolerance_;
            const Eigen::Matrix2d planner_xy_from_plane =
              planar->frame.planner_to_base.linear().topLeftCorner<2, 2>();
            post_process.planner_xy_from_plane[0] = planner_xy_from_plane(0, 0);
            post_process.planner_xy_from_plane[1] = planner_xy_from_plane(0, 1);
            post_process.planner_xy_from_plane[2] = planner_xy_from_plane(1, 0);
            post_process.planner_xy_from_plane[3] = planner_xy_from_plane(1, 1);
          }
        }
        const bool scored = planar != nullptr ?
          mppi_cuda_critics_->scoreDevice(
          critic_config, critic_data, device_batch, critic_result, critic_error,
          use_gpu_zero_readback ? &post_process : nullptr) :
          mppi_cuda_critics_->score(
          critic_config, critic_data, critic_result, critic_error);
        if(!scored)
        {
          throw MppiCudaScoringError(
            "CUDA critics failed: " +
            (critic_error.empty() ? std::string("unknown error") :
             critic_error));
        }
      }
      else{
        critic_result = mppi_critic_manager_.score(critic_data);
      }
      mppi_scored_trajectories = use_gpu_zero_readback ?
        candidates.size() : critic_data.trajectories.size();
      mppi_scored_points = use_gpu_zero_readback ? device_batch.point_count : 0u;
      mppi_finite_clearance_points = 0;
      mppi_collision_trajectories = 0;
      mppi_valid_scores = 0;
      mppi_critic_fail_flag = critic_result.fail_flag;
      mppi_min_clearance = std::numeric_limits<double>::infinity();
      mppi_clear_capped_points = 0;
      mppi_clear_evaluated_points = 0;
      mppi_clear_sum = 0.0;
      mppi_end_lateral_min = std::numeric_limits<double>::infinity();
      mppi_end_lateral_max = -std::numeric_limits<double>::infinity();
      mppi_end_along_max = -std::numeric_limits<double>::infinity();
      mppi_probe_points = 0;
      mppi_probe_block_m = std::numeric_limits<double>::infinity();
      mppi_path_occupancy_ratio = critic_data.path_obstacle_occupancy_ratio;
      mppi_blocked_path_points = critic_data.blocked_path_points;
      mppi_diagnostic_path_ = critic_data.path;
      if(critic_data.blocked_path_points >= 3){
        if(planar == nullptr){
          mppi_lateral_profile = measureMppiLateralOccupancyForObstacleCloud(
            critic_data.path, obstacle_snapshot);
        }
        else if(!planar_lateral_profile_ready){
          mppi_lateral_profile = measureMppiLateralOccupancyForTiltedPlane(
            critic_data.path, planar_scene);
          planar_lateral_profile_ready = true;
        }
      }
      else{
        mppi_lateral_profile = MppiLateralOccupancyProfile{};
      }
      mppi_preferred_bypass_side = preferredMppiBypassSide(mppi_lateral_profile);
      mppi_robot_path_offset = critic_data.robot_path_offset;
      mppi_robot_path_offset_valid = critic_data.robot_path_offset_valid;
      mppi_left_detour = mppiBypassBandDetour(
        mppi_lateral_profile, MppiBypassSide::Left, mppi_robot_path_offset);
      mppi_right_detour = mppiBypassBandDetour(
        mppi_lateral_profile, MppiBypassSide::Right, mppi_robot_path_offset);
      mppi_detour_valid = mppi_robot_path_offset_valid &&
        std::isfinite(mppi_left_detour) && std::isfinite(mppi_right_detour);
      mppi_collision_node_checks += critic_data.obstacle_collision_node_checks;
      mppi_collision_candidate_checks += critic_data.obstacle_collision_point_checks;
      mppi_clearance_node_checks += critic_data.obstacle_clearance_node_checks;
      mppi_clearance_candidate_checks += critic_data.obstacle_clearance_point_checks;

      if(!use_gpu_zero_readback){
        const double robot_x = planar != nullptr ? 0.0 :
          trans_gbl2b_.transform.translation.x;
        const double robot_y = planar != nullptr ? 0.0 :
          trans_gbl2b_.transform.translation.y;
        const double robot_yaw = planar != nullptr ? 0.0 : getRobotYaw();
        const double clearance_cap =
          std::max(0.0, mppi_critic_manager_.config().obstacles.inflation_radius);
        for(const auto & trajectory : critic_data.trajectories){
          bool trajectory_collides = false;
          for(const auto & point : trajectory.points){
            ++mppi_scored_points;
            if(point.in_collision){
              trajectory_collides = true;
            }
            if(std::isfinite(point.obstacle_clearance)){
              ++mppi_finite_clearance_points;
              mppi_min_clearance = std::min(mppi_min_clearance, point.obstacle_clearance);
              ++mppi_clear_evaluated_points;
              mppi_clear_sum += point.obstacle_clearance;
              if(clearance_cap > 0.0 && point.obstacle_clearance >= clearance_cap - 1e-9){
                ++mppi_clear_capped_points;
              }
            }
          }
          if(trajectory_collides){
            ++mppi_collision_trajectories;
          }
          else if(!trajectory.points.empty()){
            const auto & end = trajectory.points.back();
            const double dx = end.x - robot_x;
            const double dy = end.y - robot_y;
            const double along = std::cos(robot_yaw) * dx + std::sin(robot_yaw) * dy;
            const double lateral = -std::sin(robot_yaw) * dx + std::cos(robot_yaw) * dy;
            mppi_end_along_max = std::max(mppi_end_along_max, along);
            mppi_end_lateral_min = std::min(mppi_end_lateral_min, lateral);
            mppi_end_lateral_max = std::max(mppi_end_lateral_max, lateral);
          }
          mppi_probe_points += trajectory.probe_points.size();
          if(trajectory.probe_first_block_m >= 0.0){
            mppi_probe_block_m = std::min(
              mppi_probe_block_m, trajectory.probe_first_block_m);
          }
        }
      }

      if(critic_result.fail_flag){
        return std::vector<MppiCandidateScore>(
          candidates.size(),
          MppiCandidateScore{false, -1.0});
      }

      if(critic_result.scores.size() != candidates.size()){
        return std::vector<MppiCandidateScore>(
          candidates.size(),
          MppiCandidateScore{false, -1.0});
      }

      if(mppi_cycle_speed_cap > 0.0){
        for(std::size_t i = 0; i < candidates.size(); ++i){
          if(!mppiSequenceRespectsSpeedCap(
              candidates[i].controls,
              measured_speed.vx,
              mppi_cycle_speed_cap,
              mppi_controller_.config().shift_control_sequence,
              mppi_controller_.config().ax_min,
              mppi_controller_.config().model_dt,
              mppi_controller_.config().controller_period,
              mppi_controller_.config().ax_max))
          {
            critic_result.scores[i] = MppiCandidateScore{false, -1.0};
          }
        }
      }

      if(!use_gpu_zero_readback){
        annotateMppiCandidateMetadata(critic_data, &critic_result);
        if(bypass_target.valid){
          for(std::size_t i = 0; i < critic_result.scores.size(); ++i){
            auto & score = critic_result.scores[i];
            if(score.valid && score.collision_free && score.bypass_side != MppiBypassSide::Neutral){
              score.bypass_progress = bypass_progress(critic_data.trajectories[i], score.bypass_side);
            }
          }
        }
        if(goal_approach_active && !mppi_directed_retreat_.active() &&
          !mppi_controller_.reverseRecoveryActive())
        {
          for(std::size_t i = 0; i < critic_result.scores.size(); ++i){
            auto & score = critic_result.scores[i];
            const auto & trajectory = critic_data.trajectories[i];
            if(!score.valid || !score.collision_free || trajectory.controls.empty() ||
              trajectory.controls.back().vx < 0.0)
            {
              continue;
            }
            const double arrival_cost = goal_approach_weight * mppiPlanarGoalApproachDelayCost(
              planar->frame, goal_offset_map_xy, xy_goal_tolerance_, trajectory.points,
              std::max(0.02, mppi_config.model_dt));
            score.cost += arrival_cost;
            if(i < critic_result.term_costs.size()){
              critic_result.term_costs[i].goal += arrival_cost;
            }
          }
        }
      }

      mppi_path_align_applied = critic_result.path_align_applied;
      mppi_path_align_skipped_blocked = critic_result.path_align_skipped_blocked;
      mppi_path_follow_applied = critic_result.path_follow_applied;
      mppi_path_follow_skipped_blocked = critic_result.path_follow_skipped_blocked;
      mppi_path_follow_target_m = critic_result.path_follow_target_distance;
      mppi_term_costs = critic_result.term_costs;
      mppi_last_scores = critic_result.scores;

      // Structured-sample attribution is resolved at the print site, where the
      // controller's actual active structured count is known.

      for(const auto & score : critic_result.scores){
        if(score.valid && std::isfinite(score.cost) && score.cost >= 0.0){
          ++mppi_valid_scores;
        }
      }

      return critic_result.scores;
    };

  bool optimal_sequence_collision_free = false;
  bool bypass_progress_rejected = false;
  bool bypass_fallback_used = false;
  MppiBypassProgress weighted_bypass_progress = MppiBypassProgress::None;
  bool has_optimal_collision_pose = false;
  double optimal_collision_x = 0.0;
  double optimal_collision_y = 0.0;
  double optimal_collision_yaw = 0.0;
  std::size_t optimization_attempts = 0;
  constexpr std::size_t max_optimization_attempts = 2;
  const MppiAvoidanceState entry_avoidance_state = mppi_controller_.avoidanceState();
  const auto check_sequence = [&](const MppiScoredTrajectory & trajectory) {
      for(const auto & point : trajectory.points){
        mppi_collision_node_checks += point.collision_node_checks;
        mppi_collision_candidate_checks += point.collision_point_checks;
        mppi_clearance_node_checks += point.clearance_node_checks;
        mppi_clearance_candidate_checks += point.clearance_point_checks;
      }
      return isMppiTrajectoryCollisionFree(trajectory, false) &&
        (mppi_cycle_speed_cap <= 0.0 || mppiSequenceRespectsSpeedCap(
          trajectory.controls, measured_speed.vx, mppi_cycle_speed_cap,
          mppi_config.shift_control_sequence, mppi_config.ax_min,
          mppi_config.model_dt, mppi_config.controller_period, mppi_config.ax_max));
    };
  for(; optimization_attempts < max_optimization_attempts; ++optimization_attempts){
    bypass_progress_rejected = false;
    weighted_bypass_progress = MppiBypassProgress::None;
    try{
    result = mppi_controller_.optimizeBatch(
      measured_speed,
      score_function,
      [&]() {
        MppiDirectionalContext context{
          mppi_blocked_path_points >= 3,
          mppi_robot_path_offset,
          mppi_robot_path_offset_valid};
        context.preferred_side = mppi_preferred_bypass_side;
        context.left_detour = mppi_left_detour;
        context.right_detour = mppi_right_detour;
        context.detour_valid = mppi_detour_valid;
        context.require_bypass_progress = bypass_target.valid;
        return context;
      },
      mppi_cycle_speed_cap,
      [&](bool) {
        const auto metadata = buildMppiCriticData({}, obstacle_snapshot, planar);
        std::vector<int> directed_retreat_obstacle_ids;
        const MppiDirectedRetreat::PoseValidator validator =
          [&](MppiRetreatPose & pose) {
            if(planar != nullptr){
              // Unreachable: computeMppiDirectedRetreat replaces this
              // validator with its own map-anchored grid query in
              // tilted_plane_2d. Refuse instead of touching the deliberately
              // empty legacy snapshot.
              return false;
            }
            geometry_msgs::msg::PoseStamped candidate;
            candidate.pose.position.x = pose.x;
            candidate.pose.position.y = pose.y;
            candidate.pose.position.z = pose.z;
            tf2::Quaternion q;
            q.setRPY(pose.roll, pose.pitch, pose.yaw);
            candidate.pose.orientation = tf2::toMsg(q);
            const auto collision = evaluateMppiObstacleCollisionForCuboid(
              transformRobotCuboid(candidate),
              obstacle_snapshot,
              &directed_retreat_obstacle_ids);
            return collision.evaluated && !collision.in_collision;
          };
        // The legacy snapshot is rebuilt for every update, so it has no stable
        // environment identity; pass zero to force route revalidation.
        return computeMppiDirectedRetreat(
          measured_speed, metadata.path, context.current_allowed_max_linear_speed,
          validator, 0, planar);
      });
    }
    catch(const MppiCudaScoringError & error){
      RCLCPP_ERROR(
        this->get_logger().get_child(name_),
        "MPPI CUDA scoring failed; stopping without CPU fallback: %s",
        error.what());
      if(mppi_directed_retreat_.active()){
        invalidateMppiDirectedRetreat();
      }
      mppi_controller_.resetControlSequenceForRetry(
        measured_speed, entry_avoidance_state);
      if(cmd_vel != nullptr){
        cmd_vel->linear.x = 0.0;
        cmd_vel->linear.y = 0.0;
        cmd_vel->linear.z = 0.0;
        cmd_vel->angular.x = 0.0;
        cmd_vel->angular.y = 0.0;
        cmd_vel->angular.z = 0.0;
      }
      return dddmr_sys_core::ALL_TRAJECTORIES_FAIL;
    }
    if(!result.backend_error.empty()){
      RCLCPP_ERROR(
        this->get_logger().get_child(name_),
        "MPPI CUDA backend failed; stopping without CPU fallback: %s",
        result.backend_error.c_str());
      if(mppi_directed_retreat_.active()){
        invalidateMppiDirectedRetreat();
      }
      mppi_controller_.resetControlSequenceForRetry(
        measured_speed, entry_avoidance_state);
      if(cmd_vel != nullptr){
        cmd_vel->linear.x = 0.0;
        cmd_vel->linear.y = 0.0;
        cmd_vel->linear.z = 0.0;
        cmd_vel->angular.x = 0.0;
        cmd_vel->angular.y = 0.0;
        cmd_vel->angular.z = 0.0;
      }
      return dddmr_sys_core::ALL_TRAJECTORIES_FAIL;
    }
    if(!result.has_valid_control){
      break;
    }

    const auto optimal_scored_trajectory = buildMppiScoredTrajectory(
      result.optimal_sequence,
      obstacle_snapshot,
      true,
      planar);
    const bool require_progress = bypass_target.valid && !result.reverse_recovery_active &&
      !result.reverse_motion_active && result.selected_bypass_side != MppiBypassSide::Neutral;
    const bool weighted_safe = check_sequence(optimal_scored_trajectory);
    if(require_progress && weighted_safe){
      weighted_bypass_progress = bypass_progress(optimal_scored_trajectory, result.selected_bypass_side);
      bypass_progress_rejected = weighted_bypass_progress == MppiBypassProgress::None;
    }
    optimal_sequence_collision_free = weighted_safe && !bypass_progress_rejected;
    has_optimal_collision_pose = false;
    if(!weighted_safe){
      // Record where the averaged command actually hits, so the diagnostic
      // distinguishes a corner-cutting average from a speed-cap rejection.
      for(const auto & point : optimal_scored_trajectory.points){
        if(point.in_collision){
          has_optimal_collision_pose = true;
          optimal_collision_x = point.x;
          optimal_collision_y = point.y;
          optimal_collision_yaw = point.yaw;
          break;
        }
      }
    }
    if(!optimal_sequence_collision_free && require_progress && !result.bypass_fallback_sequence.empty()){
      const auto fallback = buildMppiScoredTrajectory(
        result.bypass_fallback_sequence, obstacle_snapshot, true, planar);
      if(check_sequence(fallback) &&
        bypass_progress(fallback, result.selected_bypass_side) != MppiBypassProgress::None &&
        mppi_controller_.useValidatedBypassFallback(result))
      {
        bypass_fallback_used = true;
        bypass_progress_rejected = false;
        has_optimal_collision_pose = false;
        optimal_sequence_collision_free = true;
      }
    }
    if(optimal_sequence_collision_free){
      if(mppi_directed_retreat_.active() && !result.reverse_recovery_active){
        mppi_directed_retreat_.reset();
        mppi_retreat_anchor_valid_ = false;
        RCLCPP_INFO(
          this->get_logger().get_child(name_),
          "MPPI directed retreat: early handoff to forward MPPI (cmd_vx=%.2f)",
          result.command.vx);
      }
      ++optimization_attempts;
      break;
    }

    RCLCPP_WARN_THROTTLE(
      this->get_logger().get_child(name_), *clock_, 2000,
      "MPPI optimal trajectory validation failed: resetting control sequence and retrying, controller=%s, attempt=%zu/%zu, reason=%s",
      controller_name.c_str(),
      optimization_attempts + 1,
      max_optimization_attempts,
      bypass_progress_rejected ? "bypass_no_progress" : "collision_or_speed_cap");
    mppi_controller_.resetControlSequenceForRetry(
      measured_speed, entry_avoidance_state);
  }
  const std::size_t mppi_command_index =
    mppi_controller_.config().shift_control_sequence &&
    mppi_controller_.controlSequence().size() > 1 ? 1 : 0;
  const MppiControl best_sample_command =
    result.best_sample_sequence.empty() ? MppiControl{} :
    result.best_sample_sequence[
      std::min(mppi_command_index, result.best_sample_sequence.size() - 1)];
  const double mppi_scoring_ms = std::chrono::duration<double, std::milli>(
    std::chrono::steady_clock::now() - mppi_scoring_start).count();
  const std::string mppi_obstacle_query_metrics = formatMppiObstacleQueryMetrics(
    mppi_collision_node_checks,
    mppi_collision_candidate_checks,
    mppi_clearance_node_checks,
    mppi_clearance_candidate_checks);
  mppi_lookahead_m = std::fabs(measured_speed.vx) *
    static_cast<double>(mppi_controller_.config().time_steps) *
    mppi_controller_.config().model_dt;
  const double mppi_clear_mean = mppi_clear_evaluated_points > 0 ?
    mppi_clear_sum / static_cast<double>(mppi_clear_evaluated_points) : -1.0;
  const double mppi_end_lateral_spread =
    (std::isfinite(mppi_end_lateral_min) && std::isfinite(mppi_end_lateral_max)) ?
    (mppi_end_lateral_max - mppi_end_lateral_min) : -1.0;
  const double mppi_end_along_max_m =
    std::isfinite(mppi_end_along_max) ? mppi_end_along_max : -1.0;
  MppiCriticTermCosts mppi_best_terms;
  if(result.best_sample_index < mppi_term_costs.size()){
    mppi_best_terms = mppi_term_costs[result.best_sample_index];
  }
  // Structured samples are always the first active count of the batch. The
  // active count is 4 when a side is latched, so it must come from the MPPI
  // result rather than the configured maximum.
  mppi_struct_total = std::min(result.structured_candidates, mppi_last_scores.size());
  mppi_struct_free = 0;
  mppi_struct_best_cost = std::numeric_limits<double>::infinity();
  mppi_noise_best_cost = std::numeric_limits<double>::infinity();
  for(std::size_t i = 0; i < mppi_last_scores.size(); ++i){
    const auto & score = mppi_last_scores[i];
    const bool usable = score.valid && std::isfinite(score.cost) && score.cost >= 0.0;
    if(i < mppi_struct_total){
      if(usable && score.collision_free){
        ++mppi_struct_free;
      }
      if(usable){
        mppi_struct_best_cost = std::min(mppi_struct_best_cost, score.cost);
      }
    }
    else if(usable){
      mppi_noise_best_cost = std::min(mppi_noise_best_cost, score.cost);
    }
  }
  // Device-side planar diagnostics. Legacy mode never uploads a planar grid,
  // so its values stay at the -1/0 sentinels.
  MppiCudaPlanarStats planar_stats;
  if(planar != nullptr &&
     mppi_controller_.config().compute_backend == MppiComputeBackend::Cuda &&
     mppi_cuda_obstacles_)
  {
    planar_stats = mppi_cuda_obstacles_->lastPlanarStats();
  }
  {
    const auto timing_now = std::chrono::steady_clock::now();
    const double mppi_total_ms = std::chrono::duration<double, std::milli>(
      timing_now - mppi_cycle_start).count();
    if(mppi_timing_window_.window_start == std::chrono::steady_clock::time_point{}){
      mppi_timing_window_.window_start = timing_now;
    }
    mppi_timing_window_.total_ms.push_back(mppi_total_ms);
    mppi_timing_window_.scoring_ms.push_back(mppi_scoring_ms);
    if(mppi_plane_build_ms >= 0.0){
      mppi_timing_window_.plane_build_ms.push_back(mppi_plane_build_ms);
    }
    if(planar_stats.rollout_ms >= 0.0){
      mppi_timing_window_.rollout_ms.push_back(planar_stats.rollout_ms);
    }
    if(planar_stats.readback_ms >= 0.0){
      mppi_timing_window_.readback_ms.push_back(planar_stats.readback_ms);
    }
    if(mppi_gpu_local_grid_shadow_){
      const auto grid_status = mppi_gpu_local_grid_shadow_->status();
      if(grid_status.frames_processed > 0){
        mppi_timing_window_.gpu_grid_ms.push_back(grid_status.last_stats.total_ms);
      }
    }
    const double window_sec = std::chrono::duration<double>(
      timing_now - mppi_timing_window_.window_start).count();
    if(window_sec >= 5.0 && !mppi_timing_window_.total_ms.empty()){
      const auto quantile = [](std::vector<double> & values, const double q) -> double {
        if(values.empty()){
          return -1.0;
        }
        std::sort(values.begin(), values.end());
        const std::size_t idx = std::min<std::size_t>(
          values.size() - 1,
          static_cast<std::size_t>(std::floor(q * static_cast<double>(values.size() - 1))));
        return values[idx];
      };
      const double total_med = quantile(mppi_timing_window_.total_ms, 0.50);
      const double total_p95 = quantile(mppi_timing_window_.total_ms, 0.95);
      const double total_max = mppi_timing_window_.total_ms.back();
      const double scoring_med = quantile(mppi_timing_window_.scoring_ms, 0.50);
      const double scoring_p95 = quantile(mppi_timing_window_.scoring_ms, 0.95);
      const double scoring_max = mppi_timing_window_.scoring_ms.back();
      const double plane_med = quantile(mppi_timing_window_.plane_build_ms, 0.50);
      const double plane_max = mppi_timing_window_.plane_build_ms.empty() ?
        -1.0 : mppi_timing_window_.plane_build_ms.back();
      const double rollout_med = quantile(mppi_timing_window_.rollout_ms, 0.50);
      const double rollout_max = mppi_timing_window_.rollout_ms.empty() ?
        -1.0 : mppi_timing_window_.rollout_ms.back();
      const double readback_med = quantile(mppi_timing_window_.readback_ms, 0.50);
      const double gpu_grid_med = quantile(mppi_timing_window_.gpu_grid_ms, 0.50);
      const double gpu_grid_max = mppi_timing_window_.gpu_grid_ms.empty() ?
        -1.0 : mppi_timing_window_.gpu_grid_ms.back();
      RCLCPP_INFO(
        this->get_logger().get_child(name_),
        "MPPI timing (%.1fs, n=%zu, batch=%zux%zu): total=%.2f/%.2f/%.2fms (med/p95/max), scoring=%.2f/%.2f/%.2fms, plane_build=%.2f/%.2fms, rollout=%.2f/%.2fms, readback=%.2fms, gpu_grid=%.2f/%.2fms",
        window_sec,
        mppi_timing_window_.total_ms.size(),
        mppi_controller_.config().batch_size,
        mppi_controller_.config().time_steps,
        total_med, total_p95, total_max,
        scoring_med, scoring_p95, scoring_max,
        plane_med, plane_max,
        rollout_med, rollout_max,
        readback_med,
        gpu_grid_med, gpu_grid_max);
      mppi_timing_window_.total_ms.clear();
      mppi_timing_window_.scoring_ms.clear();
      mppi_timing_window_.plane_build_ms.clear();
      mppi_timing_window_.rollout_ms.clear();
      mppi_timing_window_.readback_ms.clear();
      mppi_timing_window_.gpu_grid_ms.clear();
      mppi_timing_window_.window_start = timing_now;
    }
  }
  RCLCPP_DEBUG_THROTTLE(
    this->get_logger().get_child(name_), *clock_, 2000,
    "MPPI debug: controller=%s, obstacle_points=%zu, scoring_ms=%.2f, trajectories=%zu, trajectory_points=%zu, %s, finite_clearances=%zu, min_clearance=%.3f, path_occupancy=%.3f, collision_trajectories=%zu, valid_scores=%zu, critic_fail=%d, rejected=%zu, best_cost=%.3f, best_vx=%.3f, best_wz=%.3f, prefilter_wz=%.3f, cmd_vx=%.3f, cmd_wz=%.3f, effective_samples=%.2f, weight_pos=%.3f, weight_neg=%.3f, weight_neutral=%.3f, structured=%zu, structured_weight=%.3f, selected_side=%s, best_side=%s, feasible_left=%zu, feasible_right=%zu, feasible_neutral=%zu, phase_compatible=%zu, side_failures=%zu, quality_advantage=%zu, best_left_cost=%.3f, best_right_cost=%.3f, avoidance_stage=%s, path_offset=%.3f, path_offset_valid=%d, preferred_side=%s, obstacle_offset=%.3f, lateral_profile_valid=%d, departure_offset=%.3f, best_sample=%zu, best_critic_cost=%.3f, best_energy=%.3f, optimal_valid=%d, attempts=%zu, allowed_max_speed=%.3f, lookahead_m=%.2f, end_along_max_m=%.2f, end_lat_spread_m=%.3f, clear_mean=%.3f, clear_capped=%zu/%zu, align_applied=%d, align_skip_blocked=%d, follow_applied=%d, follow_skip_blocked=%d, follow_target_m=%.2f, struct_free=%zu/%zu, struct_best_cost=%.2f, noise_best_cost=%.2f, guard_applied=%d, guard_removed=%zu, best_terms=obs:%.2f,align:%.2f,follow:%.2f,angle:%.2f,constr:%.2f,prefer:%.2f,goal:%.2f,term_sum:%.2f, probe_points=%zu, probe_block_m=%.2f, planar_grid_points=%zu, plane_build_ms=%.2f, planar_upload_ms=%.2f, planar_rollout_ms=%.2f, planar_cuda_grid_points=%zu, planar_grid_cells=%zu, "
    "planar_pose_kernel_ms=%.3f, planar_query_kernel_ms=%.3f, "
    "planar_probe_kernel_ms=%.3f, planar_readback_ms=%.3f, "
    "planar_distance_field_build_ms=%.3f, planar_distance_field_cells=%zu, "
    "bypass_progress_guard=%d, bypass_weighted_progress=%d, bypass_fallback_used=%d, "
    "goal_approach_active=%d, goal_approach_distance_m=%.3f",
    controller_name.c_str(),
    mppi_obstacle_points,
    mppi_scoring_ms,
    mppi_scored_trajectories,
    mppi_scored_points,
    mppi_obstacle_query_metrics.c_str(),
    mppi_finite_clearance_points,
    std::isfinite(mppi_min_clearance) ? mppi_min_clearance : -1.0,
    mppi_path_occupancy_ratio,
    mppi_collision_trajectories,
    mppi_valid_scores,
    mppi_critic_fail_flag,
    result.rejected_samples,
    result.best_cost,
    best_sample_command.vx,
    best_sample_command.wz,
    result.prefilter_command.wz,
    result.command.vx,
    result.command.wz,
    result.effective_sample_size,
    result.positive_weight_mass,
    result.negative_weight_mass,
    result.neutral_weight_mass,
    result.structured_candidates,
    result.structured_weight_mass,
    toString(result.selected_bypass_side),
    toString(result.best_sample_side),
    result.feasible_left_candidates,
    result.feasible_right_candidates,
    result.feasible_neutral_candidates,
    result.phase_compatible_candidates,
    result.side_infeasible_cycles,
    result.side_quality_advantage_cycles,
    result.best_left_cost,
    result.best_right_cost,
    toString(result.avoidance_stage),
    mppi_robot_path_offset,
    mppi_robot_path_offset_valid ? 1 : 0,
    toString(mppi_preferred_bypass_side),
    mppi_lateral_profile.obstacle_offset,
    mppi_lateral_profile.valid ? 1 : 0,
    mppi_controller_.config().departure_lateral_offset,
    result.best_sample_index,
    result.best_critic_cost,
    result.best_control_energy,
    optimal_sequence_collision_free ? 1 : 0,
    optimization_attempts,
    context.current_allowed_max_linear_speed,
    mppi_lookahead_m,
    mppi_end_along_max_m,
    mppi_end_lateral_spread,
    mppi_clear_mean,
    mppi_clear_capped_points,
    mppi_clear_evaluated_points,
    mppi_path_align_applied ? 1 : 0,
    mppi_path_align_skipped_blocked ? 1 : 0,
    mppi_path_follow_applied ? 1 : 0,
    mppi_path_follow_skipped_blocked ? 1 : 0,
    mppi_path_follow_target_m,
    mppi_struct_free,
    mppi_struct_total,
    std::isfinite(mppi_struct_best_cost) ? mppi_struct_best_cost : -1.0,
    std::isfinite(mppi_noise_best_cost) ? mppi_noise_best_cost : -1.0,
    result.bypass_guard_applied ? 1 : 0,
    result.bypass_guard_removed,
    mppi_best_terms.obstacles,
    mppi_best_terms.path_align,
    mppi_best_terms.path_follow,
    mppi_best_terms.path_angle,
    mppi_best_terms.constraint,
    mppi_best_terms.prefer_forward,
    mppi_best_terms.goal + mppi_best_terms.goal_angle,
    mppi_best_terms.obstacles + mppi_best_terms.path_align +
    mppi_best_terms.path_follow + mppi_best_terms.path_angle +
    mppi_best_terms.constraint + mppi_best_terms.prefer_forward +
    mppi_best_terms.goal + mppi_best_terms.goal_angle,
    mppi_probe_points,
    std::isfinite(mppi_probe_block_m) ? mppi_probe_block_m : -1.0,
    mppi_planar_grid_points,
    mppi_plane_build_ms,
    planar_stats.upload_ms,
    planar_stats.rollout_ms,
    planar_stats.grid_points,
    planar_stats.grid_cells,
    planar_stats.pose_kernel_ms,
    planar_stats.query_kernel_ms,
    planar_stats.probe_kernel_ms,
    planar_stats.readback_ms,
    planar_scene.distance_field_build_ms,
    planar_scene.grid.distance_field.distances.empty() ?
      (planar_scene.grid.distance_field.width *
       planar_scene.grid.distance_field.height) :
      planar_scene.grid.distance_field.distances.size(),
    bypass_target.valid ? 1 : 0,
    static_cast<int>(weighted_bypass_progress),
    bypass_fallback_used ? 1 : 0,
    goal_approach_active ? 1 : 0,
    goal_approach_distance);

  maybeLogMppiBlockedDiagnostics(
    obstacle_snapshot, result, best_sample_command, mppi_lateral_profile,
    mppi_robot_path_offset, mppi_robot_path_offset_valid,
    optimal_sequence_collision_free, has_optimal_collision_pose,
    optimal_collision_x, optimal_collision_y, optimal_collision_yaw,
    mppi_blocked_path_points, planar);

  if(result.reverse_recovery_active || result.reverse_candidates_generated ||
     result.reverse_budget_exhausted)
  {
    RCLCPP_DEBUG_THROTTLE(
      this->get_logger().get_child(name_), *clock_, 2000,
      "MPPI reverse telemetry (distance cap removed): active=%d, motion=%d, generated=%d, used=%.3f, remaining=%.3f, exhausted=%d, cmd_vx=%.3f, cmd_wz=%.3f, measured_vx=%.3f",
      result.reverse_recovery_active ? 1 : 0,
      result.reverse_motion_active ? 1 : 0,
      result.reverse_candidates_generated ? 1 : 0,
      result.reverse_distance_used,
      result.reverse_distance_remaining,
      result.reverse_budget_exhausted ? 1 : 0,
      result.command.vx,
      result.command.wz,
      measured_speed.vx);
  }

  if(!result.has_valid_control){
    if(mppi_directed_retreat_.active()){
      // Directed retreat still owns the cycle (searching, invalidated, or
      // braking). A missing control is a temporary stopping condition, not
      // evidence that the global route is blocked; requesting a replan here
      // aborts a recovery that is still making progress.
      if(cmd_vel != nullptr){
        cmd_vel->linear.x = 0.0;
        cmd_vel->linear.y = 0.0;
        cmd_vel->linear.z = 0.0;
        cmd_vel->angular.x = 0.0;
        cmd_vel->angular.y = 0.0;
        cmd_vel->angular.z = 0.0;
      }
      RCLCPP_WARN_THROTTLE(
        this->get_logger().get_child(name_), *clock_, 2000,
        "MPPI trigger: state=PATH_BLOCKED_WAIT, action=stop_wait, reason=directed_retreat_braking, controller=%s, route_version=%zu, goal_seq=%zu, source=%s, retreat_reason=%s",
        controller_name.c_str(),
        route_version_,
        goal_seq_,
        route_source_label_.c_str(),
        mppi_directed_retreat_.reason().c_str());
      return dddmr_sys_core::PATH_BLOCKED_WAIT;
    }
    const char * failure_reason =
      result.reverse_budget_exhausted ?
      "directed_retreat_unavailable" :
      (mppi_scored_trajectories == 0 ?
      "no_scored_forward_candidates" :
      (result.rejected_samples >= mppi_scored_trajectories ?
      "all_samples_rejected" :
      (result.selected_bypass_side == MppiBypassSide::Neutral ?
      "directional_selection_failed" : "directional_side_unavailable")));
    RCLCPP_WARN_THROTTLE(
      this->get_logger().get_child(name_), *clock_, 2000,
      "MPPI trigger: state=PATH_BLOCKED_REPLANNING, action=route_replan, reason=%s, controller=%s, route_version=%zu, goal_seq=%zu, source=%s, rejected=%zu, valid_scores=%zu",
      failure_reason,
      controller_name.c_str(),
      route_version_,
      goal_seq_,
      route_source_label_.c_str(),
      result.rejected_samples,
      mppi_valid_scores);
    return dddmr_sys_core::PATH_BLOCKED_REPLANNING;
  }

  if(!optimal_sequence_collision_free){
    if(mppi_directed_retreat_.active()){
      // Feed the final backend rollout rejection back into directed retreat:
      // the selected route is no longer executable, so clear it and brake.
      invalidateMppiDirectedRetreat();
    }
    mppi_controller_.resetControlSequenceForRetry(
      measured_speed, entry_avoidance_state);
    RCLCPP_WARN_THROTTLE(
      this->get_logger().get_child(name_), *clock_, 2000,
      "MPPI trigger: state=PATH_BLOCKED_REPLANNING, action=route_replan, reason=%s, controller=%s, route_version=%zu, goal_seq=%zu, source=%s, attempts=%zu",
      bypass_progress_rejected ? "bypass_no_progress" : "optimal_sequence_collision",
      controller_name.c_str(),
      route_version_,
      goal_seq_,
      route_source_label_.c_str(),
      optimization_attempts);
    return dddmr_sys_core::PATH_BLOCKED_REPLANNING;
  }

  mppi_last_command_ = result.command;
  if(cmd_vel != nullptr){
    cmd_vel->linear.x = result.command.vx;
    cmd_vel->linear.y = 0.0;
    cmd_vel->linear.z = 0.0;
    cmd_vel->angular.x = 0.0;
    cmd_vel->angular.y = 0.0;
    cmd_vel->angular.z = result.command.wz;
  }

  auto best_traj = buildPredictedTrajectoryFromMppiControls(
    result.optimal_sequence, planar);
  publishDebugPath(
    buildPathFromTrajectory(best_traj),
    pub_best_trajectory_path_,
    "mppi_best_trajectory",
    route_version_,
    goal_seq_,
    route_source_label_,
    true);

  // nav_msgs/Path carries one colour for the whole polyline, so the two
  // segments are published separately: green is the time rollout, orange the
  // distance probe, red the first probe contact. The probe is recomputed from
  // the published endpoint so the tail stays attached to the rollout that is
  // actually drawn.
  if(debug_publish_best_trajectory_ && best_traj.getPointsSize() > 0 &&
    !result.optimal_sequence.empty())
  {
    const bool want_markers =
      pub_best_trajectory_markers_->get_subscription_count() > 0;
    const bool want_probe = pub_best_trajectory_probe_pose_ &&
      pub_best_trajectory_probe_pose_->get_subscription_count() > 0;
    if(want_markers || want_probe){
      double first_block_m = -1.0;
      // In tilted-plane mode the probe is expanded in the plane and converted
      // point by point afterwards, so its position and orientation follow the
      // frozen attitude exactly like the rollout itself.
      geometry_msgs::msg::Pose terminal_pose;
      double probe_z = 0.0;
      if(planar){
        // Same Ackermann integration the scorer used, so the drawn probe
        // starts exactly where the drawn rollout ends.
        const auto terminal = mppiPlanarRolloutTerminal(
          result.optimal_sequence,
          std::max(0.02, mppi_controller_.config().model_dt));
        terminal_pose.position.x = terminal.x;
        terminal_pose.position.y = terminal.y;
        terminal_pose.position.z = 0.0;
        tf2::Quaternion plane_q;
        plane_q.setRPY(0.0, 0.0, terminal.yaw);
        terminal_pose.orientation = tf2::toMsg(plane_q);
      }
      else{
        terminal_pose = best_traj.getPoint(best_traj.getPointsSize() - 1).pose;
        probe_z = terminal_pose.position.z;
      }
      const auto probe = buildMppiDistanceProbe(
        terminal_pose,
        result.optimal_sequence.back(), obstacle_snapshot, &first_block_m,
        planar);
      const auto probePose = [&](const MppiTrajectoryPoint & point) {
          geometry_msgs::msg::Pose pose;
          if(planar){
            const Eigen::Isometry3d plane_pose = mppiPlanarPoseToPlanner(
              planar_scene.frame, point.x, point.y, point.yaw);
            const Eigen::Quaterniond orientation(plane_pose.linear());
            pose.position.x = plane_pose.translation().x();
            pose.position.y = plane_pose.translation().y();
            pose.position.z = plane_pose.translation().z();
            pose.orientation.x = orientation.x();
            pose.orientation.y = orientation.y();
            pose.orientation.z = orientation.z();
            pose.orientation.w = orientation.w();
          }
          else{
            pose.position.x = point.x;
            pose.position.y = point.y;
            pose.position.z = probe_z;
            tf2::Quaternion q;
            q.setRPY(0.0, 0.0, point.yaw);
            pose.orientation = tf2::toMsg(q);
          }
          return pose;
        };

      if(want_probe){
        geometry_msgs::msg::PoseArray probe_arr;
        probe_arr.header.frame_id = global_frame_;
        probe_arr.header.stamp = clock_->now();
        probe_arr.poses.reserve(probe.size());
        for(const auto & probe_point : probe){
          probe_arr.poses.push_back(probePose(probe_point));
        }
        pub_best_trajectory_probe_pose_->publish(probe_arr);
      }

      if(want_markers){
        const auto stamp = clock_->now();
        visualization_msgs::msg::MarkerArray markers;

        visualization_msgs::msg::Marker rollout_marker;
        rollout_marker.header.frame_id = global_frame_;
        rollout_marker.header.stamp = stamp;
        rollout_marker.ns = "mppi_best";
        rollout_marker.id = 0;
        rollout_marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
        rollout_marker.action = visualization_msgs::msg::Marker::ADD;
        rollout_marker.scale.x = 0.03;
        rollout_marker.color.r = 0.10f;
        rollout_marker.color.g = 0.90f;
        rollout_marker.color.b = 0.20f;
        rollout_marker.color.a = 1.0f;
        rollout_marker.pose.orientation.w = 1.0;
        rollout_marker.points.reserve(best_traj.getPointsSize());
        for(unsigned int i = 0; i < best_traj.getPointsSize(); ++i){
          const auto & pose = best_traj.getPoint(i).pose;
          geometry_msgs::msg::Point point;
          point.x = pose.position.x;
          point.y = pose.position.y;
          point.z = pose.position.z;
          rollout_marker.points.push_back(point);
        }
        markers.markers.push_back(rollout_marker);

        visualization_msgs::msg::Marker probe_marker = rollout_marker;
        probe_marker.id = 1;
        probe_marker.color.r = 1.00f;
        probe_marker.color.g = 0.55f;
        probe_marker.color.b = 0.10f;
        // Start where the rollout ended so the two drawn segments join up.
        probe_marker.points.clear();
        probe_marker.points.push_back(rollout_marker.points.back());
        for(const auto & probe_point : probe){
          const auto pose = probePose(probe_point);
          geometry_msgs::msg::Point point;
          point.x = pose.position.x;
          point.y = pose.position.y;
          point.z = pose.position.z;
          probe_marker.points.push_back(point);
        }
        markers.markers.push_back(probe_marker);

        if(first_block_m >= 0.0 && !probe_marker.points.empty()){
          visualization_msgs::msg::Marker block_marker = rollout_marker;
          block_marker.id = 2;
          block_marker.type = visualization_msgs::msg::Marker::SPHERE;
          block_marker.scale.x = 0.18;
          block_marker.scale.y = 0.18;
          block_marker.scale.z = 0.18;
          block_marker.color.r = 1.00f;
          block_marker.color.g = 0.10f;
          block_marker.color.b = 0.10f;
          block_marker.points.clear();
          block_marker.pose.position = probe_marker.points.back();
          markers.markers.push_back(block_marker);
        }
        pub_best_trajectory_markers_->publish(markers);
      }
    }
  }

  if(debug_publish_best_trajectory_ && pub_best_trajectory_pose_->get_subscription_count() > 0){
    geometry_msgs::msg::PoseArray best_pose_arr;
    trajectory2posearray_cuboids(best_traj, best_pose_arr);
    best_pose_arr.header.frame_id = global_frame_;
    best_pose_arr.header.stamp = clock_->now();
    pub_best_trajectory_pose_->publish(best_pose_arr);
  }

  return dddmr_sys_core::TRAJECTORY_FOUND;
}

dddmr_sys_core::PlannerState Local_Planner::computeControlCommand(
  const std::string & controller_name,
  geometry_msgs::msg::Twist * cmd_vel)
{
  if(cmd_vel != nullptr){
    cmd_vel->linear.x = 0.0;
    cmd_vel->linear.y = 0.0;
    cmd_vel->linear.z = 0.0;
    cmd_vel->angular.x = 0.0;
    cmd_vel->angular.y = 0.0;
    cmd_vel->angular.z = 0.0;
  }

  if(controller_backend_ == "regulated_pure_pursuit"){
    return computeRppControlCommand(controller_name, cmd_vel);
  }

  if(controller_backend_ == "mppi"){
    return computeMppiControlCommand(controller_name, cmd_vel);
  }

  base_trajectory::Trajectory best_traj;
  const auto planner_state = computeVelocityCommand(controller_name, best_traj);
  if(planner_state == dddmr_sys_core::TRAJECTORY_FOUND && cmd_vel != nullptr){
    cmd_vel->linear.x = best_traj.xv_;
    cmd_vel->linear.y = best_traj.yv_;
    cmd_vel->angular.z = best_traj.thetav_;
  }
  return planner_state;
}

void Local_Planner::trajectory2posearray_cuboids(const base_trajectory::Trajectory& a_traj,
                                      geometry_msgs::msg::PoseArray& pose_arr){

  for(unsigned int i=0;i<a_traj.getPointsSize();i++){
      auto p = a_traj.getPoint(i);
      pose_arr.poses.push_back(p.pose);
  }

}


}// end of name space
