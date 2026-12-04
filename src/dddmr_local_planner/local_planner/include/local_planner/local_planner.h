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

#ifndef DDDMR_LOCAL_PLANNER_H_
#define DDDMR_LOCAL_PLANNER_H_

#include <angles/angles.h>

#include <chrono>
#include <limits>
#include <string>
#include <vector>

#include <local_planner/mppi_critic_manager.h>
#include <local_planner/mppi_controller.h>
#include <local_planner/mppi_cuda_critics.h>
#include <local_planner/mppi_cuda_obstacles.h>
#include <local_planner/mppi_ackermann_reorientation.h>
#include <local_planner/mppi_directed_retreat.h>
#include <local_planner/mppi_environment_backend.h>
#include <local_planner/mppi_measured_travel.h>
#include <local_planner/mppi_obstacle_geometry.h>
#include <local_planner/mppi_gpu_local_grid_ros.h>
#include <local_planner/mppi_tilted_plane.h>
#include <local_planner/published_cloud_cache.h>
#include <local_planner/debug_publish.h>

#include <Eigen/Geometry>

/*For graph*/
#include <queue>
#include <set>
#include <unordered_map>
/*For perception plugin*/
#include <perception_3d/perception_3d_ros.h>

/*For critics plugin*/
#include <mpc_critics/mpc_critics_ros.h>

/*For trajectory generators plugin*/
#include <trajectory_generators/trajectory_generators_ros.h>

/*For edge markers*/
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <nav_msgs/msg/path.hpp>

//@planner state
#include <dddmr_sys_core/dddmr_enum_states.h>
#include <dddmr_coop_msgs/msg/mppi_safety_scale.hpp>
#include <dddmr_sys_core/route_tracking_controller.h>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace local_planner {

class Local_Planner : public rclcpp::Node, public dddmr_sys_core::RouteTrackingController {

    public:
      Local_Planner(const std::string& name);
      bool requiresLocalPerception();
      
      void initial(
        const std::shared_ptr<perception_3d::Perception3D_ROS>& perception_3d,
        const std::shared_ptr<mpc_critics::MPC_Critics_ROS>& mpc_critics,
        const std::shared_ptr<trajectory_generators::Trajectory_Generators_ROS>& trajectory_generators);

      ~Local_Planner();

      void setRoute(
        const std::vector<geometry_msgs::msg::PoseStamped>& orig_global_plan,
        std::size_t route_version = 0,
        std::size_t goal_seq = 0,
        const std::string & source_label = "planner_result") override;
      void setPlan(
        const std::vector<geometry_msgs::msg::PoseStamped>& orig_global_plan,
        std::size_t route_version = 0,
        std::size_t goal_seq = 0,
        const std::string & source_label = "planner_result");
      dddmr_sys_core::PlannerState computeControlCommand(
        const std::string & controller_name,
        geometry_msgs::msg::Twist * cmd_vel) override;
      dddmr_sys_core::PlannerState computeVelocityCommand(std::string traj_gen_name, base_trajectory::Trajectory& best_traj);
      void getBestTrajectory(std::string traj_gen_name, base_trajectory::Trajectory& best_traj);

      bool isGoalPositionReached() override;
      bool isGoalReached();
      
      bool isGoalHeadingSatisfied() override;
      bool isGoalHeadingAligned();

      bool updateGlobalPose();
      geometry_msgs::msg::TransformStamped getGlobalPose() override;
      
    private: 
      
      rclcpp::Clock::SharedPtr clock_;

      rclcpp::CallbackGroup::SharedPtr cbs_group_;
      rclcpp::CallbackGroup::SharedPtr tf_listener_group_;

      //@ for percertion
      std::shared_ptr<perception_3d::Perception3D_ROS> perception_3d_ros_;
      //@ for critics
      std::shared_ptr<mpc_critics::MPC_Critics_ROS> mpc_critics_ros_;
      //@ for trajectory generator
      std::shared_ptr<trajectory_generators::Trajectory_Generators_ROS> trajectory_generators_ros_;

      std::string global_frame_;
      std::string robot_frame_;
      std::string sensor_frame_{"hesai_lidar"};
      std::string odom_topic_;
      std::string odom_topic_qos_;
      bool debug_publish_robot_cuboid_;
      bool debug_publish_aggregated_pc_;
      bool debug_publish_prune_plan_;
      bool debug_publish_accepted_trajectory_;
      bool debug_publish_best_trajectory_;
      bool debug_publish_all_trajectories_;

      /*Diagnostic aggregated_pc publishing, decoupled from the control loop.
        The perception cache refreshes at its own frequency, so a dedicated
        timer publishes only freshly refreshed clouds and the planner cycle
        never pays for PointCloud2 conversion.*/
      double debug_publish_aggregated_pc_frequency_{10.0};
      lp::PublishedCloudCache aggregate_cloud_cache_;
      rclcpp::TimerBase::SharedPtr aggregate_cloud_timer_;
      rclcpp::CallbackGroup::SharedPtr aggregate_cloud_callback_group_;
      void publishAggregatedCloud();
      double planar_min_obstacle_z_{local_planner::kMppiPlanarMinObstacleZ};
      double planar_max_obstacle_z_{local_planner::kMppiPlanarMaxObstacleZ};
      local_planner::MppiGpuLocalGridRosConfig mppi_gpu_local_grid_config_;
      std::unique_ptr<local_planner::MppiGpuLocalGridRosAdapter>
        mppi_gpu_local_grid_shadow_;
      std::string mppi_cpu_cloud_topic_;
      std::string mppi_cpu_cloud_qos_{"sensor_data"};
      std::string mppi_obstacle_cloud_topic_{"local_grid/obstacle_cloud"};
      std::string mppi_ground_cloud_topic_{"local_grid/ground_cloud"};
      double mppi_cpu_cloud_max_age_sec_{0.8};
      double mppi_cpu_cloud_max_range_{10.0};
      rclcpp::CallbackGroup::SharedPtr mppi_cpu_cloud_callback_group_;
      rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr mppi_cpu_cloud_sub_;
      rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_mppi_cpu_obstacle_cloud_;
      rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_mppi_cpu_ground_cloud_;
      mutable std::mutex mppi_cpu_cloud_mutex_;
      pcl::PointCloud<pcl::PointXYZI>::Ptr mppi_cpu_cloud_;
      double mppi_cpu_cloud_stamp_sec_{0.0};
      bool mppi_cpu_cloud_received_{false};
      void cbMppiCpuCloud(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);
      
      /*For cuboid visualization*/
      visualization_msgs::msg::MarkerArray robot_cuboid_;
      visualization_msgs::msg::Marker marker_edge_;

      /*global plan from global planner*/
      std::vector<geometry_msgs::msg::PoseStamped> global_plan_;

      /*store global pose*/
      geometry_msgs::msg::TransformStamped trans_gbl2b_;
      
      /*Compute shortest between robot heading and given pose*/
      double getShortestAngleFromPose2RobotHeading(tf2::Transform m_pose);

      /*Pub*/
      rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_robot_cuboid_;
      rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_aggregate_observation_;
      rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_prune_plan_;
      rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_route_sent_to_local_;
      rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_local_pruned_path_;
      rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_best_trajectory_path_;
      // Same data as /debug/best_trajectory, split into coloured segments:
      // time rollout, distance probe, and the first probe contact.
      rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr
        pub_best_trajectory_markers_;
      // The distance-probe tail alone, as a PoseArray so the web UI can draw it
      // as a second series with its own colour.
      rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr
        pub_best_trajectory_probe_pose_;
      rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr pub_accepted_trajectory_pose_array_;
      rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr pub_best_trajectory_pose_;
      rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr pub_trajectory_pose_array_;
      

      /*Sub*/
      rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_ros_sub_;

      /*cb*/
      void cbOdom(const nav_msgs::msg::Odometry::SharedPtr msg);

      void trajectory2posearray_cuboids(const base_trajectory::Trajectory& a_traj,
                                      geometry_msgs::msg::PoseArray& pose_arr);
      
      void parseCuboid();
      bool prunePlan(double forward_distance, double backward_distance);
      double getDistanceBTWPoseStamp(const geometry_msgs::msg::PoseStamped& a, const geometry_msgs::msg::PoseStamped& b) const;
      void resetLocalRouteTrackingState();
      void rebuildGlobalPlanArcLengths();
      double getGlobalPlanArcDistance(std::size_t start_index, std::size_t end_index) const;
      double getRobotYaw() const;
      double getRouteSegmentLateralDistance(std::size_t index) const;
      double getRouteHeadingError(std::size_t index) const;
      bool selectCausalPruneAnchor(std::size_t * anchor_index, double * robot_to_route_distance);
      bool buildPrunedPlanAroundIndex(
        std::size_t anchor_index,
        double forward_distance,
        double backward_distance,
        nav_msgs::msg::Path * prune_plan,
        pcl::PointCloud<pcl::PointXYZI> * pcl_prune_plan) const;
      bool tryReuseCachedPrunedPath();
      bool buildHeadingReferenceFromPoseOrientation(
        const geometry_msgs::msg::PoseStamped & pose,
        tf2::Transform * reference_pose) const;

      /* Variables for prune. I have no idea to put these variables now.
         This should be optimize in future. The variables affect the control behavior.
         The variable should be adapt to vehicle speed!!!
      */
      double forward_prune_, backward_prune_;
      std::size_t causal_prune_search_window_, causal_prune_max_index_jump_;
      double causal_prune_max_arc_jump_, causal_prune_max_lateral_distance_, causal_prune_max_heading_error_;
      std::size_t max_prune_failure_cycles_;
      double cached_pruned_path_timeout_sec_;
      bool allow_offroute_anchor_recovery_;

      /*Timer for robust system design*/
      double prune_plane_timeout_;
      rclcpp::Time last_valid_prune_plan_;
      rclcpp::Time cached_local_pruned_path_stamp_;
      bool got_odom_;
      std::size_t local_route_progress_index_;
      double last_robot_to_route_distance_;
      std::size_t consecutive_prune_failure_cycles_;
      bool last_prune_used_cache_;
      bool cached_local_pruned_path_valid_;
      nav_msgs::msg::Path cached_local_pruned_path_;
      pcl::PointCloud<pcl::PointXYZI> cached_pcl_prune_plan_;
      std::vector<double> global_plan_arc_lengths_;

      double xy_goal_tolerance_, yaw_goal_tolerance_;
      double controller_frequency_;

      rclcpp::Time control_loop_time_;
      std::size_t route_version_;
      std::size_t goal_seq_;
      std::string route_source_label_;

      nav_msgs::msg::Path buildPathFromPlan(
        const std::vector<geometry_msgs::msg::PoseStamped> & poses) const;
      nav_msgs::msg::Path buildPathFromTrajectory(
        const base_trajectory::Trajectory & traj) const;
      void publishDebugPath(
        const nav_msgs::msg::Path & path,
        const rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr & publisher,
        const std::string & stage_label,
        std::size_t route_version,
        std::size_t goal_seq,
        const std::string & source_label,
        bool throttle_log) const;

      struct ControllerContext
      {
        pcl::PointCloud<pcl::PointXYZI>::Ptr aggregate_observation;
        pcl::KdTreeFLANN<pcl::PointXYZI>::Ptr aggregate_observation_kdtree;
        std::vector<perception_3d::PerceptionOpinion> opinions;
        double current_allowed_max_linear_speed = -1.0;
      };

      dddmr_sys_core::PlannerState prepareControllerContext(
        ControllerContext * context);
      dddmr_sys_core::PlannerState evaluatePerceptionOpinions(
        const std::vector<perception_3d::PerceptionOpinion> & opinions) const;
      void updateCriticSharedData(
        const pcl::PointCloud<pcl::PointXYZI>::Ptr & aggregate_observation,
        const pcl::KdTreeFLANN<pcl::PointXYZI>::Ptr & aggregate_observation_kdtree);
      bool selectLookaheadPose(
        double lookahead_distance,
        geometry_msgs::msg::PoseStamped * lookahead_pose) const;
      bool buildGoalAlignmentReference(tf2::Transform * reference_pose) const;
      double getDistanceToGoal() const;
      double getMaxAckermannCurvature() const;
      pcl::PointCloud<pcl::PointXYZ> transformRobotCuboid(
        const geometry_msgs::msg::PoseStamped & pose) const;
      pcl::PointCloud<pcl::PointXYZ> transformCuboidVertices(
        const geometry_msgs::msg::PoseStamped & pose,
        const std::vector<pcl::PointXYZ> & vertices) const;
      base_trajectory::cuboid_min_max_t computeCuboidMinMax(
        const pcl::PointCloud<pcl::PointXYZ> & cuboid) const;
      base_trajectory::Trajectory buildPredictedTrajectory(
        double linear_velocity,
        double angular_velocity) const;
      bool isRppTrajectoryInCollision(
        const base_trajectory::Trajectory & trajectory,
        const pcl::PointCloud<pcl::PointXYZI>::Ptr & observation,
        const pcl::KdTreeFLANN<pcl::PointXYZI>::Ptr & observation_kdtree) const;
      base_trajectory::Trajectory buildPredictedTrajectoryFromMppiControls(
        const std::vector<local_planner::MppiControl> & controls,
        const local_planner::MppiPlanarScene * planar_scene = nullptr) const;
      local_planner::MppiScoredTrajectory buildMppiScoredTrajectory(
        const std::vector<local_planner::MppiControl> & controls,
        const local_planner::MppiObstacleSnapshot & obstacle_snapshot,
        bool collision_only = false,
        const local_planner::MppiPlanarScene * planar_scene = nullptr) const;
      // Distance-parameterized continuation of one terminal control from the
      // given pose. Collision-only and stopped at first contact.
      // first_block_m receives the arc length of that contact, or -1.
      std::vector<local_planner::MppiTrajectoryPoint> buildMppiDistanceProbe(
        const geometry_msgs::msg::Pose & terminal_pose,
        const local_planner::MppiControl & terminal,
        const local_planner::MppiObstacleSnapshot & obstacle_snapshot,
        double * first_block_m,
        const local_planner::MppiPlanarScene * planar_scene = nullptr) const;
      local_planner::MppiCriticData buildMppiCriticData(
        const std::vector<local_planner::MppiCandidate> & candidates,
        const local_planner::MppiObstacleSnapshot & obstacle_snapshot,
        const local_planner::MppiPlanarScene * planar_scene = nullptr,
        local_planner::MppiCudaTrajectoryBatchView * device_batch = nullptr,
        bool skip_host_readback = false) const;
      dddmr_sys_core::PlannerState computeRppControlCommand(
        const std::string & controller_name,
        geometry_msgs::msg::Twist * cmd_vel);
      dddmr_sys_core::PlannerState computeMppiControlCommand(
        const std::string & controller_name,
        geometry_msgs::msg::Twist * cmd_vel);

      // Derived from mppi.compute_backend: cpu -> tilted_plane_2d, cuda -> gpu_local_grid.
      bool isMppiTiltedPlaneBackendSelected() const;
      bool isMppiGpuLocalGridBackendSelected() const;
      // Composes the one immutable plane cycle used by every candidate, the
      // final check, the output conversion and the retreat validator: frozen
      // map<-base_link transform, height-filtered/flattened obstacle grid,
      // planar reference and planar body envelope. Returns false with a detail
      // string when the transform or the inputs are unusable.
      bool composeMppiTiltedPlaneScene(
        const ControllerContext & context,
        local_planner::MppiPlanarScene * scene,
        std::string * reason) const;
      dddmr_sys_core::PlannerState composeMppiGpuLocalGridScene(
        local_planner::MppiPlanarScene * scene,
        std::string * reason) const;
      local_planner::MppiLateralOccupancyProfile measureMppiLateralOccupancyForObstacleCloud(
        const std::vector<local_planner::MppiPathPoint> & path,
        const local_planner::MppiObstacleSnapshot & obstacle_snapshot) const;
      // Tilted-plane counterpart: probes the 2-D grid instead of a 3-D
      // snapshot. Each probe tests the whole oriented body rectangle against
      // the projected obstacle points, so the predicate is footprint
      // clearance and is stricter than the legacy 3-D point-radius probe. The
      // grid covers only the upstream perception window.
      local_planner::MppiLateralOccupancyProfile measureMppiLateralOccupancyForTiltedPlane(
        const std::vector<local_planner::MppiPathPoint> & path,
        const local_planner::MppiPlanarScene & planar_scene) const;
      local_planner::MppiBypassSide preferredMppiBypassSide(
        const local_planner::MppiLateralOccupancyProfile & profile) const;
      // Effective forward speed cap for the MPPI backends: the external
      // allowed speed and the linear goal-approach slowdown, whichever is
      // lower. Applied to candidate rejection and the reverse ceiling.
      double mppiCurvatureSpeedCap() const;
      double mppiSpeedCap(double allowed_max_linear_speed) const;
      bool computeReorientationHeadingError(double * signed_heading_error) const;
      void updateMppiMeasuredTravelFromOdom(
        const nav_msgs::msg::Odometry & msg);

    protected:

      std::shared_ptr<tf2_ros::TransformListener> tfl_;
      std::shared_ptr<tf2_ros::Buffer> tf2Buffer_;  ///< @brief Used for transforming point clouds
      nav_msgs::msg::Odometry robot_state_;
      std::shared_ptr<std::vector<base_trajectory::Trajectory>> trajectories_;
      nav_msgs::msg::Path prune_plan_;
      pcl::PointCloud<pcl::PointXYZI> pcl_prune_plan_; //@ will be copied to perception_ros, so do not use shared_ptr
      std::string name_;
      std::string controller_backend_;
      local_planner::MppiController mppi_controller_;
      local_planner::MppiDirectedRetreat mppi_directed_retreat_;
      local_planner::MppiAckermannReorientation mppi_ackermann_reorientation_;
      std::size_t mppi_retreat_route_version_{std::numeric_limits<std::size_t>::max()};
      std::size_t mppi_retreat_goal_seq_{std::numeric_limits<std::size_t>::max()};
      // Stable map-anchored frame for the directed retreat in tilted-plane
      // mode. Frozen when a search starts and held until the route finishes,
      // so small cycle-to-cycle attitude changes cannot reset the search.
      Eigen::Isometry3d mppi_retreat_anchor_to_planner_{Eigen::Isometry3d::Identity()};
      bool mppi_retreat_anchor_valid_{false};
      // External invalidation of the directed retreat. MppiDirectedRetreat::
      // invalidate() deliberately leaves the retreat active (braking), so
      // computeMppiDirectedRetreat() never reaches its "inactive" branch to
      // clear the anchor. Dropping the anchor here forces the next planar
      // search to re-anchor to the current cycle's plane instead of reusing a
      // frozen frame that no longer corresponds to it.
      void invalidateMppiDirectedRetreat();
      local_planner::MppiResult computeMppiDirectedRetreat(
        const local_planner::MppiControl & measured,
        const std::vector<local_planner::MppiPathPoint> & path,
        double runtime_speed_limit,
        const local_planner::MppiDirectedRetreat::PoseValidator & validator,
        std::uint64_t environment_id,
        const local_planner::MppiPlanarScene * planar_scene = nullptr);

      // Diagnostic-only blocked-corridor trace. It never feeds a control
      // decision; it records why the controller saw (or lost) a passable side.
      // Emitted on side/stage/feasibility changes and periodically while the
      // path is blocked, so the 0.1 s transition that a 2 s debug line hides is
      // visible.
      void maybeLogMppiBlockedDiagnostics(
        const local_planner::MppiObstacleSnapshot & obstacle_snapshot,
        const local_planner::MppiResult & result,
        const local_planner::MppiControl & best_sample_command,
        const local_planner::MppiLateralOccupancyProfile & profile,
        double path_offset,
        bool path_offset_valid,
        bool optimal_sequence_collision_free,
        bool has_optimal_collision_pose,
        double optimal_collision_x,
        double optimal_collision_y,
        double optimal_collision_yaw,
        std::size_t blocked_path_points,
        const local_planner::MppiPlanarScene * planar_scene);
      std::vector<local_planner::MppiPathPoint> mppi_diagnostic_path_;
      std::string mppi_blocked_diagnostics_state_;
      std::chrono::steady_clock::time_point mppi_blocked_diagnostics_last_{};
      bool mppi_debug_blocked_diagnostics_{true};
      double mppi_debug_blocked_diagnostics_period_{0.1};
      struct MppiTimingWindow
      {
        std::chrono::steady_clock::time_point window_start{};
        std::vector<double> total_ms;
        std::vector<double> scoring_ms;
        std::vector<double> plane_build_ms;
        std::vector<double> rollout_ms;
        std::vector<double> readback_ms;
        std::vector<double> gpu_grid_ms;
      };
      MppiTimingWindow mppi_timing_window_;

      local_planner::MppiCriticManager mppi_critic_manager_;
      local_planner::MppiCriticConfig nominal_critics_;
      mutable std::mutex coop_input_mutex_;
      rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr coop_cloud_sub_;
      rclcpp::Subscription<dddmr_coop_msgs::msg::MppiSafetyScale>::SharedPtr coop_scale_sub_;
      std::vector<MppiGpuPoint3f> coop_points_;
      dddmr_coop_msgs::msg::MppiSafetyScale coop_scale_;
      double coop_cloud_stamp_{0.0};
      std::chrono::steady_clock::time_point coop_cloud_received_{};
      std::chrono::steady_clock::time_point coop_scale_received_{};
      double coop_obstacle_timeout_{0.5};
      double coop_speed_scale_{1.0};
      double coop_margin_scale_{1.0};
      double coop_penalty_scale_{1.0};
      void initializeCoopInputs(const std::string & global_frame);
      std::vector<MppiGpuPoint3f> coopObstacles() const;
      bool applyCoopSafetyScale();
      bool mergeCoopObstacles(
        const std::vector<MppiGpuPoint3f> & points, const MppiPlanarFrame & frame,
        MppiPlanarObstacleGrid & grid, std::string * reason) const;
      // Reusable CUDA objects. The const scoring helpers upload scene data
      // once per pinned cycle and reuse these instances for every candidate
      // batch/attempt; the caches hold the owning shared_ptr, not a bare
      // address, so allocator reuse cannot masquerade as the same scene.
      mutable std::unique_ptr<local_planner::MppiCudaCritics> mppi_cuda_critics_;
      mutable std::unique_ptr<local_planner::MppiCudaObstacles> mppi_cuda_obstacles_;
      mutable pcl::PointCloud<pcl::PointXYZI>::Ptr
        mppi_cuda_obstacle_scene_cloud_;
      mutable std::shared_ptr<const local_planner::MppiObstacleSpatialIndex>
        mppi_cuda_obstacle_scene_index_;
      // Tilted-plane CUDA scene cache: every successful composition receives a
      // fresh monotonic identity, and the device 2-D grid is re-uploaded only
      // when that identity differs from the last one uploaded.
      mutable std::uint64_t mppi_tilted_plane_scene_sequence_{0};
      mutable std::uint64_t mppi_cuda_planar_scene_identity_{0};
      mutable std::uint64_t mppi_cuda_gpu_grid_sequence_{0};
      local_planner::MppiControl mppi_last_command_;
      bool mppi_use_perception_blocked_preemption_;
      // Simple MPPI 2-D avoidance: freeze the current base_link attitude for
      // the tick, filter/flatten obstacles in that plane, and run the existing
      // planar Ackermann model locally. Selected only through
      // mppi.environment_backend=tilted_plane_2d so legacy points and the
      // optional local_map backend retain their current semantics.
      std::string mppi_tilted_plane_init_error_;
      std::string mppi_gpu_local_grid_init_error_;
      void populateMppiPlanarPathOccupancy(
        local_planner::MppiPlanarScene * scene) const;
      // Autoware-style geometric bypass side selection. When disabled the
      // controller keeps its previous cost-based side comparison.
      bool mppi_bypass_geometry_enabled_{true};
      double mppi_preferred_side_min_offset_{0.15};
      double mppi_bypass_width_margin_{0.10};
      // Distance from the goal at which the forward speed cap starts to ramp
      // down to vx_min; 0 disables the goal-approach slowdown.
      double mppi_goal_slowdown_distance_{2.5};
      double mppi_curvature_lookahead_distance_{3.5};
      double mppi_curvature_min_radius_{2.6};
      double mppi_curvature_min_speed_{0.45};
      local_planner::MppiLateralProfileConfig mppi_lateral_profile_config_;
      local_planner::MppiMeasuredTravelTracker mppi_measured_travel_tracker_;
      local_planner::MppiEnvironmentBackend mppi_environment_backend_{
        local_planner::MppiEnvironmentBackend::kLegacyPoints};
      std::string mppi_environment_backend_name_{"legacy_points"};
      std::string mppi_environment_backend_error_;
      std::vector<pcl::PointXYZ> robot_cuboid_vertices_;
      // Half the widest lateral extent of the loaded collision cuboid. Used as
      // the minimum free width a geometric bypass side must offer.
      double robot_half_width_{0.35};
      double rpp_nominal_linear_speed_;
      double rpp_min_linear_speed_;
      double rpp_alignment_linear_speed_;
      double rpp_goal_slowdown_distance_;
      bool rpp_use_velocity_scaled_lookahead_dist_;
      double rpp_lookahead_dist_;
      double rpp_min_lookahead_distance_;
      double rpp_max_lookahead_distance_;
      double rpp_lookahead_time_;
      double rpp_alignment_lookahead_distance_;
      double rpp_max_lateral_accel_;
      double rpp_prediction_horizon_sec_;
      double rpp_prediction_step_sec_;
      double rpp_wheelbase_;
      double rpp_max_steer_;
      double rpp_max_angular_velocity_;
      bool rpp_collision_check_enabled_{true};
      double rpp_collision_search_radius_{2.5};
      double rpp_collision_margin_distance_{0.15};
      int rpp_collision_trajectory_point_step_{1};

};

} // end of name space

#endif  // DDDMR_LOCAL_PLANNER_H_
