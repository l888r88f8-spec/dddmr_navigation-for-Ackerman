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

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

#include "sensor_msgs/msg/point_cloud2.hpp"
#include "std_msgs/msg/string.hpp"

/*Fast triangulation of unordered point clouds*/
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/features/normal_3d.h>

/*voxel*/
#include <pcl/filters/voxel_grid.h>

/*For edge markers*/
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

/*
for graph
type edge_t is inside here
*/
#include <global_planner/a_star_on_pc.h>
#include <global_planner/a_star_on_pre_graph.h>
#include <global_planner/forward_hybrid_a_star.h>
#include <global_planner/scene_pipeline.h>
#include <functional>
#include <set>
#include <mutex>

/*For distance calculation*/
#include <pcl/common/geometry.h>
#include <math.h>

/*RANSAC*/
#include <pcl/ModelCoefficients.h>
#include <pcl/sample_consensus/method_types.h>
#include <pcl/sample_consensus/model_types.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/filters/extract_indices.h>

/*TF listener, although it is included in sensor.h*/
#include "tf2_ros/buffer.hpp"
#include <tf2_ros/transform_listener.hpp>
#include "tf2_ros/create_timer_ros.hpp"
#include "tf2/LinearMath/Transform.hpp"
#include "tf2/time.hpp"
#include <geometry_msgs/msg/transform_stamped.hpp>

/*srv msg for make plan*/
#include "dddmr_sys_core/action/get_plan.hpp"
#include "dddmr_sys_core/planner_diagnostics.h"
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <cstdint>
#include <atomic>
#include <string>

namespace global_planner
{

class GlobalPlanner : public rclcpp::Node {
    public:
      using CancelRequestedCallback = std::function<bool()>;

      GlobalPlanner(const std::string& name);
      ~GlobalPlanner();

      void initial(const std::shared_ptr<perception_3d::Perception3D_ROS>& perception_3d);
      
      nav_msgs::msg::Path makeROSPlan(
        const geometry_msgs::msg::PoseStamped& start,
        const geometry_msgs::msg::PoseStamped& goal,
        bool force_position_only_goal = false,
        bool force_use_goal_heading = false,
        const CancelRequestedCallback & cancel_requested = CancelRequestedCallback(),
        bool * was_canceled = nullptr,
        const std::string & debug_label = "",
        ForwardHybridAStar::SearchDiagnostics * search_diagnostics = nullptr,
        ForwardHybridAStar::ProjectionDiagnostics * start_projection = nullptr,
        ForwardHybridAStar::ProjectionDiagnostics * goal_projection = nullptr,
        const ForwardHybridAStar::ProgressCallback & progress_callback =
          ForwardHybridAStar::ProgressCallback());
      std::shared_ptr<dddmr_sys_core::action::GetPlan::Result> global_plan_result_;

    private:

      bool is_active(const std::shared_ptr<rclcpp_action::ServerGoalHandle<dddmr_sys_core::action::GetPlan>> handle) const
      {
        return handle != nullptr && handle->is_active();
      }

      rclcpp_action::GoalResponse handle_goal(
        const rclcpp_action::GoalUUID & uuid,
        std::shared_ptr<const dddmr_sys_core::action::GetPlan::Goal> goal);

      rclcpp_action::CancelResponse handle_cancel(
        const std::shared_ptr<rclcpp_action::ServerGoalHandle<dddmr_sys_core::action::GetPlan>> goal_handle);

      void handle_accepted(const std::shared_ptr<rclcpp_action::ServerGoalHandle<dddmr_sys_core::action::GetPlan>> goal_handle);
      
      std::shared_ptr<rclcpp_action::ServerGoalHandle<dddmr_sys_core::action::GetPlan>> current_handle_;
      std::mutex current_handle_mutex_;

      rclcpp_action::Server<dddmr_sys_core::action::GetPlan>::SharedPtr action_server_global_planner_;

      rclcpp::CallbackGroup::SharedPtr tf_listener_group_;
      rclcpp::CallbackGroup::SharedPtr action_server_group_;
      
      rclcpp::Clock::SharedPtr clock_;

      std::shared_ptr<perception_3d::Perception3D_ROS> perception_3d_ros_;
      std::shared_ptr<A_Star_on_Graph> a_star_planner_;
      std::shared_ptr<A_Star_on_PreGraph> a_star_planner_pre_graph_;
      std::shared_ptr<ForwardHybridAStar> forward_hybrid_astar_planner_;

      std::string global_frame_;
      std::string robot_frame_;
      bool graph_ready_;
      bool has_initialized_;
      
      double turning_weight_;
      bool enable_detail_log_;
      double a_star_expanding_radius_;
      std::string raw_route_backend_;
      bool graph_path_smoothing_enable_;
      int graph_path_smoothing_iterations_;
      double graph_path_smoothing_weight_;
      double graph_path_smoothing_max_shift_;
      double graph_path_smoothing_lock_start_distance_;
      double graph_path_smoothing_lock_goal_distance_;
      double graph_path_smoothing_ground_search_radius_;
      bool use_pre_graph_;
      ForwardHybridAStar::Config forward_hybrid_astar_config_;

      /*
      Immutable scene cache. The latest complete static view and its source-map
      identity are updated by the perception check timer; route builds read the
      same pointers under their own workspace lock. No mutable SharedData or
      PCL owner is retained here.
      */
      std::shared_ptr<const perception_3d::LegacyStaticView> current_static_view_;
      perception_3d::SourceMapIdentity current_static_identity_;
      std::uint64_t static_scene_generation_{0};
      std::mutex scene_cache_mutex_;

      /*Legacy pre-graph constructor placeholder. It is never populated with a
      shallow SharedData graph copy and is unused after setSceneSnapshot().*/
      perception_3d::StaticGraph static_graph_ = perception_3d::StaticGraph();

      rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_ground_;
      rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr clicked_point_sub_;
      
      rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_path_;
      rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_raw_route_path_;
      rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_frozen_route_path_;
      rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_route_request_stage_;
      std::unique_ptr<dddmr_sys_core::PlannerDiagnostics> planner_diagnostics_;
      std::atomic<bool> planner_cost_verified_{false};
      perception_3d::SourceMapIdentity planner_verified_source_;
      rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_static_graph_;
      rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_weighted_pc_;
      std::size_t debug_goal_seq_;
      std::size_t debug_route_version_;
      std::size_t debug_request_id_;

      /*cb*/
      rclcpp::TimerBase::SharedPtr perception_3d_check_timer_;
      void checkPerception3DThread();
      void cbClickedPoint(const geometry_msgs::msg::PointStamped::SharedPtr clicked_goal);
      

      /*Func*/
      void makePlan(const std::shared_ptr<rclcpp_action::ServerGoalHandle<dddmr_sys_core::action::GetPlan>> goal_handle);

      void getStaticGraphFromPerception3D();

      bool getStartGoalID(
        const geometry_msgs::msg::PoseStamped& start,
        const geometry_msgs::msg::PoseStamped& goal,
        const ScenePipelineContext & scene,
        unsigned int& start_id,
        unsigned int& goal_id,
        ForwardHybridAStar::ProjectionDiagnostics * start_projection = nullptr,
        ForwardHybridAStar::ProjectionDiagnostics * goal_projection = nullptr);

      unsigned int getClosestIndexFromRadiusSearch(
        const std::vector<int>& point_indices,
        const std::vector<float>& point_squared_distances) const;

      bool clearCurrentHandleIfMatches(
        const std::shared_ptr<rclcpp_action::ServerGoalHandle<dddmr_sys_core::action::GetPlan>> goal_handle);
      void publishRawRouteDebugPath(
        const nav_msgs::msg::Path & path,
        std::size_t goal_seq,
        std::size_t route_version,
        const std::string & source_label);
      void publishFrozenRouteDebugPath(
        const nav_msgs::msg::Path & path,
        std::size_t goal_seq,
        std::size_t route_version,
        const std::string & source_label);
      void publishRouteRequestStageDebug(
        std::size_t request_id,
        std::size_t goal_seq,
        const std::string & stage,
        double stage_elapsed_sec,
        std::size_t expansions,
        const std::string & result_class);
      nav_msgs::msg::Path makeROSPlanLocked(
        const geometry_msgs::msg::PoseStamped & start,
        const geometry_msgs::msg::PoseStamped & goal,
        const ScenePipelineContext & scene,
        bool force_position_only_goal = false,
        bool force_use_goal_heading = false,
        const CancelRequestedCallback & cancel_requested = CancelRequestedCallback(),
        bool * was_canceled = nullptr,
        const std::string & debug_label = "",
        ForwardHybridAStar::SearchDiagnostics * search_diagnostics = nullptr,
        ForwardHybridAStar::ProjectionDiagnostics * start_projection = nullptr,
        ForwardHybridAStar::ProjectionDiagnostics * goal_projection = nullptr,
        const ForwardHybridAStar::ProgressCallback & progress_callback =
          ForwardHybridAStar::ProgressCallback(),
        const std::string & route_backend_override = "");
      nav_msgs::msg::Path makeGraphRouteLocked(
        const geometry_msgs::msg::PoseStamped & start,
        const geometry_msgs::msg::PoseStamped & goal,
        const ScenePipelineContext & scene,
        const CancelRequestedCallback & cancel_requested = CancelRequestedCallback(),
        bool * was_canceled = nullptr,
        ForwardHybridAStar::SearchDiagnostics * search_diagnostics = nullptr,
        ForwardHybridAStar::ProjectionDiagnostics * start_projection = nullptr,
        ForwardHybridAStar::ProjectionDiagnostics * goal_projection = nullptr);
      nav_msgs::msg::Path makeHybridRefinedRouteLocked(
        const geometry_msgs::msg::PoseStamped & start,
        const geometry_msgs::msg::PoseStamped & goal,
        const nav_msgs::msg::Path & graph_route,
        const ScenePipelineContext & scene,
        const CancelRequestedCallback & cancel_requested = CancelRequestedCallback(),
        bool * was_canceled = nullptr,
        const std::string & debug_label = "");
      bool buildFrozenRouteLocked(
        const geometry_msgs::msg::PoseStamped & start,
        const geometry_msgs::msg::PoseStamped & goal,
        const ScenePipelineContext & scene,
        nav_msgs::msg::Path * raw_route,
        nav_msgs::msg::Path * frozen_route,
        const CancelRequestedCallback & cancel_requested = CancelRequestedCallback(),
        bool * was_canceled = nullptr,
        std::size_t request_id = 0,
        std::size_t goal_seq = 0,
        std::string * request_result_class = nullptr,
        dddmr_sys_core::PlannerDiagnosticReason * request_reason = nullptr);

      void pubStaticGraph();
      void getROSPath(
        std::vector<unsigned int>& path_id,
        nav_msgs::msg::Path& ros_path,
        const ScenePipelineContext & scene);
      void smoothGraphPathForAckermann(
        nav_msgs::msg::Path * path,
        const ScenePipelineContext & scene) const;
      void refreshPathOrientations(nav_msgs::msg::Path * path) const;
      void pubWeight();

      /*
      Scene acquisition and latest-route validation. Acquisition is a hard
      requirement: a missing/incomplete snapshot aborts the request and never
      falls back to live SharedData. Validation pins one newer complete scene
      and never re-reads live data.
      */
      bool acquirePinnedScene(
        ScenePipelineContext * scene,
        std::string * rejection_reason);
      bool acquireLatestPinnedScene(
        const ScenePipelineContext & pinned,
        ScenePipelineContext * latest,
        bool * static_map_changed,
        std::string * rejection_reason);
      enum class LatestRouteStatus
      {
        kAccepted,
        kReplan,
        kRejected,
      };
      LatestRouteStatus validateRouteAgainstLatest(
        const ScenePipelineContext & pinned,
        const nav_msgs::msg::Path & route,
        ScenePipelineContext * latest,
        std::string * result_class,
        std::string * detail);

      /*Serializes route builds and A-star/hybrid scene re-pinning. This is the
      planner's own workspace/job lock, not a perception lock.*/
      std::mutex protect_kdtree_ground_;

    protected:
      std::shared_ptr<tf2_ros::Buffer> tf2Buffer_;
      std::shared_ptr<tf2_ros::TransformListener> tfl_;
};

}
