#ifndef LOCAL_PLANNER_MPPI_ACKERMANN_REORIENTATION_H_
#define LOCAL_PLANNER_MPPI_ACKERMANN_REORIENTATION_H_

#include <cstddef>
#include <functional>
#include <string>
#include <vector>

#include "local_planner/mppi_controller.h"

namespace local_planner
{

struct MppiAckermannReorientationConfig
{
  bool enabled = true;
  bool prefer_three_point = true;
  double enter_heading_error_rad = 1.65;       // ~95 deg
  double exit_heading_error_rad = 0.60;        // ~34 deg
  double reverse_handoff_heading_rad = 1.35;   // ~77 deg
  double reverse_speed = 0.50;
  double forward_speed = 0.70;
  double uturn_forward_speed = 0.80;
  double steer_fraction = 0.95;
  double safety_margin = 0.15;
  double min_leg_free_arc = 0.45;
  double max_reverse_leg_arc = 2.30;
  double max_reverse_leg_yaw_rad = 1.45;       // ~83 deg
  double max_forward_leg_arc = 3.60;
  double max_uturn_arc = 8.50;
  int max_leg_switches = 6;
  double max_duration_sec = 20.0;
  double cooldown_sec = 1.5;
};

struct MppiAckermannReorientationInput
{
  double now_sec = 0.0;
  std::size_t route_version = 0;
  std::size_t goal_seq = 0;
  double robot_x = 0.0;
  double robot_y = 0.0;
  double robot_yaw = 0.0;
  MppiControl measured_speed{};
  // Signed shortest angular distance from robot_yaw to desired path heading.
  double target_heading_error = 0.0;
  double distance_to_goal = 0.0;
  double goal_tolerance = 0.3;
  double runtime_speed_limit = 0.0;
  MppiConfig mppi_config{};
  // Evaluates a candidate pose (x, y, yaw) in the current base_link plane
  // where the robot is at (0, 0, 0).
  // Returns < 0.0 if colliding or unevaluated; otherwise obstacle clearance in m
  // (+inf if no obstacle within inflation radius).
  std::function<double(double, double, double)> pose_clearance_checker;
};

struct MppiAckermannReorientationResult
{
  bool active = false;
  bool just_exited = false;
  bool has_valid_control = false;
  MppiControl command{};
  std::vector<MppiControl> predicted_sequence;
  std::string phase_name;
  std::string reason;
  int turn_sign = 0;
  bool three_point_mode = false;
};

// Deterministic rear-path reorientation state machine for Ackermann vehicles.
// Decouples large-heading-error turnarounds (> ~95 deg) from short-horizon MPPI
// tracking so left/right symmetry cancellation and Ackermann vx~0 dead-zones
// cannot trap the vehicle in slow creeping. Prefers a compact 3-point turn
// (reverse-with-opposite-steer -> brake -> forward-with-steer), falling back to
// a locked-side forward U-turn when space behind is blocked, and seamlessly
// switches between legs when tight obstacles require multi-point strokes.
class MppiAckermannReorientation
{
public:
  enum class Phase
  {
    Inactive = 0,
    Reverse,
    BrakeToForward,
    Forward,
    BrakeToReverse,
  };

  void setConfig(const MppiAckermannReorientationConfig & config);
  const MppiAckermannReorientationConfig & config() const { return config_; }

  void reset();
  bool active() const { return phase_ != Phase::Inactive; }
  Phase phase() const { return phase_; }
  int turnSign() const { return turn_sign_; }

  MppiAckermannReorientationResult update(const MppiAckermannReorientationInput & input);

  static const char * phaseToString(Phase phase);

private:
  struct ArcProbeResult
  {
    double free_arc = 0.0;
    double min_clearance = 0.0;
  };

  double maxCurvature(const MppiConfig & mppi_config, double target_speed) const;
  ArcProbeResult probeArc(
    const MppiAckermannReorientationInput & input,
    int vx_sign,
    int turn_sign,
    double kappa,
    double max_probe_arc) const;

  void beginLeg(Phase next_phase, const MppiAckermannReorientationInput & input);
  void beginBrake(Phase brake_phase, const MppiAckermannReorientationInput & input);
  void abortWithCooldown(double now_sec, const std::string & reason, MppiAckermannReorientationResult * out);
  void finishSuccessfully(const std::string & reason, MppiAckermannReorientationResult * out);

  MppiControl computeStepCommand(
    const MppiControl & reference,
    double target_vx,
    double kappa,
    int turn_sign,
    double dt,
    const MppiConfig & mppi_config) const;

  std::vector<MppiControl> buildPredictedSequence(
    const MppiControl & first_cmd,
    double target_vx,
    double kappa,
    int turn_sign,
    const MppiConfig & mppi_config,
    const MppiControl & measured_speed) const;

  MppiAckermannReorientationConfig config_{};
  Phase phase_{Phase::Inactive};
  int turn_sign_{0};
  bool three_point_mode_{true};
  std::size_t active_goal_seq_{0};
  bool has_goal_seq_{false};
  double start_time_sec_{0.0};
  double leg_start_time_sec_{0.0};
  double brake_start_sec_{0.0};
  double cooldown_until_sec_{-1.0};
  double leg_arc_traveled_{0.0};
  double leg_yaw_rotated_{0.0};
  double prev_robot_x_{0.0};
  double prev_robot_y_{0.0};
  double prev_robot_yaw_{0.0};
  bool has_prev_pose_{false};
  int leg_switches_{0};
  MppiControl last_command_{};
};

}  // namespace local_planner

#endif  // LOCAL_PLANNER_MPPI_ACKERMANN_REORIENTATION_H_
