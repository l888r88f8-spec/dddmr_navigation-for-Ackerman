#include "local_planner/mppi_ackermann_reorientation.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace local_planner
{
namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kProbeStepArcM = 0.08;
constexpr double kStopSpeedThreshold = 0.05;
constexpr double kMaxBrakeDurationSec = 0.90;
constexpr double kSymmetricHeadingThresholdRad = 2.62;  // ~150 deg

double normalizeAngle(const double value)
{
  return std::remainder(value, 2.0 * kPi);
}

double clampValue(const double value, const double low, const double high)
{
  return std::max(low, std::min(high, value));
}

}  // namespace

const char * MppiAckermannReorientation::phaseToString(const Phase phase)
{
  switch(phase){
    case Phase::Inactive:
      return "inactive";
    case Phase::Reverse:
      return "reverse";
    case Phase::BrakeToForward:
      return "brake_to_forward";
    case Phase::Forward:
      return "forward";
    case Phase::BrakeToReverse:
      return "brake_to_reverse";
  }
  return "unknown";
}

void MppiAckermannReorientation::setConfig(
  const MppiAckermannReorientationConfig & config)
{
  config_ = config;
  config_.enter_heading_error_rad = clampValue(config_.enter_heading_error_rad, 0.8, kPi);
  config_.exit_heading_error_rad = clampValue(
    config_.exit_heading_error_rad, 0.15, config_.enter_heading_error_rad - 0.15);
  config_.reverse_handoff_heading_rad = clampValue(
    config_.reverse_handoff_heading_rad,
    config_.exit_heading_error_rad + 0.10,
    config_.enter_heading_error_rad);
  config_.reverse_speed = std::max(0.10, std::fabs(config_.reverse_speed));
  config_.forward_speed = std::max(0.15, std::fabs(config_.forward_speed));
  config_.uturn_forward_speed = std::max(0.15, std::fabs(config_.uturn_forward_speed));
  config_.steer_fraction = clampValue(config_.steer_fraction, 0.25, 1.0);
  config_.safety_margin = std::max(0.0, config_.safety_margin);
  config_.min_leg_free_arc = std::max(0.20, config_.min_leg_free_arc);
  config_.max_reverse_leg_arc = std::max(config_.min_leg_free_arc, config_.max_reverse_leg_arc);
  config_.max_reverse_leg_yaw_rad = clampValue(config_.max_reverse_leg_yaw_rad, 0.5, 2.4);
  config_.max_forward_leg_arc = std::max(config_.min_leg_free_arc, config_.max_forward_leg_arc);
  config_.max_uturn_arc = std::max(config_.max_forward_leg_arc, config_.max_uturn_arc);
  config_.max_leg_switches = std::max(1, config_.max_leg_switches);
  config_.max_duration_sec = std::max(3.0, config_.max_duration_sec);
  config_.cooldown_sec = std::max(0.0, config_.cooldown_sec);
}

void MppiAckermannReorientation::reset()
{
  phase_ = Phase::Inactive;
  turn_sign_ = 0;
  three_point_mode_ = config_.prefer_three_point;
  has_goal_seq_ = false;
  start_time_sec_ = 0.0;
  brake_start_sec_ = 0.0;
  cooldown_until_sec_ = -1.0;
  leg_arc_traveled_ = 0.0;
  leg_yaw_rotated_ = 0.0;
  has_prev_pose_ = false;
  leg_switches_ = 0;
  last_command_ = MppiControl{};
}

double MppiAckermannReorientation::maxCurvature(
  const MppiConfig & mppi_config,
  const double target_speed) const
{
  const double wheelbase = std::max(1e-3, mppi_config.wheelbase);
  const double max_steer = std::max(1e-4, std::fabs(mppi_config.max_steer));
  double kappa = config_.steer_fraction * std::tan(max_steer) / wheelbase;
  if(target_speed > 1e-3 && mppi_config.wz_max > 0.0 && std::isfinite(mppi_config.wz_max)){
    kappa = std::min(kappa, mppi_config.wz_max / target_speed);
  }
  return std::max(0.0, kappa);
}

MppiAckermannReorientation::ArcProbeResult MppiAckermannReorientation::probeArc(
  const MppiAckermannReorientationInput & input,
  const int vx_sign,
  const int turn_sign,
  const double kappa,
  const double max_probe_arc) const
{
  ArcProbeResult result;
  result.free_arc = 0.0;
  result.min_clearance = std::numeric_limits<double>::infinity();
  if(!input.pose_clearance_checker || max_probe_arc <= 0.0 ||
     (vx_sign != 1 && vx_sign != -1) || (turn_sign != 1 && turn_sign != -1))
  {
    result.min_clearance = 0.0;
    return result;
  }

  const double c0 = input.pose_clearance_checker(0.0, 0.0, 0.0);
  const double initial_margin =
    (c0 >= 0.0 && std::isfinite(c0)) ?
    std::min(config_.safety_margin, std::max(0.0, c0 - 0.02)) :
    (c0 < 0.0 ? 0.0 : config_.safety_margin);

  double lx = 0.0;
  double ly = 0.0;
  double lyaw = 0.0;
  double arc = 0.0;
  const int steps = std::max(1, static_cast<int>(std::ceil(max_probe_arc / kProbeStepArcM)));
  const double ds = max_probe_arc / static_cast<double>(steps);
  const double ds_signed = static_cast<double>(vx_sign) * ds;
  const double dyaw = static_cast<double>(turn_sign) * ds * kappa;

  for(int step = 0; step < steps; ++step){
    const double mid_yaw = lyaw + 0.5 * dyaw;
    lx += ds_signed * std::cos(mid_yaw);
    ly += ds_signed * std::sin(mid_yaw);
    lyaw = normalizeAngle(lyaw + dyaw);
    const double next_arc = arc + ds;

    const double clearance = input.pose_clearance_checker(lx, ly, lyaw);
    const double required_margin = next_arc <= 0.25 ? initial_margin : config_.safety_margin;
    if(clearance < 0.0 || (std::isfinite(clearance) && clearance < required_margin)){
      break;
    }
    if(std::isfinite(clearance)){
      result.min_clearance = std::min(result.min_clearance, clearance);
    }
    arc = next_arc;
  }

  result.free_arc = arc;
  if(!std::isfinite(result.min_clearance)){
    result.min_clearance = 2.0;
  }
  return result;
}

void MppiAckermannReorientation::beginLeg(
  const Phase next_phase,
  const MppiAckermannReorientationInput & input)
{
  phase_ = next_phase;
  leg_start_time_sec_ = input.now_sec;
  leg_arc_traveled_ = 0.0;
  leg_yaw_rotated_ = 0.0;
  prev_robot_x_ = input.robot_x;
  prev_robot_y_ = input.robot_y;
  prev_robot_yaw_ = input.robot_yaw;
  has_prev_pose_ = true;
}

void MppiAckermannReorientation::beginBrake(
  const Phase brake_phase,
  const MppiAckermannReorientationInput & input)
{
  phase_ = brake_phase;
  brake_start_sec_ = input.now_sec;
}

void MppiAckermannReorientation::abortWithCooldown(
  const double now_sec,
  const std::string & reason,
  MppiAckermannReorientationResult * out)
{
  phase_ = Phase::Inactive;
  turn_sign_ = 0;
  has_prev_pose_ = false;
  cooldown_until_sec_ = now_sec + config_.cooldown_sec;
  if(out != nullptr){
    out->active = false;
    out->just_exited = true;
    out->has_valid_control = false;
    out->phase_name = phaseToString(phase_);
    out->reason = reason;
  }
}

void MppiAckermannReorientation::finishSuccessfully(
  const std::string & reason,
  MppiAckermannReorientationResult * out)
{
  phase_ = Phase::Inactive;
  turn_sign_ = 0;
  has_prev_pose_ = false;
  cooldown_until_sec_ = -1.0;
  if(out != nullptr){
    out->active = false;
    out->just_exited = true;
    out->has_valid_control = false;
    out->phase_name = phaseToString(phase_);
    out->reason = reason;
  }
}

MppiControl MppiAckermannReorientation::computeStepCommand(
  const MppiControl & reference,
  const double target_vx,
  const double kappa,
  const int turn_sign,
  const double dt,
  const MppiConfig & mppi_config) const
{
  const double step_dt = std::max(1e-3, dt);
  const double ax_max = std::min(1.2, std::max(0.1, std::fabs(mppi_config.ax_max)));
  const double ax_min = std::min(1.2, std::max(0.1, std::fabs(mppi_config.ax_min)));
  const double az_max = std::max(0.2, std::fabs(mppi_config.az_max));

  double vx = target_vx;
  if(target_vx > reference.vx){
    vx = std::min(target_vx, reference.vx + ax_max * step_dt);
  }
  else{
    vx = std::max(target_vx, reference.vx - ax_min * step_dt);
  }

  const double wheelbase = std::max(1e-3, mppi_config.wheelbase);
  const double max_steer = std::max(1e-4, std::fabs(mppi_config.max_steer));
  const double kin_wz_limit = std::min(
    mppi_config.wz_max > 0.0 ? mppi_config.wz_max : std::numeric_limits<double>::infinity(),
    std::fabs(vx) * std::tan(max_steer) / wheelbase);

  const double desired_wz = clampValue(
    static_cast<double>(turn_sign) * std::fabs(vx) * kappa,
    -kin_wz_limit,
    kin_wz_limit);
  double wz = clampValue(
    desired_wz,
    reference.wz - az_max * step_dt,
    reference.wz + az_max * step_dt);
  wz = clampValue(wz, -kin_wz_limit, kin_wz_limit);
  return MppiControl{vx, wz};
}

std::vector<MppiControl> MppiAckermannReorientation::buildPredictedSequence(
  const MppiControl & first_cmd,
  const double target_vx,
  const double kappa,
  const int turn_sign,
  const MppiConfig & mppi_config,
  const MppiControl & measured_speed) const
{
  const std::size_t time_steps = std::max<std::size_t>(2, mppi_config.time_steps);
  std::vector<MppiControl> seq(time_steps);
  std::size_t start_step = 0;
  MppiControl prev = first_cmd;
  if(mppi_config.shift_control_sequence){
    seq[0] = measured_speed;
    seq[1] = first_cmd;
    start_step = 2;
  }
  else{
    seq[0] = first_cmd;
    start_step = 1;
  }
  for(std::size_t i = start_step; i < time_steps; ++i){
    seq[i] = computeStepCommand(
      prev, target_vx, kappa, turn_sign, mppi_config.model_dt, mppi_config);
    prev = seq[i];
  }
  return seq;
}

MppiAckermannReorientationResult MppiAckermannReorientation::update(
  const MppiAckermannReorientationInput & input)
{
  MppiAckermannReorientationResult out;
  if(!config_.enabled ||
     input.mppi_config.motion_model != MppiMotionModel::Ackermann ||
     !input.pose_clearance_checker)
  {
    if(active()){
      finishSuccessfully("disabled_or_non_ackermann", &out);
    }
    return out;
  }

  // New goal resets active maneuver state cleanly.
  if(has_goal_seq_ && input.goal_seq != active_goal_seq_){
    if(active()){
      finishSuccessfully("goal_changed", &out);
      return out;
    }
    cooldown_until_sec_ = -1.0;
  }
  active_goal_seq_ = input.goal_seq;
  has_goal_seq_ = true;

  const double heading_err = normalizeAngle(input.target_heading_error);
  const double abs_heading_err = std::fabs(heading_err);
  const double speed_cap =
    (input.runtime_speed_limit > 0.0 && std::isfinite(input.runtime_speed_limit)) ?
    input.runtime_speed_limit : std::numeric_limits<double>::infinity();
  const double eff_reverse_speed = std::min(config_.reverse_speed, speed_cap);
  const double eff_forward_speed = std::min(config_.forward_speed, speed_cap);
  const double eff_uturn_speed = std::min(config_.uturn_forward_speed, speed_cap);

  // If currently inactive, evaluate whether to enter reorientation mode.
  if(phase_ == Phase::Inactive){
    if(input.now_sec < cooldown_until_sec_){
      return out;
    }
    if(abs_heading_err <= config_.enter_heading_error_rad ||
       input.distance_to_goal <= input.goal_tolerance + 0.15)
    {
      return out;
    }

    const double rev_kappa = maxCurvature(input.mppi_config, eff_reverse_speed);
    const double uturn_kappa = maxCurvature(input.mppi_config, eff_uturn_speed);
    if(rev_kappa <= 1e-4 || uturn_kappa <= 1e-4){
      return out;
    }

    const int preferred_sign = heading_err >= 0.0 ? 1 : -1;
    const ArcProbeResult rev_pos = probeArc(input, -1, +1, rev_kappa, config_.max_reverse_leg_arc);
    const ArcProbeResult rev_neg = probeArc(input, -1, -1, rev_kappa, config_.max_reverse_leg_arc);
    const ArcProbeResult fwd_pos = probeArc(input, +1, +1, uturn_kappa, 4.5);
    const ArcProbeResult fwd_neg = probeArc(input, +1, -1, uturn_kappa, 4.5);

    auto probe_for = [&](const ArcProbeResult & pos, const ArcProbeResult & neg, const int s)
      -> const ArcProbeResult & {
        return s > 0 ? pos : neg;
      };
    auto score_probe = [&](const ArcProbeResult & p, const int s, const double max_useful_arc,
                           const double pref_bonus) {
        if(p.free_arc < config_.min_leg_free_arc){
          return -1.0;
        }
        return std::min(p.free_arc, max_useful_arc) +
               0.45 * std::min(p.min_clearance, 1.5) +
               (s == preferred_sign ? pref_bonus : 0.0);
      };

    bool selected = false;
    Phase initial_phase = Phase::Inactive;
    int chosen_sign = 0;
    bool chosen_three_point = config_.prefer_three_point;

    if(config_.prefer_three_point){
      if(abs_heading_err < kSymmetricHeadingThresholdRad){
        // Clearly shorter rotation side: prefer 3-point on preferred_sign,
        // then forward U-turn on preferred_sign, before turning the long way.
        if(probe_for(rev_pos, rev_neg, preferred_sign).free_arc >= config_.min_leg_free_arc){
          selected = true;
          initial_phase = Phase::Reverse;
          chosen_sign = preferred_sign;
          chosen_three_point = true;
        }
        else if(probe_for(fwd_pos, fwd_neg, preferred_sign).free_arc >= 1.20){
          selected = true;
          initial_phase = Phase::Forward;
          chosen_sign = preferred_sign;
          chosen_three_point = false;
        }
        else if(probe_for(rev_pos, rev_neg, -preferred_sign).free_arc >= config_.min_leg_free_arc){
          selected = true;
          initial_phase = Phase::Reverse;
          chosen_sign = -preferred_sign;
          chosen_three_point = true;
        }
        else if(probe_for(fwd_pos, fwd_neg, -preferred_sign).free_arc >= config_.min_leg_free_arc){
          selected = true;
          initial_phase = Phase::Forward;
          chosen_sign = -preferred_sign;
          chosen_three_point = false;
        }
      }
      else{
        // Nearly 180 deg behind: compare both sides cleanly for 3-point first,
        // then fall back to forward U-turn if rear is blocked.
        const double rev_pos_score = score_probe(rev_pos, +1, config_.max_reverse_leg_arc, 0.12);
        const double rev_neg_score = score_probe(rev_neg, -1, config_.max_reverse_leg_arc, 0.12);
        if(rev_pos_score >= 0.0 || rev_neg_score >= 0.0){
          selected = true;
          initial_phase = Phase::Reverse;
          chosen_sign = rev_pos_score >= rev_neg_score ? +1 : -1;
          chosen_three_point = true;
        }
        else{
          const double fwd_pos_score = score_probe(fwd_pos, +1, 4.5, 0.12);
          const double fwd_neg_score = score_probe(fwd_neg, -1, 4.5, 0.12);
          if(fwd_pos_score >= 0.0 || fwd_neg_score >= 0.0){
            selected = true;
            initial_phase = Phase::Forward;
            chosen_sign = fwd_pos_score >= fwd_neg_score ? +1 : -1;
            chosen_three_point = false;
          }
        }
      }
    }
    else{
      // Forward U-turn priority: decisive forward swing whenever space allows;
      // falls back to 3-point turn (reverse first) when front space is tight.
      const double min_uturn_arc = 1.50;
      if(abs_heading_err < kSymmetricHeadingThresholdRad){
        if(probe_for(fwd_pos, fwd_neg, preferred_sign).free_arc >= 1.20){
          selected = true;
          initial_phase = Phase::Forward;
          chosen_sign = preferred_sign;
          chosen_three_point = false;
        }
        else if(probe_for(fwd_pos, fwd_neg, -preferred_sign).free_arc >= 2.20){
          selected = true;
          initial_phase = Phase::Forward;
          chosen_sign = -preferred_sign;
          chosen_three_point = false;
        }
        else if(probe_for(rev_pos, rev_neg, preferred_sign).free_arc >= config_.min_leg_free_arc){
          selected = true;
          initial_phase = Phase::Reverse;
          chosen_sign = preferred_sign;
          chosen_three_point = true;
        }
        else if(probe_for(rev_pos, rev_neg, -preferred_sign).free_arc >= config_.min_leg_free_arc){
          selected = true;
          initial_phase = Phase::Reverse;
          chosen_sign = -preferred_sign;
          chosen_three_point = true;
        }
        else if(probe_for(fwd_pos, fwd_neg, preferred_sign).free_arc >= config_.min_leg_free_arc){
          selected = true;
          initial_phase = Phase::Forward;
          chosen_sign = preferred_sign;
          chosen_three_point = false;
        }
      }
      else{
        const double best_fwd_arc = std::max(fwd_pos.free_arc, fwd_neg.free_arc);
        if(best_fwd_arc >= min_uturn_arc){
          const double fwd_pos_score = score_probe(fwd_pos, +1, 4.5, 0.15);
          const double fwd_neg_score = score_probe(fwd_neg, -1, 4.5, 0.15);
          selected = true;
          initial_phase = Phase::Forward;
          chosen_sign = fwd_pos_score >= fwd_neg_score ? +1 : -1;
          chosen_three_point = false;
        }
        else{
          const double rev_pos_score = score_probe(rev_pos, +1, config_.max_reverse_leg_arc, 0.15);
          const double rev_neg_score = score_probe(rev_neg, -1, config_.max_reverse_leg_arc, 0.15);
          if(rev_pos_score >= 0.0 || rev_neg_score >= 0.0){
            selected = true;
            initial_phase = Phase::Reverse;
            chosen_sign = rev_pos_score >= rev_neg_score ? +1 : -1;
            chosen_three_point = true;
          }
          else if(best_fwd_arc >= config_.min_leg_free_arc){
            selected = true;
            initial_phase = Phase::Forward;
            chosen_sign = fwd_pos.free_arc >= fwd_neg.free_arc ? +1 : -1;
            chosen_three_point = false;
          }
        }
      }
    }

    if(!selected){
      return out;
    }

    turn_sign_ = chosen_sign;
    three_point_mode_ = chosen_three_point;
    start_time_sec_ = input.now_sec;
    leg_switches_ = 0;
    last_command_ = input.measured_speed;

    // If vehicle is currently moving in the opposite longitudinal direction,
    // brake cleanly to zero first before engaging the chosen leg.
    if(initial_phase == Phase::Reverse && input.measured_speed.vx > kStopSpeedThreshold){
      beginBrake(Phase::BrakeToReverse, input);
    }
    else if(initial_phase == Phase::Forward && input.measured_speed.vx < -kStopSpeedThreshold){
      beginBrake(Phase::BrakeToForward, input);
    }
    else{
      beginLeg(initial_phase, input);
    }
  }

  // Active state machine tick.
  if(input.distance_to_goal <= input.goal_tolerance + 0.10){
    finishSuccessfully("goal_reached", &out);
    return out;
  }
  if((input.now_sec - start_time_sec_) > config_.max_duration_sec){
    abortWithCooldown(input.now_sec, "timeout", &out);
    return out;
  }

  // Update leg progress from odometry/pose delta.
  if(has_prev_pose_){
    const double step_dist = std::hypot(
      input.robot_x - prev_robot_x_,
      input.robot_y - prev_robot_y_);
    const double step_yaw = std::fabs(
      normalizeAngle(input.robot_yaw - prev_robot_yaw_));
    if(step_dist < 1.0){
      leg_arc_traveled_ += step_dist;
    }
    if(step_yaw < 1.0){
      leg_yaw_rotated_ += step_yaw;
    }
  }
  prev_robot_x_ = input.robot_x;
  prev_robot_y_ = input.robot_y;
  prev_robot_yaw_ = input.robot_yaw;
  has_prev_pose_ = true;

  // Check aligned exit condition.
  if(abs_heading_err <= config_.exit_heading_error_rad){
    if(phase_ == Phase::Forward || phase_ == Phase::BrakeToForward ||
       input.measured_speed.vx >= -kStopSpeedThreshold)
    {
      finishSuccessfully("heading_aligned", &out);
      return out;
    }
    // Currently reversing while already aligned: brake to zero cleanly before exit.
    beginBrake(Phase::BrakeToForward, input);
  }

  const double ax_max = std::max(0.1, std::fabs(input.mppi_config.ax_max));
  const double ax_min = std::max(0.1, std::fabs(input.mppi_config.ax_min));
  const double active_fwd_speed = three_point_mode_ ? eff_forward_speed : eff_uturn_speed;
  const double rev_kappa = maxCurvature(input.mppi_config, eff_reverse_speed);
  const double fwd_kappa = maxCurvature(input.mppi_config, active_fwd_speed);

  std::string tick_reason = "executing";

  if(phase_ == Phase::Reverse){
    const double speed_mag = std::max(
      std::fabs(input.measured_speed.vx), std::fabs(last_command_.vx));
    const double stop_dist = (speed_mag * speed_mag) / (2.0 * ax_max) + 0.28;
    const ArcProbeResult probe = probeArc(
      input, -1, turn_sign_, rev_kappa, std::max(stop_dist + 0.5, 1.5));

    bool handoff_ready = false;
    if(abs_heading_err <= config_.reverse_handoff_heading_rad &&
       (leg_switches_ == 0 || leg_arc_traveled_ >= config_.min_leg_free_arc))
    {
      const ArcProbeResult fwd_probe = probeArc(
        input, +1, turn_sign_, fwd_kappa, config_.min_leg_free_arc + 0.55);
      handoff_ready = fwd_probe.free_arc >= (config_.min_leg_free_arc + 0.45);
    }
    const bool arc_limit_hit = leg_arc_traveled_ >= config_.max_reverse_leg_arc;
    const bool yaw_limit_hit = leg_yaw_rotated_ >= config_.max_reverse_leg_yaw_rad;
    const bool obstacle_ahead = probe.free_arc <= stop_dist;
    const bool reverse_stalled =
      (input.now_sec - leg_start_time_sec_) >= 3.0 &&
      leg_arc_traveled_ < 0.25 &&
      leg_yaw_rotated_ < 0.25;

    if(handoff_ready || arc_limit_hit || yaw_limit_hit || obstacle_ahead || reverse_stalled){
      tick_reason = handoff_ready ? "reverse_handoff_angle" :
        (reverse_stalled ? "reverse_stall_switch_forward" :
        (obstacle_ahead ? "reverse_obstacle_margin" :
        (yaw_limit_hit ? "reverse_yaw_limit" : "reverse_arc_limit")));
      if(reverse_stalled){
        three_point_mode_ = false;  // Promote to full forward U-turn if reverse stalls.
      }
      beginBrake(Phase::BrakeToForward, input);
      if(probe.free_arc <= 0.12){
        last_command_ = MppiControl{0.0, 0.0};
      }
    }
  }
  else if(phase_ == Phase::Forward){
    const double speed_mag = std::max(
      std::fabs(input.measured_speed.vx), std::fabs(last_command_.vx));
    const double stop_dist = (speed_mag * speed_mag) / (2.0 * ax_min) + 0.30;
    const ArcProbeResult probe = probeArc(
      input, +1, turn_sign_, fwd_kappa, std::max(stop_dist + 0.5, 1.8));
    const double max_arc = three_point_mode_ ?
      config_.max_forward_leg_arc : config_.max_uturn_arc;

    const bool obstacle_ahead = probe.free_arc <= stop_dist;
    const bool arc_limit_hit = leg_arc_traveled_ >= max_arc;
    if(obstacle_ahead || arc_limit_hit){
      three_point_mode_ = true;  // Forward U-turn hit obstacle -> convert to K-turn.
      tick_reason = obstacle_ahead ? "forward_obstacle_margin" : "forward_arc_limit";
      beginBrake(Phase::BrakeToReverse, input);
      if(probe.free_arc <= 0.12){
        last_command_ = MppiControl{0.0, 0.0};
      }
    }
  }

  // Handle braking phases (transition once nearly stopped).
  if(phase_ == Phase::BrakeToForward || phase_ == Phase::BrakeToReverse){
    const bool stopped =
      (std::fabs(input.measured_speed.vx) <= kStopSpeedThreshold &&
       std::fabs(last_command_.vx) <= kStopSpeedThreshold) ||
      ((input.now_sec - brake_start_sec_) >= kMaxBrakeDurationSec);
    if(stopped){
      if(abs_heading_err <= config_.exit_heading_error_rad){
        finishSuccessfully("aligned_after_brake", &out);
        return out;
      }
      ++leg_switches_;
      if(leg_switches_ > config_.max_leg_switches){
        abortWithCooldown(input.now_sec, "max_leg_switches", &out);
        return out;
      }

      const Phase desired_next =
        (phase_ == Phase::BrakeToForward) ? Phase::Forward : Phase::Reverse;
      const int next_vx_sign = (desired_next == Phase::Forward) ? +1 : -1;
      const double next_kappa = (desired_next == Phase::Forward) ? fwd_kappa : rev_kappa;
      const double next_probe_dist = (desired_next == Phase::Forward) ? 2.5 : config_.max_reverse_leg_arc;

      // Re-check turn sign if we somehow overshot past 180 or current side is blocked.
      const ArcProbeResult same_side = probeArc(
        input, next_vx_sign, turn_sign_, next_kappa, next_probe_dist);
      if(same_side.free_arc >= config_.min_leg_free_arc){
        beginLeg(desired_next, input);
        tick_reason = "switch_leg";
      }
      else{
        const ArcProbeResult opp_side = probeArc(
          input, next_vx_sign, -turn_sign_, next_kappa, next_probe_dist);
        if(opp_side.free_arc >= config_.min_leg_free_arc){
          turn_sign_ = -turn_sign_;
          beginLeg(desired_next, input);
          tick_reason = "switch_leg_flip_side";
        }
        else{
          abortWithCooldown(input.now_sec, "next_leg_blocked", &out);
          return out;
        }
      }
    }
  }

  // Compute control command for the current phase.
  double target_vx = 0.0;
  double active_kappa = fwd_kappa;
  if(phase_ == Phase::Reverse){
    target_vx = -eff_reverse_speed;
    active_kappa = rev_kappa;
  }
  else if(phase_ == Phase::Forward){
    target_vx = active_fwd_speed;
    active_kappa = fwd_kappa;
  }
  else if(phase_ == Phase::BrakeToForward){
    target_vx = 0.0;
    active_kappa = rev_kappa;
  }
  else if(phase_ == Phase::BrakeToReverse){
    target_vx = 0.0;
    active_kappa = fwd_kappa;
  }

  // Ramp continuously from last_command_ rather than snapping back to lagged
  // odometry twist, which would repeatedly chop cmd_vx during acceleration.
  const MppiControl cmd = computeStepCommand(
    last_command_,
    target_vx,
    active_kappa,
    turn_sign_,
    input.mppi_config.controller_period,
    input.mppi_config);
  last_command_ = cmd;

  out.active = true;
  out.has_valid_control = true;
  out.command = cmd;
  out.predicted_sequence = buildPredictedSequence(
    cmd, target_vx, active_kappa, turn_sign_, input.mppi_config, input.measured_speed);
  out.phase_name = phaseToString(phase_);
  out.reason = tick_reason;
  out.turn_sign = turn_sign_;
  out.three_point_mode = three_point_mode_;
  return out;
}

}  // namespace local_planner
