#pragma once

#include <chrono>
#include <cmath>
#include <cstddef>
#include <mutex>
#include <optional>
#include <string>
#include <utility>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>

namespace dddmr_sys_core
{
struct PlannerDiagnosticReason
{
  std::string code;
  std::string detail;
};

class PlannerDiagnostics
{
public:
  PlannerDiagnostics(rclcpp::Node & node, std::string backend)
  : node_(node), backend_(std::move(backend)),
    publisher_(node.create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
        "/navigation/planner_readiness", rclcpp::QoS(1).reliable().durability_volatile()))
  {}

  void publish(bool ready, const PlannerDiagnosticReason & reason)
  {
    diagnostic_msgs::msg::DiagnosticArray heartbeat;
    heartbeat.header.stamp = node_.now();
    auto status = makeStatus("navigation/planner_readiness",
        ready ? Status::OK : Status::WARN, reason);
    heartbeat.status.push_back(std::move(status));
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (last_result_) {
        heartbeat.status.push_back(*last_result_);
      }
    }
    publisher_->publish(heartbeat);
  }

  void record(
    std::size_t request_id, std::size_t goal_seq, const std::string & result_code,
    const PlannerDiagnosticReason & reason, double elapsed_sec,
    const nav_msgs::msg::Path * path = nullptr)
  {
    const bool succeeded = result_code == "succeeded";
    auto status = makeStatus("navigation/last_plan",
        succeeded ? Status::OK : result_code == "planner_canceled" ? Status::WARN : Status::ERROR,
        {reason.code.empty() ? result_code : reason.code, reason.detail});
    add(status, "raw_code", result_code);
    add(status, "request_id", std::to_string(request_id));
    add(status, "goal_seq", std::to_string(goal_seq));
    add(status, "elapsed_ms", std::to_string(elapsed_sec * 1000.0));
    const auto completed_at = std::chrono::system_clock::now().time_since_epoch();
    add(status, "completed_at_unix",
        std::to_string(std::chrono::duration<double>(completed_at).count()));
    if (succeeded && path) {
      double length = 0.0;
      for (std::size_t i = 1; i < path->poses.size(); ++i) {
        const auto & a = path->poses[i - 1].pose.position;
        const auto & b = path->poses[i].pose.position;
        length += std::hypot(b.x - a.x, b.y - a.y, b.z - a.z);
      }
      add(status, "path_length_m", std::to_string(length));
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (request_id >= last_request_id_) {
      last_request_id_ = request_id;
      last_result_ = std::move(status);
    }
  }

private:
  using Status = diagnostic_msgs::msg::DiagnosticStatus;

  static void add(Status & status, std::string key, std::string value)
  {
    diagnostic_msgs::msg::KeyValue entry;
    entry.key = std::move(key);
    entry.value = std::move(value);
    status.values.push_back(std::move(entry));
  }

  Status makeStatus(
    const char * name, unsigned char level, const PlannerDiagnosticReason & reason) const
  {
    Status status;
    status.name = name;
    status.level = level;
    status.hardware_id = backend_;
    status.message = reason.detail;
    add(status, "code", reason.code);
    return status;
  }

  rclcpp::Node & node_;
  std::string backend_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr publisher_;
  std::mutex mutex_;
  std::size_t last_request_id_ = 0;
  std::optional<Status> last_result_;
};
}  // namespace dddmr_sys_core
