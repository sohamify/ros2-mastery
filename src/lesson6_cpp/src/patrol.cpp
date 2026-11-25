#include <chrono>
#include <memory>
#include <stdexcept>
#include <utility>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "robot_interfaces/action/move_to_point.hpp"

using namespace std::chrono_literals;
using MoveToPoint = robot_interfaces::action::MoveToPoint;
using GoalHandle = rclcpp_action::ClientGoalHandle<MoveToPoint>;

class Patrol : public rclcpp::Node
{
public:
  Patrol()
  : Node("patrol")
  {
    // Parameters can't be nested arrays, so waypoints are a FLAT list:
    // [x0, y0, x1, y1, ...]
    declare_parameter<std::vector<double>>(
      "waypoints", {3.0, 3.0, 8.0, 3.0, 8.0, 8.0, 3.0, 8.0});
    declare_parameter("tolerance", 0.1);

    const auto flat = get_parameter("waypoints").as_double_array();
    if (flat.size() < 2 || flat.size() % 2 != 0) {
      // Fail fast: a bad config should stop the node at startup,
      // not halfway through a mission.
      throw std::invalid_argument(
        "parameter 'waypoints' must be [x0, y0, x1, y1, ...] "
        "(even length, >= 2)");
    }
    for (std::size_t i = 0; i < flat.size(); i += 2) {
      waypoints_.emplace_back(flat[i], flat[i + 1]);
    }
    tolerance_ = get_parameter("tolerance").as_double();

    // Runtime validation. KEEP THE HANDLE as a member, or the callback is
    // unregistered immediately (same trap as the subscription in Lesson 3!).
    param_cb_handle_ = add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & params) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        for (const auto & p : params) {
          if (p.get_name() == "tolerance") {
            if (p.as_double() <= 0.0) {
              result.successful = false;
              result.reason = "tolerance must be > 0";
            } else {
              tolerance_ = p.as_double();
            }
          } else if (p.get_name() == "waypoints") {
            result.successful = false;
            result.reason = "waypoints can only be set at startup";
          }
        }
        return result;
      });

    RCLCPP_INFO(get_logger(), "Patrol with %zu waypoints, tolerance %.2f m",
                waypoints_.size(), tolerance_);

    client_ = rclcpp_action::create_client<MoveToPoint>(this, "move_to_point");
    // Never block in a constructor. Poll for the server with a timer instead.
    startup_timer_ = create_wall_timer(500ms, [this]() { try_start(); });
  }

private:
  void try_start()
  {
    if (!client_->action_server_is_ready()) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
                           "Waiting for move_to_point...");
      return;
    }
    startup_timer_->cancel();
    send_next();
  }

  void send_next()
  {
    if (index_ >= waypoints_.size()) {
      RCLCPP_INFO(get_logger(), "Patrol complete: %zu waypoints",
                  waypoints_.size());
      rclcpp::shutdown();
      return;
    }
    const auto [x, y] = waypoints_[index_];

    MoveToPoint::Goal goal;
    goal.x = x;
    goal.y = y;
    goal.tolerance = tolerance_;   // <-- from the parameter, not hard-coded

    auto options = rclcpp_action::Client<MoveToPoint>::SendGoalOptions();

    options.goal_response_callback =
      [this](const GoalHandle::SharedPtr & handle) {
        if (!handle) {                               // nullptr = rejected
          RCLCPP_ERROR(get_logger(), "Waypoint %zu REJECTED", index_);
          rclcpp::shutdown();
        }
      };

    options.feedback_callback =
      [this](GoalHandle::SharedPtr,
             const std::shared_ptr<const MoveToPoint::Feedback> fb) {
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
          "  waypoint %zu: %.2f m to go", index_, fb->distance_remaining);
      };

    options.result_callback = [this](const GoalHandle::WrappedResult & wrapped) {
      switch (wrapped.code) {
        case rclcpp_action::ResultCode::SUCCEEDED:
          RCLCPP_INFO(get_logger(), "Reached waypoint %zu in %.1f s",
            index_, wrapped.result->elapsed_sec);
          ++index_;
          send_next();                             // chain the next goal
          return;
        case rclcpp_action::ResultCode::ABORTED:
          RCLCPP_ERROR(get_logger(), "Waypoint %zu ABORTED: %s",
            index_, wrapped.result->message.c_str());
          break;
        case rclcpp_action::ResultCode::CANCELED:
          RCLCPP_WARN(get_logger(), "Waypoint %zu CANCELED", index_);
          break;
        default:
          RCLCPP_ERROR(get_logger(), "Unknown result code");
          break;
      }
      rclcpp::shutdown();                          // stop on any failure
    };

    RCLCPP_INFO(get_logger(), "Sending waypoint %zu: (%.1f, %.1f)",
                index_, x, y);
    client_->async_send_goal(goal, options);
  }

  rclcpp_action::Client<MoveToPoint>::SharedPtr client_;
  rclcpp::TimerBase::SharedPtr startup_timer_;
  std::vector<std::pair<double, double>> waypoints_;
  std::size_t index_{0};

  // Parameter-related members
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr
    param_cb_handle_;
  double tolerance_{0.1};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Patrol>());
  rclcpp::shutdown();
  return 0;
}