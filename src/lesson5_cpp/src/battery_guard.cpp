#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "robot_interfaces/msg/robot_status.hpp"
#include "robot_interfaces/srv/set_mode.hpp"

using robot_interfaces::msg::RobotStatus;
using robot_interfaces::srv::SetMode;

class BatteryGuard : public rclcpp::Node
{
public:
  BatteryGuard()
  : Node("battery_guard")
  {
    client_ = create_client<SetMode>("set_mode");
    sub_ = create_subscription<RobotStatus>(
      "robot_status", 10,
      [this](const RobotStatus & msg) { on_status(msg); });
    RCLCPP_INFO(get_logger(), "Guarding: will force IDLE below %.0f%%", threshold_ * 100.0);
  }

private:
  void on_status(const RobotStatus & msg)
  {
    const bool needs_action =
      msg.mode == RobotStatus::MODE_AUTONOMOUS && msg.battery_percentage < threshold_;
    if (!needs_action || request_pending_) {
      return;                                   // nothing to do, or already asked
    }
    if (!client_->service_is_ready()) {         // non-blocking check (no wait in a callback!)
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "set_mode service not ready");
      return;
    }

    auto request = std::make_shared<SetMode::Request>();
    request->mode = RobotStatus::MODE_IDLE;
    request->reason = "battery guard: battery below threshold";

    request_pending_ = true;
    // async_send_request with a callback: returns immediately, response handled later
    client_->async_send_request(
      request,
      [this](rclcpp::Client<SetMode>::SharedFuture future) {
        request_pending_ = false;
        const auto response = future.get();
        if (response->success) {
          RCLCPP_WARN(get_logger(), "Forced IDLE: %s", response->message.c_str());
        } else {
          RCLCPP_ERROR(get_logger(), "Guard request rejected: %s", response->message.c_str());
        }
      });
  }

  rclcpp::Client<SetMode>::SharedPtr client_;
  rclcpp::Subscription<RobotStatus>::SharedPtr sub_;
  bool request_pending_{false};
  double threshold_{0.15};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<BatteryGuard>());
  rclcpp::shutdown();
  return 0;
}