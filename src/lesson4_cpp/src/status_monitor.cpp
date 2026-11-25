#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "robot_interfaces/msg/robot_status.hpp"   // RobotStatus.msg -> robot_status.hpp

using robot_interfaces::msg::RobotStatus;

class StatusMonitor : public rclcpp::Node
{
public:
  StatusMonitor()
  : Node("status_monitor")
  {
    // Callback takes a const reference: no shared_ptr needed when you only read
    sub_ = create_subscription<RobotStatus>(
      "robot_status", 10,
      [this](const RobotStatus & msg) { on_status(msg); });
  }

private:
  static const char * mode_to_string(uint8_t mode)
  {
    switch (mode) {   // constants are static constexpr members of the struct
      case RobotStatus::MODE_IDLE:       return "IDLE";
      case RobotStatus::MODE_TELEOP:     return "TELEOP";
      case RobotStatus::MODE_AUTONOMOUS: return "AUTONOMOUS";
      case RobotStatus::MODE_ERROR:      return "ERROR";
      default:                           return "UNKNOWN";
    }
  }

  void on_status(const RobotStatus & msg)
  {
    RCLCPP_INFO(get_logger(), "[%s] mode=%s battery=%.0f%% motors=%zu",
      msg.robot_name.c_str(), mode_to_string(msg.mode),
      msg.battery_percentage * 100.0, msg.motors.size());

    for (const auto & motor : msg.motors) {          // std::vector<MotorStatus>
      if (motor.fault) {
        RCLCPP_ERROR(get_logger(), "  FAULT %s at %.1f C",
                     motor.name.c_str(), motor.temperature);
      }
    }
    for (const auto & warning : msg.active_warnings) {   // std::vector<std::string>
      RCLCPP_WARN(get_logger(), "  warning: %s", warning.c_str());
    }
  }

  rclcpp::Subscription<RobotStatus>::SharedPtr sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<StatusMonitor>());
  rclcpp::shutdown();
  return 0;
}