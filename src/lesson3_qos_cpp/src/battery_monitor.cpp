#include <memory>
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "std_msgs/msg/string.hpp"

using std::placeholders::_1;

class BatteryMonitor : public rclcpp::Node
{
public:
  BatteryMonitor() : Node("battery_monitor_cpp")
  {
    // Battery: match Python side's qos_profile_sensor_data (best effort)
    battery_sub_ = create_subscription<sensor_msgs::msg::BatteryState>(
      "battery", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::BatteryState::SharedPtr msg) {
        RCLCPP_INFO(get_logger(), "Battery: %.2f%%  Voltage: %.2fV",
                    msg->percentage * 100.0, msg->voltage);
      });

    // robot_info: TRANSIENT_LOCAL, must be late-join compatible
    rclcpp::QoS latched_qos(1);
    latched_qos.reliable().transient_local();
    info_sub_ = create_subscription<std_msgs::msg::String>(
      "robot_info", latched_qos,
      [this](std_msgs::msg::String::SharedPtr msg) {
        RCLCPP_INFO(get_logger(), "Robot Info: %s", msg->data.c_str());
      });
  }

private:
  rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr battery_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr info_sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<BatteryMonitor>());
  rclcpp::shutdown();
  return 0;
}