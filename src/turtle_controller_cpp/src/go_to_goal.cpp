#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "turtlesim/msg/pose.hpp"

using namespace std::chrono_literals;   // lets us write 50ms

class GoToGoal : public rclcpp::Node
{
public:
  GoToGoal()
  : Node("go_to_goal")                  // node name, set in the initializer list
  {
    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("/turtle1/cmd_vel", 10);

    // Lambda callback: just cache the latest pose
    pose_sub_ = create_subscription<turtlesim::msg::Pose>(
      "/turtle1/pose", 10,
      [this](const turtlesim::msg::Pose::SharedPtr msg) { pose_ = msg; });

    // std::bind callback: run the control loop at 20 Hz
    timer_ = create_wall_timer(50ms, std::bind(&GoToGoal::control_loop, this));

    RCLCPP_INFO(get_logger(), "Heading to goal (%.2f, %.2f)", goal_x_, goal_y_);
  }

private:
  void control_loop()
  {
    if (!pose_) {
      return;                           // no pose received yet
    }

    const double dx = goal_x_ - pose_->x;
    const double dy = goal_y_ - pose_->y;
    const double distance = std::hypot(dx, dy);

    if (distance < tolerance_) {
      cmd_pub_->publish(geometry_msgs::msg::Twist());   // explicit stop
      RCLCPP_INFO(get_logger(), "Goal reached!");
      timer_->cancel();
      return;
    }

    double angle_error = std::atan2(dy, dx) - pose_->theta;
    angle_error = std::atan2(std::sin(angle_error), std::cos(angle_error));  // wrap to [-pi, pi]

    geometry_msgs::msg::Twist cmd;
    cmd.linear.x = std::min(kp_lin_ * distance * std::max(0.0, std::cos(angle_error)), 2.0);
    cmd.angular.z = std::clamp(kp_ang_ * angle_error, -3.0, 3.0);
    cmd_pub_->publish(cmd);
  }

  // Member variables: trailing underscore is the ROS 2 C++ style convention
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Subscription<turtlesim::msg::Pose>::SharedPtr pose_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  turtlesim::msg::Pose::SharedPtr pose_;

  double goal_x_{16.0}, goal_y_{16.0}, tolerance_{0.1};
  double kp_lin_{1.5}, kp_ang_{6.0};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GoToGoal>());
  rclcpp::shutdown();
  return 0;
}