#include <cmath>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "turtlesim/msg/pose.hpp"

using std::placeholders::_1;

static double wrap_to_pi(double angle)
{
  while (angle >  M_PI) angle -= 2.0 * M_PI;
  while (angle < -M_PI) angle += 2.0 * M_PI;
  return angle;
}

class DrawSquare : public rclcpp::Node
{
public:
  DrawSquare() : Node("draw_square")
  {
    // ---- pick the turtle you actually want to drive ----
    turtle_name_ = "turtle2";

    const std::string pose_topic = "/" + turtle_name_ + "/pose";
    const std::string cmd_topic  = "/" + turtle_name_ + "/cmd_vel";

    pub_ = create_publisher<geometry_msgs::msg::Twist>(cmd_topic, 10);
    sub_ = create_subscription<turtlesim::msg::Pose>(
      pose_topic, 10, std::bind(&DrawSquare::pose_callback, this, _1));

    // Geometry
    side_length_  = 2.0;
    turn_angle_   = M_PI / 2.0;
    dist_tol_     = 0.02;
    ang_tol_      = 0.02;

    // Speeds
    linear_speed_  = 1.0;
    angular_speed_ = 1.5;

    timer_ = create_wall_timer(
      std::chrono::milliseconds(50),
      std::bind(&DrawSquare::control_loop, this));

    RCLCPP_INFO(get_logger(),
      "Draw-square started on %s (pose=%s, cmd=%s)",
      turtle_name_.c_str(), pose_topic.c_str(), cmd_topic.c_str());
  }

private:
  enum class State { FORWARD, TURN, DONE };

  void pose_callback(const turtlesim::msg::Pose::SharedPtr msg)
  {
    pose_ = *msg;
    have_pose_ = true;
  }

  void publish_stop()
  {
    pub_->publish(geometry_msgs::msg::Twist());
  }

  void begin_forward()
  {
    state_ = State::FORWARD;
    start_x_ = pose_.x;
    start_y_ = pose_.y;
    forward_initialised_ = true;
    RCLCPP_INFO(get_logger(), "FORWARD side %d from (%.2f, %.2f)",
                sides_done_ + 1, pose_.x, pose_.y);
  }

  void begin_turn()
  {
    state_ = State::TURN;
    target_theta_ = wrap_to_pi(pose_.theta + turn_angle_);
    RCLCPP_INFO(get_logger(), "TURN to %.2f rad (current %.2f)",
                target_theta_, pose_.theta);
  }

  void control_loop()
  {
    if (!have_pose_) return;

    geometry_msgs::msg::Twist cmd;

    if (state_ == State::FORWARD) {
      if (!forward_initialised_) {
        begin_forward();
      }

      const double dx = pose_.x - start_x_;
      const double dy = pose_.y - start_y_;
      const double travelled = std::sqrt(dx * dx + dy * dy);

      if (travelled >= side_length_ - dist_tol_) {
        publish_stop();
        begin_turn();
        return;
      }

      cmd.linear.x  = linear_speed_;
      cmd.angular.z = 0.0;

    } else if (state_ == State::TURN) {
      const double err = wrap_to_pi(target_theta_ - pose_.theta);

      if (std::fabs(err) < ang_tol_) {
        publish_stop();
        sides_done_++;
        if (sides_done_ >= 4) {
          RCLCPP_INFO(get_logger(), "Square complete!");
          state_ = State::DONE;
          timer_->cancel();
        } else {
          forward_initialised_ = false;   // force re-init next tick
          state_ = State::FORWARD;
          RCLCPP_INFO(get_logger(), "Turn done, next side %d", sides_done_ + 1);
        }
        return;
      }

      double w = 2.0 * err;
      if (w >  angular_speed_) w =  angular_speed_;
      if (w < -angular_speed_) w = -angular_speed_;
      cmd.linear.x  = 0.0;
      cmd.angular.z = w;

    } else {  // DONE
      return;
    }

    pub_->publish(cmd);
  }

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_;
  rclcpp::Subscription<turtlesim::msg::Pose>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr timer_;

  turtlesim::msg::Pose pose_{};
  bool have_pose_{false};

  State state_{State::FORWARD};
  bool forward_initialised_{false};
  int sides_done_{0};
  double start_x_{0.0}, start_y_{0.0};
  double target_theta_{0.0};

  std::string turtle_name_;
  double side_length_, turn_angle_, dist_tol_, ang_tol_;
  double linear_speed_, angular_speed_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DrawSquare>());
  rclcpp::shutdown();
  return 0;
}