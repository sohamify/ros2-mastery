#include <chrono>
#include <memory>
#include <cmath>
#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Matrix3x3.h"

using namespace std::chrono_literals;

class TurtleFollower : public rclcpp::Node {
public:
  TurtleFollower() : Node("turtle_follower_cpp") {
    declare_parameter("target_frame", "turtle1");
    declare_parameter("follower", "turtle2");
    declare_parameter("distance_tolerance", 1.0);
    declare_parameter("angular_tolerance", 0.1);
    
    target_frame_ = get_parameter("target_frame").as_string();
    follower_ = get_parameter("follower").as_string();
    dist_tol_ = get_parameter("distance_tolerance").as_double();
    ang_tol_ = get_parameter("angular_tolerance").as_double();

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    publisher_ = create_publisher<geometry_msgs::msg::Twist>(follower_ + "/cmd_vel", 10);
    timer_ = create_wall_timer(100ms, std::bind(&TurtleFollower::control_loop, this));
  }

private:
  void control_loop() {
    geometry_msgs::msg::TransformStamped t;
    try {
      t = tf_buffer_->lookupTransform(follower_, target_frame_, tf2::TimePointZero);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000, "waiting: %s", ex.what());
      return;
    }

    double dx = t.transform.translation.x;
    double dy = t.transform.translation.y;
    double dist = std::sqrt(dx*dx + dy*dy);

    tf2::Quaternion q(
      t.transform.rotation.x, t.transform.rotation.y, 
      t.transform.rotation.z, t.transform.rotation.w);
    tf2::Matrix3x3 m(q);
    double roll, pitch, yaw;
    m.getRPY(roll, pitch, yaw);

    geometry_msgs::msg::Twist cmd;
    if (dist > dist_tol_) {
      cmd.linear.x = 0.5 * dist;
    }
    if (std::abs(yaw) > ang_tol_) {
      cmd.angular.z = 2.0 * yaw;
    }
    publisher_->publish(cmd);
  }

  std::string target_frame_, follower_;
  double dist_tol_, ang_tol_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TurtleFollower>());
  rclcpp::shutdown();
  return 0;
}