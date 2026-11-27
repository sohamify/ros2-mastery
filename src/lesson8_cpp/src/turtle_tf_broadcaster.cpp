#include <memory>
#include <string>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_ros/transform_broadcaster.h"
#include "turtlesim/msg/pose.hpp"

class TurtleTfBroadcaster : public rclcpp::Node
{
public:
  TurtleTfBroadcaster()
  : Node("turtle_tf_broadcaster_cpp")
  {
    turtle_name_ = declare_parameter<std::string>("turtle_name", "turtle1");
    broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    pose_sub_ = create_subscription<turtlesim::msg::Pose>(
      turtle_name_ + "/pose", 10,
      [this](const turtlesim::msg::Pose & pose) { on_pose(pose); });
  }

private:
  void on_pose(const turtlesim::msg::Pose & pose)
  {
    geometry_msgs::msg::TransformStamped t;
    t.header.stamp = now();
    t.header.frame_id = "world";
    t.child_frame_id = turtle_name_;
    t.transform.translation.x = pose.x;
    t.transform.translation.y = pose.y;
    t.transform.translation.z = 0.0;

    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, pose.theta);   // tf2's own conversion (same formula as ours)
    t.transform.rotation.x = q.x();
    t.transform.rotation.y = q.y();
    t.transform.rotation.z = q.z();
    t.transform.rotation.w = q.w();

    broadcaster_->sendTransform(t);
  }

  std::string turtle_name_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> broadcaster_;
  rclcpp::Subscription<turtlesim::msg::Pose>::SharedPtr pose_sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TurtleTfBroadcaster>());
  rclcpp::shutdown();
  return 0;
}