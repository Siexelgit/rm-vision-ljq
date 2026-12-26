#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <autoaim_msgs/msg/orienta.hpp>

class GimbalTf : public rclcpp::Node
{
public:
  GimbalTf() : Node("gimbal_tf")
  {
    parent_frame_ = declare_parameter<std::string>("parent_frame", "base_link");
    child_frame_ = declare_parameter<std::string>("child_frame", "gimbal_link");
    broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    sub_ = create_subscription<autoaim_msgs::msg::Orienta>(
      "/imu/quaternion", rclcpp::SensorDataQoS(),
      std::bind(&GimbalTf::callback, this, std::placeholders::_1));
  }

private:
  void callback(const autoaim_msgs::msg::Orienta::SharedPtr msg)
  {
    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = now();
    tf.header.frame_id = parent_frame_;
    tf.child_frame_id = child_frame_;
    tf.transform.rotation.w = msg->w;
    tf.transform.rotation.x = msg->x;
    tf.transform.rotation.y = msg->y;
    tf.transform.rotation.z = msg->z;
    broadcaster_->sendTransform(tf);
  }

  std::string parent_frame_;
  std::string child_frame_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> broadcaster_;
  rclcpp::Subscription<autoaim_msgs::msg::Orienta>::SharedPtr sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GimbalTf>());
  rclcpp::shutdown();
  return 0;
}
