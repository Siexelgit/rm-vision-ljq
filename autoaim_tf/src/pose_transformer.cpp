#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2/time.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

class PoseTransformer : public rclcpp::Node
{
public:
  PoseTransformer() : Node("pose_transformer")
  {
    target_frame_ = declare_parameter<std::string>("target_frame", "base_link");
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/target_pose_base", 10);
    sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "/target_pose", 10,
      std::bind(&PoseTransformer::callback, this, std::placeholders::_1));
  }

private:
  void callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    geometry_msgs::msg::PoseStamped out;
    try {
      out = tf_buffer_->transform(*msg, target_frame_, tf2::durationFromSec(0.05));
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "tf failed: %s", ex.what());
      return;
    }
    pub_->publish(out);
    RCLCPP_INFO(get_logger(), "cam (%.3f %.3f %.3f) -> base (%.3f %.3f %.3f)",
      msg->pose.position.x, msg->pose.position.y, msg->pose.position.z,
      out.pose.position.x, out.pose.position.y, out.pose.position.z);
  }

  std::string target_frame_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PoseTransformer>());
  rclcpp::shutdown();
  return 0;
}
