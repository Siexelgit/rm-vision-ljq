#pragma once

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#if __has_include(<cv_bridge/cv_bridge.hpp>)
#include <cv_bridge/cv_bridge.hpp>
#else
#include <cv_bridge/cv_bridge.h>
#endif

#include "armor_detector/armor_core.hpp"
#include "armor_interfaces/msg/armors.hpp"

namespace armor_detector
{

class ArmorDetectorNode : public rclcpp::Node
{
public:
    explicit ArmorDetectorNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
    void imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr msg);

    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub_;
    rclcpp::Publisher<armor_interfaces::msg::Armors>::SharedPtr armors_pub_;

    SegParam seg_param_;
    LightBarFilterParam bar_filter_param_;
    PairParam pair_param_;
};

} // namespace armor_detector
