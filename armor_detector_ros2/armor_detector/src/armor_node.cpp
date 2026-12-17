#include "armor_detector/armor_node.hpp"

namespace armor_detector
{

ArmorDetectorNode::ArmorDetectorNode(const rclcpp::NodeOptions & options)
: Node("armor_detector", options)
{
    this->declare_parameter<std::string>("image_topic", "/image_raw");
    this->declare_parameter<std::string>("result_topic", "/armor_detector/result_image");
    this->declare_parameter<std::string>("armors_topic", "/armor_detector/armors");

    std::string image_topic = this->get_parameter("image_topic").as_string();
    std::string result_topic = this->get_parameter("result_topic").as_string();
    std::string armors_topic = this->get_parameter("armors_topic").as_string();

    auto sub_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile();

    image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
        image_topic, sub_qos,
        std::bind(&ArmorDetectorNode::imageCallback, this, std::placeholders::_1));
    RCLCPP_INFO(this->get_logger(), "订阅话题: %s", image_topic.c_str());

    image_pub_ = this->create_publisher<sensor_msgs::msg::Image>(
        result_topic, rclcpp::QoS(rclcpp::KeepLast(1)).reliable());
    RCLCPP_INFO(this->get_logger(), "发布结果图: %s", result_topic.c_str());

    armors_pub_ = this->create_publisher<armor_interfaces::msg::Armors>(
        armors_topic, rclcpp::QoS(rclcpp::KeepLast(1)).reliable());
    RCLCPP_INFO(this->get_logger(), "发布检测消息: %s", armors_topic.c_str());

    seg_param_ = SegParam{};
    bar_filter_param_ = LightBarFilterParam{};
    pair_param_ = PairParam{};

    this->declare_parameter<int>("red_diff_thresh", seg_param_.red_diff_thresh);
    this->declare_parameter<int>("blue_diff_thresh", seg_param_.blue_diff_thresh);
    this->declare_parameter<double>("width_ratio_max", pair_param_.width_ratio_max);
    this->declare_parameter<double>("y_diff_norm_max", pair_param_.y_diff_norm_max);
    this->declare_parameter<double>("roi_min_gray", pair_param_.roi_min_gray);
    this->declare_parameter<double>("roi_min_std", pair_param_.roi_min_std);

    seg_param_.red_diff_thresh = this->get_parameter("red_diff_thresh").as_int();
    seg_param_.blue_diff_thresh = this->get_parameter("blue_diff_thresh").as_int();
    pair_param_.width_ratio_max = static_cast<float>(this->get_parameter("width_ratio_max").as_double());
    pair_param_.y_diff_norm_max = static_cast<float>(this->get_parameter("y_diff_norm_max").as_double());
    pair_param_.roi_min_gray = static_cast<float>(this->get_parameter("roi_min_gray").as_double());
    pair_param_.roi_min_std = static_cast<float>(this->get_parameter("roi_min_std").as_double());

    RCLCPP_INFO(this->get_logger(), "ArmorDetector 节点已就绪，等待图像...");
}

void ArmorDetectorNode::imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr msg)
{
    cv_bridge::CvImageConstPtr cv_ptr;
    try
    {
        cv_ptr = cv_bridge::toCvShare(msg, "bgr8");
    }
    catch (cv_bridge::Exception & e)
    {
        RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
            "cv_bridge 转换失败: %s (encoding=%s)", e.what(), msg->encoding.c_str());
        return;
    }

    cv::Mat frame = cv_ptr->image.clone();

    ArmorDetectResult det_result = detectArmorCoreEx(
        frame, seg_param_, bar_filter_param_, pair_param_);

    drawArmor(frame, det_result.armors);

    if (det_result.final_armors > 0)
    {
        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 500,
            "检测到 %zu 个装甲板 (灯条=%zu, 候选=%zu)",
            det_result.final_armors, det_result.total_light_bars, det_result.candidates_after_pairing);
    }

    armor_interfaces::msg::Armors armors_msg;
    armors_msg.header = msg->header;
    for (const auto & arm : det_result.armors)
    {
        armor_interfaces::msg::Armor a;
        a.color = static_cast<uint8_t>(arm.color);
        for (int k = 0; k < 4; k++)
        {
            a.kpts[2 * k]     = arm.kpts[k].x;
            a.kpts[2 * k + 1] = arm.kpts[k].y;
        }
        armors_msg.armors.push_back(a);
    }
    armors_pub_->publish(armors_msg);

    cv_bridge::CvImage cv_image;
    cv_image.header = msg->header;
    cv_image.encoding = "bgr8";
    cv_image.image = frame;
    image_pub_->publish(*cv_image.toImageMsg());
}

} // namespace armor_detector
