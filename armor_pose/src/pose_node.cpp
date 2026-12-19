#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#if __has_include(<cv_bridge/cv_bridge.hpp>)
#include <cv_bridge/cv_bridge.hpp>
#else
#include <cv_bridge/cv_bridge.h>
#endif
#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/exact_time.h>
#include <opencv2/opencv.hpp>

#include "armor_interfaces/msg/armors.hpp"
#include "armor_interfaces/msg/armor_pose.hpp"
#include "armor_interfaces/msg/armor_pose_array.hpp"
#include "armor_pose/pose_core.hpp"

using Armors = armor_interfaces::msg::Armors;
using ArmorPose = armor_interfaces::msg::ArmorPose;
using ArmorPoseArray = armor_interfaces::msg::ArmorPoseArray;
using Image = sensor_msgs::msg::Image;
using SyncPolicy = message_filters::sync_policies::ExactTime<Armors, Image>;

class PoseNode : public rclcpp::Node
{
public:
    PoseNode()
    : Node("armor_pose_node"),
      armors_sub_(this, "/armor_detector/armors"),
      image_sub_(this, "/armor_detector/result_image"),
      sync_(SyncPolicy(10), armors_sub_, image_sub_)
    {
        this->declare_parameter<std::string>("camera_file", "");
        this->declare_parameter<double>("bar_center_dist_mm", 135.0);
        this->declare_parameter<double>("bar_length_mm", 55.0);
        model_.bar_center_dist_mm = static_cast<float>(this->get_parameter("bar_center_dist_mm").as_double());
        model_.bar_length_mm = static_cast<float>(this->get_parameter("bar_length_mm").as_double());

        const std::string path = this->get_parameter("camera_file").as_string();
        if (path.empty()) {
            RCLCPP_ERROR(this->get_logger(), "参数 camera_file 未指定");
            throw std::runtime_error("camera_file required");
        }
        cv::FileStorage fs(path, cv::FileStorage::READ);
        if (!fs.isOpened()) {
            RCLCPP_ERROR(this->get_logger(), "打不开标定文件: %s", path.c_str());
            throw std::runtime_error("camera_file open failed");
        }
        fs["camera_matrix"] >> K_;
        fs["distortion_coefficients"] >> D_;
        RCLCPP_INFO(this->get_logger(), "已载入内参: %s", path.c_str());

        poses_pub_ = this->create_publisher<ArmorPoseArray>(
            "/armor_pose/poses", rclcpp::QoS(rclcpp::KeepLast(1)).reliable());
        debug_pub_ = this->create_publisher<Image>(
            "/armor_pose/debug_image", rclcpp::QoS(rclcpp::KeepLast(1)).reliable());
        sync_.registerCallback(
            std::bind(&PoseNode::onFrame, this, std::placeholders::_1, std::placeholders::_2));
    }

private:
    void onFrame(const Armors::ConstSharedPtr & armors, const Image::ConstSharedPtr & img)
    {
        cv::Mat vis;
        try {
            vis = cv_bridge::toCvShare(img, "bgr8")->image.clone();
        } catch (const cv_bridge::Exception & e) {
            RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                                  "转换失败: %s", e.what());
            return;
        }

        ArmorPoseArray out;
        out.header = armors->header;
        const std::vector<cv::Point3f> obj = armor_pose::makeObjectPoints(model_);

        for (const auto & a : armors->armors) {
            std::vector<cv::Point2f> pts;
            pts.reserve(4);
            for (int k = 0; k < 4; ++k) pts.emplace_back(a.kpts[2 * k], a.kpts[2 * k + 1]);

            const armor_pose::PoseResult res = armor_pose::solvePose(pts, K_, D_, model_);
            if (!res.valid) continue;

            ArmorPose p;
            p.color = a.color;
            for (int i = 0; i < 3; ++i) {
                p.rvec[i] = res.rvec[i];
                p.tvec[i] = res.tvec[i];
            }
            p.rms = static_cast<float>(res.rms_px);
            out.poses.push_back(p);

            std::vector<cv::Point2f> proj;
            cv::projectPoints(obj, res.rvec, res.tvec, K_, D_, proj);
            for (int k = 0; k < 4; ++k) {
                cv::circle(vis, pts[k], 3, cv::Scalar(255, 0, 0), -1);
                cv::circle(vis, proj[k], 3, cv::Scalar(0, 0, 255), -1);
                cv::line(vis, proj[k], proj[(k + 1) % 4], cv::Scalar(0, 255, 0), 1);
            }
        }

        poses_pub_->publish(out);

        cv_bridge::CvImage dbg;
        dbg.header = armors->header;
        dbg.encoding = "bgr8";
        dbg.image = vis;
        debug_pub_->publish(*dbg.toImageMsg());
    }

    message_filters::Subscriber<Armors> armors_sub_;
    message_filters::Subscriber<Image> image_sub_;
    message_filters::Synchronizer<SyncPolicy> sync_;
    rclcpp::Publisher<ArmorPoseArray>::SharedPtr poses_pub_;
    rclcpp::Publisher<Image>::SharedPtr debug_pub_;
    cv::Mat K_;
    cv::Mat D_;
    armor_pose::BoardModel model_{135.0f, 55.0f};
};

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    try {
        rclcpp::spin(std::make_shared<PoseNode>());
    } catch (const std::exception & e) {
        RCLCPP_FATAL(rclcpp::get_logger("armor_pose_node"), "%s", e.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
