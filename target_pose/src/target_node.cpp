#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <cv_bridge/cv_bridge.hpp>

#include <cmath>
#include <cstdio>
#include <memory>
#include <string>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "target_pose/target_core.hpp"

namespace
{

geometry_msgs::msg::Quaternion quatFromRvec(const cv::Vec3d & rvec)
{
  cv::Matx33d R;
  cv::Rodrigues(rvec, R);
  const double tr = R(0, 0) + R(1, 1) + R(2, 2);
  double w = 1.0;
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  if (tr > 0.0) {
    const double s = std::sqrt(tr + 1.0) * 2.0;
    w = 0.25 * s;
    x = (R(2, 1) - R(1, 2)) / s;
    y = (R(0, 2) - R(2, 0)) / s;
    z = (R(1, 0) - R(0, 1)) / s;
  } else if (R(0, 0) > R(1, 1) && R(0, 0) > R(2, 2)) {
    const double s = std::sqrt(1.0 + R(0, 0) - R(1, 1) - R(2, 2)) * 2.0;
    w = (R(2, 1) - R(1, 2)) / s;
    x = 0.25 * s;
    y = (R(0, 1) + R(1, 0)) / s;
    z = (R(0, 2) + R(2, 0)) / s;
  } else if (R(1, 1) > R(2, 2)) {
    const double s = std::sqrt(1.0 + R(1, 1) - R(0, 0) - R(2, 2)) * 2.0;
    w = (R(0, 2) - R(2, 0)) / s;
    x = (R(0, 1) + R(1, 0)) / s;
    y = 0.25 * s;
    z = (R(1, 2) + R(2, 1)) / s;
  } else {
    const double s = std::sqrt(1.0 + R(2, 2) - R(0, 0) - R(1, 1)) * 2.0;
    w = (R(1, 0) - R(0, 1)) / s;
    x = (R(0, 2) + R(2, 0)) / s;
    y = (R(1, 2) + R(2, 1)) / s;
    z = 0.25 * s;
  }
  geometry_msgs::msg::Quaternion q;
  q.w = w;
  q.x = x;
  q.y = y;
  q.z = z;
  return q;
}

}

class TargetPoseNode : public rclcpp::Node
{
public:
  TargetPoseNode() : Node("target_pose")
  {
    camera_file_ = this->declare_parameter<std::string>("camera_file", "camera.yml");
    board_size_mm_ = this->declare_parameter<double>("board_size_mm", 200.0);
    smooth_alpha_ = this->declare_parameter<double>("smooth_alpha", 0.55);
    max_reproj_px_ = this->declare_parameter<double>("max_reproj_px", 6.0);
    frame_id_ = this->declare_parameter<std::string>("frame_id", "camera_optical_frame");
    lost_reset_ = this->declare_parameter<int>("lost_reset", 10);

    if (!loadCamera()) {
      RCLCPP_ERROR(this->get_logger(), "cannot load camera file: %s", camera_file_.c_str());
      return;
    }

    pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
      "target_pose", rclcpp::QoS(rclcpp::KeepLast(1)).reliable());
    debug_pub_ = this->create_publisher<sensor_msgs::msg::Image>(
      "target_pose/debug_image", rclcpp::QoS(rclcpp::KeepLast(1)).best_effort());

    image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
      "image_raw", rclcpp::QoS(rclcpp::KeepLast(1)).reliable(),
      std::bind(&TargetPoseNode::onImage, this, std::placeholders::_1));

    RCLCPP_INFO(this->get_logger(), "target_pose ready, board=%.1fmm, calib=%dx%d",
      board_size_mm_, cal_w_, cal_h_);
  }

private:
  bool loadCamera()
  {
    cv::FileStorage fs(camera_file_, cv::FileStorage::READ);
    if (!fs.isOpened()) {
      return false;
    }
    fs["camera_matrix"] >> K_raw_;
    fs["distortion_coefficients"] >> D_;
    cal_w_ = static_cast<int>(fs["image_width"]);
    cal_h_ = static_cast<int>(fs["image_height"]);
    if (K_raw_.empty() || D_.empty()) {
      return false;
    }
    if (K_raw_.type() != CV_64F) {
      K_raw_.convertTo(K_raw_, CV_64F);
    }
    if (D_.type() != CV_64F) {
      D_.convertTo(D_, CV_64F);
    }
    return true;
  }

  void ensureSolver(int width, int height)
  {
    if (solver_) {
      return;
    }
    cv::Mat K = K_raw_.clone();
    if (cal_w_ > 0 && cal_h_ > 0 && (width != cal_w_ || height != cal_h_)) {
      const double sx = static_cast<double>(width) / cal_w_;
      const double sy = static_cast<double>(height) / cal_h_;
      K.at<double>(0, 0) *= sx;
      K.at<double>(0, 2) *= sx;
      K.at<double>(1, 1) *= sy;
      K.at<double>(1, 2) *= sy;
      RCLCPP_INFO(this->get_logger(), "intrinsics scaled %.3fx%.3f -> %dx%d", sx, sy, width, height);
    }
    target_pose::PoseParams pp;
    pp.board_size_m = board_size_mm_ / 1000.0;
    pp.max_reproj_px = max_reproj_px_;
    pp.smooth_alpha = smooth_alpha_;
    solver_ = std::make_unique<target_pose::PoseSolver>(K, D_, pp);
    K_ = K;
  }

  void onImage(const sensor_msgs::msg::Image::ConstSharedPtr msg)
  {
    if (K_raw_.empty()) {
      return;
    }
    ensureSolver(static_cast<int>(msg->width), static_cast<int>(msg->height));
    if (!solver_) {
      return;
    }

    cv_bridge::CvImagePtr cv_ptr;
    try {
      cv_ptr = cv_bridge::toCvCopy(msg, "bgr8");
    } catch (const cv_bridge::Exception & e) {
      RCLCPP_WARN(this->get_logger(), "cv_bridge: %s", e.what());
      return;
    }

    cv::Mat gray;
    cv::cvtColor(cv_ptr->image, gray, cv::COLOR_BGR2GRAY);

    const double ds = (gray.cols > 800) ? 0.5 : 1.0;
    cv::Mat work = gray;
    if (ds != 1.0) {
      cv::resize(gray, work, cv::Size(), ds, ds, cv::INTER_AREA);
    }

    target_pose::Detection det = target_pose::detectTarget(work, detect_params_);
    if (det.found && ds != 1.0) {
      const float inv = static_cast<float>(1.0 / ds);
      for (auto & p : det.corners) {
        p.x *= inv;
        p.y *= inv;
      }
      cv::cornerSubPix(gray, det.corners, cv::Size(5, 5), cv::Size(-1, -1),
        cv::TermCriteria(cv::TermCriteria::EPS + cv::TermCriteria::MAX_ITER, 30, 0.01));
    }

    if (!det.found) {
      ++lost_;
      if (lost_ >= lost_reset_) {
        solver_->reset();
      }
      if (++fail_count_ % 60 == 1) {
        cv::imwrite("/tmp/fail_raw.png", cv_ptr->image);
        RCLCPP_WARN(this->get_logger(), "saved /tmp/fail_raw.png");
      }
      drawDebug(cv_ptr->image, det, target_pose::Pose{});
      return;
    }
    lost_ = 0;

    const target_pose::Pose pose = solver_->solve(det.corners);
    if (!pose.valid) {
      drawDebug(cv_ptr->image, det, pose);
      return;
    }

    geometry_msgs::msg::PoseStamped out;
    out.header.stamp = msg->header.stamp;
    out.header.frame_id = frame_id_;
    out.pose.position.x = pose.tvec[0];
    out.pose.position.y = pose.tvec[1];
    out.pose.position.z = pose.tvec[2];
    geometry_msgs::msg::Quaternion q = quatFromRvec(pose.rvec);
    if (has_last_q_) {
      const double dot = q.x * last_q_.x + q.y * last_q_.y + q.z * last_q_.z + q.w * last_q_.w;
      if (dot < 0.0) {
        q.x = -q.x;
        q.y = -q.y;
        q.z = -q.z;
        q.w = -q.w;
      }
    }
    last_q_ = q;
    has_last_q_ = true;
    out.pose.orientation = q;
    pose_pub_->publish(out);

    drawDebug(cv_ptr->image, det, pose);
  }

  void drawDebug(cv::Mat & img, const target_pose::Detection & det,
    const target_pose::Pose & pose)
  {
    if (det.found && det.corners.size() == 4) {
      for (int i = 0; i < 4; ++i) {
        cv::circle(img, det.corners[i], 6, cv::Scalar(255, 128, 0), 2);
      }
    }

    if (pose.valid) {
      std::vector<cv::Point2f> reproj;
      cv::projectPoints(target_pose::makeObjectPoints(board_size_mm_ / 1000.0),
        pose.rvec, pose.tvec, K_, D_, reproj);
      for (int i = 0; i < 4; ++i) {
        cv::circle(img, reproj[i], 3, cv::Scalar(0, 0, 255), -1);
      }
      cv::drawFrameAxes(img, K_, D_, pose.rvec, pose.tvec,
        static_cast<float>(board_size_mm_ / 1000.0 * 0.75));
    }

    char buf[160];
    if (pose.valid) {
      snprintf(buf, sizeof(buf), "d=%.3fm rms=%.2fpx", pose.distance, pose.reproj_rms);
    } else if (det.found) {
      snprintf(buf, sizeof(buf), "pose rejected");
    } else {
      snprintf(buf, sizeof(buf), "no target");
    }
    cv::putText(img, buf, cv::Point(12, 34), cv::FONT_HERSHEY_SIMPLEX, 0.8,
      cv::Scalar(0, 255, 0), 2);

    std_msgs::msg::Header hdr;
    hdr.stamp = this->now();
    hdr.frame_id = frame_id_;
    cv::Mat small;
    cv::resize(img, small, cv::Size(), 0.5, 0.5);
    debug_pub_->publish(*cv_bridge::CvImage(hdr, "bgr8", small).toImageMsg());
  }

  std::string camera_file_;
  std::string frame_id_;
  double board_size_mm_{200.0};
  double smooth_alpha_{0.55};
  double max_reproj_px_{4.0};
  int lost_reset_{10};
  int cal_w_{0};
  int cal_h_{0};
  int lost_{0};
  int fail_count_{0};
  geometry_msgs::msg::Quaternion last_q_;
  bool has_last_q_{false};

  cv::Mat K_raw_;
  cv::Mat K_;
  cv::Mat D_;
  target_pose::DetectParams detect_params_;
  std::unique_ptr<target_pose::PoseSolver> solver_;

  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr debug_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TargetPoseNode>());
  rclcpp::shutdown();
  return 0;
}
