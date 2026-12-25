#ifndef TARGET_POSE_TARGET_CORE_HPP_
#define TARGET_POSE_TARGET_CORE_HPP_

#include <vector>

#include <opencv2/core.hpp>

namespace target_pose
{

struct DetectParams
{
  double min_area_ratio{0.004};
  double max_area_ratio{0.90};
  double square_tol{0.25};
  double inner_ratio_min{0.40};
  double inner_ratio_max{0.75};
  double circle_ratio_min{0.05};
  double circle_ratio_max{0.25};
  int min_side_px{20};
};

struct Detection
{
  bool found{false};
  std::vector<cv::Point2f> corners;
  double outer_area{0.0};
};

struct PoseParams
{
  double board_size_m{0.200};
  double max_reproj_px{4.0};
  double smooth_alpha{0.55};
};

struct Pose
{
  bool valid{false};
  cv::Vec3d rvec;
  cv::Vec3d tvec;
  double reproj_rms{0.0};
  double distance{0.0};
};

std::vector<cv::Point3f> makeObjectPoints(double board_size_m);

std::vector<cv::Point2f> orderCorners(const std::vector<cv::Point2f> & pts);

Detection detectTarget(const cv::Mat & gray, const DetectParams & params);

class PoseSolver
{
public:
  PoseSolver(const cv::Mat & camera_matrix, const cv::Mat & dist_coeffs, const PoseParams & params);

  Pose solve(const std::vector<cv::Point2f> & corners);

  void reset();

  bool hasPrevious() const { return has_prev_; }

private:
  cv::Mat K_;
  cv::Mat D_;
  PoseParams params_;
  std::vector<cv::Point3f> object_;

  bool has_prev_{false};
  cv::Vec3d t_prev_;
  cv::Matx33d R_prev_{1, 0, 0, 0, 1, 0, 0, 0, 1};
};

}

#endif
