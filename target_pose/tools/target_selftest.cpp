#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "target_pose/target_core.hpp"

namespace
{

cv::Mat loadCameraOrDefault(const std::string & path, cv::Mat & D, int & cal_w, int & cal_h)
{
  cv::Mat K;
  if (!path.empty()) {
    cv::FileStorage fs(path, cv::FileStorage::READ);
    if (fs.isOpened()) {
      fs["camera_matrix"] >> K;
      fs["distortion_coefficients"] >> D;
      cal_w = static_cast<int>(fs["image_width"]);
      cal_h = static_cast<int>(fs["image_height"]);
      if (!K.empty() && K.type() != CV_64F) {
        K.convertTo(K, CV_64F);
      }
      if (!D.empty() && D.type() != CV_64F) {
        D.convertTo(D, CV_64F);
      }
    }
  }
  if (K.empty()) {
    K = (cv::Mat_<double>(3, 3) << 1834.300, 0.0, 688.185, 0.0, 1837.121, 542.952, 0.0, 0.0, 1.0);
    D = cv::Mat::zeros(5, 1, CV_64F);
    cal_w = 1376;
    cal_h = 1088;
  }
  return K;
}

cv::Mat render(const cv::Mat & tpl, const std::vector<cv::Point2f> & tpl_quad,
  const std::vector<cv::Point3f> & object, const cv::Mat & K, const cv::Vec3d & rvec,
  const cv::Vec3d & tvec, int width, int height, double noise_sigma)
{
  const cv::Mat zero_d = cv::Mat::zeros(5, 1, CV_64F);
  std::vector<cv::Point2f> projected;
  cv::projectPoints(object, rvec, tvec, K, zero_d, projected);

  const cv::Mat M = cv::getPerspectiveTransform(tpl_quad, projected);
  cv::Mat canvas;
  cv::warpPerspective(tpl, canvas, M, cv::Size(width, height), cv::INTER_LINEAR,
    cv::BORDER_CONSTANT, cv::Scalar(255));
  cv::GaussianBlur(canvas, canvas, cv::Size(3, 3), 0.8);

  if (noise_sigma > 0.0) {
    cv::Mat noise(canvas.size(), CV_16SC1);
    cv::randn(noise, cv::Scalar(0), cv::Scalar(noise_sigma));
    cv::Mat acc;
    canvas.convertTo(acc, CV_16SC1);
    acc += noise;
    acc.convertTo(canvas, CV_8UC1);
  }
  return canvas;
}

}

int main(int argc, char ** argv)
{
  std::string tpl_path = "target_board/target.png";
  std::string cam_path;
  double board_mm = 200.0;

  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--template" && i + 1 < argc) {
      tpl_path = argv[++i];
    } else if (a == "--camera" && i + 1 < argc) {
      cam_path = argv[++i];
    } else if (a == "--board-mm" && i + 1 < argc) {
      board_mm = std::atof(argv[++i]);
    }
  }

  cv::Mat D;
  int cal_w = 0;
  int cal_h = 0;
  const cv::Mat K = loadCameraOrDefault(cam_path, D, cal_w, cal_h);
  const int width = cal_w > 0 ? cal_w : 1376;
  const int height = cal_h > 0 ? cal_h : 1088;

  cv::Mat tpl = cv::imread(tpl_path, cv::IMREAD_GRAYSCALE);
  if (tpl.empty()) {
    printf("template not found: %s\n", tpl_path.c_str());
    printf("usage: target_selftest --template <png> [--camera camera.yml] [--board-mm 200]\n");
    return 1;
  }

  target_pose::DetectParams dp;
  const target_pose::Detection tpl_det = target_pose::detectTarget(tpl, dp);
  if (!tpl_det.found) {
    printf("template detection failed\n");
    return 1;
  }
  printf("template: %s  %dx%d  board=%.1fmm  image=%dx%d\n",
    tpl_path.c_str(), tpl.cols, tpl.rows, board_mm, width, height);

  const std::vector<cv::Point3f> object = target_pose::makeObjectPoints(board_mm / 1000.0);

  target_pose::PoseParams pp;
  pp.board_size_m = board_mm / 1000.0;
  pp.smooth_alpha = 0.0;
  pp.max_reproj_px = 6.0;

  printf("%-7s %-6s %-6s %-9s %-8s %-8s\n", "z_t", "yaw", "pitch", "z_est", "err%", "rms_px");
  int total = 0;
  int miss = 0;
  double worst = 0.0;

  const double zs[] = {0.8, 1.5, 2.5};
  const double angles[] = {-30.0, -15.0, 0.0, 15.0, 30.0};

  for (double z : zs) {
    for (double yaw : angles) {
      for (double pitch : angles) {
        ++total;
        cv::Vec3d rv(pitch * M_PI / 180.0, yaw * M_PI / 180.0, 0.0);
        const cv::Vec3d tv(0.0, 0.0, z);
        const cv::Mat canvas = render(tpl, tpl_det.corners, object, K, rv, tv,
          width, height, 3.0);
        const target_pose::Detection det = target_pose::detectTarget(canvas, dp);
        if (!det.found) {
          ++miss;
          printf("%-7.2f %-6.0f %-6.0f %-9s %-8s %-8s\n", z, yaw, pitch, "MISS", "-", "-");
          continue;
        }
        target_pose::PoseSolver solver(K, cv::Mat::zeros(5, 1, CV_64F), pp);
        const target_pose::Pose pose = solver.solve(det.corners);
        if (!pose.valid) {
          ++miss;
          printf("%-7.2f %-6.0f %-6.0f %-9s %-8s %-8s\n", z, yaw, pitch, "INVALID", "-", "-");
          continue;
        }
        const double err = std::fabs(pose.tvec[2] - z) / z * 100.0;
        if (err > worst) {
          worst = err;
        }
        if (err > 5.0 || pose.reproj_rms > 3.0) {
          printf("%-7.2f %-6.0f %-6.0f %-9.4f %-8.2f %-8.3f\n",
            z, yaw, pitch, pose.tvec[2], err, pose.reproj_rms);
        }
      }
    }
  }

  printf("---\ncases=%d miss=%d worst_z_err=%.2f%%\n", total, miss, worst);
  return (miss == 0 && worst < 10.0) ? 0 : 2;
}
