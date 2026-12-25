#include "target_pose/target_core.hpp"

#include <algorithm>
#include <cmath>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

namespace target_pose
{

namespace
{

void rotToQuat(const cv::Matx33d & R, double & w, double & x, double & y, double & z)
{
  const double tr = R(0, 0) + R(1, 1) + R(2, 2);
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
}

void quatToRot(double w, double x, double y, double z, cv::Matx33d & R)
{
  const double n = std::sqrt(w * w + x * x + y * y + z * z);
  w /= n;
  x /= n;
  y /= n;
  z /= n;
  R(0, 0) = 1.0 - 2.0 * (y * y + z * z);
  R(0, 1) = 2.0 * (x * y - w * z);
  R(0, 2) = 2.0 * (x * z + w * y);
  R(1, 0) = 2.0 * (x * y + w * z);
  R(1, 1) = 1.0 - 2.0 * (x * x + z * z);
  R(1, 2) = 2.0 * (y * z - w * x);
  R(2, 0) = 2.0 * (x * z - w * y);
  R(2, 1) = 2.0 * (y * z + w * x);
  R(2, 2) = 1.0 - 2.0 * (x * x + y * y);
}

void slerpInto(double & w0, double & x0, double & y0, double & z0,
  double w1, double x1, double y1, double z1, double t)
{
  double dot = w0 * w1 + x0 * x1 + y0 * y1 + z0 * z1;
  if (dot < 0.0) {
    w1 = -w1;
    x1 = -x1;
    y1 = -y1;
    z1 = -z1;
    dot = -dot;
  }
  double a = 0.0;
  double b = 0.0;
  if (dot > 0.9995) {
    a = 1.0 - t;
    b = t;
  } else {
    const double th = std::acos(std::min(1.0, dot));
    const double s = std::sin(th);
    a = std::sin((1.0 - t) * th) / s;
    b = std::sin(t * th) / s;
  }
  const double w = a * w0 + b * w1;
  const double x = a * x0 + b * x1;
  const double y = a * y0 + b * y1;
  const double z = a * z0 + b * z1;
  const double n = std::sqrt(w * w + x * x + y * y + z * z);
  w0 = w / n;
  x0 = x / n;
  y0 = y / n;
  z0 = z / n;
}

double reprojRms(const std::vector<cv::Point3f> & object, const std::vector<cv::Point2f> & image,
  const cv::Mat & K, const cv::Mat & D, const cv::Vec3d & rvec, const cv::Vec3d & tvec)
{
  std::vector<cv::Point2f> proj;
  cv::projectPoints(object, rvec, tvec, K, D, proj);
  double sum = 0.0;
  for (size_t i = 0; i < proj.size(); ++i) {
    const double dx = proj[i].x - image[i].x;
    const double dy = proj[i].y - image[i].y;
    sum += dx * dx + dy * dy;
  }
  return std::sqrt(sum / static_cast<double>(proj.size()));
}

}

std::vector<cv::Point3f> makeObjectPoints(double board_size_m)
{
  const float h = static_cast<float>(board_size_m * 0.5);
  return {
    cv::Point3f(-h, h, 0.0f),
    cv::Point3f(h, h, 0.0f),
    cv::Point3f(h, -h, 0.0f),
    cv::Point3f(-h, -h, 0.0f)
  };
}

std::vector<cv::Point2f> orderCorners(const std::vector<cv::Point2f> & pts)
{
  std::vector<cv::Point2f> out(4);
  if (pts.size() != 4) {
    return out;
  }
  float s_min = 1e18f;
  float s_max = -1e18f;
  float d_min = 1e18f;
  float d_max = -1e18f;
  int i_tl = 0;
  int i_br = 0;
  int i_tr = 0;
  int i_bl = 0;
  for (int i = 0; i < 4; ++i) {
    const float s = pts[i].x + pts[i].y;
    const float d = pts[i].x - pts[i].y;
    if (s < s_min) {
      s_min = s;
      i_tl = i;
    }
    if (s > s_max) {
      s_max = s;
      i_br = i;
    }
    if (d > d_max) {
      d_max = d;
      i_tr = i;
    }
    if (d < d_min) {
      d_min = d;
      i_bl = i;
    }
  }
  out[0] = pts[i_tl];
  out[1] = pts[i_tr];
  out[2] = pts[i_br];
  out[3] = pts[i_bl];
  return out;
}

static bool isTargetCandidate(const std::vector<std::vector<cv::Point>> & contours,
  const std::vector<cv::Vec4i> & hierarchy, int i, double img_area,
  const DetectParams & params, double & out_area)
{
  const double area = std::fabs(cv::contourArea(contours[i]));
  if (area < img_area * params.min_area_ratio || area > img_area * params.max_area_ratio) {
    return false;
  }
  const cv::RotatedRect box = cv::minAreaRect(contours[i]);
  const double w = std::max(box.size.width, box.size.height);
  const double h = std::min(box.size.width, box.size.height);
  if (w < params.min_side_px || (w - h) / w > params.square_tol) {
    return false;
  }
  const int child = hierarchy[i][2];
  if (child < 0) {
    return false;
  }
  const double inner_area = std::fabs(cv::contourArea(contours[child]));
  const double inner_ratio = inner_area / area;
  if (inner_ratio < params.inner_ratio_min || inner_ratio > params.inner_ratio_max) {
    return false;
  }
  const int grand = hierarchy[child][2];
  if (grand < 0) {
    return false;
  }
  const double circle_ratio = std::fabs(cv::contourArea(contours[grand])) / inner_area;
  if (circle_ratio < params.circle_ratio_min || circle_ratio > params.circle_ratio_max) {
    return false;
  }
  out_area = area;
  return true;
}

static bool findInBinary(const cv::Mat & bw, double img_area, const DetectParams & params,
  std::vector<cv::Point2f> & corners, double & area)
{
  std::vector<std::vector<cv::Point>> contours;
  std::vector<cv::Vec4i> hierarchy;
  cv::findContours(bw, contours, hierarchy, cv::RETR_TREE, cv::CHAIN_APPROX_SIMPLE);
  if (hierarchy.empty()) {
    return false;
  }
  double best_area = 0.0;
  int best = -1;
  for (size_t i = 0; i < contours.size(); ++i) {
    double a = 0.0;
    if (!isTargetCandidate(contours, hierarchy, static_cast<int>(i), img_area, params, a)) {
      continue;
    }
    if (a > best_area) {
      best_area = a;
      best = static_cast<int>(i);
    }
  }
  if (best < 0) {
    return false;
  }
  const cv::RotatedRect box = cv::minAreaRect(contours[best]);
  std::vector<cv::Point> quad;
  cv::approxPolyDP(contours[best], quad,
    std::max(2.0, 0.03 * cv::arcLength(contours[best], true)), true);
  if (quad.size() == 4) {
    cv::Point2f pts[4];
    for (int k = 0; k < 4; ++k) {
      pts[k] = cv::Point2f(static_cast<float>(quad[k].x), static_cast<float>(quad[k].y));
    }
    corners.assign(pts, pts + 4);
  } else {
    cv::Point2f pts[4];
    box.points(pts);
    corners.assign(pts, pts + 4);
  }
  area = best_area;
  return true;
}

Detection detectTarget(const cv::Mat & gray, const DetectParams & params)
{
  Detection det;
  if (gray.empty()) {
    return det;
  }
  const double img_area = static_cast<double>(gray.rows) * static_cast<double>(gray.cols);

  cv::Mat bw;
  std::vector<cv::Point2f> corners;
  double area = 0.0;

  cv::threshold(gray, bw, 0, 255, cv::THRESH_BINARY_INV | cv::THRESH_OTSU);
  bool ok = findInBinary(bw, img_area, params, corners, area);

  if (!ok) {
    const int fixed[] = {110, 140};
    for (int t : fixed) {
      cv::threshold(gray, bw, t, 255, cv::THRESH_BINARY_INV);
      ok = findInBinary(bw, img_area, params, corners, area);
      if (ok) {
        break;
      }
    }
  }

  if (!ok) {
    return det;
  }

  cv::cornerSubPix(gray, corners, cv::Size(5, 5), cv::Size(-1, -1),
    cv::TermCriteria(cv::TermCriteria::EPS + cv::TermCriteria::MAX_ITER, 30, 0.01));

  det.found = true;
  det.corners = orderCorners(corners);
  det.outer_area = area;
  return det;
}

PoseSolver::PoseSolver(const cv::Mat & camera_matrix, const cv::Mat & dist_coeffs,
  const PoseParams & params)
: K_(camera_matrix.clone()), D_(dist_coeffs.clone()), params_(params),
  object_(makeObjectPoints(params.board_size_m))
{
}

void PoseSolver::reset()
{
  has_prev_ = false;
}

Pose PoseSolver::solve(const std::vector<cv::Point2f> & corners)
{
  Pose out;
  if (corners.size() != 4) {
    return out;
  }

  std::vector<cv::Vec3d> rvecs;
  std::vector<cv::Vec3d> tvecs;
  std::vector<double> errs;
  const int n = cv::solvePnPGeneric(object_, corners, K_, D_, rvecs, tvecs,
    false, cv::SOLVEPNP_IPPE, cv::noArray(), cv::noArray(), errs);
  if (n <= 0) {
    return out;
  }

  int pick = -1;
  double pick_cost = 1e18;
  for (int i = 0; i < n; ++i) {
    if (tvecs[i][2] <= 0.05) {
      continue;
    }
    const double rms = reprojRms(object_, corners, K_, D_, rvecs[i], tvecs[i]);
    if (rms > params_.max_reproj_px) {
      continue;
    }
    double cost = rms;
    if (has_prev_) {
      cv::Matx33d R;
      cv::Rodrigues(rvecs[i], R);
      const double trace = R(0, 0) * R_prev_(0, 0) + R(0, 1) * R_prev_(0, 1) +
        R(0, 2) * R_prev_(0, 2) + R(1, 0) * R_prev_(1, 0) + R(1, 1) * R_prev_(1, 1) +
        R(1, 2) * R_prev_(1, 2) + R(2, 0) * R_prev_(2, 0) + R(2, 1) * R_prev_(2, 1) +
        R(2, 2) * R_prev_(2, 2);
      const double ang = std::acos(std::max(-1.0, std::min(1.0, (trace - 1.0) * 0.5)));
      const double dt = cv::norm(tvecs[i] - t_prev_);
      cost = rms + 20.0 * ang + 50.0 * dt;
    }
    if (cost < pick_cost) {
      pick_cost = cost;
      pick = i;
    }
  }

  if (pick < 0) {
    return out;
  }

  cv::Vec3d rvec = rvecs[pick];
  cv::Vec3d tvec = tvecs[pick];
  cv::Matx33d R;
  cv::Rodrigues(rvec, R);

  if (has_prev_ && params_.smooth_alpha > 0.0 && params_.smooth_alpha < 1.0) {
    const double a = params_.smooth_alpha;
    double w0, x0, y0, z0;
    double w1, x1, y1, z1;
    rotToQuat(R_prev_, w0, x0, y0, z0);
    rotToQuat(R, w1, x1, y1, z1);
    slerpInto(w0, x0, y0, z0, w1, x1, y1, z1, a);
    quatToRot(w0, x0, y0, z0, R);
    tvec = a * tvec + (1.0 - a) * t_prev_;
    cv::Rodrigues(R, rvec);
  }

  out.valid = true;
  out.rvec = rvec;
  out.tvec = tvec;
  out.reproj_rms = reprojRms(object_, corners, K_, D_, rvec, tvec);
  out.distance = cv::norm(tvec);

  has_prev_ = true;
  t_prev_ = tvec;
  R_prev_ = R;

  return out;
}

}
