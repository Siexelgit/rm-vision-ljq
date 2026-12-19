#pragma once

#include <opencv2/core.hpp>
#include <vector>

namespace armor_pose
{

struct BoardModel
{
    float bar_center_dist_mm;
    float bar_length_mm;
};

struct PoseResult
{
    bool valid{false};
    cv::Vec3d rvec{0.0, 0.0, 0.0};
    cv::Vec3d tvec{0.0, 0.0, 0.0};
    double rms_px{0.0};
    double z_c{0.0};
    double dist{0.0};
};

std::vector<cv::Point3f> makeObjectPoints(const BoardModel & model);

PoseResult solvePose(const std::vector<cv::Point2f> & image_points,
                     const cv::Mat & camera_matrix,
                     const cv::Mat & dist_coeffs,
                     const BoardModel & model);

}
