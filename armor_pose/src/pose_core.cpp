#include "armor_pose/pose_core.hpp"

#include <opencv2/calib3d.hpp>
#include <cmath>

namespace armor_pose
{

std::vector<cv::Point3f> makeObjectPoints(const BoardModel & model)
{
    const float hw = model.bar_center_dist_mm * 0.5f / 1000.0f;
    const float hh = model.bar_length_mm * 0.5f / 1000.0f;
    return {
        {-hw, -hh, 0.0f},
        { hw, -hh, 0.0f},
        { hw,  hh, 0.0f},
        {-hw,  hh, 0.0f},
    };
}

PoseResult solvePose(const std::vector<cv::Point2f> & image_points,
                     const cv::Mat & camera_matrix,
                     const cv::Mat & dist_coeffs,
                     const BoardModel & model)
{
    PoseResult out;
    if (image_points.size() != 4 || camera_matrix.empty()) return out;

    const std::vector<cv::Point3f> obj = makeObjectPoints(model);
    cv::Vec3d rvec;
    cv::Vec3d tvec;
    if (!cv::solvePnP(obj, image_points, camera_matrix, dist_coeffs,
                      rvec, tvec, false, cv::SOLVEPNP_IPPE)) {
        return out;
    }

    std::vector<cv::Point2f> proj;
    cv::projectPoints(obj, rvec, tvec, camera_matrix, dist_coeffs, proj);

    double se = 0.0;
    for (size_t i = 0; i < 4; ++i) {
        const double dx = proj[i].x - image_points[i].x;
        const double dy = proj[i].y - image_points[i].y;
        se += dx * dx + dy * dy;
    }

    out.valid = true;
    out.rvec = rvec;
    out.tvec = tvec;
    out.rms_px = std::sqrt(se / 4.0);
    out.z_c = tvec[2];
    out.dist = cv::norm(tvec);
    return out;
}

}
