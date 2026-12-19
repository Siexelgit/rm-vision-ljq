#include "armor_pose/pose_core.hpp"

#include <opencv2/calib3d.hpp>
#include <cstdio>
#include <vector>

int main()
{
    cv::Mat K = (cv::Mat_<double>(3, 3) << 900.0, 0.0, 360.0,
                                           0.0, 900.0, 216.0,
                                           0.0, 0.0, 1.0);
    cv::Mat D = cv::Mat::zeros(5, 1, CV_64F);
    armor_pose::BoardModel model{135.0f, 55.0f};
    const auto obj = armor_pose::makeObjectPoints(model);

    const double zs[] = {0.8, 1.5, 2.0, 4.0, 8.0};
    const double yaws[] = {0.0, 20.0, 40.0};
    int total = 0;
    int pass = 0;

    for (double z : zs) {
        for (double yaw : yaws) {
            const cv::Vec3d rvec_true(0.0, yaw * CV_PI / 180.0, 0.0);
            const cv::Vec3d tvec_true(0.03, -0.02, z);
            std::vector<cv::Point2f> img;
            cv::projectPoints(obj, rvec_true, tvec_true, K, D, img);

            const auto res = armor_pose::solvePose(img, K, D, model);
            const double dt = cv::norm(res.tvec - tvec_true);
            const double dr = cv::norm(res.rvec - rvec_true);
            const bool ok = res.valid && dt < 1e-4 && dr < 1e-4;
            total++;
            pass += ok ? 1 : 0;
            std::printf("z=%.1f yaw=%2.0f  dt=%.2e  dr=%.2e  rms=%.4f  %s\n",
                        z, yaw, dt, dr, res.rms_px, ok ? "OK" : "FAIL");
        }
    }

    const cv::Vec3d r0(0.0, 0.0, 0.0);
    const cv::Vec3d t0(0.0, 0.0, 2.0);
    std::vector<cv::Point2f> base;
    cv::projectPoints(obj, r0, t0, K, D, base);

    const std::vector<cv::Point2f> shifted{base[1], base[2], base[3], base[0]};
    const auto res1 = armor_pose::solvePose(shifted, K, D, model);
    std::printf("[负例1 点序错位] rms=%.3f  z=%.3f  (真值 2.000)\n", res1.rms_px, res1.z_c);

    const armor_pose::BoardModel big{270.0f, 110.0f};
    const auto res2 = armor_pose::solvePose(base, K, D, big);
    std::printf("[负例2 尺寸填两倍] rms=%.3f  z=%.3f  (真值 2.000)\n", res2.rms_px, res2.z_c);

    std::printf("汇总: %d/%d 通过\n", pass, total);
    return pass == total ? 0 : 1;
}
