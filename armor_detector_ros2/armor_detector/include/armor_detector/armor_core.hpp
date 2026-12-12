#pragma once
#include <opencv2/opencv.hpp>
#include <vector>
#include <utility>

namespace armor_detector
{

struct SegParam
{
    int gray_min{55};
    int gray_min_blue{150};
    int red_diff_thresh{55};
    int blue_diff_thresh{45};
    int min_contour_area{7};
    bool enable_dilate{false};
};

struct LightBarFilterParam
{
    float min_aspect_ratio{1.4f};
    float max_aspect_ratio{7.0f};
    float max_tilt_from_vertical{35.0f};
};

struct PairParam
{
    float len_ratio_max{1.8f};
    float width_ratio_max{3.0f};
    float y_diff_norm_max{0.60f};
    float dist_len_ratio_min{1.0f};
    float dist_len_ratio_max{3.0f};
    float pair_line_angle_max{22.0f};
    float bar_parallel_max_diff{26.0f};
    float armor_expand_ratio{0.22f};
    float roi_min_gray{18.0f};
    float roi_min_std{4.0f};
};

struct LightBar
{
    cv::Point2f top;
    cv::Point2f bottom;
    cv::Point2f center;
    cv::Point2f dir;
    float real_len;
    float real_width;
    float angle;
    int color;
    size_t idx;
};

struct ArmorInstance
{
    int color;
    cv::Point2f kpts[4];
    std::pair<size_t, size_t> bar_idx_pair;
};

struct ArmorDetectResult
{
    std::vector<ArmorInstance> armors;
    size_t total_light_bars;
    size_t candidates_after_pairing;
    size_t final_armors;
};

void extractLightBar(const cv::Mat& gray_img,
                     const cv::Mat& chA, const cv::Mat& chB,
                     int gray_min, int diff_thresh, int color_flag, size_t start_idx,
                     const SegParam& segParam,
                     const LightBarFilterParam& filterParam,
                     std::vector<LightBar>& bars);

bool armorRoiCheck(const cv::Mat& gray, const ArmorInstance& arm, const PairParam& p);

std::vector<ArmorInstance> detectArmorCore(const cv::Mat& src,
                                           const SegParam& segP,
                                           const LightBarFilterParam& barFiltP,
                                           const PairParam& pairP);

ArmorDetectResult detectArmorCoreEx(const cv::Mat& src,
                                    const SegParam& segP,
                                    const LightBarFilterParam& barFiltP,
                                    const PairParam& pairP);

void drawArmor(cv::Mat& img, const std::vector<ArmorInstance>& armors);

} // namespace armor_detector
