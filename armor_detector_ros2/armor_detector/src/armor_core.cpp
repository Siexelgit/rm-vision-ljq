#include "armor_detector/armor_core.hpp"
#include <cmath>
#include <algorithm>

namespace armor_detector
{

inline float dist2f(const cv::Point2f& a, const cv::Point2f& b)
{
    return std::hypot(a.x - b.x, a.y - b.y);
}

inline float vecAngle(const cv::Point2f& dir)
{
    return std::atan2(dir.y, dir.x) * 180.0 / CV_PI;
}

void extractLightBar(const cv::Mat& gray_img,
                     const cv::Mat& chA, const cv::Mat& chB,
                     int gray_min, int diff_thresh, int color_flag, size_t start_idx,
                     const SegParam& segParam,
                     const LightBarFilterParam& filterParam,
                     std::vector<LightBar>& bars)
{
    cv::Mat diff;
    cv::subtract(chA, chB, diff);
    cv::Mat mask_gray, mask_diff, mask;
    cv::threshold(gray_img, mask_gray, gray_min, 255, cv::THRESH_BINARY);
    cv::threshold(diff, mask_diff, diff_thresh, 255, cv::THRESH_BINARY);
    cv::bitwise_and(mask_gray, mask_diff, mask);

    if (segParam.enable_dilate)
    {
        cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3));
        cv::dilate(mask, mask, kernel);
    }

    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    for (const auto& cnt : contours)
    {
        if (cv::contourArea(cnt) < segParam.min_contour_area) continue;

        cv::RotatedRect rect = cv::minAreaRect(cnt);
        cv::Point2f pts[4];
        rect.points(pts);

        float d01 = dist2f(pts[0], pts[1]);
        float d12 = dist2f(pts[1], pts[2]);
        float d23 = dist2f(pts[2], pts[3]);
        float d30 = dist2f(pts[3], pts[0]);
        std::vector<std::pair<float, std::pair<cv::Point2f, cv::Point2f>>> edges;
        edges.emplace_back(d01, std::make_pair(pts[0], pts[1]));
        edges.emplace_back(d12, std::make_pair(pts[1], pts[2]));
        edges.emplace_back(d23, std::make_pair(pts[2], pts[3]));
        edges.emplace_back(d30, std::make_pair(pts[3], pts[0]));
        using Edge = std::pair<float, std::pair<cv::Point2f, cv::Point2f>>;
        std::sort(edges.begin(), edges.end(),
                  [](const Edge& a, const Edge& b) { return a.first < b.first; });

        float real_wid = (edges[0].first + edges[1].first) / 2.0f;
        float real_len = (edges[2].first + edges[3].first) / 2.0f;
        if (real_wid < 1e-3f) continue;

        float aspect = real_len / real_wid;
        if (aspect < filterParam.min_aspect_ratio ||
            aspect > filterParam.max_aspect_ratio) continue;

        cv::Point2f endA = (edges[0].second.first + edges[0].second.second) * 0.5f;
        cv::Point2f endB = (edges[1].second.first + edges[1].second.second) * 0.5f;

        cv::Point2f bar_top    = (endA.y <= endB.y) ? endA : endB;
        cv::Point2f bar_bottom = (endA.y <= endB.y) ? endB : endA;

        LightBar bar{};
        bar.real_len = real_len;
        bar.real_width = real_wid;
        bar.center = rect.center;
        bar.color = color_flag;
        bar.idx = start_idx++;
        bar.top = bar_top;
        bar.bottom = bar_bottom;
        bar.dir = bar.top - bar.bottom;
        bar.angle = vecAngle(bar.dir);

        float tilt_from_vertical = std::fabs(std::fabs(bar.angle) - 90.0f);
        if (tilt_from_vertical > filterParam.max_tilt_from_vertical) continue;

        bars.push_back(bar);
    }
}

bool armorRoiCheck(const cv::Mat& gray, const ArmorInstance& arm, const PairParam& p)
{
    cv::Point2f c = (arm.kpts[0] + arm.kpts[1] + arm.kpts[2] + arm.kpts[3]) / 4.0f;
    int roi_sz = 6;
    cv::Rect roi(cvRound(c.x - roi_sz), cvRound(c.y - roi_sz), roi_sz * 2, roi_sz * 2);
    if (roi.x < 0 || roi.y < 0 || roi.br().x >= gray.cols || roi.br().y >= gray.rows)
        return false;
    cv::Mat patch = gray(roi);
    cv::Scalar mean, stddev;
    cv::meanStdDev(patch, mean, stddev);
    return mean[0] > p.roi_min_gray && stddev[0] > p.roi_min_std;
}

std::vector<ArmorInstance> detectArmorCore(const cv::Mat& src,
                                           const SegParam& segP,
                                           const LightBarFilterParam& barFiltP,
                                           const PairParam& pairP)
{
    return detectArmorCoreEx(src, segP, barFiltP, pairP).armors;
}

ArmorDetectResult detectArmorCoreEx(const cv::Mat& src,
                                    const SegParam& segP,
                                    const LightBarFilterParam& barFiltP,
                                    const PairParam& pairP)
{
    ArmorDetectResult result;
    if (src.empty()) return result;

    cv::Mat gray;
    cv::cvtColor(src, gray, cv::COLOR_BGR2GRAY);
    std::vector<cv::Mat> channels;
    cv::split(src, channels);

    std::vector<LightBar> all_bars;

    extractLightBar(gray, channels[2], channels[0],
                    segP.gray_min, segP.red_diff_thresh, 1, 0,
                    segP, barFiltP, all_bars);

    extractLightBar(gray, channels[0], channels[2],
                    segP.gray_min_blue, segP.blue_diff_thresh, 2, all_bars.size(),
                    segP, barFiltP, all_bars);

    result.total_light_bars = all_bars.size();

    std::vector<ArmorInstance> raw_candidates;
    for (size_t i = 0; i < all_bars.size(); i++)
    {
        for (size_t j = i + 1; j < all_bars.size(); j++)
        {
            LightBar b1 = all_bars[i];
            LightBar b2 = all_bars[j];
            if (b1.color != b2.color) continue;
            if (b1.center.x > b2.center.x) std::swap(b1, b2);

            float angleDiff = std::fabs(b1.angle - b2.angle);
            if (angleDiff > 180.0f) angleDiff = 360.0f - angleDiff;
            if (angleDiff > pairP.bar_parallel_max_diff) continue;

            float avg_len = (b1.real_len + b2.real_len) / 2.0f;
            if (avg_len < 3.0f) continue;
            float len_max = std::max(b1.real_len, b2.real_len);
            float len_min = std::min(b1.real_len, b2.real_len);
            float len_ratio = len_max / len_min;
            if (len_ratio > pairP.len_ratio_max) continue;

            float w_max = std::max(b1.real_width, b2.real_width);
            float w_min = std::min(b1.real_width, b2.real_width);
            if (w_max / w_min > pairP.width_ratio_max) continue;

            float y_diff = std::fabs(b1.center.y - b2.center.y);
            float y_diff_norm = y_diff / avg_len;
            if (y_diff_norm > pairP.y_diff_norm_max) continue;

            float dist_cent = dist2f(b1.center, b2.center);
            float dist_ratio = dist_cent / avg_len;
            if (dist_ratio < pairP.dist_len_ratio_min || dist_ratio > pairP.dist_len_ratio_max)
                continue;

            float dx = b2.center.x - b1.center.x;
            float dy = b2.center.y - b1.center.y;
            float angle = std::atan2(dy, dx) * 180.0 / CV_PI;
            if (std::fabs(angle) > pairP.pair_line_angle_max) continue;

            ArmorInstance inst{};
            inst.color = b1.color;
            inst.kpts[0] = b1.top;
            inst.kpts[1] = b2.top;
            inst.kpts[2] = b2.bottom;
            inst.kpts[3] = b1.bottom;
            inst.bar_idx_pair = {b1.idx, b2.idx};

            if (!armorRoiCheck(gray, inst, pairP)) continue;
            raw_candidates.push_back(inst);
        }
    }

    result.candidates_after_pairing = raw_candidates.size();

    std::vector<bool> used_bar(all_bars.size(), false);
    std::sort(raw_candidates.begin(), raw_candidates.end(),
              [](const ArmorInstance& a, const ArmorInstance& b)
              {
                  auto score = [](const ArmorInstance& arm)
                  {
                      cv::Point2f c0 = (arm.kpts[0] + arm.kpts[3]) / 2.0f;
                      cv::Point2f c1 = (arm.kpts[1] + arm.kpts[2]) / 2.0f;
                      float d = dist2f(c0, c1);
                      float h0 = dist2f(arm.kpts[0], arm.kpts[3]);
                      float h1 = dist2f(arm.kpts[1], arm.kpts[2]);
                      float avgH = (h0 + h1) / 2.0f;
                      float r = d / avgH;
                      return std::fabs(r - 2.5f);
                  };
                  float sa = score(a);
                  float sb = score(b);
                  if (sa != sb) return sa < sb;
                  if (a.bar_idx_pair.first != b.bar_idx_pair.first)
                      return a.bar_idx_pair.first < b.bar_idx_pair.first;
                  return a.bar_idx_pair.second < b.bar_idx_pair.second;
              });

    for (auto& cand : raw_candidates)
    {
        size_t idL = cand.bar_idx_pair.first;
        size_t idR = cand.bar_idx_pair.second;
        if (!used_bar[idL] && !used_bar[idR])
        {
            result.armors.push_back(cand);
            used_bar[idL] = true;
            used_bar[idR] = true;
        }
    }

    result.final_armors = result.armors.size();
    return result;
}

void drawArmor(cv::Mat& img, const std::vector<ArmorInstance>& armors)
{
    for (auto& arm : armors)
    {
        cv::Scalar color = (arm.color == 1) ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 255, 255);
        for (int k = 0; k < 4; k++)
        {
            cv::line(img, arm.kpts[k], arm.kpts[(k + 1) % 4], color, 2);
            cv::circle(img, arm.kpts[k], 4, cv::Scalar(0, 0, 255), -1);
            cv::putText(img, std::to_string(k), arm.kpts[k] + cv::Point2f(6, -6),
                        cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 255, 0), 1);
        }
    }
}

} // namespace armor_detector
