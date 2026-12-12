"""
armor_detector Python 离线验证脚本
用途：不依赖 ROS2，直接读 test.jpg 跑检测，输出 result_out.jpg
      逻辑与 C++ 版完全对齐，调参数用这个最快
运行：python3 armor_detector_pkg/tools/armor_detector_offline.py /path/to/test.jpg
输出：同目录 result_out.jpg，控制台打印逐级通过表
"""

import sys
import math
import cv2
import numpy as np


# ============================================================
# 参数（与 C++ 版默认值严格一致）
# ============================================================
SEG = {
    "gray_min": 55,
    "gray_min_blue": 150,
    "red_diff_thresh": 55,
    "blue_diff_thresh": 45,
    "min_contour_area": 7,
    "enable_dilate": False,
}

BAR_FILT = {
    "min_aspect_ratio": 1.4,
    "max_aspect_ratio": 7.0,
    "max_tilt_from_vertical": 35.0,
}

PAIR = {
    "len_ratio_max": 1.8,
    "width_ratio_max": 3.0,
    "y_diff_norm_max": 0.60,
    "dist_len_ratio_min": 1.0,
    "dist_len_ratio_max": 3.0,
    "pair_line_angle_max": 22.0,
    "bar_parallel_max_diff": 26.0,
    "roi_min_gray": 18.0,
    "roi_min_std": 4.0,
}


# ============================================================
# 工具函数
# ============================================================
def dist2(a: np.ndarray, b: np.ndarray) -> float:
    return float(np.hypot(a[0] - b[0], a[1] - b[1]))


def vec_angle(dx: float, dy: float) -> float:
    return math.degrees(math.atan2(dy, dx))


# ============================================================
# 灯条提取（与 C++ extractLightBar 逻辑等价）
# ============================================================
def extract_light_bars(gray, chA, chB, gray_min, diff_thresh, color_flag, start_idx, seg, filt):
    diff = cv2.subtract(chA, chB)
    _, mask_gray = cv2.threshold(gray, gray_min, 255, cv2.THRESH_BINARY)
    _, mask_diff = cv2.threshold(diff, diff_thresh, 255, cv2.THRESH_BINARY)
    mask = cv2.bitwise_and(mask_gray, mask_diff)

    if seg["enable_dilate"]:
        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
        mask = cv2.dilate(mask, kernel)

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    bars = []
    for cnt in contours:
        area = cv2.contourArea(cnt)
        if area < seg["min_contour_area"]:
            continue

        rect = cv2.minAreaRect(cnt)
        pts = cv2.boxPoints(rect)  # 4个角点 [[x,y],[x,y],[x,y],[x,y]]

        d = [dist2(pts[i], pts[(i + 1) % 4]) for i in range(4)]
        edges = sorted(zip(d, [(pts[i], pts[(i + 1) % 4]) for i in range(4)]),
                       key=lambda x: x[0])

        real_wid = (edges[0][0] + edges[1][0]) / 2.0
        real_len = (edges[2][0] + edges[3][0]) / 2.0
        if real_wid < 1e-3:
            continue

        aspect = real_len / real_wid
        if aspect < filt["min_aspect_ratio"] or aspect > filt["max_aspect_ratio"]:
            continue

        # 端点 = 两条短边的中点
        endA = (edges[0][1][0] + edges[0][1][1]) * 0.5
        endB = (edges[1][1][0] + edges[1][1][1]) * 0.5

        if endA[1] <= endB[1]:
            bar_top, bar_bottom = endA, endB
        else:
            bar_top, bar_bottom = endB, endA

        dx, dy = bar_top[0] - bar_bottom[0], bar_top[1] - bar_bottom[1]
        angle = vec_angle(dx, dy)

        tilt = abs(abs(angle) - 90.0)
        if tilt > filt["max_tilt_from_vertical"]:
            continue

        bars.append({
            "top": bar_top,
            "bottom": bar_bottom,
            "center": rect[0],
            "dir": (dx, dy),
            "real_len": real_len,
            "real_width": real_wid,
            "angle": angle,
            "color": color_flag,
            "idx": start_idx + len(bars),
        })

    return bars


# ============================================================
# ROI 校验（与 C++ armorRoiCheck 等价）
# ============================================================
def armor_roi_check(gray, kpts, pair_param):
    center = np.mean(kpts, axis=0)
    roi_sz = 6
    x0 = int(round(center[0] - roi_sz))
    y0 = int(round(center[1] - roi_sz))
    x1, y1 = x0 + roi_sz * 2, y0 + roi_sz * 2
    if x0 < 0 or y0 < 0 or x1 >= gray.shape[1] or y1 >= gray.shape[0]:
        return False
    patch = gray[y0:y1, x0:x1]
    mean_val = float(np.mean(patch))
    std_val = float(np.std(patch))
    return mean_val > pair_param["roi_min_gray"] and std_val > pair_param["roi_min_std"]


# ============================================================
# 主检测流程（与 C++ detectArmorCoreEx 等价）
# ============================================================
def detect_armor(src: np.ndarray):
    if src is None or src.size == 0:
        return [], 0, 0, 0

    gray = cv2.cvtColor(src, cv2.COLOR_BGR2GRAY)
    channels = cv2.split(src)  # [B, G, R]

    all_bars = []

    # 红色：R-B
    red_bars = extract_light_bars(gray, channels[2], channels[0],
                                  SEG["gray_min"], SEG["red_diff_thresh"], 1, 0,
                                  SEG, BAR_FILT)
    all_bars.extend(red_bars)

    # 蓝色：B-R（只取亮核 gray_min_blue=150）
    blue_bars = extract_light_bars(gray, channels[0], channels[2],
                                    SEG["gray_min_blue"], SEG["blue_diff_thresh"], 2,
                                    len(all_bars),
                                    SEG, BAR_FILT)
    all_bars.extend(blue_bars)

    total_bars = len(all_bars)
    print(f"[逐级通过表] 提取灯条基元总数 = {total_bars}")

    # ============ 配对 ============
    raw_candidates = []
    for i in range(len(all_bars)):
        for j in range(i + 1, len(all_bars)):
            b1 = dict(all_bars[i])
            b2 = dict(all_bars[j])
            if b1["color"] != b2["color"]:
                continue
            if b1["center"][0] > b2["center"][0]:
                b1, b2 = b2, b1

            angle_diff = abs(b1["angle"] - b2["angle"])
            if angle_diff > 180.0:
                angle_diff = 360.0 - angle_diff
            if angle_diff > PAIR["bar_parallel_max_diff"]:
                continue

            avg_len = (b1["real_len"] + b2["real_len"]) / 2.0
            if avg_len < 3.0:
                continue
            len_max = max(b1["real_len"], b2["real_len"])
            len_min = min(b1["real_len"], b2["real_len"])
            if len_max / len_min > PAIR["len_ratio_max"]:
                continue

            w_max = max(b1["real_width"], b2["real_width"])
            w_min = min(b1["real_width"], b2["real_width"])
            if w_max / w_min > PAIR["width_ratio_max"]:
                continue

            y_diff = abs(b1["center"][1] - b2["center"][1])
            if y_diff / avg_len > PAIR["y_diff_norm_max"]:
                continue

            dist_cent = dist2(b1["center"], b2["center"])
            dist_ratio = dist_cent / avg_len
            if dist_ratio < PAIR["dist_len_ratio_min"] or dist_ratio > PAIR["dist_len_ratio_max"]:
                continue

            dx = b2["center"][0] - b1["center"][0]
            dy = b2["center"][1] - b1["center"][1]
            pair_angle = abs(math.degrees(math.atan2(dy, dx)))
            if pair_angle > PAIR["pair_line_angle_max"]:
                continue

            kpts = np.array([b1["top"], b2["top"], b2["bottom"], b1["bottom"]], dtype=np.float32)

            if not armor_roi_check(gray, kpts, PAIR):
                continue

            raw_candidates.append({
                "color": b1["color"],
                "kpts": kpts,
                "pair": (b1["idx"], b2["idx"]),
            })

    n_candidates = len(raw_candidates)
    print(f"[逐级通过表] 几何配对+ROI校验后候选装甲数 = {n_candidates}")

    # ============ 独占去重 ============
    used_bar = [False] * len(all_bars)

    def score(arm):
        c0 = (arm["kpts"][0] + arm["kpts"][3]) / 2.0
        c1 = (arm["kpts"][1] + arm["kpts"][2]) / 2.0
        d = dist2(c0, c1)
        h0 = dist2(arm["kpts"][0], arm["kpts"][3])
        h1 = dist2(arm["kpts"][1], arm["kpts"][2])
        avgH = (h0 + h1) / 2.0
        r = d / avgH if avgH > 1e-6 else 999.0
        return abs(r - 2.5)

    raw_candidates.sort(key=lambda arm: (score(arm), arm["pair"][0], arm["pair"][1]))

    final = []
    for cand in raw_candidates:
        idL, idR = cand["pair"]
        if not used_bar[idL] and not used_bar[idR]:
            final.append(cand)
            used_bar[idL] = True
            used_bar[idR] = True

    print(f"[逐级通过表] 部件独占去重后最终装甲数 = {len(final)}")
    return final, total_bars, n_candidates, len(final)


# ============================================================
# 绘制（与 C++ drawArmor 等价）
# ============================================================
def draw_armors(img: np.ndarray, armors: list):
    vis = img.copy()
    for arm in armors:
        color = (0, 255, 0) if arm["color"] == 1 else (0, 255, 255)
        kpts = arm["kpts"].astype(int)
        for k in range(4):
            cv2.line(vis, tuple(kpts[k]), tuple(kpts[(k + 1) % 4]), color, 2)
            cv2.circle(vis, tuple(kpts[k]), 4, (0, 0, 255), -1)
            cv2.putText(vis, str(k),
                        (kpts[k][0] + 6, kpts[k][1] - 6),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 1)
    return vis


# ============================================================
# main
# ============================================================
def main():
    img_path = sys.argv[1] if len(sys.argv) > 1 else "test.jpg"
    src = cv2.imread(img_path)
    if src is None:
        print(f"ERROR: 读不到图 {img_path}")
        sys.exit(1)

    print(f"输入图: {img_path}  shape={src.shape}")
    armors, n_bars, n_cand, n_final = detect_armor(src)

    vis = draw_armors(src, armors)
    out_path = "result_out.jpg"
    cv2.imwrite(out_path, vis)
    print(f"\n输出: {out_path}  (检测到 {n_final} 个装甲板)")


if __name__ == "__main__":
    main()
