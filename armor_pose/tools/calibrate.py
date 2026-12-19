#!/usr/bin/env python3
import argparse
import glob
import os

import cv2
import numpy as np

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--images", default=os.path.expanduser("~/calib"))
    ap.add_argument("--cols", type=int, default=9)
    ap.add_argument("--rows", type=int, default=6)
    ap.add_argument("--square", type=float, default=0.025)
    ap.add_argument("--holdout", type=int, default=3)
    ap.add_argument("--out", default=os.path.expanduser("~/camera.yml"))
    ap.add_argument("--fix-k3", action="store_true")
    args = ap.parse_args()

    files = sorted(glob.glob(os.path.join(args.images, "*.png")))
    if not files:
        print("没有找到图片")
        return

    pattern = (args.cols, args.rows)
    objp = np.zeros((args.cols * args.rows, 3), np.float32)
    objp[:, :2] = np.mgrid[0:args.cols, 0:args.rows].T.reshape(-1, 2) * args.square

    holdout_files = files[-args.holdout:] if args.holdout > 0 else []
    calib_files = [f for f in files if f not in holdout_files]

    obj_points, img_points, used = [], [], []
    size = None
    for f in calib_files:
        img = cv2.imread(f, cv2.IMREAD_GRAYSCALE)
        if img is None:
            print(f"[跳过] 读不了 {os.path.basename(f)}")
            continue
        size = img.shape[::-1]
        ok, corners = cv2.findChessboardCornersSB(img, pattern)
        if not ok:
            print(f"[失败] 角点未找到 {os.path.basename(f)}")
            continue
        obj_points.append(objp)
        img_points.append(corners.reshape(-1, 1, 2))
        used.append(f)
        print(f"[成功] {os.path.basename(f)}")

    if len(used) < 5:
        print(f"可用图片只有 {len(used)} 张，至少需要 5 张")
        return

    flags = cv2.CALIB_FIX_K3 if args.fix_k3 else 0
    rms, K, D, rvecs, tvecs = cv2.calibrateCamera(
        obj_points, img_points, size, None, None, flags=flags)
    print()
    print(f"标定集: {len(used)} 张, 重投影 RMS = {rms:.4f} px")

    per = []
    for i, op in enumerate(obj_points):
        proj, _ = cv2.projectPoints(op, rvecs[i], tvecs[i], K, D)
        per.append(float(np.linalg.norm(proj - img_points[i], axis=2).mean()))
    print("逐张平均误差: " + ", ".join(f"{e:.3f}" for e in per))

    if holdout_files:
        print()
        print("留出图检验（未参与标定）:")
        for f in holdout_files:
            img = cv2.imread(f, cv2.IMREAD_GRAYSCALE)
            if img is None:
                print(f"  {os.path.basename(f)}: 读不了")
                continue
            ok, corners = cv2.findChessboardCornersSB(img, pattern)
            if not ok:
                print(f"  {os.path.basename(f)}: 角点未找到")
                continue
            c = corners.reshape(-1, 1, 2)
            ok2, rvec, tvec = cv2.solvePnP(objp, c, K, D, flags=cv2.SOLVEPNP_IPPE)
            proj, _ = cv2.projectPoints(objp, rvec, tvec, K, D)
            err = float(np.linalg.norm(proj - c, axis=2).mean())
            print(f"  {os.path.basename(f)}: RMS = {err:.4f} px")

    fs = cv2.FileStorage(args.out, cv2.FILE_STORAGE_WRITE)
    fs.write("image_width", int(size[0]))
    fs.write("image_height", int(size[1]))
    fs.write("camera_matrix", K)
    fs.write("distortion_coefficients", D)
    fs.release()
    print()
    print(f"已写入 {args.out}")
    print(f"fx={K[0,0]:.3f} fy={K[1,1]:.3f} cx={K[0,2]:.3f} cy={K[1,2]:.3f}")
    print("dist =", np.round(D.ravel(), 5).tolist())

if __name__ == "__main__":
    main()
