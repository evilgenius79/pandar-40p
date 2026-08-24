#!/usr/bin/env python3
"""Solve camera intrinsics from captured checkerboard frames.

    calib_solve.py ~/calib/A --square-mm 25.0
    calib_solve.py ~/calib/A --square-mm-x 37.15 --square-mm-y 37.65
    calib_solve.py ~/calib/B --square-mm 25.0 --model fisheye

Rectangular cells are supported ON PURPOSE: the wallpaper target measured
14 5/8 in over 10 squares by 10 3/8 in over 7 -- cells 1.3 percent taller
than wide. Fed as a single size that stretch is absorbed into fx/fy and
biases the calibration; fed as two spacings it is modelled exactly. The
9-corner direction always maps to the physical 10-square axis (9 != 6, so
detection cannot mirror it), so the two spacings stay attached to the
right axes no matter how the board is held.

Reads the frames and manifest written by calib_capture.py, redetects the
corners (from the saved grayscale, so the solve is reproducible from disk),
and calibrates. Writes <dir>/intrinsics.yaml ONLY -- adopting a solve into
ros2/config/cameras/ is a deliberate manual copy + commit. Compare fx/cx/
rms against what you adopt: the 2026-08-09 stale-B incident put an old
RMS-3.97 solve in the repo while the real RMS-0.74 one sat here unadopted.

Model choice: these ~108-degree lenses sit near the edge of what the
standard (pinhole + radial) model handles. The default run uses the
standard model with k1..k3; if RMS reprojection error stays above ~1 px,
rerun with --model fisheye (equidistant) and keep whichever is better.
The yaml records which model won and the RMS of both if both were run.

Numbers to expect: RMS < 0.5 px is good for this class of camera;
0.5-1.0 acceptable; >1.0 means bad frames (blur, curl in the board,
wrong square size does NOT affect RMS -- it scales T only).
"""
import argparse
import glob
import json
import os
import sys

import cv2
import numpy as np


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dir")
    ap.add_argument("--square-mm", type=float, default=None)
    ap.add_argument("--square-mm-x", type=float, default=None,
                    help="cell pitch along the 10-square (9-corner) axis")
    ap.add_argument("--square-mm-y", type=float, default=None,
                    help="cell pitch along the 7-square (6-corner) axis")
    ap.add_argument("--model", choices=["standard", "fisheye", "both"],
                    default="both")
    a = ap.parse_args()

    d = os.path.expanduser(a.dir)
    with open(os.path.join(d, "manifest.json")) as fh:
        manifest = json.load(fh)
    cols, rows = manifest["pattern_interior_corners"]
    pattern = (cols, rows)

    frames = sorted(glob.glob(os.path.join(d, "frame_*.png")))
    if len(frames) < 10:
        sys.exit(f"only {len(frames)} frames in {d}; capture more first")

    if a.square_mm_x and a.square_mm_y:
        sx, sy = a.square_mm_x, a.square_mm_y
    elif a.square_mm:
        sx = sy = a.square_mm
    else:
        sys.exit("give --square-mm, or --square-mm-x and --square-mm-y")
    objp = np.zeros((cols * rows, 3), np.float32)
    objp[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2)
    objp[:, 0] *= sx / 1000.0             # metres, per-axis cell pitch
    objp[:, 1] *= sy / 1000.0

    objpoints, imgpoints, used = [], [], []
    crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.01)
    size = None
    for fn in frames:
        g = cv2.imread(fn, cv2.IMREAD_GRAYSCALE)
        size = (g.shape[1], g.shape[0])
        found, corners = cv2.findChessboardCorners(
            g, pattern, cv2.CALIB_CB_ADAPTIVE_THRESH
            + cv2.CALIB_CB_NORMALIZE_IMAGE)
        if not found:
            print(f"  skip (no board on re-detect): {os.path.basename(fn)}")
            continue
        corners = cv2.cornerSubPix(g, corners, (11, 11), (-1, -1), crit)
        objpoints.append(objp)
        imgpoints.append(corners)
        used.append(os.path.basename(fn))
    print(f"{len(used)} usable frames of {len(frames)} at {size[0]}x{size[1]}")

    results = {}
    if a.model in ("standard", "both"):
        rms, K, D, rv, tv = cv2.calibrateCamera(
            objpoints, imgpoints, size, None, None,
            flags=cv2.CALIB_RATIONAL_MODEL)
        results["standard"] = (rms, K, D)
        print(f"standard model: RMS {rms:.3f} px")
    if a.model in ("fisheye", "both"):
        op = [o.reshape(1, -1, 3) for o in objpoints]
        ip = [i.reshape(1, -1, 2) for i in imgpoints]
        K2 = np.zeros((3, 3))
        D2 = np.zeros((4, 1))
        try:
            rms2, K2, D2, _, _ = cv2.fisheye.calibrate(
                op, ip, size, K2, D2,
                flags=cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC
                + cv2.fisheye.CALIB_FIX_SKEW,
                criteria=(cv2.TERM_CRITERIA_EPS
                          + cv2.TERM_CRITERIA_MAX_ITER, 100, 1e-6))
            results["fisheye"] = (rms2, K2, D2)
            print(f"fisheye model:  RMS {rms2:.3f} px")
        except cv2.error as exc:
            print(f"fisheye solve failed ({exc}); keeping standard")

    best = min(results, key=lambda k: results[k][0])
    rms, K, D = results[best]
    print(f"\nbest: {best} (RMS {rms:.3f} px)")
    print(f"fx {K[0,0]:.1f}  fy {K[1,1]:.1f}  cx {K[0,2]:.1f}  cy {K[1,2]:.1f}")
    hfov = 2 * np.degrees(np.arctan(size[0] / 2 / K[0, 0]))
    print(f"implied HFOV (pinhole approx): {hfov:.1f} deg")

    out = os.path.join(d, "intrinsics.yaml")
    fs = cv2.FileStorage(out, cv2.FILE_STORAGE_WRITE)
    fs.write("image_width", size[0])
    fs.write("image_height", size[1])
    fs.write("camera_name", manifest["camera"])
    fs.write("model", best)
    fs.write("rms_px", rms)
    fs.write("camera_matrix", K)
    fs.write("distortion_coefficients", D)
    fs.write("square_mm_x", sx)
    fs.write("square_mm_y", sy)
    fs.write("frames_used", len(used))
    fs.release()
    print(f"wrote {out}")


if __name__ == "__main__":
    main()
