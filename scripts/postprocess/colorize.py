#!/usr/bin/env python3
"""Colorize a FAST-LIO2 map from the rig's camera recordings.

    colorize.py <map.pcd> <traj.tum> <bag_dir> [-o out.ply] [--stride 5]

Inputs, all produced by the standard pipeline:
  map.pcd    save_map.py export (points in camera_init)
  traj.tum   save_traj.py export (IMU poses in camera_init)
  bag_dir    the ORIGINAL bag (full dual-lens CompressedImage topics)

For every Nth camera frame (--stride), the map is projected into that
frame through the chain

  camera_init <- T_pose(t) <- IMU <- T_imu_lidar <- lidar <- T_lidar_cam

using the calibrations committed in the repo:
  ros2/config/cameras/T_lidar_camera.json     (this file's own limits note
                                               applies: rotation ~2-3 deg,
                                               translation approximate)
  T_imu_lidar from the FAST-LIO2 config: extrinsic_R identity,
  extrinsic_T [-0.057,-0.023,0.047]  (p_imu = p_lidar + T)

Occlusion is a per-frame z-buffer (12 cm margin). Each map point keeps the
color from the frame that saw it CLOSEST -- near views beat far views,
which suppresses bleed-through and favors sharp texture. Points never seen
by any camera stay uncolored and are written dark gray, so coverage gaps
are visible instead of invisible.

Auto-exposure caveat: until exposure is locked per run (see camera_node
notes), colors from different frames can disagree in brightness; the
closest-view rule keeps each point's color from a single frame, so seams
appear at coverage boundaries rather than as flicker.

Output is a binary PLY with RGB -- opens directly in CloudCompare, and is
the input format for the browsable-map path (Potree/web viewer, planned).
"""
import argparse
import json
import os
import sys

import cv2
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CompressedImage

REPO = os.path.expanduser("~/pandar-40p")

# keeper halves, per CLAUDE.md
CAMS = {
    "A": {"topic": "/camera_a/image_raw/compressed", "half": "L",
          "K": np.array([[580.0, 0, 807.0], [0, 580.0, 633.4], [0, 0, 1]]),
          "D": np.array([0.02836, -0.04389, -0.00147, 0.00056, 0.00857])},
    "B": {"topic": "/camera_b/image_raw/compressed", "half": "R",
          "K": np.array([[593.9, 0, 805.1], [0, 593.9, 589.4], [0, 0, 1]]),
          "D": np.array([0.0208, -0.0354, -0.0013, 0.0015, 0.0063])},
}
T_IMU_LIDAR = np.array([-0.057, -0.023, 0.047])   # p_imu = p_lidar + T (R=I)


def T_from(v):
    t = np.array(v[:3]); x, y, z, w = v[3:]
    R = np.array([[1-2*(y*y+z*z), 2*(x*y-z*w),   2*(x*z+y*w)],
                  [2*(x*y+z*w),   1-2*(x*x+z*z), 2*(y*z-x*w)],
                  [2*(x*z-y*w),   2*(y*z+x*w),   1-2*(x*x+y*y)]])
    return R, t


def read_pcd(path):
    """Minimal binary-PCD reader for save_map.py output (x y z float32)."""
    with open(path, "rb") as f:
        fields = None; count = 0
        while True:
            line = f.readline().decode("ascii", "replace").strip()
            if line.startswith("FIELDS"):
                fields = line.split()[1:]
            elif line.startswith("POINTS"):
                count = int(line.split()[1])
            elif line.startswith("DATA"):
                if not line.endswith("binary"):
                    sys.exit("only binary PCD supported")
                break
        data = np.fromfile(f, dtype=np.float32, count=count * len(fields))
    return data.reshape(count, len(fields))[:, :3].copy()


def load_traj(path):
    rows = np.loadtxt(path)
    return rows[:, 0], rows[:, 1:4], rows[:, 4:8]      # t, pos, quat xyzw


def slerp_pose(times, pos, quat, t):
    """Interpolate pose at t. Nearest-neighbor quat is fine at 10 Hz odom."""
    i = np.searchsorted(times, t)
    if i <= 0: i = 1
    if i >= len(times): i = len(times) - 1
    a = (t - times[i-1]) / max(1e-9, times[i] - times[i-1])
    a = min(1.0, max(0.0, a))
    p = pos[i-1] * (1-a) + pos[i] * a
    q = quat[i-1] if a < 0.5 else quat[i]
    return T_from([*p, *q])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("map_pcd")
    ap.add_argument("traj_tum")
    ap.add_argument("bag_dir")
    ap.add_argument("-o", "--out", default=None)
    ap.add_argument("--stride", type=int, default=5,
                    help="use every Nth camera frame (5 -> ~3 Hz)")
    ap.add_argument("--zbuf-margin", type=float, default=0.12)
    ap.add_argument("--cams", default="AB",
                    help="which cameras to color from (e.g. A). Exists "
                         "because a blown-out camera paints its damage into "
                         "the map -- camera B's covered-lens overexposure on "
                         "2026-08-09 painted its whole side clipped white.")
    ap.add_argument("--no-level", action="store_true",
                    help="keep camera_init orientation (default: gravity-level "
                         "the output like floorplan.py, so viewers show the "
                         "floor down instead of the rig's 45-degree tilt)")
    ap.add_argument("--mat", default=None,
                    help="mat_out.txt to take the gravity vector from. Default "
                         "prefers <map>_mat.txt (the copy run_test.sh saves "
                         "beside the map), falling back to the TRANSIENT "
                         "~/ros2_ws/.../Log/mat_out.txt, which every replay "
                         "overwrites -- wrong-run gravity levels the map wrong")
    a = ap.parse_args()
    out = a.out or os.path.splitext(a.map_pcd)[0] + "_color.ply"

    for c in [k for k in list(CAMS) if k not in a.cams.upper()]:
        del CAMS[c]
    calib = json.load(open(f"{REPO}/ros2/config/cameras/T_lidar_camera.json"))
    for c in CAMS:
        R, t = T_from(calib["cameras"][c]["xyz_qxyzw"])
        CAMS[c]["R"], CAMS[c]["t"] = R, t

    xyz = read_pcd(a.map_pcd)
    print(f"map: {len(xyz)} points")
    times, pos, quat = load_traj(a.traj_tum)
    print(f"trajectory: {len(times)} poses, {times[-1]-times[0]:.1f} s")

    rgb = np.zeros((len(xyz), 3), np.uint8)
    bestz = np.full(len(xyz), np.inf, np.float32)

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=a.bag_dir, storage_id="sqlite3"),
                rosbag2_py.ConverterOptions("", ""))
    topic_cam = {v["topic"]: k for k, v in CAMS.items()}
    nframe = {k: 0 for k in CAMS}
    used = 0
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic not in topic_cam:
            continue
        cam = topic_cam[topic]
        nframe[cam] += 1
        if nframe[cam] % a.stride:
            continue
        m = deserialize_message(data, CompressedImage)
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if t < times[0] - 0.2 or t > times[-1] + 0.2:
            continue
        img = cv2.imdecode(np.frombuffer(m.data, np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            continue
        w2 = img.shape[1] // 2
        img = img[:, :w2] if CAMS[cam]["half"] == "L" else img[:, w2:]
        h, w = img.shape[:2]

        Rwb, twb = slerp_pose(times, pos, quat, t)     # IMU pose
        Rc, tc = CAMS[cam]["R"], CAMS[cam]["t"]
        # Process the map in chunks: town-scale maps are tens of millions
        # of points, and projectPoints on the whole array at float64
        # spikes several GB per frame -- the first 22M-point run died as a
        # silent OOM kill. Chunking bounds peak memory at ~constant.
        CH = 4_000_000
        ds = 2
        zb = np.full((h//ds+1, w//ds+1), np.inf, np.float32)
        cand_idx = []; cand_uv = []; cand_z = []
        for c0 in range(0, len(xyz), CH):
            sl = slice(c0, min(c0+CH, len(xyz)))
            p_cam = ((xyz[sl] - twb) @ Rwb - T_IMU_LIDAR - tc) @ Rc
            infront = p_cam[:, 2] > 0.3
            idx = np.where(infront)[0]
            if not len(idx):
                continue
            uv, _ = cv2.projectPoints(p_cam[idx].astype(np.float64),
                                      np.zeros(3), np.zeros(3),
                                      CAMS[cam]["K"], CAMS[cam]["D"])
            uv = uv.reshape(-1, 2)
            inim = (uv[:, 0] >= 0) & (uv[:, 0] < w) & (uv[:, 1] >= 0) & (uv[:, 1] < h)
            idx = idx[inim]; uv = uv[inim]
            z = p_cam[idx, 2].astype(np.float32)
            ui = (uv[:, 0] / ds).astype(int); vi = (uv[:, 1] / ds).astype(int)
            np.minimum.at(zb, (vi, ui), z)
            cand_idx.append(idx + c0); cand_uv.append(uv); cand_z.append(z)
        if not cand_idx:
            continue
        idx = np.concatenate(cand_idx); uv = np.concatenate(cand_uv)
        z = np.concatenate(cand_z)
        ui = (uv[:, 0] / ds).astype(int); vi = (uv[:, 1] / ds).astype(int)
        vis = z <= zb[vi, ui] + a.zbuf_margin
        idx = idx[vis]; uv = uv[vis]; z = z[vis]
        # closest-view-wins
        better = z < bestz[idx]
        tgt = idx[better]
        rgb[tgt] = img[uv[better][:, 1].astype(int), uv[better][:, 0].astype(int)]
        bestz[tgt] = z[better]
        used += 1
        if used % 20 == 0:
            print(f"  {used} frames in, {np.isfinite(bestz).sum()} pts colored")

    got = np.isfinite(bestz)
    print(f"colored {got.sum()}/{len(xyz)} points ({100*got.mean():.1f}%) "
          f"from {used} frames")
    rgb[~got] = 60                                     # visible gray, not black

    if not a.no_level:
        # same gravity levelling floorplan.py applies, so the web viewer and
        # CloudCompare open the map floor-down instead of tilted 45 degrees
        sys.path.insert(0, f"{REPO}/scripts/diagnostics")
        try:
            from floorplan import gravity_from_log, rotation_bringing_to_down
            sidecar = os.path.splitext(a.map_pcd)[0] + "_mat.txt"
            if a.mat:
                mat = a.mat
            elif os.path.exists(sidecar):
                mat = sidecar
            else:
                mat = os.path.expanduser(
                    "~/ros2_ws/src/FAST_LIO/Log/mat_out.txt")
                print(f"WARN: no {os.path.basename(sidecar)} beside the map; "
                      "using the TRANSIENT Log/mat_out.txt. That file is "
                      "overwritten by every replay -- only trust this if the "
                      "last replay was this very bag.")
            g = gravity_from_log(mat)
            xyz = xyz @ rotation_bringing_to_down(g).T
            print(f"gravity-levelled output using {mat} "
                  "(--no-level to keep camera_init)")
        except Exception as exc:                       # noqa: BLE001
            print(f"levelling skipped ({exc}); output stays in camera_init")

    with open(out, "wb") as f:
        f.write((f"ply\nformat binary_little_endian 1.0\n"
                 f"element vertex {len(xyz)}\n"
                 "property float x\nproperty float y\nproperty float z\n"
                 "property uchar red\nproperty uchar green\nproperty uchar blue\n"
                 "end_header\n").encode())
        rec = np.zeros(len(xyz), dtype=[('x','<f4'),('y','<f4'),('z','<f4'),
                                        ('r','u1'),('g','u1'),('b','u1')])
        rec['x'], rec['y'], rec['z'] = xyz[:, 0], xyz[:, 1], xyz[:, 2]
        rec['r'], rec['g'], rec['b'] = rgb[:, 2], rgb[:, 1], rgb[:, 0]
        rec.tofile(f)
    print(f"wrote {out}")


if __name__ == "__main__":
    main()
