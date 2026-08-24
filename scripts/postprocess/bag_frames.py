#!/usr/bin/env python3
"""Export camera footage from a rig bag: video, stills, or exact windows.

    bag_frames.py <bag_dir> video [A|B|AB]
    bag_frames.py <bag_dir> stills --every 1.0            # one still/second
    bag_frames.py <bag_dir> window --from 45.24 --to 46.73 [--cam A]
    (output lands in ~/Videos/<bagname>_*/ unless -o is given)

Born 2026-08-09, the day the rig's cameras incidentally captured someone
the police were looking for, and the footage had to be extracted with
ad-hoc one-liners. This is those one-liners made permanent.

Modes:
  video   -- MJPEG .avi per camera (plays anywhere; ~3 MB/s of footage).
  stills  -- one full frame every N seconds, a browsable index of a walk.
  window  -- EVERY frame in a time range, written as the ORIGINAL sensor
             JPEG bytes, untouched (no decode/re-encode). This is the
             evidence mode: filenames carry elapsed seconds to 0.01 s and
             the bag's epoch timestamps are recoverable to pair with them.

The elapsed clock starts at each camera's first frame, matching what a
video player shows for that camera's .avi -- so "the guy is at 0:45 in
the video" translates directly to --from 44 --to 47.

The bag remains the original record; everything here is a derivative.
Do not delete a bag that matters legally.
"""
import argparse
import glob
import os
import sqlite3
import sys

import numpy as np
import cv2
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CompressedImage

TOPICS = {"A": "/camera_a/image_raw/compressed",
          "B": "/camera_b/image_raw/compressed"}


def bag_fps(bag, topic):
    """Measured mean frame rate of a topic, from the bag's own timestamps.

    The .avi must be encoded at the TRUE rate or player time drifts from
    bag elapsed time -- a hardcoded 14.0 against a real ~15 puts "0:45 in
    the video" ~3 s away from elapsed 45 s, which matters when the frames
    are evidence. Falls back to 14.0 only if the bag cannot be read.
    """
    try:
        db = glob.glob(os.path.join(bag, "*.db3"))[0]
        con = sqlite3.connect(f"file:{db}?mode=ro", uri=True)
        row = con.execute("SELECT id FROM topics WHERE name=?",
                          (topic,)).fetchone()
        if row is None:
            return None
        n, t0, t1 = con.execute(
            "SELECT COUNT(*), MIN(timestamp), MAX(timestamp) "
            "FROM messages WHERE topic_id=?", (row[0],)).fetchone()
        if not n or n < 2 or t1 <= t0:
            return None
        return (n - 1) / ((t1 - t0) * 1e-9)
    except (OSError, IndexError, sqlite3.Error):
        return None


def frames(bag, topic):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id="sqlite3"),
           rosbag2_py.ConverterOptions("", ""))
    t0 = None
    while r.has_next():
        tp, data, _ = r.read_next()
        if tp != topic:
            continue
        m = deserialize_message(data, CompressedImage)
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if t0 is None:
            t0 = t
        yield t - t0, t, m.data


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bag_dir")
    ap.add_argument("mode", choices=["video", "stills", "window"])
    ap.add_argument("cams", nargs="?", default="AB")
    ap.add_argument("--cam", default=None, help="alias for cams in window mode")
    ap.add_argument("--every", type=float, default=1.0)
    ap.add_argument("--from", dest="t_from", type=float, default=0.0)
    ap.add_argument("--to", dest="t_to", type=float, default=1e9)
    ap.add_argument("-o", "--outdir", default=None)
    a = ap.parse_args()
    cams = (a.cam or a.cams).upper()
    bag = a.bag_dir.rstrip("/")
    name = os.path.basename(bag)
    out = a.outdir or os.path.expanduser(f"~/Videos/{name}_{a.mode}")
    os.makedirs(out, exist_ok=True)

    for cam in cams:
        if cam not in TOPICS:
            continue
        topic = TOPICS[cam]
        if a.mode == "video":
            fps = bag_fps(bag, topic) or 14.0
            vw = None
            n = 0
            for el, t, data in frames(bag, topic):
                img = cv2.imdecode(np.frombuffer(data, np.uint8),
                                   cv2.IMREAD_COLOR)
                if img is None:
                    continue
                if vw is None:
                    h, w = img.shape[:2]
                    vw = cv2.VideoWriter(f"{out}/cam{cam}.avi",
                                         cv2.VideoWriter_fourcc(*"MJPG"),
                                         fps, (w, h))
                vw.write(img)
                n += 1
            if vw:
                vw.release()
            print(f"cam{cam}: {n} frames @ {fps:.2f} fps "
                  f"-> {out}/cam{cam}.avi")
        elif a.mode == "stills":
            nxt = 0.0
            n = 0
            for el, t, data in frames(bag, topic):
                if el < nxt:
                    continue
                nxt = el + a.every
                with open(f"{out}/cam{cam}_{el:07.2f}s.jpg", "wb") as f:
                    f.write(bytes(data))
                n += 1
            print(f"cam{cam}: {n} stills every {a.every}s -> {out}/")
        else:                                              # window
            n = 0
            for el, t, data in frames(bag, topic):
                if a.t_from <= el <= a.t_to:
                    with open(f"{out}/cam{cam}_{el:07.2f}s.jpg", "wb") as f:
                        f.write(bytes(data))
                    n += 1
            print(f"cam{cam}: {n} original frames "
                  f"[{a.t_from}-{a.t_to}s] -> {out}/")


if __name__ == "__main__":
    main()
