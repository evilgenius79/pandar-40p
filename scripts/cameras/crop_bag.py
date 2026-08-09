#!/usr/bin/env python3
"""Derive a per-camera calibration bag with keeper-cropped images.

    crop_bag.py <src_bag_dir> <camera A|B> <dst_bag_dir>

The rig records each camera's FULL dual-lens frame (3200x1200) by design —
zero re-encode, both lenses preserved. Koide's calibration consumes images
that must match the intrinsics, and the intrinsics were solved on the
keeper crop (1600x1200; A keeps LEFT, B keeps RIGHT, per CLAUDE.md). This
tool writes a derived bag containing /lidar_points untouched plus the one
camera's images cropped to the keeper half, re-encoded q92.

The source bag is never modified. Derived bags are disposable artifacts —
regenerate rather than archive them.
"""
import sys

import cv2
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import CompressedImage, PointCloud2

KEEPER = {"A": ("/camera_a/image_raw/compressed", "L"),
          "B": ("/camera_b/image_raw/compressed", "R")}


def main():
    src, cam, dst = sys.argv[1], sys.argv[2].upper(), sys.argv[3]
    img_topic, half = KEEPER[cam]

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=src, storage_id="sqlite3"),
                rosbag2_py.ConverterOptions("", ""))
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=dst, storage_id="sqlite3"),
                rosbag2_py.ConverterOptions("", ""))
    writer.create_topic(rosbag2_py.TopicMetadata(
        name="/lidar_points", type="sensor_msgs/msg/PointCloud2",
        serialization_format="cdr"))
    writer.create_topic(rosbag2_py.TopicMetadata(
        name=img_topic, type="sensor_msgs/msg/CompressedImage",
        serialization_format="cdr"))

    n_pts = n_img = 0
    while reader.has_next():
        topic, data, t = reader.read_next()
        if topic == "/lidar_points":
            writer.write("/lidar_points", data, t)
            n_pts += 1
        elif topic == img_topic:
            m = deserialize_message(data, CompressedImage)
            img = cv2.imdecode(np.frombuffer(m.data, np.uint8),
                               cv2.IMREAD_COLOR)
            if img is None:
                continue
            w = img.shape[1] // 2
            img = img[:, :w] if half == "L" else img[:, w:]
            ok, enc = cv2.imencode(".jpg", img,
                                   [cv2.IMWRITE_JPEG_QUALITY, 92])
            if not ok:
                continue
            m.data = enc.tobytes()
            writer.write(img_topic, serialize_message(m), t)
            n_img += 1
    print(f"{dst}: {n_pts} clouds, {n_img} cropped {cam} images")


if __name__ == "__main__":
    main()
