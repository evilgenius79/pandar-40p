#!/usr/bin/env python3
"""Publish both rig cameras as CompressedImage topics for bag recording.

    camera_node.py                    # both cameras, 3200x1200@15
    camera_node.py --cameras A        # one camera only

Topics:
    /camera_a/image_raw/compressed    sensor_msgs/CompressedImage (jpeg)
    /camera_b/image_raw/compressed

DESIGN: ZERO RE-ENCODE, FULL FRAME. The cameras emit MJPEG; this node
passes each frame's JPEG bytes straight into a CompressedImage without
decoding. Capture is a `v4l2-ctl --stream-to=-` pipe, NOT OpenCV:
cv2.VideoCapture decodes MJPEG internally even with CONVERT_RGB=0 in this
build, each decode takes ~130 ms at 3200x1200, and the loop drops every
other frame -- measured 7.7 Hz against the camera's negotiated 15. The
pipe just moves bytes and holds the full 15 at almost no CPU -- which
matters because FAST-LIO2 runs live -- and the bag stores exactly what
the sensor produced, BOTH lenses included. The keeper crop (A -> left half, B ->
right half, per CLAUDE.md) happens downstream at use time. Storing the
unused halves costs ~2x the camera bytes (~12-24 MB/s for both cameras
against the lidar's 37.6), and disk was measured never to be the
bottleneck; in exchange the discarded lenses stay available (the Tier 3
stereo experiment would need them, and a re-crop costs nothing).

Timestamps are host receive time, consistent with the rest of the rig
(the lidar runs use_timestamp_type: 1, the IMU is stamped on arrival).
There is no hardware trigger on these cameras, so ~15 fps arrival jitter
is the floor regardless; at 0.93 m/s that is millimetres.

THIS NODE NEVER TOUCHES EXPOSURE. Locking is a per-run decision made in
the light of that day: run scripts/cameras/lock_exposure.sh right before
a color run (it locks both cameras identically, then verifies with a real
frame and prints an OK / TOO BRIGHT verdict), and lock_exposure.sh auto
afterwards. Auto-exposure flicker shows up as brightness seams in the
coloured map; a blind lock at the wrong value is worse (2026-08-09 burned
a whole run clipped white). Keeping the controls out of this node means a
lock survives node restarts and a restart never silently unlocks.

A missing camera is a warning, not a failure -- the rig must still record
lidar-only bags with a camera unplugged.
"""
import argparse
import subprocess
import threading
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage

CAMS = {"A": ("/dev/video2", "camera_a"),
        "B": ("/dev/video4", "camera_b")}


class CameraPub(threading.Thread):
    def __init__(self, node, dev, topic_ns, w, h, fps):
        super().__init__(daemon=True)
        self.node = node
        self.dev = dev
        self.pub = node.create_publisher(
            CompressedImage, f"{topic_ns}/image_raw/compressed", 10)
        self.w, self.h, self.fps = w, h, fps
        self.frames = 0
        self.ok = False

    def run(self):
        cmd = ["v4l2-ctl", "-d", self.dev,
               f"--set-fmt-video=width={self.w},height={self.h},"
               f"pixelformat=MJPG",
               f"--set-parm={self.fps}",
               "--stream-mmap=4", "--stream-to=-"]
        try:
            proc = subprocess.Popen(cmd, stdout=subprocess.PIPE,
                                    stderr=subprocess.DEVNULL, bufsize=0)
        except OSError as exc:
            self.node.get_logger().warning(f"{self.dev}: {exc}")
            return
        self.ok = True
        buf = b""
        SOI, EOI = b"\xff\xd8", b"\xff\xd9"
        while rclpy.ok():
            chunk = proc.stdout.read(262144)
            if not chunk:
                self.ok = False
                self.node.get_logger().warning(
                    f"{self.dev}: stream ended (unplugged?)")
                return
            buf += chunk
            while True:
                s0 = buf.find(SOI)
                if s0 < 0:
                    buf = b""
                    break
                e0 = buf.find(EOI, s0 + 2)
                if e0 < 0:
                    buf = buf[s0:]
                    break
                data = buf[s0:e0 + 2]
                buf = buf[e0 + 2:]
                m = CompressedImage()
                m.header.stamp = self.node.get_clock().now().to_msg()
                m.header.frame_id = self.pub.topic_name.split("/")[1]
                m.format = "jpeg"
                m.data = data
                self.pub.publish(m)
                self.frames += 1


class CameraNode(Node):
    def __init__(self, cams, w, h, fps):
        super().__init__("cameras")
        self.workers = []
        for c in cams:
            dev, ns = CAMS[c]
            t = CameraPub(self, dev, ns, w, h, fps)
            t.start()
            self.workers.append((c, t))
        self.create_timer(10.0, self.report)
        self.last = {c: 0 for c in cams}

    def report(self):
        parts = []
        for c, t in self.workers:
            d = t.frames - self.last[c]
            self.last[c] = t.frames
            parts.append(f"{c}: {d/10:.1f} Hz" + ("" if t.ok else " (DOWN)"))
        self.get_logger().info("  ".join(parts))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cameras", default="AB",
                    help="which cameras: A, B or AB")
    ap.add_argument("--width", type=int, default=3200)
    ap.add_argument("--height", type=int, default=1200)
    ap.add_argument("--fps", type=int, default=15)
    a = ap.parse_args()
    rclpy.init()
    node = CameraNode([c for c in a.cameras.upper() if c in CAMS],
                      a.width, a.height, a.fps)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as exc:                          # noqa: BLE001
        if type(exc).__name__ != "ExternalShutdownException":
            raise


if __name__ == "__main__":
    main()
