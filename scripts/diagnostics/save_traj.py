#!/usr/bin/env python3
"""Record the mapper's trajectory during a replay, in TUM format.

    save_traj.py [out.tum]          # default ~/traj.tum
    (run alongside save_map.py, before bag playback; Ctrl+C after)

Subscribes /Odometry from FAST-LIO2 and writes one line per pose:
    timestamp x y z qx qy qz qw          (camera_init frame)

WHY THIS EXISTS: colorization needs the pose of the rig at each camera
frame's timestamp, and the bag does not contain the trajectory -- it is
produced during replay. mat_out.txt also has poses but stores rotation as
Euler angles from SO3ToEuler, whose convention has burned this project
before; quaternions straight from /Odometry are unambiguous.

run_test.sh runs this automatically; the .tum lands next to the map.
"""
import sys

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy


class TrajSaver(Node):
    def __init__(self, out):
        super().__init__("traj_saver")
        self.fh = open(out, "w")
        self.n = 0
        qos = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT,
                         history=QoSHistoryPolicy.KEEP_LAST, depth=200)
        self.create_subscription(Odometry, "/Odometry", self.cb, qos)
        self.get_logger().info(f"writing {out}")

    def cb(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        p = m.pose.pose.position
        q = m.pose.pose.orientation
        self.fh.write(f"{t:.6f} {p.x:.6f} {p.y:.6f} {p.z:.6f} "
                      f"{q.x:.8f} {q.y:.8f} {q.z:.8f} {q.w:.8f}\n")
        self.n += 1


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else "/home/lidar/traj.tum"
    rclpy.init()
    node = TrajSaver(out)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as exc:                          # noqa: BLE001
        if type(exc).__name__ != "ExternalShutdownException":
            raise
    finally:
        node.fh.close()
        print(f"\n{node.n} poses written")


if __name__ == "__main__":
    main()
