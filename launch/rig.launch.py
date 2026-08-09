#!/usr/bin/env python3
"""One-command rig startup: lidar driver + sensor bridge (+ optional record).

The Hesai driver launch spawns its own preconfigured RViz window (already
pointed at /lidar_points with the right frame), so this file no longer starts
a second one — that was the extra-window fix.

Usage:
    ros2 launch ~/pandar-40p/launch/rig.launch.py
    ros2 launch ~/pandar-40p/launch/rig.launch.py record:=true

Run it from the REPO path, not from a copy on the Desktop. Every node it
spawns now lives in the repo, so there is one file to edit and one file
under version control. An identical copy at ~/Desktop/rig_launch_v2.py is
what older notes referenced; it still works, but it is a copy and copies
drift.
"""
import os
from datetime import datetime
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

# ---------------- CONFIG: adjust these two paths once ----------------
HESAI_LAUNCH = os.path.expanduser(
    "~/ros2_ws/src/HesaiLidar_ROS_2.0/launch/start.py")
BAG_DIR = os.path.expanduser("~/bags")
# ---------------------------------------------------------------------

REPO = os.path.expanduser("~/pandar-40p")
# All three nodes come from the repo. BRIDGE_SCRIPT used to point at
# ~/Desktop/imu_bridge_node/ while the other two already came from here,
# which meant the file that actually ran was not the file under version
# control. They were byte-identical when this was changed (2026-08-06).
BRIDGE_SCRIPT = f"{REPO}/ros2/imu_bridge_node/imu_bridge_node.py"
LIDAR_TEMP = f"{REPO}/ros2/lidar_temp_node/lidar_temp_node.py"
RIG_STATUS = f"{REPO}/ros2/rig_status_node/rig_status_node.py"
GNSS_NODE = f"{REPO}/ros2/gnss_node/gnss_node.py"
CAMERA_NODE = f"{REPO}/ros2/camera_node/camera_node.py"

# "auto" makes the bridge resolve the XIAO by USB identity via
# /dev/serial/by-id/. It used to be "/dev/ttyACM0", which broke the moment
# the LG290P arrived: with both plugged in on 2026-08-06 the GNSS took
# ttyACM0 and the XIAO took ttyACM1, so the bridge opened the GNSS and
# published nothing -- silently, because NMEA contains no 0xAA sync byte.
# Enumeration order is not a stable identifier. Do not put a ttyACM number
# back here.
BRIDGE_PORT = "auto"
# /gps/pps is GONE from this list. Nothing publishes it since the M10 was
# removed on 2026-08-06, and rosbag2 records a declared-but-silent topic
# without complaint -- you only find out when you go looking for the data.
# /gps/rtk_quality carries the raw GGA fix quality, which NavSatStatus
# cannot represent (it has no RTK value, so fixed and float both flatten to
# GBAS). Without it a bag cannot tell centimetres from metres.
# Camera topics are full-frame MJPEG pass-through (both lenses; keeper
# crop happens at use time). ~12-24 MB/s for the pair on top of the
# lidar's 37.6 -- disk was measured at 1000+.
RECORD_TOPICS = ["/lidar_points", "/imu/data_raw",
                 "/gps/fix", "/gps/rtk_quality",
                 "/imu/temperature", "/lidar/temperature",
                 "/camera_a/image_raw/compressed",
                 "/camera_b/image_raw/compressed"]


def generate_launch_description():
    record_arg = DeclareLaunchArgument("record", default_value="false")

    lidar = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(HESAI_LAUNCH))

    bridge = ExecuteProcess(
        cmd=["python3", BRIDGE_SCRIPT, "--port", BRIDGE_PORT],
        name="sensor_bridge", output="screen")

    # Thermal context for drift analysis. The IMU's own temperature now rides
    # along in the bridge's stream; this adds the lidar's, polled from the
    # console API. Both are cheap and neither existed before 2026-08-01.
    lidar_temp = ExecuteProcess(
        cmd=["python3", LIDAR_TEMP],
        name="lidar_temp", output="log")

    # Status JSON on :8080. Read-only, BEST_EFFORT subscriptions only, so it
    # cannot add back-pressure to the pipeline it observes. Reachable over
    # Tailscale, so rig state is checkable from a phone mid-run.
    rig_status = ExecuteProcess(
        cmd=["python3", RIG_STATUS],
        name="rig_status", output="log")

    # GNSS. Replaces the M10-via-XIAO path, removed 2026-08-06. NTRIP runs
    # INSIDE this node (corrections start with everything else); with no
    # ~/.config/ntrip/incors.conf or no internet it degrades to autonomous
    # with a warning rather than failing.
    gnss = ExecuteProcess(
        cmd=["python3", GNSS_NODE],
        name="gnss", output="log")

    cameras = ExecuteProcess(
        cmd=["python3", CAMERA_NODE],
        name="cameras", output="log")

    bag_path = os.path.join(BAG_DIR,
                            datetime.now().strftime("run_%Y%m%d_%H%M%S"))
    record = ExecuteProcess(
        cmd=["ros2", "bag", "record", "-o", bag_path] + RECORD_TOPICS,
        name="bag_record", output="screen",
        condition=IfCondition(LaunchConfiguration("record")))

    return LaunchDescription(
        [record_arg, lidar, bridge, gnss, cameras, lidar_temp, rig_status, record])
