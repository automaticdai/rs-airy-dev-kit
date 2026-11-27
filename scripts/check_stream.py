#!/usr/bin/env python3
"""Check the point cloud and IMU topics while the driver is running.

Reports frame rate, gaps between frames (from the lidar's own timestamps), points per
frame and intensity range. Run `source scripts/env.sh` first.

Uses a reliable subscription on purpose: a best-effort one drops some of these 1.4 MB
clouds and under-reports the rate.
"""
import argparse, time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Imu, PointCloud2

from snapshot import cloud_to_array

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--seconds", type=float, default=8.0)
ap.add_argument("--cloud", default="/rslidar_points")
ap.add_argument("--imu", default="/rslidar_imu_data")
a = ap.parse_args()

rclpy.init()
node = Node("airy_check_stream")
rows, imu_count = [], [0]


def on_cloud(m):
    c = cloud_to_array(m)
    ok = np.isfinite(c["x"])
    i = c["intensity"][ok]
    rows.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, time.time(), ok.sum(), ok.size,
                 i.max() if i.size else np.nan))


node.create_subscription(PointCloud2, a.cloud, on_cloud, QoSProfile(depth=100))
node.create_subscription(Imu, a.imu, lambda m: imu_count.__setitem__(0, imu_count[0] + 1), qos_profile_sensor_data)

t0 = time.time()
while time.time() - t0 < a.seconds:
    rclpy.spin_once(node, timeout_sec=0.05)
dt = time.time() - t0

if len(rows) < 2:
    raise SystemExit("No point clouds on %s in %.0f s. Is the driver running, and is ROS_LOCALHOST_ONLY "
                     "the same here as in the driver's terminal?" % (a.cloud, dt))
r = np.array(rows, dtype=float)
d = np.diff(r[:, 0]) * 1e3
period = np.median(d)
print("Point cloud  %d frames, %.2f Hz by lidar timestamps" % (len(r), 1e3 / period))
print("  frame spacing  min %.1f / median %.1f / max %.1f ms; gaps over 1.5 periods: %d" % (
    d.min(), period, d.max(), int((d > 1.5 * period).sum())))
print("  valid points   min %d / median %d / max %d of %d per frame" % (
    r[:, 2].min(), np.median(r[:, 2]), r[:, 2].max(), r[:, 3].max()))
print("  brightest point per frame ranges %d..%d" % (np.nanmin(r[:, 4]), np.nanmax(r[:, 4])))
print("IMU          %.1f Hz" % (imu_count[0] / dt))
