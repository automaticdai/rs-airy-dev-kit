#!/usr/bin/env bash
# Build the driver workspace (rslidar_sdk + rslidar_msg) with IMU parsing enabled.
set -e
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
cd "$ROOT/ws"
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release -DENABLE_IMU_DATA_PARSE=ON
