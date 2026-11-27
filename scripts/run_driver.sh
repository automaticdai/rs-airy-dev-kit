#!/usr/bin/env bash
# Start the RoboSense driver for the Airy. Publishes /rslidar_points and /rslidar_imu_data.
# Only one copy may run at a time: a second one steals the UDP ports from the first.
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"
if pgrep -x rslidar_sdk_nod >/dev/null; then
  echo "rslidar_sdk_node is already running (pid $(pgrep -x rslidar_sdk_nod | tr '\n' ' ')). Stop it first." >&2
  exit 1
fi
if ! ip -br addr | grep -q '192\.168\.1\.184/'; then
  echo "Warning: this machine does not have 192.168.1.184, the address the lidar sends to." >&2
fi
exec "$AIRY_ROOT/ws/install/rslidar_sdk/lib/rslidar_sdk/rslidar_sdk_node" \
  --ros-args -p config_path:="$AIRY_ROOT/airy_config.yaml"
