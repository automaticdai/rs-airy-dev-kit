# Source this to set up a terminal for the Airy lidar:  source scripts/env.sh
_AIRY_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
source "$_AIRY_ROOT/ws/install/setup.bash"
export ROS_LOCALHOST_ONLY=1   # driver, RViz and tools must all agree on this
export AIRY_ROOT="$_AIRY_ROOT"
export AIRY_IP="${AIRY_IP:-192.168.1.200}"
