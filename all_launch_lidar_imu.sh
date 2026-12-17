#!/usr/bin/env bash
# Jetson sensor-only mapping: GLIM CPU + MID360 + recording + RViz by default.
set -e
lio_ws_root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
lio_domain_id=${ROS_DOMAIN_ID:-0}
lio_localhost_only=${ROS_LOCALHOST_ONLY:-1}
source /opt/ros/humble/setup.bash
source "$lio_ws_root/install/setup.bash"
source "$lio_ws_root/src/ws_livox/install/setup.bash"
export ROS_DOMAIN_ID=$lio_domain_id ROS_LOCALHOST_ONLY=$lio_localhost_only
lio_view_args=(--rviz)
if [[ "${1:-}" == --no-rviz ]]; then
  lio_view_args=()
  shift
fi
exec python3 "$lio_ws_root/scripts/live_lidar_imu.py" start "${lio_view_args[@]}" "$@"
