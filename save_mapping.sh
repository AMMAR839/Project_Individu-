#!/usr/bin/env bash
# Save the sole NDT backend or finish and verify the active LiDAR-IMU session.
set -e
save_ws_root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
source /opt/ros/humble/setup.bash
source "$save_ws_root/install/setup.bash"
exec python3 "$save_ws_root/scripts/save_mapping.py"
