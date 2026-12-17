#!/usr/bin/env bash
# Satu perintah: environment ROS, persiapan CAN di launch, lalu kendali stik.
set -eo pipefail
joystick_ws_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
cd "$joystick_ws_dir"
if [[ ! -r /opt/ros/humble/setup.bash || ! -r install/setup.bash ]]; then
    printf 'ROS Humble/workspace belum tersedia. Jalankan skrip ini di Jetson setelah build.\n' >&2
    exit 2
fi
joystick_domain_id=${ROS_DOMAIN_ID:-0}
joystick_localhost_only=${ROS_LOCALHOST_ONLY:-1}
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=$joystick_domain_id ROS_LOCALHOST_ONLY=$joystick_localhost_only
exec ros2 launch canbus_cmd_vel joystick_manual.launch.py \
    with_can:=true enable_motion:=true "$@"
