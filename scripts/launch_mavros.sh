#!/usr/bin/env bash
# Menjalankan MAVROS untuk PX4 SITL (Gazebo gz_x500).
# PX4 SITL: link "onboard" lokal UDP 14580 -> remote UDP 14540.
# MAVROS mendengarkan 14540 dan membalas ke 14580.
set -e
source /opt/ros/humble/setup.bash
FCU_URL="${FCU_URL:-udp://:14540@127.0.0.1:14580}"
echo "MAVROS fcu_url = $FCU_URL"
exec ros2 launch mavros px4.launch fcu_url:="$FCU_URL" "$@"
