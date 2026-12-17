#!/bin/bash
# Quick drive test from the ROS 2 host.
# Usage: mk_drive.sh <speed m/s> <seconds> [omega rad/s]
#   mk_drive.sh 0.15 3          # forward 0.15 m/s for 3 s
#   mk_drive.sh -0.15 3         # reverse
#   mk_drive.sh 0 3 0.045       # steer ~15 deg left while standing
# Lift the wheels or clear the area, and keep the remote in hand (SWA down).
set -e
source /opt/ros/${ROS_DISTRO:-humble}/setup.bash

V=${1:-0.15}
T=${2:-3}
W=${3:-0.0}

status() {
  timeout 3 ros2 topic echo --once --full-length /mkmini/status | head -1 | cut -c1-200
}

echo "== before";  status
timeout "$T" ros2 topic pub -r 10 /cmd_vel_out geometry_msgs/msg/Twist \
  "{linear: {x: $V}, angular: {z: $W}}" > /dev/null 2>&1 &
sleep $((T > 1 ? T - 1 : 1))
echo "== driving"; status
wait || true
sleep 1.5
echo "== after";   status
