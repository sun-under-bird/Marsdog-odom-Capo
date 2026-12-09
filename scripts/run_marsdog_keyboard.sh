#!/usr/bin/env bash
set -eo pipefail

source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID="${MARSDOG_CAPO_ROS_DOMAIN_ID:-173}" ROS_LOCALHOST_ONLY=1

exec ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
  -p "speed:=${MARSDOG_TELEOP_SPEED:-0.15}" \
  -p "turn:=${MARSDOG_TELEOP_TURN:-0.25}" "$@"
