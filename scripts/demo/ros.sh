#!/usr/bin/env bash
# Bounded, sourced ROS CLI for diagnostics and explicit lifecycle recovery.
source "$(dirname -- "$0")/common.sh"
docker exec -i -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" "$CONTAINER" bash -c 'source /opt/ros/humble/setup.bash; source "$1/install/setup.bash"; shift; exec timeout 8 ros2 "$@"' demo "$WORKSPACE" "$@"
