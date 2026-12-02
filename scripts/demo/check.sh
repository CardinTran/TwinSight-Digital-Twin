#!/usr/bin/env bash
source "$(dirname -- "$0")/common.sh"
echo "Docker: $CONTAINER running; workspace: $WORKSPACE; ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}"
docker inspect -f 'Network={{.HostConfig.NetworkMode}} Devices={{json .HostConfig.Devices}} Privileged={{.HostConfig.Privileged}} Ports={{json .NetworkSettings.Ports}}' "$CONTAINER"
inside check "$@"
