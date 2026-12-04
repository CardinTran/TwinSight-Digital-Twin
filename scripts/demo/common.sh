#!/usr/bin/env bash
set -euo pipefail
DEMO_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
CONTAINER="${TWINSIGHT_CONTAINER:-TurboPi}"
WORKSPACE="${TWINSIGHT_WORKSPACE:-/home/ubuntu/ros2_ws}"
REMOTE_DIR=/home/ubuntu/twinsight-demo
docker inspect "$CONTAINER" >/dev/null
[[ "$(docker inspect -f '{{.State.Running}}' "$CONTAINER")" == true ]] || { echo "Container $CONTAINER is stopped. Run: docker start $CONTAINER" >&2; exit 1; }
mkdir -p "$DEMO_DIR/config"
# Never replace an operator's saved measurements with repository examples.
for name in arm_calibration.yaml arm_lifecycle.json; do
  [[ -f "$DEMO_DIR/config/$name" ]] || cp "$DEMO_DIR/examples/$name" "$DEMO_DIR/config/$name"
done
docker exec "$CONTAINER" mkdir -p "$REMOTE_DIR/config"
docker cp "$DEMO_DIR/inside.py" "$CONTAINER:$REMOTE_DIR/inside.py" >/dev/null
docker cp "$DEMO_DIR/config/." "$CONTAINER:$REMOTE_DIR/config/" >/dev/null
with_ros() {
  docker exec -i -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" "$CONTAINER" bash -c 'set -e; source /opt/ros/humble/setup.bash; source "$1/install/setup.bash"; shift; exec "$@"' demo "$WORKSPACE" "$@"
}
inside() {
  with_ros python3 /home/ubuntu/twinsight-demo/inside.py "$@"
}
