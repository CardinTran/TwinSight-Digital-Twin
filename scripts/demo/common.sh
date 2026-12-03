#!/usr/bin/env bash
set -euo pipefail
DEMO_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
CONTAINER="${TWINSIGHT_CONTAINER:-TurboPi}"
WORKSPACE="${TWINSIGHT_WORKSPACE:-/home/ubuntu/ros2_ws}"
REMOTE_DIR=/home/ubuntu/twinsight-demo
MANUAL_DIR="$REMOTE_DIR/manual"
docker inspect "$CONTAINER" >/dev/null
[[ "$(docker inspect -f '{{.State.Running}}' "$CONTAINER")" == true ]] || { echo "Container $CONTAINER is stopped. Run: docker start $CONTAINER" >&2; exit 1; }
sync_manual() {
  python3 "$DEMO_DIR/manual-config.py" "$CONTAINER" "$MANUAL_DIR" "$DEMO_DIR/config"
}
prepare_host_config() {
  exec 9>"$DEMO_DIR/.arm-operation.lock"
  flock -n 9 || { echo 'Another TwinSight demo operation is running.' >&2; exit 1; }
  mkdir -p "$DEMO_DIR/config"
  # Never replace an operator's saved measurements with repository examples.
  local name
  for name in arm_calibration.yaml arm_lifecycle.json; do
    [[ -f "$DEMO_DIR/config/$name" ]] || cp "$DEMO_DIR/examples/$name" "$DEMO_DIR/config/$name"
  done
  sync_manual
}
copy_config() {
  local name="$1" directory="$2"
  docker exec -i "$CONTAINER" bash -c '
set -e
temporary=$(mktemp "$1/.incoming.XXXXXX")
trap '\''rm -f -- "$temporary"'\'' EXIT
cat > "$temporary"
mv -- "$temporary" "$1/$2"
' demo "$directory" "$name" < "$DEMO_DIR/config/$name"
}
inside() {
  docker exec "$CONTAINER" mkdir -p "$REMOTE_DIR/config"
  docker cp "$DEMO_DIR/inside.py" "$CONTAINER:$REMOTE_DIR/inside.py" >/dev/null
  if [[ "$1" != stop ]]; then
    prepare_host_config
    local name
    for name in arm_calibration.yaml arm_lifecycle.json; do
      copy_config "$name" "$REMOTE_DIR/config"
    done
  fi
  docker exec -i -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" "$CONTAINER" bash -c 'set -e; source /opt/ros/humble/setup.bash; source "$1/install/setup.bash"; shift; exec python3 /home/ubuntu/twinsight-demo/inside.py "$@"' demo "$WORKSPACE" "$@"
}
