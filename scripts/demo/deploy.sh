#!/usr/bin/env bash
set -euo pipefail
export COPYFILE_DISABLE=1
ROOT="$(cd -- "$(dirname -- "$0")/../.." && pwd)"
PI="${TWINSIGHT_PI:-pi@192.168.149.1}"
CONTAINER="${TWINSIGHT_CONTAINER:-TurboPi}"
[[ "$CONTAINER" =~ ^[a-zA-Z0-9_-]+$ ]] || exit 1
STAGE="$(mktemp -d)"
trap 'rm -rf -- "$STAGE"' EXIT
mkdir -p "$STAGE/packages" "$STAGE/demo/examples"
cp "$ROOT/scripts/demo/"*.sh "$ROOT/scripts/demo/inside.py" "$STAGE/demo/"
cp -R "$ROOT/scripts/demo/examples/." "$STAGE/demo/examples/"
cp -R "$ROOT/turbopi_ros2/ros2_ws/src/arm_control" "$STAGE/packages/"
cp -R "$ROOT/turbopi_ros2/ros2_ws/src/driver/controller" "$STAGE/packages/"
cp -R "$ROOT/turbopi_ros2/ros2_ws/src/driver/ros_robot_controller" "$STAGE/packages/"
cp -R "$ROOT/turbopi_ros2/ros2_ws/src/ROS-TCP-Endpoint" "$STAGE/packages/"
# No Unity, Git history, unrelated packages, or dependency downloads.
tar --exclude='._*' --exclude='.AppleDouble' --exclude='__MACOSX' -czf "$STAGE/payload.tgz" -C "$STAGE" packages demo
ssh -o ConnectTimeout=8 "$PI" 'mkdir -p ~/twinsight-demo'
scp -o ConnectTimeout=8 "$STAGE/payload.tgz" "$PI:twinsight-demo/payload.tgz"
ssh -o ConnectTimeout=8 "$PI" bash -s -- "$CONTAINER" <<'REMOTE'
set -euo pipefail
container="$1"
cd ~/twinsight-demo
stage="$(mktemp -d)"
trap 'rm -rf -- "$stage"' EXIT
tar -xzf payload.tgz -C "$stage"
cp -R "$stage/demo/." .
docker inspect "$container" >/dev/null
[[ "$(docker inspect -f '{{.State.Running}}' "$container")" == true ]] || { echo 'Start the existing container first.'; exit 1; }
docker exec "$container" mkdir -p /tmp/twinsight-demo-packages
docker cp "$stage/packages/." "$container:/tmp/twinsight-demo-packages/"
docker exec "$container" bash -c '
set -e
source /opt/ros/humble/setup.bash
cd /home/ubuntu/ros2_ws
backup=/home/ubuntu/twinsight-demo-backup/$(date +%Y%m%d-%H%M%S)
mkdir -p "$backup" src
for package in arm_control controller ros_robot_controller ros_tcp_endpoint; do
  old=$(colcon list --base-paths src | awk -v p="$package" '\''$1==p {print $2}'\'')
  [[ $(echo "$old" | sed "/^$/d" | wc -l) -le 1 ]] || { echo "Duplicate package $package"; exit 1; }
  case "$package" in ros_tcp_endpoint) incoming=ROS-TCP-Endpoint;; *) incoming=$package;; esac
  if [[ -n "$old" ]]; then cp -a "$old" "$backup/$incoming"; dest="$old"; else dest="src/$incoming"; mkdir -p "$dest"; fi
  cp -a "/tmp/twinsight-demo-packages/$incoming/." "$dest/"
  # Preserve measured configuration in an existing arm package as well as its backup.
  if [[ "$package" == arm_control && -d "$backup/$incoming/config" ]]; then
    cp -a "$backup/$incoming/config/." "$dest/config/"
  fi
done
colcon build --packages-select arm_control controller ros_robot_controller ros_tcp_endpoint --symlink-install
source install/setup.bash
python3 -c "import rclpy, yaml; import arm_control.arm_controller; import controller.base_guard; import ros_robot_controller.wheel_interlock; import ros_tcp_endpoint"
echo "Build complete. Existing source backed up at $backup"
'
# Adopt existing package calibration only on the very first demo deployment.
if [[ ! -f config/arm_calibration.yaml ]]; then
  mkdir -p config
  docker exec "$container" bash -c 'source /opt/ros/humble/setup.bash; source /home/ubuntu/ros2_ws/install/setup.bash; cat "$(ros2 pkg prefix arm_control)/share/arm_control/config/arm_calibration.yaml"' > config/arm_calibration.yaml
fi
echo 'Deployment complete. For the desktop/VR prototype: bash ~/twinsight-demo/desktop.sh configure-prototype'
bash ./desktop.sh audit || echo 'Desktop preflight reported a problem. Inspect the diagnostic before desktop startup.' >&2
REMOTE
