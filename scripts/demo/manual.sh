#!/usr/bin/env bash
[[ -t 0 && -t 1 ]] || { echo 'Run manual.sh from an interactive terminal (ssh -t).' >&2; exit 1; }
source "$(dirname -- "$0")/common.sh"
prepare_host_config
for name in arm_calibration.yaml arm_lifecycle.json; do
  copy_config "$name" "$MANUAL_DIR"
done
if [[ -f "$DEMO_DIR/config/manual-candidates.json" ]] &&
   ! docker exec "$CONTAINER" test -e "$MANUAL_DIR/manual-candidates.json"; then
  copy_config manual-candidates.json "$MANUAL_DIR"
fi
status=0
docker exec -it "$CONTAINER" bash -c '
set -e
source /opt/ros/humble/setup.bash
source "$1/install/setup.bash"
exec python3 -m arm_control.manual --config-dir "$2"
' demo "$WORKSPACE" "$MANUAL_DIR" || status=$?
sync_manual
exit "$status"
