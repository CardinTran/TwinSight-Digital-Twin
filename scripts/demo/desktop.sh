#!/usr/bin/env bash
set -euo pipefail
source "$(dirname -- "$0")/common.sh"
action="${1:-validate}"
mode="${2:-real}"
[[ "$mode" == real || "$mode" == mock ]] || { echo 'Mode must be real or mock' >&2; exit 2; }
case "$action" in
  migrate)
    target="$DEMO_DIR/config/desktop_pwm.json"
    if [[ -f "$target" ]]; then
      echo "Preserving $target"
      exit 0
    fi
    backup="$(mktemp -d "$DEMO_DIR/desktop-config-backup.XXXXXX")"
    cp -p "$DEMO_DIR/config/"arm_{calibration.yaml,lifecycle.json} "$backup/"
    echo "Host backup: $backup"
    # Generate in a fresh container staging directory so an old container-only file cannot be adopted.
    stage="$(docker exec "$CONTAINER" mktemp -d)"
    docker cp "$backup/." "$CONTAINER:$stage/"
    with_ros python3 -m arm_control.desktop_cli migrate --directory "$stage"
    docker cp "$CONTAINER:$stage/desktop_pwm.json" "$backup/desktop_pwm.generated.json"
    (set -o noclobber; cat "$backup/desktop_pwm.generated.json" > "$target")
    echo "Active host desktop config: $target"
    ;;
  validate|audit)
    with_ros python3 -m arm_control.desktop_cli "$action" --mode "$mode" --directory "$REMOTE_DIR/config"
    ;;
  commission)
    target="$DEMO_DIR/config/desktop_pwm.json"
    [[ "$mode" == real && -f "$target" ]] || { echo 'Run desktop.sh migrate first' >&2; exit 1; }
    backup="$(mktemp -d "$DEMO_DIR/desktop-commissioning-backup.XXXXXX")"
    cp -p "$target" "$backup/desktop_pwm.json"
    stage="$(docker exec "$CONTAINER" mktemp -d)"
    docker cp "$backup/desktop_pwm.json" "$CONTAINER:$stage/desktop_pwm.json"
    with_ros python3 -m arm_control.desktop_cli commission --directory "$stage"
    docker cp "$CONTAINER:$stage/desktop_pwm.commissioned.json" "$backup/desktop_pwm.commissioned.json"
    cmp -s "$target" "$backup/desktop_pwm.json" || { echo 'Configuration changed during review; nothing installed' >&2; exit 1; }
    mv "$backup/desktop_pwm.commissioned.json" "$target"
    echo "Saved verification. Previous configuration: $backup/desktop_pwm.json. Restart the controller to load it."
    ;;
  run)
    options=(--arm-only --desktop-pwm)
    [[ "$mode" == mock ]] && options+=(--mock)
    inside start "${options[@]}"
    ;;
  run-mobile)
    [[ "$mode" == real ]] || { echo 'Use desktop.sh run mock for simulated driving' >&2; exit 2; }
    inside start --arm-only --desktop-pwm --mobile
    ;;
  stop-mobile)
    inside stop --mobile
    ;;
  stop)
    inside stop --arm-only
    ;;
  start)
    args=(hardware:="$mode" desktop_pwm:=true)
    if [[ "$mode" == real ]]; then
      [[ -f "$DEMO_DIR/config/desktop_pwm.json" ]] || { echo 'Run desktop.sh migrate first' >&2; exit 1; }
      args+=(desktop_config_path:="$REMOTE_DIR/config/desktop_pwm.json")
    fi
    docker exec -it -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" "$CONTAINER" bash -c 'set -e; source /opt/ros/humble/setup.bash; source "$1/install/setup.bash"; shift; exec ros2 launch arm_control arm.launch.py "$@"' demo "$WORKSPACE" "${args[@]}"
    ;;
  *) echo 'Usage: desktop.sh migrate|validate|audit|commission|run|stop|start|run-mobile|stop-mobile [real|mock]' >&2; exit 2;;
esac
