#!/usr/bin/env bash
set -euo pipefail
source "$(dirname -- "$0")/common.sh"
action="${1:-validate}"
mode="${2:-real}"
if [[ "$action" != configure-prototype ]]; then
  [[ "$mode" == real || "$mode" == mock ]] || { echo 'Mode must be real or mock' >&2; exit 2; }
fi
case "$action" in
  configure-prototype)
    options=()
    shift
    for option in "$@"; do
      case "$option" in
        --confirm-rates|--confirm-gripper-open) options+=("$option") ;;
        *) echo 'Usage: desktop.sh configure-prototype [--confirm-rates] [--confirm-gripper-open]' >&2; exit 2 ;;
      esac
    done
    backup="$(mktemp -d "$DEMO_DIR/prototype-config-backup.XXXXXX")"
    echo "Configuration backup: $backup"
    stage="$(docker exec "$CONTAINER" mktemp -d)"
    trap 'docker exec "$CONTAINER" rm -rf -- "$stage" >/dev/null 2>&1 || true' EXIT
    active_config="$DEMO_DIR/config"
    host_files=()
    for name in desktop_pwm.json mock_desktop_pwm.json; do
      if [[ -f "$active_config/$name" ]]; then
        cp -p "$active_config/$name" "$backup/$name"
        host_files+=("$name")
      elif docker exec "$CONTAINER" test -f "$REMOTE_DIR/config/$name"; then
        docker cp "$CONTAINER:$REMOTE_DIR/config/$name" "$backup/$name"
      fi
    done
    if docker exec "$CONTAINER" test -f "$REMOTE_DIR/config/joint_ranges.json"; then
      docker cp "$CONTAINER:$REMOTE_DIR/config/joint_ranges.json" "$backup/joint_ranges.json"
    fi
    if [[ ! -f "$backup/desktop_pwm.json" ]]; then
      docker cp "$active_config/arm_calibration.yaml" "$CONTAINER:$stage/arm_calibration.yaml"
      docker cp "$active_config/arm_lifecycle.json" "$CONTAINER:$stage/arm_lifecycle.json"
      with_ros python3 -m arm_control.desktop_cli migrate --directory "$stage"
    fi
    docker cp "$backup/." "$CONTAINER:$stage/"
    with_ros python3 -m arm_control.desktop_cli configure-prototype --directory "$stage" "${options[@]}"
    for name in desktop_pwm mock_desktop_pwm; do
      docker cp "$CONTAINER:$stage/$name.configured.json" "$backup/$name.configured.json"
    done
    for name in desktop_pwm.json mock_desktop_pwm.json; do
      if [[ " ${host_files[*]} " == *" $name "* ]]; then
        cmp -s "$backup/$name" "$active_config/$name" || { echo "$name changed; nothing installed" >&2; exit 1; }
      elif [[ -e "$active_config/$name" ]]; then
        echo "$name appeared during configuration; nothing installed" >&2
        exit 1
      fi
    done
    for name in desktop_pwm mock_desktop_pwm; do
      mv "$backup/$name.configured.json" "$active_config/$name.json"
      docker cp "$active_config/$name.json" "$CONTAINER:$REMOTE_DIR/config/$name.json"
    done
    for mode in mock real; do
      with_ros python3 -m arm_control.desktop_cli preflight --mode "$mode" --directory "$REMOTE_DIR/config"
    done
    echo 'Configuration saved. Running controllers retain their current settings until restarted.'
    ;;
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
    with_ros python3 -m arm_control.desktop_cli preflight --mode "$mode" --directory "$REMOTE_DIR/config"
    options=(--arm-only --desktop-pwm)
    [[ "$mode" == mock ]] && options+=(--mock)
    inside start "${options[@]}"
    ;;
  run-mobile)
    [[ "$mode" == real ]] || { echo 'Use desktop.sh run mock for simulated driving' >&2; exit 2; }
    with_ros python3 -m arm_control.desktop_cli preflight --mode real --directory "$REMOTE_DIR/config"
    inside start --arm-only --desktop-pwm --mobile
    ;;
  stop-mobile)
    inside stop --mobile
    ;;
  stop)
    inside stop --arm-only
    ;;
  start)
    with_ros python3 -m arm_control.desktop_cli preflight --mode "$mode" --directory "$REMOTE_DIR/config"
    args=(hardware:="$mode" desktop_pwm:=true)
    if [[ "$mode" == real ]]; then
      [[ -f "$DEMO_DIR/config/desktop_pwm.json" ]] || { echo 'Run desktop.sh migrate first' >&2; exit 1; }
      args+=(desktop_config_path:="$REMOTE_DIR/config/desktop_pwm.json")
    elif [[ -f "$DEMO_DIR/config/mock_desktop_pwm.json" ]]; then
      args+=(desktop_config_path:="$REMOTE_DIR/config/mock_desktop_pwm.json")
    fi
    docker exec -it -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" "$CONTAINER" bash -c 'set -e; source /opt/ros/humble/setup.bash; source "$1/install/setup.bash"; shift; exec ros2 launch arm_control arm.launch.py "$@"' demo "$WORKSPACE" "${args[@]}"
    ;;
  *) echo 'Usage: desktop.sh configure-prototype [--confirm-rates] [--confirm-gripper-open] | migrate|validate|audit|commission|run|stop|start|run-mobile|stop-mobile [real|mock]' >&2; exit 2;;
esac
