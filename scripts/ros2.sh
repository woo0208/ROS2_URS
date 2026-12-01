#!/usr/bin/env bash
# UNO Q의 Docker에서 빌드, 시작, Mock 시작 및 소켓 진단을 수행한다.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."

action=${1:-}
if [[ -z "$action" ]]; then
  echo "usage: bash scripts/ros2.sh build|test|check-config|run|mock|check-router|check-firmware [arguments]" >&2
  exit 2
fi
shift

case "$action" in
  build)
    exec docker compose build "$@" radar
    ;;
  test)
    exec docker compose build "$@" --build-arg BUILD_TESTING=ON radar
    ;;
  check-config)
    exec docker compose --profile mock config "$@"
    ;;
  run|check-router|check-firmware)
    export RADAR_ROUTER_SOCKET=${RADAR_ROUTER_SOCKET:-/var/run/arduino-router.sock}
    if [[ ! -S "$RADAR_ROUTER_SOCKET" ]]; then
      echo "Router socket unavailable: $RADAR_ROUTER_SOCKET" >&2
      exit 1
    fi
    export RADAR_ROUTER_GID=${RADAR_ROUTER_GID:-$(stat -Lc %g "$RADAR_ROUTER_SOCKET")}
    service=radar
    ;;
  mock)
    service=radar-mock
    ;;
  *)
    echo "unknown action: $action" >&2
    exit 2
    ;;
esac

mkdir -p data
export RADAR_UID=${RADAR_UID:-$(id -u)}
export RADAR_GID=${RADAR_GID:-$(id -g)}
case "$action" in
  check-router|check-firmware) set -- "--$action" "$@" ;;
  mock) set -- --ros-args -p mock:=true "$@" ;;
esac
exec docker compose run --rm "$service" ros2 run ultrasonic_radar radar_node "$@"
