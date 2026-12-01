#!/usr/bin/env bash
# 기존 Mock 발행기와 결정적 시험 스캔으로 외부 PC의 분석·시각화 경로를 검사한다.
set -euo pipefail
radar=$1
monitor=$2
checker=$3
temp=$(mktemp -d)
radar_pid=
monitor_pid=
finish() {
  for pid in "$radar_pid" "$monitor_pid"; do
    if [[ -n "$pid" ]]; then kill "$pid" 2>/dev/null || true; wait "$pid" || true; fi
  done
  if [[ $1 != 0 ]]; then cat "$temp"/*.log; fi
  rm -rf -- "$temp"
}
trap 'finish $?' EXIT
unset ROS_LOCALHOST_ONLY
export ROS_DOMAIN_ID=$((100 + $$ % 100))
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_STATIC_PEERS=
export ROS_LOG_DIR="$temp/ros"

"$radar" --ros-args -p mock:=true >"$temp/radar.log" 2>&1 &
radar_pid=$!
"$monitor" >"$temp/mock-monitor.log" 2>&1 &
monitor_pid=$!
"$checker" mock
kill "$radar_pid" "$monitor_pid"
wait "$radar_pid"
wait "$monitor_pid"
radar_pid=
monitor_pid=

"$monitor" --ros-args -p scan_timeout_s:=2.0 -p csv_path:="$temp/assessments.csv" \
  >"$temp/monitor.log" 2>&1 &
monitor_pid=$!
"$checker" scenarios
kill "$monitor_pid"
wait "$monitor_pid"
monitor_pid=

awk -F, '
  NR == 1 { if ($0 != "sequence,stamp_ns,valid_count,min_distance_m,risk,approach,reduction_m,pair_interval_s,angle_rad") bad=1; next }
  NF != 9 || $1 != NR-1 || $2 != (NR-1)*1000000000 { bad=1 }
  $1 == 3 && !($3 == 1 && $4 == "1.100000" && $5 == "SAFE" && $6 == "APPROACHING" && $7 > 0.1 && $8 == "1.000000") { bad=1 }
  $1 == 6 && !($3 == 0 && $4 == "" && $5 == "UNKNOWN" && $6 == "UNKNOWN" && $7 == "" && $8 == "" && $9 == "") { bad=1 }
  END { exit !(NR == 12 && !bad) }
' "$temp/assessments.csv"
