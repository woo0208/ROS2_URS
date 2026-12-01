#!/usr/bin/env bash
# Ubuntu 24.04 또는 WSL2의 Jazzy 작업 공간을 빌드하고 시각화·검증 명령을 실행한다.
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."

action=${1:-}
case "$action" in
  build|monitor|rviz|mock|check|test) shift ;;
  *) echo "usage: bash scripts/radar_pc.sh build|monitor|rviz|mock|check|test [arguments]" >&2; exit 2 ;;
esac

if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
  echo 'ROS 2 Jazzy setup not found at /opt/ros/jazzy/setup.bash' >&2
  exit 1
fi
source /opt/ros/jazzy/setup.bash
unset ROS_LOCALHOST_ONLY
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}
export RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}
export ROS_AUTOMATIC_DISCOVERY_RANGE=${ROS_AUTOMATIC_DISCOVERY_RANGE:-SUBNET}
export ROS_STATIC_PEERS=${ROS_STATIC_PEERS:-}

case "$action" in
  build|test)
    colcon --log-base ros2_ws/log build --base-paths ros2_ws/src --build-base ros2_ws/build \
      --install-base ros2_ws/install --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON "$@"
    if [[ "$action" == test ]]; then
      exec ctest --test-dir ros2_ws/build/ultrasonic_radar --output-on-failure
    fi
    ;;
  check)
    exec ros2 topic echo /scan sensor_msgs/msg/LaserScan --qos-reliability best_effort --once "$@"
    ;;
  rviz)
    exec rviz2 -d config/radar_pc.rviz "$@"
    ;;
  monitor|mock)
    if [[ ! -f ros2_ws/install/local_setup.bash ]]; then
      echo 'Build the workspace first with bash scripts/radar_pc.sh build' >&2
      exit 1
    fi
    source ros2_ws/install/local_setup.bash
    mkdir -p data
    if [[ "$action" == monitor ]]; then
      exec ros2 run ultrasonic_radar obstacle_monitor --ros-args -p csv_path:=data/obstacle_assessments.csv "$@"
    fi
    exec ros2 run ultrasonic_radar radar_node --ros-args -p mock:=true "$@"
    ;;
esac
