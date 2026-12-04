#!/usr/bin/env bash
# Reusable ROS 2 MCAP bag recorder for EUFS Sim2 (Tasks 2, 4, 5, and 6)
# Usage inside Docker container:
#   ./record_bag.sh <run_name>
# Example:
#   ./record_bag.sh task4_accel_75m

set -euo pipefail

BAG_DIR="${BAG_DIR:-$HOME/bags}"
mkdir -p "$BAG_DIR"

RUN_NAME="${1:-run_$(date +%Y%m%d_%H%M%S)}"
OUT_PATH="$BAG_DIR/$RUN_NAME"

echo "Recording MCAP bag (simulation time) to: $OUT_PATH"
echo "Press Ctrl+C to stop recording..."

ros2 bag record \
  -s mcap \
  --use-sim-time \
  -o "$OUT_PATH" \
  /clock \
  /cmd \
  /driving_flag \
  /odom \
  /imu/data \
  /ros_can/twist \
  /ros_can/wheel_speeds \
  /eufs/joint_states \
  /plugin/oss_plugin/oss/data \
  /plugin/force_publisher/car_forces \
  /sim/ros_can/state \
  /sim/ros_can/state_str \
  /ros_can/mission_completed \
  /plugin/cone_collision_tracker/colliding_cones \
  /cones \
  /ground_truth/map \
  /tf \
  /tf_static
