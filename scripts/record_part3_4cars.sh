#!/usr/bin/env bash
# Capture the raw four-car Part 3 race on ORIGINAL Sepang (no static obstacles).
# Start after the simulator and BEFORE the timer and synchronized controllers.
set -eo pipefail

REPO="$(cd "$(dirname "$0")/.." && pwd)"
WORKSPACE="$HOME/F1Tenth-4Cars"
if [ -n "$F1TENTH_WORKSPACE" ]; then WORKSPACE="$F1TENTH_WORKSPACE"; fi

if [ ! -f /opt/ros/humble/setup.bash ] || [ ! -f "$WORKSPACE/install/local_setup.bash" ]; then
  echo "ERROR: ROS 2 Humble or four-car workspace not found." >&2
  exit 1
fi
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
# shellcheck disable=SC1090
source "$WORKSPACE/install/local_setup.bash"

ACTIVE_MAP="$(ros2 param get /bridge map_path 2>&1 || true)"
if ! printf '%s\n' "$ACTIVE_MAP" | grep -Eq '/Sepang_map[[:space:]]*$'; then
  echo "ERROR: /bridge is not using ORIGINAL Sepang_map." >&2
  echo "Current ROS parameter: $ACTIVE_MAP" >&2
  echo "Launch sim_4cars_original.yaml first. Do not record the five-obstacle test here." >&2
  exit 2
fi

TOPIC_LIST="$(ros2 topic list)"
for topic in /ego_racecar/odom /opp_racecar/odom /opp_racecar2/odom /opp_racecar3/odom; do
  if ! printf '%s\n' "$TOPIC_LIST" | grep -Fxq "$topic"; then
    echo "ERROR: Missing required odometry topic: $topic" >&2
    echo "Verify all four robots are spawned." >&2
    exit 3
  fi
done

RUN_ROOT="$REPO/results/part3_4cars_original"
RUN_DIR="$RUN_ROOT/$(date +%Y%m%d_%H%M%S)"
mkdir -p "$RUN_DIR"
printf '%s\n' "$RUN_DIR" > "$RUN_ROOT/latest_run.txt"
echo "=== PART 3: FOUR VEHICLES, ORIGINAL SEPANG ==="
echo "Active map: $ACTIVE_MAP"
echo "Run directory: $RUN_DIR"
echo "Recording 4x LiDAR, 4x odometry, 4x Ackermann commands."
echo "IMPORTANT: Start the four-car LAP TIMER, then start the MANUAL GATE."
echo "After the race, press Ctrl+C here to finalize the ROSBAG."

ros2 bag record -o "$RUN_DIR/rosbag" \
  /scan /ego_racecar/odom /drive \
  /opp_scan /opp_racecar/odom /opp_drive \
  /opp_scan2 /opp_racecar2/odom /opp_drive2 \
  /opp_scan3 /opp_racecar3/odom /opp_drive3

echo "ROSBAG saved to: $RUN_DIR/rosbag"
echo "Next: python3 scripts/export_part3_4cars_csv.py \"$RUN_DIR/rosbag\""
