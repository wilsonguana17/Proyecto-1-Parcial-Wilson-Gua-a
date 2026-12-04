#!/usr/bin/env bash
# Capture four-car Part 3 runs on original Sepang OR the five-static-obstacle map.
# Start after the simulator and BEFORE the timer and synchronized controllers.
set -eo pipefail

MODE="full"
TRACK="original"
for arg in "$@"; do
  case "$arg" in
    --light) MODE="light" ;;
    --five-obstacles) TRACK="five_obstacles" ;;
    *)
      echo "Usage: bash scripts/record_part3_4cars.sh [--light] [--five-obstacles]" >&2
      echo "  Default: original Sepang, full 12-topic recording." >&2
      echo "  --light: 8 topics (4 odometry + 4 drive), no LiDAR." >&2
      echo "  --five-obstacles: Sepang with five static obstacles, saved separately." >&2
      exit 64 ;;
  esac
done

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
if [ "$TRACK" = "five_obstacles" ]; then
  EXPECTED_MAP="Sepang_5obs_map"
  RUN_ROOT="$REPO/results/part3_4cars_5obs"
else
  EXPECTED_MAP="Sepang_map"
  RUN_ROOT="$REPO/results/part3_4cars_original"
fi
if ! printf '%s\n' "$ACTIVE_MAP" | grep -Eq "/$EXPECTED_MAP[[:space:]]*$"; then
  echo "ERROR: /bridge map_path does not match the selected track ($EXPECTED_MAP)." >&2
  echo "Current ROS parameter: $ACTIVE_MAP" >&2
  echo "Restart the simulator with the correct sim_4cars*.yaml configuration." >&2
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

RUN_DIR="$RUN_ROOT/$(date +%Y%m%d_%H%M%S)"
mkdir -p "$RUN_DIR"
printf '%s\n' "$RUN_DIR" > "$RUN_ROOT/latest_run.txt"
echo "=== PART 3: FOUR VEHICLES, $EXPECTED_MAP ==="
echo "Active map: $ACTIVE_MAP"
echo "Run directory: $RUN_DIR"
echo "Mode: $MODE"
TOPICS=(
  /ego_racecar/odom /drive
  /opp_racecar/odom /opp_drive
  /opp_racecar2/odom /opp_drive2
  /opp_racecar3/odom /opp_drive3
)
if [ "$MODE" = "full" ]; then
  TOPICS+=(/scan /opp_scan /opp_scan2 /opp_scan3)
  echo "Recording 4x LiDAR + 4x odometry + 4x Ackermann commands (12 topics)."
else
  echo "LIGHT: Recording 4x odometry + 4x Ackermann commands (8 topics)."
  echo "LiDAR is intentionally omitted to reduce recording size and disk I/O."
fi
echo "IMPORTANT: Start the four-car LAP TIMER, then start the MANUAL GATE."
echo "After the race, press Ctrl+C here to finalize the ROSBAG."

set +e
ros2 bag record -o "$RUN_DIR/rosbag" "${TOPICS[@]}"
STATUS=$?
set -e
if [ "$STATUS" -ne 0 ] && [ "$STATUS" -ne 130 ]; then
  echo "Warning: recorder returned status $STATUS." >&2
fi
if [ -f "$RUN_DIR/rosbag/metadata.yaml" ]; then
  echo "ROSBAG finalized: $RUN_DIR/rosbag"
else
  echo "WARNING: metadata.yaml not found; check ros2 bag recording output." >&2
fi
echo "Next: python3 scripts/export_part3_4cars_csv.py \"$RUN_DIR/rosbag\""
