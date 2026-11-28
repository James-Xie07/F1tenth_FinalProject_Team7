#!/bin/bash
# One live ROS-simulator run of a scenario, scored by ros_episode_monitor.py.
#   scripts/run_ros_scenario.sh <scenario.json> <out_dir> [timeout_s] [extra launch args...]
# Uses an isolated ROS domain and keeps ROS logs / temp files in <out_dir>.
# (no set -u: the ROS setup scripts reference unset variables)
SCN=$(realpath "$1"); OUT=$(realpath -m "$2"); TMO=${3:-90}; shift 3 || shift $#
mkdir -p "$OUT/log" "$OUT/tmp"
HERE=$(cd "$(dirname "$0")/.." && pwd)
NAME=$(basename "$SCN" .json)
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-57} ROS_LOG_DIR="$OUT/log" TMPDIR="$OUT/tmp"
source /opt/ros/jazzy/setup.bash >/dev/null 2>&1
source "$HERE/../../../install/setup.bash" >/dev/null 2>&1
setsid ros2 launch "$HERE/launch/sim_obstacles.launch.py" scenario:="$SCN" "$@" > "$OUT/launch_$NAME.log" 2>&1 &
LPID=$!
python3 "$HERE/scripts/ros_episode_monitor.py" "$SCN" --timeout "$TMO" --out "$OUT/ros_$NAME.json"
kill -INT -- -"$LPID" 2>/dev/null; sleep 5; kill -KILL -- -"$LPID" 2>/dev/null; wait "$LPID" 2>/dev/null
grep -c -E "Traceback|process has died" "$OUT/launch_$NAME.log" | sed 's/^/launch errors: /'
