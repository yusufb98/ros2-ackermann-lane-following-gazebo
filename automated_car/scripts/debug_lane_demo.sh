#!/usr/bin/env bash
set -euo pipefail

# Quick sanity checks for the lane demo + obstacle behavior.
# Expected when approaching an obstacle:
# - /lane/desired_lane flips left/right (lane_obstacle_switcher)
# - /controller/lidar_cmd becomes active and ModeManager reports effective=lidar_override

if ! command -v ros2 >/dev/null 2>&1; then
  echo "ros2 CLI not found. Did you source ROS 2? (e.g., 'source /opt/ros/humble/setup.bash')" >&2
  exit 1
fi

say() { printf "\n== %s ==\n" "$1"; }

have() { command -v "$1" >/dev/null 2>&1; }

safe_timeout() {
  # Some environments might not have `timeout`.
  if have timeout; then
    timeout "$@"
  else
    shift 1
    "$@"
  fi
}

topic_pub_count() {
  # Best-effort: prints publisher count for a topic, or "?" if unknown.
  local topic="$1"
  local out
  out="$(ros2 topic info -v "$topic" 2>/dev/null || true)"
  if [[ -z "$out" ]]; then
    echo "0"
    return 0
  fi
  # Look for: "Publisher count: N"
  local n
  n="$(echo "$out" | awk -F': ' '/Publisher count:/ {print $2; exit}' | tr -d '\r' | sed -E 's/[^0-9].*$//' || true)"
  if [[ -z "$n" ]]; then
    echo "0"
  else
    echo "$n"
  fi
}

node_exists() {
  local name="$1"
  ros2 node list 2>/dev/null | grep -qx "$name"
}

get_param() {
  local node="$1"
  local param="$2"
  ros2 param get "$node" "$param" 2>/dev/null | awk -F': ' '/^\s*\w+/ {print $2; exit}' || true
}

say "Environment"
echo "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-}" 
echo "RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-}" 
echo "PWD=$PWD"

say "Relevant topics present"
ros2 topic list | egrep '(^|/)(scan|lane/desired_lane|controller/(lane_cmd|lidar_cmd)|ackermann_cmd(_raw)?|mode_manager/status)$' || true

say "Nodes present"
nodes_all="$(ros2 node list 2>/dev/null || true)"
if [[ -z "$nodes_all" ]]; then
  echo "(no nodes discovered)"
else
  echo "$nodes_all" | egrep '(^|/)(lane_follower|lane_obstacle_switcher|lidar_avoidance|mode_manager|safety_gate)$' || true
fi

if [[ -z "$nodes_all" ]]; then
  say "Nothing is running"
  cat <<'EOF'
No ROS 2 nodes were discovered, so the demo is not running (or you're in a different ROS_DOMAIN_ID).

Do this in separate terminals:
1) Terminal 1:
   source /opt/ros/humble/setup.bash
   source ~/ros2_ws/install/setup.bash
   ros2 launch automated_car_gz demo_lane_sim.launch.py

2) Terminal 2:
   source /opt/ros/humble/setup.bash
   source ~/ros2_ws/install/setup.bash
   bash "$(ros2 pkg prefix automated_car)/share/automated_car/scripts/debug_lane_demo.sh"

If you're using ROS_DOMAIN_ID, ensure both terminals match.
EOF
  exit 2
fi

say "Topic publisher counts"
for t in /scan /camera/image_raw /lane/desired_lane /controller/lane_cmd /controller/lidar_cmd /ackermann_cmd_raw /ackermann_cmd /mode_manager/status; do
  c="$(topic_pub_count "$t")"
  echo "$t pub_count=${c:-?}"
done

say "ModeManager status (3s)"
safe_timeout 3 ros2 topic echo /mode_manager/status || true

say "Desired lane (3s)"
safe_timeout 3 ros2 topic echo /lane/desired_lane || true

say "Command rates (3s each)"
for t in /controller/lane_cmd /controller/lidar_cmd /ackermann_cmd_raw /ackermann_cmd; do
  echo "-- $t"
  safe_timeout 3 ros2 topic hz "$t" || true
done

say "Automatic diagnosis"

scan_pub="$(topic_pub_count /scan)"
lidar_cmd_pub="$(topic_pub_count /controller/lidar_cmd)"
lane_cmd_pub="$(topic_pub_count /controller/lane_cmd)"
ack_pub="$(topic_pub_count /ackermann_cmd)"

if [[ "$scan_pub" == "0" ]]; then
  echo "- /scan has 0 publishers: ros_gz_bridge / sensor pipeline is not producing LiDAR." 
  echo "  Check: ros2 launch automated_car_gz demo_lane_sim.launch.py, then 'ros2 topic echo /scan --once'."
fi

if [[ "$lane_cmd_pub" == "0" ]]; then
  echo "- /controller/lane_cmd has 0 publishers: lane_follower may not be running or is crashing." 
  echo "  Check: ros2 node list | grep lane_follower, and watch its terminal output." 
fi

if [[ "$lidar_cmd_pub" == "0" ]]; then
  echo "- /controller/lidar_cmd has 0 publishers: lidar_avoidance may not be running." 
  echo "  If you are using automated_car_gz demo, ensure you're on the updated demo launch (includes lidar_avoidance)." 
  echo "  Check: ros2 node list | grep lidar_avoidance" 
fi

if [[ "$ack_pub" == "0" ]]; then
  echo "- /ackermann_cmd has 0 publishers: control stack isn't reaching safety_gate -> ackermann_to_twist." 
  echo "  Check: mode_manager + safety_gate running; and that ackermann_to_twist is started in the sim launch." 
fi

echo "\nInterpretation tips:" 
echo "- If /lane/desired_lane changes but you still hit obstacles, verify /mode_manager/status shows effective=lidar_override near obstacles." 
echo "- If /mode_manager/status never shows effective=lidar_override, check mode_manager params enable_lidar_override/lidar_override_sec." 

say "Tip"
cat <<'EOF'
Drive the car toward an obstacle.
- You should see /lane/desired_lane change AND /mode_manager/status show effective=lidar_override.
- If /controller/lidar_cmd hz stays at 0, lidar_avoidance is not running or not receiving /scan.
EOF
