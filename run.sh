#!/usr/bin/env bash
set -e
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
if [ ! -f "$HOME/robot_ws/ai_env/bin/activate" ]; then
  echo "Missing ~/robot_ws/ai_env. See README.md for setup."
  exit 1
fi
source "$HOME/robot_ws/ai_env/bin/activate"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
export OMP_NUM_THREADS="${OMP_NUM_THREADS:-2}"
export MKL_NUM_THREADS="${MKL_NUM_THREADS:-2}"
export OPENBLAS_NUM_THREADS="${OPENBLAS_NUM_THREADS:-2}"
export ROBOT_DETECTION_HZ="${ROBOT_DETECTION_HZ:-0.5}"
if [ "${1:-}" = "--llm" ] && [ -z "${OPENAI_API_KEY:-}" ]; then
  echo "Set OPENAI_API_KEY before starting with --llm. See README.md."
  exit 1
fi
if [ "${1:-}" = "--openrouter" ] && [ -z "${OPENROUTER_API_KEY:-}" ]; then
  echo "Set OPENROUTER_API_KEY before starting with --openrouter."
  exit 1
fi
if pgrep -f "gz sim (server|-r)" >/dev/null 2>&1; then
  echo "Error: an older Gazebo server is already running and would cause pose/topic conflicts."
  echo "Stop it first with: pkill -f 'gz sim (server|-r)'"
  echo "Then verify with:   pgrep -af 'gz sim'"
  exit 1
fi
mkdir -p logs
python world.py
pids=()
names=()
start() {
  local log="$1"
  shift
  setsid "$@" >"logs/$log.log" 2>&1 &
  pids+=("$!")
  names+=("$log")
}
cleanup() {
  trap - EXIT INT TERM
  for pid in "${pids[@]}"; do
    kill -TERM -- "-$pid" 2>/dev/null || true
    pkill -TERM -s "$pid" 2>/dev/null || true
  done
  sleep 1
  for pid in "${pids[@]}"; do
    kill -KILL -- "-$pid" 2>/dev/null || true
    pkill -KILL -s "$pid" 2>/dev/null || true
  done
}
check_alive() {
  local critical_only="${1:-0}"
  local i pid name
  for i in "${!pids[@]}"; do
    pid="${pids[$i]}"
    name="${names[$i]}"
    if ! kill -0 "$pid" 2>/dev/null; then
      if [ "$name" = "viewer" ]; then
        continue
      fi
      if [ "$critical_only" = "1" ] && [ "$name" = "vision" ]; then
        echo "Warning: vision process exited. Check logs/vision.log."
        tail -n 20 logs/vision.log 2>/dev/null || true
        continue
      fi
      echo "Error: '$name' exited unexpectedly. Last lines of logs/$name.log:"
      tail -n 25 "logs/$name.log" 2>/dev/null || true
      return 1
    fi
  done
  return 0
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
start gazebo gz sim -r "$PWD/world.sdf"
start bridge ros2 run ros_gz_bridge parameter_bridge \
  '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist' \
  '/wheel_odom@nav_msgs/msg/Odometry[gz.msgs.Odometry' \
  '/sim/pose@nav_msgs/msg/Odometry[gz.msgs.Odometry' \
  '/ultrasonic/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan' \
  '/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image'
start control python -u control.py
start vision python -u vision.py
if [ "${ROBOT_NO_VIEWER:-0}" != "1" ] && (command -v rqt_image_view >/dev/null 2>&1 || ros2 pkg prefix rqt_image_view >/dev/null 2>&1); then
  start viewer ros2 run rqt_image_view rqt_image_view
fi
echo "Starting simulation (ROS_DOMAIN_ID=$ROS_DOMAIN_ID, detection=${ROBOT_DETECTION_HZ} Hz). Logs are in the logs folder."
echo 'Waiting for Gazebo, bridge, and required ROS topics...'
ready=0
for _ in $(seq 1 25); do
  if ! check_alive 1; then
    exit 1
  fi
  topics="$(ros2 topic list 2>/dev/null || true)"
  if echo "$topics" | grep -qx '/sim/pose' && echo "$topics" | grep -qx '/ultrasonic/scan'; then
    ready=1
    break
  fi
  sleep 1
done
if [ "$ready" -ne 1 ]; then
  echo "Warning: /sim/pose or /ultrasonic/scan not discovered within 25s. Check logs/gazebo.log and logs/bridge.log."
  echo "Currently visible topics:"
  ros2 topic list -t 2>/dev/null || true
fi
echo 'Image View: /camera/scene_labels shows map labels; /camera/detections shows AI predictions.'
python -u planner.py "$@"
