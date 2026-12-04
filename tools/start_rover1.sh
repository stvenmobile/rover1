#!/bin/bash
# start_rover1.sh - start the rover and its web page in one go, and print the page's address.
#
#   bash ~/rover1/tools/start_rover1.sh               # rover + web page
#   bash ~/rover1/tools/start_rover1.sh teleop:=joy   # extra arguments go to rover1.launch.py
#   WEB_PORT=8000 bash ~/rover1/tools/start_rover1.sh
#
# Ctrl+C stops both. Can be called from another startup script (e.g. start_piper.sh).
# The address is looked up each time, so it stays right if the Jetson gets a new IP from a new AP.
set -uo pipefail

WS="${ROVER1_WS:-$HOME/rover1/ros2}"
WEB_PORT="${WEB_PORT:-8080}"

# ROS environment (harmless if ~/.bashrc already did this; set -u is off because the setup scripts
# read unset variables).
set +u
source /opt/ros/humble/setup.bash
if [ -f "$WS/install/setup.bash" ]; then
  source "$WS/install/setup.bash"
else
  echo "No $WS/install/setup.bash. Build the workspace first: cd $WS && colcon build"
  exit 1
fi
set -u

pids=()
cleanup() {
  trap - INT TERM EXIT
  echo
  echo "Stopping rover1..."
  # Background jobs of a script may ignore SIGINT, so fall back to SIGTERM (ros2 launch handles both).
  for p in "${pids[@]}"; do kill -INT "$p" 2>/dev/null; done
  for _ in $(seq 20); do
    alive=0
    for p in "${pids[@]}"; do kill -0 "$p" 2>/dev/null && alive=1; done
    [ "$alive" = 0 ] && break
    sleep 0.5
  done
  for p in "${pids[@]}"; do kill -TERM "$p" 2>/dev/null; done
  wait
}
trap cleanup INT TERM EXIT

ros2 launch rover1_bringup rover1.launch.py "$@" &
pids+=($!)

# Give ros2_control a moment so the first page load finds /cmd_vel and /camera_tilt handled.
sleep 3

ros2 launch rover1_web web.launch.py port:="$WEB_PORT" &
pids+=($!)

# Print the address(es). Skip loopback and Docker's bridge.
sleep 2
ips=$(hostname -I 2>/dev/null | tr ' ' '\n' | grep -E '^[0-9]+\.' | grep -vE '^(127\.|172\.17\.)')
echo
echo "=================================================================="
echo " rover1 web page - open on a phone or PC on the same network:"
for ip in $ips; do
  echo "   http://$ip:$WEB_PORT/"
done
echo "   http://$(hostname).local:$WEB_PORT/"
echo " Ctrl+C here stops the rover and the page."
echo "=================================================================="
echo

# Exit (and stop the other one) if either launch ends on its own.
wait -n
