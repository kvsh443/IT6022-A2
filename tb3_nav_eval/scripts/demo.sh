#!/usr/bin/env bash
set -e

WORLD=cluttered
STRATEGY=gap
PATROL=true
EXTRA=()
while [ $# -gt 0 ]; do
  case "$1" in
    --world) WORLD=$2; shift 2 ;;
    --strategy) STRATEGY=$2; shift 2 ;;
    --patrol) PATROL=$2; shift 2 ;;
    *) EXTRA+=("$1"); shift ;;
  esac
done

ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
WS=${WS:-/ws}
export TURTLEBOT3_MODEL=${TURTLEBOT3_MODEL:-burger}

if [ ! -f /opt/ros/jazzy/setup.bash ]; then
  echo "ROS 2 Jazzy is not installed in /opt/ros/jazzy"
  exit 1
fi
if ! mkdir -p "$WS/src" "$WS/results" 2>/dev/null; then
  echo "Cannot write to $WS. Run: sudo mkdir -p $WS && sudo chown -R \$USER:\$USER $WS"
  exit 1
fi

source /opt/ros/jazzy/setup.bash

if [ "$(realpath "$ROOT/tb3_nav_eval")" != "$(realpath -m "$WS/src/tb3_nav_eval")" ]; then
  rsync -a --delete --exclude __pycache__ "$ROOT/tb3_nav_eval/" "$WS/src/tb3_nav_eval/"
fi

cd "$WS"
colcon build --packages-select tb3_nav_eval
source "$WS/install/setup.bash"

pkill -9 -f "[g]z sim" || true
pkill -9 -f "[g]oal_navigator" || true
pkill -9 -f "[m]etrics_logger" || true
pkill -9 -f "[p]arameter_bridge" || true
sleep 1

exec ros2 launch tb3_nav_eval navigate.launch.py \
  world:="$WORLD" strategy:="$STRATEGY" gui:=true patrol:="$PATROL" \
  exit_on_finish:=false timeout:=3600 results_dir:="$WS/results/demo" "${EXTRA[@]}"
