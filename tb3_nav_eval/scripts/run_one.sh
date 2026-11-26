#!/usr/bin/env bash
source /opt/ros/jazzy/setup.bash
source /ws/install/setup.bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-42}
export GZ_PARTITION=${GZ_PARTITION:-batch}
pkill -9 -f "[g]z sim" ; pkill -9 -f "[g]oal_navigator" ; pkill -9 -f "[m]etrics_logger" ; pkill -9 -f "[p]arameter_bridge"
sleep 2
timeout ${RUN_LIMIT:-1500} ros2 launch tb3_nav_eval navigate.launch.py "$@" 2>&1 | grep -E "RESULT|ERROR" | grep -v "failed to terminate\|process has died\|exit code -15"
pkill -9 -f "[g]z sim"
sleep 1
