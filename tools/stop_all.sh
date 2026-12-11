#!/bin/bash
# Stops every leftover Webots / ROS simulation process, then clears ROS's cached graph.
for p in "ros2 launch" "ros2 service call" "ros2_supervisor" "webots_ros2_driver" "webots-controller" "webots-bin" "usr/local/webots" "controller_manager" "robot_state_publisher"; do
  pkill -9 -f "$p" 2>/dev/null
done
sleep 2
ros2 daemon stop >/dev/null 2>&1
ros2 daemon start >/dev/null 2>&1
echo "--- still running (should be empty):"
pgrep -fa "webots|ros2_supervisor|ros2 service call" | cut -c1-100
echo "--- ROS nodes (should be empty):"
ros2 node list 2>/dev/null
