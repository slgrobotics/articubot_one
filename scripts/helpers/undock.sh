#!/bin/bash

#
# Send an undocking goal to the active Nav2 docking server.
#
# Run from ~/robot_ws with the ROS underlay sourced and a docked robot in
# simulation or on hardware. The script builds the workspace, sources its
# overlay, and requests undocking with lidar_dock and a 60-second timeout.
#
#   cd ~/robot_ws && bash src/articubot_one/scripts/helpers/undock.sh
#
# Watch the action feedback and result for successful undocking.
#

colcon build

source ~/robot_ws/install/setup.bash

# Sim or Real robot:
ros2 action send_goal /undock_robot nav2_msgs/action/UndockRobot "{dock_type: lidar_dock, max_undocking_time: 60.0}" --feedback


