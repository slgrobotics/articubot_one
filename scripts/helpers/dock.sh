#!/bin/bash

#
# Send Seggy to the physical real_v_bay dock.
#
# Run from ~/robot_ws with the ROS underlay sourced and Seggy's Nav2 docking
# server running. The script builds the workspace, sources its overlay, and
# requests navigation to the staging pose followed by docking.
#
#   cd ~/robot_ws && bash src/articubot_one/scripts/helpers/dock.sh
#
# Watch the action feedback and result for successful docking.
#

colcon build

source ~/robot_ws/install/setup.bash

# Seggy Sim:
#ros2 action send_goal /dock_robot nav2_msgs/action/DockRobot "{use_dock_id: true, dock_id: sim_v_bay, navigate_to_staging_pose: true}" --feedback

# Seggy robot:
ros2 action send_goal /dock_robot nav2_msgs/action/DockRobot "{use_dock_id: true, dock_id: real_v_bay, navigate_to_staging_pose: true}" --feedback


