#!/bin/bash

#
# Open the Articubot One RViz display with joystick support.
#
# Run from ~/robot_ws with the ROS underlay sourced. The script builds the
# workspace, sources its overlay, and launches using wall time.
#
#   cd ~/robot_ws && bash src/articubot_one/scripts/helpers/rviz.sh
#
# Expect RViz to open with the main display configuration.
#

colcon build

source ~/robot_ws/install/setup.bash

ros2 launch articubot_one launch_rviz.launch.py use_sim_time:=false  # also runs joystick node

