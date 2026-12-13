#!/bin/bash

#
# Build and launch the Wi-Fi log web viewer in analysis mode.
#
# With the ROS underlay sourced and wifi_logger_visualizer available, the
# script changes to ~/robot_ws, builds it, and sources the installed overlay.
#
#   cd ~/robot_ws && bash src/articubot_one/scripts/helpers/web_viewer_run.sh
#
# Expect the web viewer to start with analysis enabled.
#

cd ~/robot_ws
colcon build
source ~/robot_ws/install/setup.bash

ros2 launch wifi_logger_visualizer web_viewer.launch.py analysis:=true


