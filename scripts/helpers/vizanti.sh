#!/bin/bash

#
# Start the Vizanti server from the installed workspace.
#
# Build or install vizanti_server in the sourced ROS environment first. This
# script sources ~/robot_ws/install/setup.bash and starts the server launch.
#
#   cd ~/robot_ws && bash src/articubot_one/scripts/helpers/vizanti.sh
#
# Expect the Vizanti web interface to become available when the server starts.
#

#colcon build

source ~/robot_ws/install/setup.bash

ros2 launch vizanti_server vizanti_server.launch.py

