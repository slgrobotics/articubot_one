#!/bin/bash

#
# Start Seggy's three-point office patrol.
#
# The script sources ~/robot_ws/install/setup.bash and starts patrol_commander
# with Seggy's office behavior tree. Build the workspace first and bring up
# Seggy's navigation stack with the matching office map.
#
#   cd ~/robot_ws && bash src/articubot_one/scripts/helpers/patrol.sh
#
# Expect the commander to run the patrol defined in the behavior tree.
#

# Seggy office 3-points patrol:

source ~/robot_ws/install/setup.bash

set -x

ros2 run turtlebot3_autonomous_patrol patrol_commander --ros-args -p bt_xml_path:=$HOME/robot_ws/src/articubot_one/robots/seggy/behavior_trees/seggy_office_patrol_bt.xml

set +x

