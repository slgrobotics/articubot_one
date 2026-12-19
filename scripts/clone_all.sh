#!/usr/bin/env bash

#
# Clone all repositories needed for articubot_one workspace on the Desktop workstation.
#
# put this script in the source root of your workspace (~/robot_ws/src)
# and run it to update all git repositories in the sub-directories:
#
#     mkdir -p ~/robot_ws/src
#     cd ~/robot_ws/src
#     wget https://raw.githubusercontent.com/slgrobotics/articubot_one/lyrical/scripts/clone_all.sh
#     wget https://raw.githubusercontent.com/slgrobotics/articubot_one/lyrical/scripts/pull_all_repos.sh
#     wget https://raw.githubusercontent.com/slgrobotics/articubot_one/lyrical/scripts/show_branches.sh
#     chmod +x *.sh
#     ./clone_all.sh
#

set -x

# Note: most of these repositories have "lyrical" branch set as default.
#       The sole "main" branches tested to work with ROS Lyrical.

git clone https://github.com/slgrobotics/articubot_one.git
git clone https://github.com/slgrobotics/outdoors_loc_nav.git
git clone https://github.com/slgrobotics/ros_battery_monitoring.git
git clone https://github.com/slgrobotics/rviz_attitude_plugin.git
git clone https://github.com/slgrobotics/scan_to_range.git
git clone https://github.com/slgrobotics/slg_bt_plugins.git
git clone https://github.com/slgrobotics/dock_detector.git
git clone https://github.com/slgrobotics/dock_detector_interfaces.git
git clone https://github.com/slgrobotics/dock_detector_nav2.git
git clone https://github.com/slgrobotics/frontier_exploration_ros2.git
git clone https://github.com/slgrobotics/keepout_mask_publisher.git
git clone https://github.com/slgrobotics/map_orientation_saver.git
git clone https://github.com/slgrobotics/turtlebot3-autonomous-patrol.git
git clone https://github.com/wimblerobotics/robot_operator_webpage.git

# Important:
# After cloning all repositories, run the following commands to install dependencies and build the workspace:
#
# sudo apt update
# sudo apt install python3-tk python3-pil python3-pil.imagetk python3-yaml python3-numpy python3-ruamel.yaml python3-shapely
# sudo apt install qt6-base-dev    # Ensure QT6 is installed - rviz_attitude_plugin needs it
#
# sudo rosdep init    # do it once, if you haven't done it before
# rosdep update
# cd ~/robot_ws
# rosdep install --from-paths src --ignore-src --rosdistro=${ROS_DISTRO} -r -y --skip-keys ament_python
# 
# cd ~/robot_ws
# colcon build
#
# use "scripts/show_branches.sh" and "scripts/pull_all_repos.sh" to check the status of all repositories and update them.

set +x
