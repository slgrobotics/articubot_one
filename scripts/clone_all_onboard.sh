#!/usr/bin/env bash

#
# Clone all repositories needed for articubot_one workspace on robot's Raspberry Pi.
#
# put this script in the source root of your workspace (~/robot_ws/src)
# and run it to update all git repositories in the sub-directories:
#
#     mkdir -p ~/robot_ws/src
#     cd ~/robot_ws/src
#     wget https://raw.githubusercontent.com/slgrobotics/articubot_one/lyrical/scripts/clone_all_onboard.sh
#     wget https://raw.githubusercontent.com/slgrobotics/articubot_one/lyrical/scripts/pull_all_repos.sh
#     wget https://raw.githubusercontent.com/slgrobotics/articubot_one/lyrical/scripts/show_branches.sh
#     chmod +x *.sh
#     ./clone_all_onboard.sh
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

git clone https://github.com/slgrobotics/diffdrive_arduino.git -b lyrical_no_serial

# Roomba USB-to-serial driver components:
#git clone https://github.com/slgrobotics/create_robot.git -b lyrical
#git clone https://github.com/slgrobotics/libcreate.git -b lyrical

# Sensors - choose what you actually have on the robot:
git clone https://github.com/slgrobotics/ldlidar_sl_ros2.git
#git clone https://github.com/slgrobotics/xv_11_driver.git -b lyrical
#git clone https://github.com/slgrobotics/depthai_rospi.git -b lyrical # OAK-D for Raspberry Pi
#git clone https://github.com/slgrobotics/huskylens2_ros2.git
#git clone https://github.com/slgrobotics/camera_publisher.git    # Arducam or FPV-USB receiver
#git clone https://github.com/slgrobotics/face_gesture_sensor.git
git clone https://github.com/slgrobotics/bno08x_ros2_driver.git  # best IMU choice
#git clone https://github.com/slgrobotics/bno055.git
#git clone https://github.com/slgrobotics/mpu9250.git
#git clone https://github.com/slgrobotics/ros2_icm20948.git


# Important:
# After cloning all repositories, run the following commands to install dependencies and build the workspace:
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
#
# this is how I run my robots from the ~/launch directory: see [launch/bootup_launch.sh](https://github.com/slgrobotics/articubot_one/blob/lyrical/launch/bootup_launch.sh)

set +x
