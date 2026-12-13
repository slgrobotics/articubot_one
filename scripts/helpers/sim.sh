#!/bin/bash

#
# Build the workspace and launch the Seggy simulation.
#
# Run from ~/robot_ws with the ROS underlay sourced and simulation
# dependencies available. The active launch starts Seggy. Other launch
# examples are commented out. After the launch exits, ps lists processes
# associated with the current terminal.
#
#   cd ~/robot_ws && bash src/articubot_one/scripts/helpers/sim.sh
#
# Expect Seggy's simulation to start and stay active until stopped.
#

colcon build
source ~/robot_ws/install/setup.bash

ros2 launch articubot_one seggy_sim.launch.py

#ros2 launch articubot_one seggy.launch.py use_sim_time:=true localizer_type:=cartographer

#ros2 launch articubot_one seggy.launch.py use_sim_time:=true localizer_type:=amcl enable_docking:=true robot_world:=four_rooms map:="$HOME/robot_ws/src/articubot_one/assets/maps/four_rooms.yaml" docking_catalogue:="$HOME/robot_ws/src/articubot_one/robots/seggy/config/docking_four_rooms_sim.yaml"

#ros2 launch articubot_one seggy_sim.launch.py map_yaml_path:="~/launch/seggy_office.yaml"

#ros2 launch articubot_one dragger.launch.py use_sim_time:=true localizer_type:=slam_toolbox wifi_version:=off robot_world:=test_patrol_world

#ros2 launch articubot_one dragger.launch.py use_sim_time:=true localizer_type:=amcl enable_docking:=true map:="$HOME/robot_ws/src/articubot_one/assets/maps/dragger_patrol_world.yaml" wifi_version:=off robot_world:=test_patrol_world docking_catalogue:="$HOME/robot_ws/src/articubot_one/robots/dragger/config/docking_test_world_sim.yaml"

#ros2 launch articubot_one dragger.launch.py use_sim_time:=true enable_docking:=true  wifi_version:=off robot_world:=test_patrol_world docking_catalogue:="$HOME/robot_ws/src/articubot_one/robots/dragger/config/docking_test_world_sim.yaml"

#ros2 launch articubot_one dragger.launch.py use_sim_time:=true enable_docking:=false  wifi_version:=off robot_world:=test_patrol_world

#ros2 launch articubot_one dragger_sim.launch.py
#ros2 launch articubot_one fido_sim.launch.py
#ros2 launch articubot_one turtle_sim.launch.py

# check if any processes are left running:
ps

