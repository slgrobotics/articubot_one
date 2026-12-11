Back to [Main Project Home](https://github.com/slgrobotics/articubot_one/wiki)

-----------------------

# SLAM Toolbox Scan Relay

**Contents:**

- [What is this feature for?](#what-is-this-feature-for)
- [Run and verify](#run-and-verify)
- [Range settings](#range-settings)

-------------

## What is this feature for?

A robot uses LiDAR to send out beams of light. When a beam hits a wall or a box, the sensor can tell how far away it is. If the beam makes it all the way across an open area without a hit, the sensor can report `.inf` on `/scan`. This means the beam found no obstacle within range.

SLAM Toolbox skips those readings when it builds the map (`/map`). That can leave open floor marked as unknown. The scan relay gives those beams a distance that SLAM Toolbox can use. For example, it helps Seggy map open floor beside it in the test world. [SLAM Toolbox ray tracing](https://github.com/SteveMacenski/slam_toolbox/blob/ros2/lib/karto_sdk/include/karto_sdk/Karto.h#L5787-L5817)

A frontier is the edge between open space on the map and space the robot has yet to map. A frontier explorer picks spots on the open side of that edge. If open floor stays marked as unknown, the robot can miss places it could explore next.

Nav2 plans routes using a costmap, a grid that shows where the robot can drive. The static layer of this grid gets its data from `/map`. The obstacle and voxel layers can also use `/scan` to clear cells along beams that report `.inf` when `inf_is_valid` is on. Seggy has `allow_unknown` on, so its planner can use unknown cells when the costmap allows it. [Nav2 obstacle layer](https://ros-navigation.github.io/mkdocs.nav2.org/lyrical/configuration_and_development/configuration_guide/core_servers/costmap_2d/costmap_plugins/obstacle/) · [Seggy Nav2 settings](https://github.com/slgrobotics/articubot_one/blob/lyrical/robots/seggy/config/nav2_params.yaml)

## Run and verify

When you choose `localizer_type:=slam_toolbox`, the robot passes its SLAM settings to `outdoors_loc_nav` via `slam_params_file`. That package starts the relay and SLAM Toolbox on real robots and in simulation.

To start just the localizer in Seggy's simulation, open a terminal where you have sourced your ROS workspace. Make sure Seggy's sensors and odometry are running. Odometry tells the robot how it has moved. Then run this command.

```bash
ros2 launch articubot_one slam_toolbox_loc.launch.py robot_model:=seggy use_sim_time:=true
```

Set `use_sim_time:=false` on a real robot.

Seggy’s SLAM YAML tells the relay to read `scan` and publish to `scan_relay`. SLAM Toolbox reads `scan_relay`. Nav2 and other tools can keep using the original scan.

Run these commands to check the relay.

```bash
ros2 param get /slam_toolbox scan_topic
ros2 topic info /scan_relay -v
```

The first command should show `scan_relay`. The second should list the relay as the publisher and SLAM Toolbox as a subscriber. If you launched with a robot namespace, add it before `/slam_toolbox` and `/scan_relay` in these commands.

## Range settings

The launch file uses the robot's `max_laser_range` for both SLAM Toolbox and the relay's `mapping_range_m`. On Seggy, the relay sends `11.91 m` in place of `.inf`. SLAM Toolbox follows that beam out to `11.9 m`. The extra centimetre keeps the end of the beam out of scan matching and keeps it from showing up as an obstacle.

The relay changes only positive infinity. It keeps all other readings, scan limits, the sensor frame, and the timestamp. When it starts, it logs the topics and ranges it uses.

Keep `max_laser_range + 0.01` below `range_max`, the upper limit set by the sensor. If the new reading would fall outside the scan's limits, the relay logs a warning and sends the scan as it came in.

The relay can fill gaps inside the map. The size of that map still depends on where the robot took its scans and what the beams hit. Check the robot's SLAM settings before you change the mapping range. [Seggy SLAM settings](https://github.com/slgrobotics/articubot_one/blob/lyrical/robots/seggy/config/slam_toolbox_params.yaml) · [Shared SLAM launch](https://github.com/slgrobotics/outdoors_loc_nav/blob/lyrical/outdoors_loc_nav/launch/slam.launch.py)

-----------------------

Back to [Main Project Home](https://github.com/slgrobotics/articubot_one/wiki)
