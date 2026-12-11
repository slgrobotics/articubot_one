Back to [Main Project Home](https://github.com/slgrobotics/articubot_one/wiki)

-----------------------

# SLAM Toolbox Scan Relay

**Contents:**

- [What is this feature for?](#what-is-this-feature-for)
- [Run and verify](#run-and-verify)
- [Range settings](#range-settings)

-------------

## What is this feature for?

> A LiDAR beam can cross open ground without hitting anything.
> SLAM Toolbox skips these readings, which can leave open floor marked as unknown.
> The scan relay lets SLAM Toolbox trace the clear part of those beams.

When a beam finds no obstacle within range, the LiDAR driver or simulator can report positive infinity (`.inf`) on `/scan`.
That reading is evidence of free space along the beam within the sensor's usable range.
SLAM Toolbox skips infinite readings when it builds `/map`, so cells seen only by those beams can stay unknown.

- [SLAM Toolbox ray tracing](https://github.com/SteveMacenski/slam_toolbox/blob/ros2/lib/karto_sdk/include/karto_sdk/Karto.h#L5787-L5817)

Nav2's global planner uses the global costmap.
The static layer of that costmap gets free, occupied, and unknown cells from `/map`.
Nav2's obstacle and voxel layers can also use `/scan` directly to clear cells along beams with no return when `inf_is_valid` is on.
Whether the planner can cross unknown cells depends on its settings.
Seggy enables `allow_unknown`.

- [Nav2 obstacle layer](https://ros-navigation.github.io/mkdocs.nav2.org/lyrical/configuration_and_development/configuration_guide/core_servers/costmap_2d/costmap_plugins/obstacle/)
- [Seggy Nav2 settings](https://github.com/slgrobotics/articubot_one/blob/lyrical/robots/seggy/config/nav2_params.yaml)

A frontier is the edge between known free space and unknown space.
A frontier explorer picks possible goals along that edge.
If the map leaves open ground unknown, the explorer can miss goals it could reach.
The relay sends finite readings so SLAM Toolbox can trace free space up to the set mapping range.
For example, when Seggy's LiDAR points into the open test world, the relay can help fill an unknown patch beside the robot.

## Run and verify

The Articubot One SLAM Toolbox launch file passes the robot YAML to `outdoors_loc_nav` via `slam_params_file`. That package starts the relay and SLAM Toolbox on hardware and in simulation.
Normal robot bring-up already calls this launch file when you choose `localizer_type:=slam_toolbox`.

To run the localizer on its own, first start Seggy's sensors and odometry.
Source your workspace and run the command below.
On hardware, use `use_sim_time:=false`.

```bash
ros2 launch articubot_one slam_toolbox_loc.launch.py robot_model:=seggy use_sim_time:=true
```

Seggy’s SLAM YAML sets the relay input to `scan` and its output to `scan_relay`.
SLAM Toolbox reads `scan_relay` in the localizer’s namespace.
Nav2 and other subscribers can still use the original scan.

Use these commands to check the setup in the root namespace.
If you chose a robot namespace, add it before the node and topic names.

```bash
ros2 param get /slam_toolbox scan_topic
ros2 topic info /scan_relay -v
```

The first command should show `scan_relay`.
The second should list the relay as a publisher and SLAM Toolbox as a subscriber.

## Range settings

The launch file sets the relay's `mapping_range_m` from the same `max_laser_range` value it passes to SLAM Toolbox.
On Seggy, the relay sends 11.91 m in place of positive infinity.
SLAM Toolbox traces the beam out to 11.9 m.
The extra centimetre keeps the new endpoint out of scan matching and keeps the map from marking it as occupied.

The relay keeps finite readings, negative infinity, and NaN as they came in.
It also keeps the scan limits, frame, and timestamp.
At startup, its log shows the topic names and the ranges it uses.

Keep `max_laser_range + 0.01` below `range_max`, the upper limit reported by the LiDAR.
If the new value falls outside the scan's limits, the relay logs a warning and forwards the original scan.
The updated rays can fill gaps inside the map.
The map's outer bounds still depend on the robot's pose when each scan was taken and what the beams hit.
Check `max_laser_range` in the robot's SLAM settings before you change the mapping range.

- [Seggy SLAM settings](https://github.com/slgrobotics/articubot_one/blob/lyrical/robots/seggy/config/slam_toolbox_params.yaml)
- [Shared SLAM launch](https://github.com/slgrobotics/outdoors_loc_nav/blob/lyrical/outdoors_loc_nav/launch/slam.launch.py)

-----------------------

Back to [Main Project Home](https://github.com/slgrobotics/articubot_one/wiki)
