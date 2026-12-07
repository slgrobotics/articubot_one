Back to [Main Project Home](https://github.com/slgrobotics/articubot_one/wiki)

-----------------------

# SLAM Toolbox Scan Relay

**Contents:**

- [What is this feature for?](#what-is-this-feature-for)
- [Run and verify](#run-and-verify)
- [Range settings](#range-settings)

-------------

## What is this feature for?

A lidar beam can travel across an open area without hitting anything. SLAM Toolbox usually skips those readings, leaving parts of the floor marked as unknown. This relay gives SLAM Toolbox a way to trace the clear part of those beams. For example, Seggy can fill in an unknown patch beside it when its lidar points out into the open test world.

## Run and verify

The Articubot One SLAM Toolbox launcher starts the relay automatically for each robot, on hardware and in simulation. From a sourced workspace with Seggy’s sensors and odometry already running, launch the localizer with:

```bash
ros2 launch articubot_one slam_toolbox_loc.launch.py robot_model:=seggy use_sim_time:=true
```

Use `use_sim_time:=false` on hardware. This command is for a standalone localizer. The normal robot bring-up already includes the wrapper when `localizer_type:=slam_toolbox` is selected.

The relay reads the original `scan_topic` from the robot’s SLAM YAML. The wrapper sets SLAM Toolbox’s effective `scan_topic` to `scan_slam` in the localizer namespace. Nav2 and other subscribers can continue to use the original scan. Verify the root-namespace topics with:

```bash
ros2 param get /slam_toolbox scan_topic
ros2 topic info /scan_slam -v
```

Expect the parameter to read `scan_slam` and the relay and SLAM Toolbox to appear as publisher and subscriber. Prefix the node and topic with the robot namespace if one was selected.

## Range settings

The relay takes `mapping_range_m` from the same `max_laser_range` value that the wrapper passes to SLAM Toolbox. On Seggy, the relay encodes positive infinity as 11.91 m and SLAM Toolbox traces that ray up to 11.9 m. The extra centimetre keeps synthetic endpoints out of scan matching and prevents them from becoming occupied cells. The relay preserves finite returns, negative infinity, NaN, scan limits, frame, and timestamp. Its startup log reports the resolved topics and applied ranges.

Keep `max_laser_range + 0.01` below the lidar’s advertised `range_max`. If the configured range does not fit a scan’s limits, the relay warns and forwards that scan as received. The filtered rays can fill gaps inside the grid, whose outer bounds still depend on the robot’s scan poses and real returns. Check the mapping threshold in the robot’s SLAM configuration before tuning it. [Seggy SLAM settings](https://github.com/slgrobotics/articubot_one/blob/lyrical/robots/seggy/config/slam_toolbox_params.yaml) · [SLAM launch wrapper](https://github.com/slgrobotics/articubot_one/blob/lyrical/launch/localizers/slam_toolbox_loc.launch.py)

-----------------------

Back to [Main Project Home](https://github.com/slgrobotics/articubot_one/wiki)
