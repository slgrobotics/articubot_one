Back to [Main Project Home](https://github.com/slgrobotics/articubot_one/wiki)

-----------------------

# SLAM Toolbox Scan Relay

**Contents:**

- [What is this feature for?](#what-is-this-feature-for)
- [Run and verify](#run-and-verify)
- [Range settings](#range-settings)

-------------

## What is this feature for?

> A lidar beam can travel across an open area without hitting anything. SLAM Toolbox usually skips those readings,
> leaving parts of the floor marked as unknown. This relay gives SLAM Toolbox a way to trace the clear part of those beams.

When a LiDAR beam detects no obstacle within its measuring range, the driver or simulator can report positive infinity (`.inf`) on `/scan`.
That reading provides evidence of open space along the beam within the sensor's usable range.
SLAM Toolbox skips infinite readings when building `/map`, so cells seen only by those beams can remain unknown.
- [SLAM Toolbox ray tracing](https://github.com/SteveMacenski/slam_toolbox/blob/ros2/lib/karto_sdk/include/karto_sdk/Karto.h#L5787-L5817)

Nav2's global planner uses the global costmap, whose static layer gets its occupancy data from `/map`.
Nav2's obstacle and voxel layers can also use `/scan` directly for clearing when `inf_is_valid` is enabled.
Whether the planner can cross unknown cells depends on its configuration.
Seggy enables `allow_unknown`.
- [Nav2 obstacle layer](https://ros-navigation.github.io/mkdocs.nav2.org/lyrical/configuration_and_development/configuration_guide/core_servers/costmap_2d/costmap_plugins/obstacle/)
- [Seggy Nav2 settings](https://github.com/slgrobotics/articubot_one/blob/lyrical/robots/seggy/config/nav2_params.yaml)

Frontier exploration is particularly sensitive to those unknown cells because it picks goal candidates along the boundary
between known free space and unknown space. If the map leaves open areas unknown, the explorer can miss usable goals.
The scan relay gives SLAM Toolbox finite readings it can trace as free space up to the configured mapping range.
For example, Seggy can fill in an unknown patch beside it when its LiDAR points out into the open test world.

## Run and verify

The Articubot One SLAM Toolbox launcher passes the robot YAML to `outdoors_loc_nav` via `slam_params_file`. That package owns the relay and starts it alongside SLAM Toolbox on hardware and in simulation. From a sourced workspace with Seggy’s sensors and odometry already running, launch the localizer with:

```bash
ros2 launch articubot_one slam_toolbox_loc.launch.py robot_model:=seggy use_sim_time:=true
```

Use `use_sim_time:=false` on hardware. This command is for a standalone localizer. The normal robot bring-up already includes the wrapper when `localizer_type:=slam_toolbox` is selected.

Seggy’s YAML configures the relay to read `/scan` and publish `scan_slam` for SLAM Toolbox. Dragger passes a shared YAML with a `scan_relay` section that explicitly sets `input_topic: scan` and `output_topic: scan_relay`. Nav2 and other subscribers can continue to use the original scan. Verify the root-namespace topics with:

```bash
ros2 param get /slam_toolbox scan_topic
ros2 topic info /scan_slam -v
```

Expect the parameter to read `scan_slam` and the relay and SLAM Toolbox to appear as publisher and subscriber. Prefix the node and topic with the robot namespace if one was selected.

## Range settings

The relay takes `mapping_range_m` from the same `max_laser_range` value that the shared launcher passes to SLAM Toolbox. On Seggy, the relay encodes positive infinity as 11.91 m and SLAM Toolbox traces that ray up to 11.9 m. The extra centimetre keeps synthetic endpoints out of scan matching and prevents them from becoming occupied cells. The relay preserves finite returns, negative infinity, NaN, scan limits, frame, and timestamp. Its startup log reports the resolved topics and applied ranges.

Keep `max_laser_range + 0.01` below the lidar’s advertised `range_max`. If the configured range does not fit a scan’s limits, the relay warns and forwards that scan as received. The filtered rays can fill gaps inside the grid, whose outer bounds still depend on the robot’s scan poses and real returns. Check the mapping threshold in the robot’s SLAM configuration before tuning it. [Seggy SLAM settings](https://github.com/slgrobotics/articubot_one/blob/lyrical/robots/seggy/config/slam_toolbox_params.yaml) · [Shared SLAM launch](https://github.com/slgrobotics/outdoors_loc_nav/blob/lyrical/outdoors_loc_nav/launch/slam.launch.py)

-----------------------

Back to [Main Project Home](https://github.com/slgrobotics/articubot_one/wiki)
