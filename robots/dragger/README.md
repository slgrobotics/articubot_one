# Dragger configuration

## Contents

- [Hardware settings](#hardware-settings)
- [Related settings](#related-settings)
- [Dragger using an empty map outdoors](#dragger-using-an-empty-map-outdoors)
- [GPS patrol with an empty map](#gps-patrol-with-an-empty-map)

----------------------------------------

## Hardware settings

`config/hardware.yaml` contains the serial connection, encoder calibration,
motor conversion factor, and battery settings for the Arduino driver.
The real-hardware branch of `description/ros2_control.xacro` loads this file.
Simulation does not load it.

The packaged file is used by default:

```bash
ros2 launch articubot_one dragger.launch.py
```

To use a machine-specific copy:

```bash
ros2 launch articubot_one dragger.launch.py \
  hardware_config:=/absolute/path/to/dragger_hardware.yaml
```

The same override is available when expanding the robot description directly:

```bash
xacro robots/dragger/description/robot.urdf.xacro sim_mode:=false \
  hardware_config:=/absolute/path/to/dragger_hardware.yaml
```

> Rebuild and source the workspace after adding the packaged YAML. Hardware
> settings are read during initialization. Restart the hardware stack to apply changes.

## Related settings

- Wheel joint names, `main_battery`, and the unused nominal `loop_rate` remain in Xacro.
- Wheel geometry and the actual controller-manager update rate remain in `config/controllers.yaml`.
- Battery broadcaster metadata also lives in `config/controllers.yaml`. Keep its
  design capacity and chemistry consistent with `hardware.yaml`; its estimated
  full capacity is currently 90% of design capacity.
- Simulation battery properties remain in `description/robot.urdf.xacro`.

> The existing sonar no-return workaround remains in `description/ros2_control.xacro`
> and is disabled by default. This extraction does not enable it.

## Dragger Using an Empty Map Outdoors

Dragger is able to patrol outdoors using latitude and longitude waypoints while building a fresh occupancy map for navigation and obstacle avoidance as it runs.

With standard GPS accuracy of roughly 2 meters, Dragger’s reported position can be offset enough to make alignment with a prebuilt map unreliable.

Dragger uses **a static 150 × 150 m empty map with GPS-based localization**. Nav2 adds LiDAR obstacles to its costmaps. The launch selects `map_server` for this setup.

Any node can convert latitude and longitude to *local* map coordinates using `/fromLL` (a service provided by `navsat_transform_node`).

## Dragger configuration

- The launch leaves `localizer_type` and `map` at their declared defaults. `localizer_type` resolves to `map_server`, which loads the empty raster when no map path is supplied.
The raster is entirely free space, with 600 × 600 cells at 0.25 m per cell and an origin of `(-75, -75)`.
[Dragger launch](https://github.com/slgrobotics/articubot_one/blob/lyrical/robots/dragger/launch/dragger.launch.py#L359) · [Map Server launch](https://github.com/slgrobotics/outdoors_loc_nav/blob/lyrical/outdoors_loc_nav/launch/map_server.launch.py#L45)
- Nav2’s global costmap combines the static map with a LiDAR obstacle layer and inflation. The planner has `allow_unknown=true`.
The empty raster gives it a fixed planning extent. [Dragger Nav2 config](https://github.com/slgrobotics/articubot_one/blob/lyrical/robots/dragger/config/nav2_params.yaml#L313)
- With `localizer_type:=slam_toolbox`, Dragger passes its shared `config/slam_toolbox_params.yaml` to `outdoors_loc_nav` via `slam_params_file`. The package starts the scan relay and SLAM Toolbox. The relay reads `scan`, publishes `scan_relay`, and takes its range from SLAM Toolbox’s `max_laser_range`. SLAM Toolbox builds the map and the GPS EKF supplies `map → odom`.
[Dragger SLAM parameters](config/slam_toolbox_params.yaml) · [Outdoor SLAM launch](https://github.com/slgrobotics/outdoors_loc_nav/blob/lyrical/outdoors_loc_nav/launch/slam.launch.py)

### How navigation works

Dragger starts with a **600 × 600-pixel empty map covering 150 × 150 meters**.
The empty map gives Nav2 a free area in which it can plan.
If that same area were marked unknown, Nav2 in this setup would decline to plan routes through it.

## GPS patrol with an empty map

Dragger can patrol outdoor waypoints saved as latitude and longitude. In Test
Patrol World, Map Server supplies an empty 600 × 600-cell map at 0.25 m per cell,
covering 150 × 150 m. The GPS/EKF stack provides localization. Nav2 adds live
LiDAR obstacles to its costmaps for route planning and obstacle avoidance.

### Run in Test Patrol World

From `~/robot_ws`, rebuild both packages so the installed workspace has the new
Patrol Commander executable and RViz configuration.

```bash
colcon build --packages-select turtlebot3_autonomous_patrol articubot_one
source install/setup.bash

ros2 launch articubot_one dragger.launch.py \
  use_sim_time:=true enable_docking:=true wifi_version:=off \
  robot_world:=test_patrol_world \
  docking_catalogue:="$HOME/robot_ws/src/articubot_one/robots/dragger/config/docking_test_world_sim.yaml"
```

Once the simulation and Nav2 are up, start Patrol Commander in a second terminal
from `~/robot_ws`.

```bash
source install/setup.bash
ros2 run turtlebot3_autonomous_patrol patrol_commander --ros-args \
  --params-file src/articubot_one/robots/dragger/config/patrol_sim.yaml
```

The [simulation profile](https://github.com/slgrobotics/articubot_one/blob/lyrical/robots/dragger/config/patrol_sim.yaml) sets the startup parameter
`coordinate_mode: "gps"`. Every patrol stop in the
[behavior tree](https://github.com/slgrobotics/articubot_one/blob/lyrical/robots/dragger/behavior_trees/dragger_test_world_patrol_bt.xml) must then
provide `latitude` and `longitude` in decimal degrees. Saved
`x_map_frame_m` and `y_map_frame_m` are optional in this mode. At each stop attempt, Patrol Commander calls
`/fromLL` and sends the returned position in the `map` frame to Nav2. If
conversion is unavailable, PACOM waits at the current stop, retries, and logs
periodic warnings until the GPS goal can be resolved. Missing or invalid GPS
inputs are reported as a stop failure.

The parameter defaults to `"xy"`, which uses the saved `x_map_frame_m`
and `y_map_frame_m`. Each test stop defines both `yaw_map_frame_deg`
(counterclockwise from map +X) and `yaw_true_north_deg` (clockwise from true
north). GPS mode uses the true-north heading, and XY mode uses the map-frame
heading. Explicit map-frame goals use their configured map coordinates.

The Test Patrol World dock catalogue uses its own `coordinate_mode: "gps"`.
Navigation waits for `/fromLL` at startup, then projects each bay’s final
position and true-north heading into `map`. Nav2 derives staging from the
configured approach offset, and PACOM uses the same staging poses. Install
`python3-geographiclib` in the ROS Python environment for GPS docking.

### View the stops in RViz

Dragger's [RViz configuration](https://github.com/slgrobotics/articubot_one/blob/lyrical/config/main.rviz) includes a **Patrol
Stops** display. To add it to an existing RViz session, set the fixed frame to
`map` and add a **MarkerArray** display on `/patrol/stop_markers` with
**Reliable** reliability and **Transient Local** durability. The markers use the same
coordinate conversion as navigation. The commander waits five seconds after
each complete marker sweep before starting the next one. A marker refresh
does not change a goal already sent to Nav2.

### Compare coordinates after a restart

The computed XY depends on the current localization datum and map alignment.
In one live patrol sample, the four computed positions stayed identical across
10 marker updates over 44 seconds, while their distances from the saved XY
ranged from 1.81 m to 6.12 m. Stop 1's computed position matched before and
after a Patrol Commander restart in the same simulator. A separate simulator
run placed that same point 1.31 m away in map coordinates. Use the markers to
inspect the computed route after restarting the simulator or localization.


## Wi-Fi monitoring: V1 and V2

Dragger starts V2 Wi-Fi monitoring, visualization, overlay, browser viewer
(port 8088), and stationary active surveys 40 seconds after bringup on real
hardware only. This mirrors Seggy's V2 setup, with GPS enabled for Dragger.
Use the matching V1 or V2 build of `wifi_logger_visualizer`; the selection does
not install or switch the package itself.

```bash
ros2 launch articubot_one dragger.launch.py wifi_version:=v2
ros2 launch articubot_one dragger.launch.py wifi_version:=v1
ros2 launch articubot_one dragger.launch.py wifi_version:=off
```

V1 uses `config/wifi_survey_config.yaml` and `wifi_data.db`. V2 uses
`config/wifi_survey_v2_config.yaml` and `wifi_data_v2.db` (paths relative to the
launch directory). Set `wifi_interface` to Dragger's connected radio if more
than one wireless adapter is present. GPS collection defaults to enabled on
`/gps/filtered`, remapped into the robot namespace. A fresh map-to-base_link TF
is still required. Missing or stale GPS data does not stop passive V2 collection.

V2 defaults to `outdoors_loc_nav/assets/maps/empty_map.yaml`: 600 x 600 cells,
0.25 m resolution, centered at (-75, -75), covering 150 x 150 m. In map_server
or AMCL mode, an explicit navigation `map` raster is also used for Wi-Fi.
Alternatively, select the captured YAML/PGM background independently:

```bash
ros2 launch articubot_one dragger.launch.py \
  wifi_map_yaml_path:=/home/ros/launch/backyard.yaml wifi_active_survey:=false
```

When using SLAM Toolbox or Cartographer, pass a saved raster YAML/PGM through
`wifi_map_yaml_path`; a serialized SLAM posegraph is not a Wi-Fi background.
Without this override those modes use the empty map. V2 stores the background
snapshot; it does not follow a live SLAM map. Keep the GPS localization datum
and map orientation consistent between runs to reuse a coverage map reliably.

Active surveys require an iperf3 server at the configured `target_host` and
create network traffic; disable with `wifi_active_survey:=false` for passive
monitoring only. Namespaced multi-robot deployments on one host must configure
separate database paths and browser ports.
