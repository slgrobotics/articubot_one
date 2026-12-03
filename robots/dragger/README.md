# Dragger configuration

## Contents

- [Hardware settings](#hardware-settings)
- [Related settings](#related-settings)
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
> settings are read during initialization; restart the hardware stack to apply changes.

## Related settings

- Wheel joint names, `main_battery`, and the unused nominal `loop_rate` remain in Xacro.
- Wheel geometry and the actual controller-manager update rate remain in `config/controllers.yaml`.
- Battery broadcaster metadata also lives in `config/controllers.yaml`. Keep its
  design capacity and chemistry consistent with `hardware.yaml`; its estimated
  full capacity is currently 90% of design capacity.
- Simulation battery properties remain in `description/robot.urdf.xacro`.

> The existing sonar no-return workaround remains in `description/ros2_control.xacro`
> and is disabled by default. This extraction does not enable it.

## GPS patrol with an empty map

Dragger can patrol outdoor waypoints saved as latitude and longitude. In Test
Patrol World, Map Server supplies an empty 600 × 600 cell map at 0.25 m per cell,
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

The [simulation profile](config/patrol_sim.yaml) sets the startup parameter
`ignore_local_xy: true`. Every patrol stop in the
[behavior tree](behavior_trees/dragger_test_world_patrol_bt.xml) must then
provide `latitude` and `longitude` in decimal degrees. Saved `x` and `y`
are optional in this mode. At each stop attempt, Patrol Commander calls
`/fromLL` and sends the returned position in the `map` frame to Nav2. If the
GPS coordinates are missing or conversion fails, it reports the stop and
sends no navigation goal for that attempt.

The parameter defaults to `false`, which uses the saved map-frame `x` and
`y`. Stop yaw is still specified in map-frame radians. Explicit map-frame
goals and docking poses continue to use their configured map coordinates.

### View the stops in RViz

Dragger's [RViz configuration](../../config/main.rviz) includes a **Patrol
Stops** display. To add it to an existing RViz session, use the `map` fixed
frame and a **MarkerArray** display on `/patrol/stop_markers` with **Reliable**
reliability and **Transient Local** durability. The markers use the same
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
(port 8088), and stationary active surveys 40 seconds after bringup, on real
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
is still required. Missing/stale GPS does not stop passive V2 collection.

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
