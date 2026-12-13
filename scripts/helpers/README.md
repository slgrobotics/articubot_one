# Helper scripts

These Bash shortcuts build, launch, or operate Articubot One tools on a
simulated or physical robot. Run them from the checkout in your ROS workspace.

## Run a helper

Source ROS 2 Lyrical and work from the workspace root. For example, to start
Seggy in simulation, run:

```bash
source /opt/ros/lyrical/setup.bash
cd ~/robot_ws
bash src/articubot_one/scripts/helpers/sim.sh
```

Substitute the helper name from the table below. Each helper has a header
with its prerequisites, invocation, and expected result. The helpers that
run `colcon build` build the workspace before loading its overlay.
`patrol.sh` and `vizanti.sh` use the existing overlay.

## Available helpers

| Script | What it does |
| --- | --- |
| `clean.sh` | Recursively deletes `build/`, `install/`, and `log/` from the current directory. Run it from the workspace you intend to clean. |
| `sim.sh` | Builds the workspace and starts Seggy in simulation. Includes commented launch examples for other setups. |
| `rviz.sh` | Builds the workspace and launches the Articubot One RViz configuration and joystick support with wall time. |
| `patrol.sh` | Starts Seggy's three-point office patrol using its office behavior tree. Requires the navigation stack and the matching office map. |
| `dock.sh` | Sends a docking goal for the physical Seggy's `real_v_bay` dock and requests navigation to the staging pose. |
| `undock.sh` | Sends an undocking goal using `lidar_dock` with a 60-second timeout. Works with a matching Nav2 docking server in simulation or on hardware. |
| `vizanti.sh` | Launches the installed `vizanti_server` package. |
| `web_viewer_run.sh` | Builds the workspace and launches the `wifi_logger_visualizer` web viewer in analysis mode. |

The patrol, dock, and undock helpers can command robot motion. Run them in the
ROS environment for the intended robot. The dock and undock commands stream
action feedback and report the final result.

This is how I run my robots from the ~/launch directory - see: 
- [Run the robot on-board Raspberry 5](https://github.com/slgrobotics/robots_bringup/tree/main/Docs/Dragger#run-the-robot-on-board-raspberry-5-8gb)
- [launch/bootup_launch.sh](https://github.com/slgrobotics/articubot_one/blob/lyrical/launch/bootup_launch.sh)
