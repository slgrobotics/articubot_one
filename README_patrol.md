Back to [Main Project Home](https://github.com/slgrobotics/articubot_one/wiki)

-----------------------

# Seggy's Four Rooms Patrol Experiment

> **Note:** I am using a fork of [TurtleBot3 Autonomous Patrol package](https://github.com/slgrobotics/turtlebot3-autonomous-patrol) - all credit and copyright belong to the original [author](https://github.com/OmarAds2002).

**Contents:**

- [What are we doing here?](#what-are-we-doing-here)
- [The Four Rooms world](#the-four-rooms-world)
- [Build the patrol package](#build-the-patrol-package)
- [Start Seggy with the saved map](#start-seggy-with-the-saved-map)
- [Start and monitor the patrol](#start-and-monitor-the-patrol)
  - [Restart patrol at a stop](#restart-patrol-at-a-stop)
- [Sim Patrol points](#sim-patrol-points)
- [Scripts at patrol stops](#scripts-at-patrol-stops)
  - [Speech and audio backends](#speech-and-audio-backends)
  - [How to install audio backends](#how-to-install-audio-backends)
  - [Prepare the arm for travel](#prepare-the-arm-for-travel)
- [Save a new map with orientation](#save-a-new-map-with-orientation)
- [Dock staging points](#dock-staging-points)
- [How the patrol works](#how-the-patrol-works)
- [Overnight test in sim](#overnight-test-in-sim)
- [Run the office patrol on the real robot](#run-the-office-patrol-on-the-real-robot)
  - [Office patrol stops](#office-patrol-stops)
  - [Arrival and monitoring](#arrival-and-monitoring)
- [Verification and remaining work](#verification-and-remaining-work)

-------------

## What are we doing here?

Seggy can visit the same places without someone driving it by hand. 
Give it a list of stops and it will use a map to find its way around walls and furniture. 
In the Four Rooms simulation, Seggy visits four indoor stops and two outdoor stops, then starts the route again.

<img alt="The Four Rooms world" src="https://github.com/user-attachments/assets/04be0637-5ecd-4947-826f-6fa5d206129b" />

-----------------

The [TurtleBot3 Autonomous Patrol package](https://github.com/slgrobotics/turtlebot3-autonomous-patrol) runs *patrol commander* as a separate ROS 2 process alongside Nav2.
The patrol commander decides which stop to visit next and sends navigation goals to Nav2, which handles planning and driving.
The commander also monitors battery level and can pause the route to dock, charge, and undock before resuming.
Seggy uses [dock_detector package](https://github.com/slgrobotics/dock_detector) for docking to a charger bay.

After Seggy reaches a stop, the commander can launch a custom executable configured for that stop in YAML. 
For example, one stop can tell Seggy to turn left twice, while another can run a different script.
The commander forwards progress and results to the `/bt_log` topic and can cancel the task if the battery runs low, invoking a docking/charging cycle.

That means you can add or change what Seggy does at each stop by updating the task configuration and scripts, without changing Nav2 or the patrol commander.

Patrol Commander also supports **outdoor patrol with GPS**. With `ignore_local_xy: true`, it converts each stop's latitude and longitude into the current map frame before sending the goal to Nav2. In either coordinate mode, it publishes labeled stops for RViz on `/patrol/stop_markers`. Dragger SIM demonstrates GPS patrol with an empty map and live LiDAR obstacle avoidance. 

> **Tips:**
> - For indoors (Seggy robot) see [patrol_sim.yaml](https://github.com/slgrobotics/articubot_one/blob/lyrical/robots/seggy/config/patrol_sim.yaml) and other related files in that directory for configuration examples.
> - For outdoors (Dragger) see [patrol_sim.yaml](https://github.com/slgrobotics/articubot_one/blob/lyrical/robots/dragger/config/patrol_sim.yaml), [this guide](https://github.com/slgrobotics/turtlebot3-autonomous-patrol#outdoor-patrol-with-gps-waypoints) and [Dragger SIM setup](https://github.com/slgrobotics/articubot_one/blob/lyrical/robots/dragger/README.md#gps-patrol-with-an-empty-map).

## The Four Rooms world

[Four Rooms](https://github.com/slgrobotics/articubot_one/blob/lyrical/assets/worlds/four_rooms.sdf) is a Gazebo practice site with four furnished rooms and an outdoor yard along the south and west sides. The wall colors are visual landmarks for the four compass directions. The coordinates below are in the Gazebo world frame.

| Wall | Color | Landmark |
| --- | --- | --- |
| North | Blue | Extends west along the yard to meet the arc. |
| South | Red | Doorway near `(2, -0.925)` leads into the yard. |
| West | Green | Doorway near `(-0.925, 2)` leads into the yard. |
| East | Yellow | Extends south along the yard to meet the arc. |
| Interior dividers and yard arc | Brown | Separate the rooms and mark the curved yard boundary. |

The walls are 2.5 m high, 0.15 m thick, and 50% transparent so you can see through them in Gazebo. Their collision geometry still blocks the robot. Four passages connect the rooms, two connect the building to the yard, and one sits at the midpoint of the yard arc. Each has 32 inches (0.8128 m) of clear width. The north and east walls extend to an 18 m radius quarter-circle built from 12 segments.

Each room has a table. The northwest room also has a sofa, the northeast an armchair, the southwest a bookcase flush with the interior divider, and the southeast a bed. The southeast table's edge is 5 cm from the south wall. Tabletops are 29.1 inches (0.74 m) high, with 27.6 inches (0.70 m) of clearance below. The table legs are spaced wide enough for Seggy to enter from a long side when centered.

Eight boxes, cylinders, and spheres give the camera objects to look for on the tables and floor. The northeast sphere is 60 cm across and weighs 50 g. The three floor cylinders weigh 200 g each. Seggy can push those four objects.

Six green circles on the muted green ground mark the patrol stops. The circles are 0.5 m in diameter and have no collision geometry. The yard also has two docking practice bays. The V-shaped bay is south of the building and opens west. The trapezoidal bay is west of the building and opens south. Painted crosses and arrows mark the approach and docking positions. See [Dock staging points](#dock-staging-points) for the coordinates.

## Build the patrol package

The C++ patrol commander lives in the separate `turtlebot3_autonomous_patrol` package under `~/robot_ws/src`. The `articubot_one` code is cloned there as well.

From a terminal:

```bash
mkdir -p ~/robot_ws/src
cd ~/robot_ws/src

# To run Seggy sim:
git clone https://github.com/slgrobotics/articubot_one.git
git clone https://github.com/slgrobotics/ros_battery_monitoring.git
git clone https://github.com/slgrobotics/scan_to_range.git
git clone https://github.com/slgrobotics/outdoors_loc_nav.git
git clone https://github.com/slgrobotics/rviz_attitude_plugin.git
git clone https://github.com/slgrobotics/dock_detector.git
git clone https://github.com/slgrobotics/dock_detector_interfaces.git
git clone https://github.com/slgrobotics/dock_detector_nav2.git
git clone https://github.com/slgrobotics/map_orientation_saver.git
git clone https://github.com/slgrobotics/slg_bt_plugins.git

# and, finally the patrol package:
git clone https://github.com/slgrobotics/turtlebot3-autonomous-patrol.git   # this pulls "lyrical" branch

cd ~/robot_ws

sudo rosdep init    # do it once, if you haven't done it before
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro=${ROS_DISTRO} -r -y --skip-keys ament_python

colcon build
```

## Start Seggy with the saved map

Pass `robot_world:=four_rooms` to select [Four Rooms](https://github.com/slgrobotics/articubot_one/blob/lyrical/assets/worlds/four_rooms.sdf) in Gazebo.

For automatic charging in Four Rooms, start Seggy with the [Four Rooms docking catalogue](https://github.com/slgrobotics/articubot_one/blob/lyrical/robots/seggy/config/docking_four_rooms_sim.yaml).
It uses the bays in this world.

From a terminal with `~/robot_ws/install/setup.bash` sourced:

```bash
cd ~/robot_ws
source ~/robot_ws/install/setup.bash

ros2 launch articubot_one seggy.launch.py \
  use_sim_time:=true \
  localizer_type:=amcl \
  enable_docking:=true \
  robot_world:=four_rooms \
  map:="$HOME/robot_ws/src/articubot_one/assets/maps/four_rooms.yaml" \
  docking_catalogue:="$HOME/robot_ws/src/articubot_one/robots/seggy/config/docking_four_rooms_sim.yaml"
```

This command starts Gazebo, RViz2, the joystick driver, and the robot’s nodes, including AMCL and Nav2.
The map was generated by driving Seggy in the *four_rooms* world, covering all areas and saving the map.

The robot spawns near `(0, 0)`, aimed about 19° north of east. In RViz, set the fixed frame to `map` and use **2D Pose Estimate** near that position and heading.

## Start and monitor the patrol

In a second terminal, source the shared robot workspace. The commander starts sending goals as soon as it loads the tree, so check localization before running it.

```bash
cd ~/robot_ws
source ~/robot_ws/install/setup.bash

ros2 run turtlebot3_autonomous_patrol patrol_commander --ros-args --params-file "src/articubot_one/robots/seggy/config/patrol_sim.yaml"
```

This uses Seggy's running Nav2 stack. Leave the TurtleBot3 simulator and its navigation launch out of this setup. The patrol commander currently expects the global `/navigate_to_pose` action.

The `patrol_sim.yaml` profile loads `patrol_sim.docks.yaml`. It enables Gazebo recharge
and lists `sim_v_bay` and `sim_trapezoid_bay`. Start Seggy with the same docking catalogue
and Nav2 docking settings referenced in that file. Relative paths resolve from `~/robot_ws`
when using the commands above.

- `random` shuffles the candidates once per charge cycle.
- `priority` tries candidates in YAML order.
- `closest` uses `/compute_path_to_pose` to rank valid paths to the staging poses, using
  offsets from `docking_params_file`. Candidates without a valid path are skipped for that
  pass.

The commander gives a rejected goal up to three retries, beginning with a two-second
delay. Recoverable failures of accepted goals use the candidate’s `max_dock_retries`
and optional map-frame `dock_retry_pose`. After those retries are exhausted, the commander
moves on to the next candidate. If every eligible candidate fails or motion safety is
uncertain, patrol stays paused and the cause is logged on `/bt_log`.

In simulation, the commander starts recharge when docking requests charge confirmation
or after successful positioning. It confirms from a fresh battery sample that recharge
has stopped before undocking or retrying after a failed docking attempt. Patrol resumes
after undocking succeeds.

The hardware profile loads `patrol_real.docks.yaml`, whose only candidate is `real_v_bay`.
Use that profile with Seggy’s hardware docking bringup enabled.

Watch the behavior tree in a separate terminal:

```bash
ros2 topic echo /bt_log --field data | grep --line-buffered -E 'NavigateToRoom|Running|RecoveryRotate|ApproachObject|CheckBattery|ChargeBattery|RunPatrolTask'

# Or save the full log.
ros2 topic echo /bt_log --field data | tee patrol_log.txt
```

`NavigateToRoom: heading to` shows the stop label, goal, and starting position with straight-line distance when TF is available, and `SUCCESS — arrived at` confirms arrival and reports the stop label,
goal coordinates, latest map pose, heading, and XY error when TF is available.

The minute-by-minute `Running:` messages include the goal and current pose when TF is available, plus distance along the Nav2 path, estimated time remaining,
and recovery count when fresh action feedback provides them.
The filter also shows failures, cancellations, and recovery.

A successful arrival at point 6 followed by a goal for point 1 marks a completed lap. The commander has no lap counter.

For live distance remaining on the current leg:

```bash
ros2 topic echo /navigate_to_pose/_action/feedback --field feedback.distance_remaining
```

### Restart patrol at a stop

A ROS 2 node can send a `turtlebot3_autonomous_patrol/action/RestartPatrol`
goal to `/patrol/restart_at_stop`. To try it from a sourced terminal:

```bash
ros2 action send_goal /patrol/restart_at_stop \
  turtlebot3_autonomous_patrol/action/RestartPatrol \
  "{stop_id: northeast_room}" --feedback
```

Use the stop ID from the patrol tree. In Four Rooms the IDs are
`southwest_room`, `northwest_room`, `northeast_room`, `southeast_room`,
`south_yard`, and `west_yard`. After taking the requested stop, Seggy
continues in route order. The action succeeds when Nav2 accepts the new
patrol goal. Arrival and stop tasks are reported as usual on `/bt_log`.

The commander interrupts a running patrol task, including a long wait,
or cancels the current patrol navigation goal before sending the new goal.
While charging takes priority, the request waits for the patrol route to
become available. The commander accepts one restart request at a time.
A queued request can be canceled before the handoff begins.

## Sim Patrol points

The [Seggy patrol tree](https://github.com/slgrobotics/articubot_one/blob/lyrical/robots/seggy/behavior_trees/seggy_four_rooms_patrol_bt.xml) keeps the six points in the order selected in RViz. The table rounds the coordinates to three decimals. The XML stores the full values.

| Stop | X (m) | Y (m) |
| ---: | ---: | ---: |
| 1 | 0.647 | 2.707 |
| 2 | 2.529 | 5.791 |
| 3 | 7.030 | 6.963 |
| 4 | 6.157 | 1.648 |
| 5 | 2.814 | −4.647 |
| 6 | −4.457 | 3.534 |

To record a different route, use RViz **Publish Point** with fixed frame `map` while running `ros2 topic echo /clicked_point`. 
Copy X and Y in visit order and verify each message has `frame_id: map`. **Publish Point** records position only. 
The current `NavigateToRoom` action sets yaw to zero. Use **Navigate Through Poses** to test a route once you have selected the stops.

Gazebo world coordinates and ROS map coordinates have different origins. The green circles are 0.5 m diameter and use the measured map-to-world alignment.
If you regenerate the map, verify the route in the new frame before reusing the XML or moving the circles.

The simulation profile also loads [patrol_four_rooms_sim.tasks.yaml](https://github.com/slgrobotics/articubot_one/blob/lyrical/robots/seggy/config/patrol_four_rooms_sim.tasks.yaml). After a successful arrival, the commander runs the stop's configured executables in YAML list order. Each executable receives the task YAML path, stop key, and one-based task index. It forwards each supported JSON event's `log` text to `/bt_log` as `RunPatrolTask:` messages.

The task's process exit status determines the outcome. An ordinary task failure skips the rest of that stop’s list and advances the patrol to the next stop. A low-battery interruption sends SIGTERM and waits for the task to exit before docking. Set `controls_motion: false` only for tasks such as speech and waits that cannot move the base or arm. Once such a task exits, patrol can continue even if it was terminated by a signal. Tasks default to `controls_motion: true`. Motion tasks must stop cleanly before returning and use exit code 3 if they cannot confirm a stop. An unconfirmed stop holds the commander for inspection.

The commander monitors each task for up to five minutes by default. Set
`enforce_monitoring_timeout: false` on a task that needs more time. A script’s own
timeout still applies. Keep Nav2 actions under Patrol Commander and use stop
tasks for local operations such as rotation and sensor reads.

## Scripts at patrol stops

The [Four Rooms task YAML](https://github.com/slgrobotics/articubot_one/blob/lyrical/robots/seggy/config/patrol_four_rooms_sim.tasks.yaml)
configures these executables. Each entry has a `name`, an `executable` in the
form `articubot_one patrol_*_at_stop.py`, and the settings for that script.

| Script | What it does | Main settings |
| --- | --- | --- |
| [`patrol_rotate_at_stop.py`](https://github.com/slgrobotics/articubot_one/blob/lyrical/scripts/patrol_rotate_at_stop.py) | Turns Seggy in place and measures progress with wheel odometry. Positive angles turn left. | `angle_deg`, `angular_speed_rad_s`, `timeout_s`, `use_sim_time` |
| [`patrol_wait_at_stop.py`](https://github.com/slgrobotics/articubot_one/blob/lyrical/scripts/patrol_wait_at_stop.py) | Waits without commanding motion, using elapsed real time. | `duration_s` |
| [`patrol_say_at_stop.py`](https://github.com/slgrobotics/articubot_one/blob/lyrical/scripts/patrol_say_at_stop.py) | Speaks a message or plays a WAV on the machine running Patrol Commander. | `backend`, `audio_device`, `timeout_s`, plus the settings below |
| [`patrol_arm_operation.py`](https://github.com/slgrobotics/articubot_one/blob/lyrical/scripts/patrol_arm_operation.py) | Runs a named arm operation at a stop, through MCP, or before commander-owned base moves. | `stub`, `arm_action`, `arm_action_type`, `operation`, `operation_field`, `timeout_s`. See [Prepare the arm for travel](#prepare-the-arm-for-travel). |

The scripts emit JSON start, progress, and finish messages. The commander
forwards their `log` field to `/bt_log` as `RunPatrolTask:` messages.

### Speech and audio backends

| `backend` | Runs on the commander host | Task settings |
| --- | --- | --- |
| `espeak-ng` (default) | Speaks directly with eSpeak NG. | Required `text`. Optional `voice`, `words_per_minute`, `pitch`, and `amplitude`. |
| `flite` | Renders speech with Flite and plays it through `aplay`. | Required `text`. Optional `voice`. |
| `piper` | Renders speech with Piper and plays it through `aplay`. | Required `text` and `piper_model`. Optional `piper_python`, which defaults to `~/piper-env/bin/python`. |
| `aplay` | Plays a prerecorded WAV through `aplay`. | Required `audio_file`. |

Here is how a stop's task list might look. If using `piper`, adjust the model path to where you downloaded the ONNX file and its companion JSON file.

```yaml
stops:
  southwest_room:
    - name: "Starting patrol with eSpeak NG"
      executable: "articubot_one patrol_say_at_stop.py"
      backend: espeak-ng
      text: "Seggy here - starting patrol in the southwest room."
      voice: en-us
      words_per_minute: 160
      pitch: 50
      amplitude: 100
      audio_device: null  # Use the host's default audio output.
      timeout_s: 30
      enforce_monitoring_timeout: true

    - name: "Announce the southwest room with Flite"
      executable: "articubot_one patrol_say_at_stop.py"
      backend: flite
      text: "This is Seggy speaking with Flite in the southwest room."
      voice: kal
      audio_device: null
      timeout_s: 30
      enforce_monitoring_timeout: true

    - name: "Announce the southwest room with Piper"
      executable: "articubot_one patrol_say_at_stop.py"
      backend: piper
      text: "This is Seggy speaking with Piper in the southwest room."
      piper_python: "~/piper-env/bin/python"
      piper_model: "~/en_US-ryan-medium.onnx"
      audio_device: null
      timeout_s: 30
      enforce_monitoring_timeout: true

    - name: "Play the prerecorded test message"
      executable: "articubot_one patrol_say_at_stop.py"
      backend: aplay
      audio_file: "~/test.wav"
      audio_device: null
      timeout_s: 30
      enforce_monitoring_timeout: true

```

File paths accept `~`. Relative file paths resolve from the task YAML directory.
Piper uses the configured Python directly, so virtual environment activation is
unnecessary. All backends accept an optional `audio_device` and use the host's
default audio output otherwise. The task's `timeout_s` defaults to 60 seconds and
covers synthesis and playback together. Cancellation stops the active subprocess.

### How to install audio backends

On a Raspberry Pi 5 running 64-bit Ubuntu 26.04.1 Server, install the backends
on the machine that runs Patrol Commander. Connect a speaker through an audio
device such as a USB adapter or an HDMI display with speakers. Test from the
same account that runs the commander so you use its audio device and permissions.

- **eSpeak NG** starts quickly and has a distinctly synthetic voice. It suits
short status reports and alerts. Patrol uses it by default and plays speech
directly. [Ubuntu package](https://packages.ubuntu.com/en/resolute/espeak-ng)

```bash
sudo apt update
sudo apt install espeak-ng
espeak-ng -v en-us "Seggy has reached the southwest room."

# Try these three combinations to see which tone fits your ear best.
# • Warm and natural (Best overall): Use +m3 with a slightly lower pitch.bash
espeak-ng -v en-us+m3 -s 150 -p 42 "This is the m3 voice variant, which sounds warmer and smoother."

# • Deep and calm: Use +m7 for a deeper, more relaxed male tone.bash
espeak-ng -v en-us+m7 -s 145 -p 38 "This is the m7 voice variant, which adds more bass and reduces sharpness."

# • Softer synthesis (Klatt engine): Append +klatt to switch to eSpeak NG's softer formant synthesizer,
#   which removes much of the metallic buzz.bash
espeak-ng -v en-us+m3+klatt -s 150 -p 45 "Using the Klatt variant softens the harsh electronic edges."
```

- **Flite** is a lightweight synthesizer for short spoken prompts. The patrol
script renders a WAV and plays it with ALSA. Use `flite -lv` to see the
installed voices. [Ubuntu package](https://packages.ubuntu.com/en/resolute/flite)

```bash
sudo apt install flite alsa-utils
flite -voice kal -t "Seggy is ready." -o /tmp/seggy-flite.wav
aplay /tmp/seggy-flite.wav
```

- **Piper** generates more natural-sounding speech locally. It suits messages
for people nearby. It needs a downloaded voice model and uses more storage
and compute than the lightweight synthesizers. Install Piper as the commander
user and keep the voice's `.onnx` and `.onnx.json` files together.
[Piper CLI documentation](https://github.com/OHF-Voice/piper1-gpl/blob/main/docs/CLI.md)

```bash
sudo apt install python3-venv alsa-utils
python3 -m venv "$HOME/piper-env"
"$HOME/piper-env/bin/python" -m pip install piper-tts
mkdir -p "$HOME/voices"
(
  cd "$HOME/voices" || exit 1
  "$HOME/piper-env/bin/python" -m piper.download_voices en_US-ryan-medium
)
printf '%s\n' "Seggy is ready." | "$HOME/piper-env/bin/python" -m piper \
  -m "$HOME/voices/en_US-ryan-medium.onnx" -f /tmp/seggy-piper.wav
aplay /tmp/seggy-piper.wav
```

Set `piper_model: ~/voices/en_US-ryan-medium.onnx` in the task YAML.
The default `piper_python` already points to this virtual environment.

- **aplay** plays prerecorded audio with no synthesis step. Use it for chimes,
fixed alerts, or a recorded human voice. It also handles playback for the
Flite and Piper tasks. [Ubuntu package](https://packages.ubuntu.com/en/resolute/alsa-utils)

```bash
sudo apt install alsa-utils
aplay -l
aplay -L
# Use a WAV you already have, or one generated above.
aplay "$HOME/test.wav"
```

If the default ALSA output is wrong, test your WAV with `aplay -D DEVICE` using
a device name from `aplay -L`. Use that same name as `audio_device` for
`aplay`, Flite, or Piper tasks.

### Prepare the arm for travel

Set `require_nav2_preparation: true` in the commander parameters and add
exactly one `prepare_for_nav2` entry under `stops` in its `patrol_tasks_file`.
The commander waits for the first valid battery reading at startup so it can
choose between patrol and docking before running the preparation task.
The commander runs the task before waypoint and object-approach navigation,
recovery spins, docking, docking retry moves, and undocking. This includes
moves requested by `/patrol/restart_at_stop`. Stop tasks can still control the
arm and base themselves.

Use this stub for an armless setup without a mock action server:

```yaml
stops:
  prepare_for_nav2:
    - name: Prepare for travel without an arm
      executable: articubot_one patrol_arm_operation.py
      stub: true
      timeout_s: 20
      enforce_monitoring_timeout: true
```

For a robot with an arm, set `stub: false` and configure the arm's ROS 2
action name in `arm_action` and its interface type in `arm_action_type`
using `package/action/ActionName`. The task sends `operation: stow` by
default. Set `operation_field` if the action uses a goal string field other
than `operation`. The action server owns how the arm folds and reports when
the stow operation completed. If the controller rejects or fails the stow,
or confirmation never arrives, patrol preparation logs a warning on
`/bt_log` and the route continues. This applies to mock and real arm
controllers. A motion goal can therefore start without a confirmed fold.
An on-demand `stow_arm` call still reports the actual failure to its caller. [Preparation script](https://github.com/slgrobotics/articubot_one/blob/lyrical/scripts/patrol_arm_operation.py)

To test the real preparation path without an arm, start the mock action
server from a second terminal with the rebuilt workspace sourced:

```bash
ros2 run turtlebot3_autonomous_patrol patrol_mock_arm.py --duration-s 2
```

Use these settings in the `prepare_for_nav2` task:

```yaml
stub: false
arm_action: /mock_arm/execute_named_operation
arm_action_type: turtlebot3_autonomous_patrol/action/MockArmOperation
operation: stow
timeout_s: 20
```

The same executable runs other named operations. In Four Rooms, Seggy runs
`wave_hello` at the northwest room and `point_forward` at the northeast room
after the configured rotations. Those room entries also make both operations
available as on-demand MCP tools.

The mock accepts `stow`, `wave_hello`, and `point_forward`. Set the simulated
durations with `--duration-s`, `--wave-duration-s`, and `--point-duration-s`.
The Four Rooms profile gives the mock 15 seconds to respond. After a
timeout, the script also allows up to 2.5 seconds for action cleanup.

The mock publishes no motion commands. Use `--outcome abort` to report a
failed stow, `--outcome reject` to reject the goal, or a duration longer
than `timeout_s` to test timeout and cancellation.

In the Four Rooms simulation, the commander waited for the first battery
reading, ran a five-second mock stow, and sent the southwest-room waypoint
goal after the mock reported completion.

## Save a new map with orientation

For a live robot or a different sim world use SLAM Toolbox to map the rooms, outdoor paths, and docking approaches. In a sourced terminal,
run the orientation-aware saver while SLAM publishes `/map`. The example uses
simulation time. Set `use_sim_time:=false` for live mapping.

```bash
mkdir -p ~/launch/maps
ros2 run map_orientation_saver map_saver_with_orientation \
  -f ~/launch/maps/four_rooms \
  --ros-args -p use_sim_time:=true \
  --params-file "$(ros2 pkg prefix --share map_orientation_saver)/config/map_saver_params.yaml"
```

The saved [map YAML](https://github.com/slgrobotics/articubot_one/blob/lyrical/assets/maps/four_rooms.yaml) references the occupancy image at 5 cm per pixel. AMCL loads those two files.
The [orientation sidecar](https://github.com/slgrobotics/articubot_one/blob/lyrical/assets/maps/four_rooms.orientation.yaml) records the map's heading estimate.
The `four_rooms_serialized.data` and `four_rooms_serialized.posegraph` files support resuming SLAM Toolbox mapping.
[Map orientation guide](https://github.com/slgrobotics/articubot_one/blob/lyrical/docs/map_orientation.md)

## Dock staging points

Each painted staging cross is 0.8 m from its target cross, toward the bay opening. The headings below describe the original reverse-docking approach.
Map coordinates are approximate, based on the live Gazebo pose and ROS transform measured at the fixed start.

| Bay | Gazebo X (m) | Gazebo Y (m) | Map X (m) | Map Y (m) | Map yaw (rad) |
| --- | ---: | ---: | ---: | ---: | ---: |
| V-shaped | 6.903 | −3.802 | 6.922 | −3.797 | 3.142 (west) |
| Trapezoidal | −4.475 | 6.903 | −4.456 | 6.908 | −1.571 (south) |

Both painted staging centers fall on free cells in the saved map. These are separate from the six patrol stops.

The current Four Rooms docking profile stages 0.5 m from each dock target and faces into the bay.

| Bay | Nav2 staging map X (m) | Nav2 staging map Y (m) | Map yaw (rad) |
| --- | ---: | ---: | ---: |
| V-shaped | 7.222 | −3.797 | 0.000 |
| Trapezoidal | −4.456 | 7.208 | 1.571 |

## How the patrol works

- The commander ticks a BehaviorTree.CPP tree at 10 Hz.
- The tree sends one Nav2 goal at a time.
- An object detection can interrupt a goal, causing the navigation action to cancel it and letting the approach branch run.
- A failed navigation can trigger a spin and one retry of the same stop. If both attempts fail, the route continues at the next stop.
Only the low-battery gate can start docking.
- A battery check gates the route on each tick.

| Function | Current behavior |
| --- | --- |
| Navigation | Sends `NavigateToPose` goals in `map`, in the configured order. |
| Object detection | Demo subscriber listens for a string on `/detections` and supplies a fixed inspection pose. |
| Recovery | Demo spin publishes an unstamped `Twist` on `cmd_vel`, followed by a short wait and retry. |
| Battery check | Reads `sensor_msgs/msg/BatteryState` on `/battery/battery_state`. Set `-p low_battery_threshold:=0.25` in the commander’s ROS arguments for a 25% cutoff. The default is 20%. After a low reading, patrol waits for `full_battery_threshold` (default 1.0) or `FULL` status. For a 95% restart threshold, also pass `-p full_battery_threshold:=0.95`. Patrol can start before the first valid reading. |
| Charging | Selects a dock from `patrol_docks_file` and calls `/dock_robot`, waits for the full battery condition, then calls `/undock_robot`. |

## Overnight test in sim

Seggy selected charging bays at random during this 15-hour, 52-minute simulation run.
It completed all 48 charging cycles and resumed patrol after each one, including five successful charging sessions at the trapezoid bay.

| First dock selected | Cycles | Outcome | Median time to resume patrol |
|---|---:|---|---:|
| V-bay | 24 | All 24 charged at the V-bay | 2:39 |
| Trapezoid bay | 24 | 5 charged at the trapezoid, 19 switched to the V-bay | 3:17 when the trapezoid succeeded, 7:22 on failover |

The V-bay completed all 43 cycles it handled, including the 19 failovers.
The trapezoid completed **5 of 24 cycles** when selected first. Of its 63 accepted attempts that failed, 49 reported a dock pose or robot TF unavailable during alignment,
13 reported failed detection, and one timed out waiting for yaw alignment to settle. Seven additional trapezoid goals were rejected before execution. 
The successful cycles confirm that the trapezoid can charge and undock when alignment succeeds.

**Patrol stayed active.** Seggy recorded 270 waypoint arrivals, 325 completed rotations, and 48 completed waits. It logged no terminal patrol-navigation failures or patrol holds.
Low battery interrupted 33 navigation legs, 14 rotations, and one wait. Stop 3 remained worth investigating for occasional slow approaches.
Its full-run median was **1:37**, although the worst approach took **3:22**. 

Charging itself took a median of **6 seconds** after docking, because of the 88%–89% [battery band](https://github.com/slgrobotics/articubot_one/blob/lyrical/robots/seggy/config/patrol_sim.yaml#L14)
and artificially reduced [charging_time](https://github.com/slgrobotics/articubot_one/blob/lyrical/description/battery.xacro#L59C7-L59C41).

============================================

## Run the office patrol on the real robot

The [office patrol tree](https://github.com/slgrobotics/articubot_one/blob/lyrical/robots/seggy/behavior_trees/seggy_office_patrol_bt.xml) uses three stops recorded on the physical Seggy.
Use the saved office map from that run.
The commands below assume the map and workspace are in the same account as the terminal running them.

```bash
# On robot's Raspberry Pi 5:

source ~/robot_ws/install/setup.bash

ros2 launch articubot_one seggy.launch.py \
  use_sim_time:=false \
  localizer_type:=amcl \
  enable_docking:=true \
  map:="$HOME/launch/maps_/seggy_office.yaml"
```

If Seggy is already running with AMCL and the correct map, keep that bringup running. 
In RViz, set the fixed frame to `map`, use **2D Pose Estimate** at the robot's actual location and heading if needed, and check that the lidar scan aligns with the map.
Confirm `ros2 action list` shows `/navigate_to_pose`.

In a workstation terminal on the same ROS network, run the patrol commander. Seggy starts moving as soon as the first goal is accepted.

```bash
cd ~/robot_ws
source install/setup.bash

ros2 run turtlebot3_autonomous_patrol patrol_commander --ros-args \
  --params-file src/articubot_one/robots/seggy/config/patrol_real.yaml
```

### Office patrol stops

| Stop | Map X (m) | Map Y (m) | Recorded yaw (rad) |
| ---: | ---: | ---: | ---: |
| 1 | −0.181 | 0.276 | 1.630 |
| 2 | −2.994 | 4.360 | 3.107 |
| 3 | −4.473 | 0.392 | 0.200 |

These poses were recorded while Seggy was stationary using `ros2 run tf2_ros tf2_echo map base_footprint`. 
The XML keeps the measured headings in comments.
The current `NavigateToRoom` action sends yaw zero, so Seggy faces the positive X direction of the map at each stop.
The [office simulation world](https://github.com/slgrobotics/articubot_one/blob/lyrical/assets/worlds/seggy_office.sdf) marks the same stops with green floor circles.

This is how the office patrol stops are shown on the digital model of the office ([assets/worlds/seggy_office.sdf](https://github.com/slgrobotics/articubot_one/blob/lyrical/assets/worlds/seggy_office.sdf)):

<img alt="Office Patrol Stops" src="https://github.com/user-attachments/assets/1e31c7a1-44d5-4d47-9244-a98b06f174db" />

### Arrival and monitoring

Seggy's standard Nav2 goal checker uses a **7 cm XY radius** and **0.10 rad (about 5.7°) yaw tolerance**. XY is *latched*.
Once Seggy enters the position radius, it can finish turning even if it drifts beyond that radius.
(See [Seggy Nav2 parameters](https://github.com/slgrobotics/articubot_one/blob/lyrical/robots/seggy/config/nav2_params.yaml#L102))

Use the same [monitoring commands](#start-and-monitor-the-patrol) as in simulation. An arrival at point 3 followed by a goal for point 1 marks the start of the next lap.
If you stop the commander while Seggy is moving, check whether a Nav2 goal is still active and cancel it in RViz if needed.

The three poses were sampled on hardware. A complete autonomous office lap has yet to be verified. The patrol tree still uses demo object detection. Verify the docking and charging cycle on hardware before relying on automatic charge stops.

## Verification and remaining work

In testing, Seggy completed numerous six-point laps with very few Nav2 failures. Each lap provides an end-to-end test of the route.

- **Camera inspection.** Connect Seggy's simulated RGB-D stream to a detector, transform detections into `map`, and plan reachable inspection poses beside objects on the tables. Track inspected objects so a repeated detection does not keep interrupting the route.
- **Recovery.** Use Seggy's Nav2 recovery actions or route recovery commands through its stamped velocity and collision-monitor path.
- **Battery and docking.** The overnight Four Rooms run verified docking, charging, and undocking in simulation. Improve trapezoid alignment reliability and verify a full cycle on hardware. Check that the active dock catalogue matches the map. [Seggy docking configuration](https://github.com/slgrobotics/articubot_one/blob/lyrical/robots/seggy/config/docking_sim.yaml)

-----------------------

Back to [Main Project Home](https://github.com/slgrobotics/articubot_one/wiki)
