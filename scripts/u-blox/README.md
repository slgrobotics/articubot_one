Back to [Main Project Home](https://github.com/slgrobotics/articubot_one/wiki)

-----------------------

> For a regular NMEA GPS setup see [this guide](https://github.com/slgrobotics/robots_bringup/blob/main/Docs/Sensors/GPS.md).

# Dual-antenna RTK GPS on Dragger

**Contents:**

- [What is this feature for?](#what-is-this-feature-for)
- [Hardware and wiring](#hardware-and-wiring)
- [Identify both receivers](#identify-both-receivers)
- [Program USB serials once](#program-usb-serials-once)
- [Save the I2C NMEA setting](#save-the-i2c-nmea-setting)
- [Launch the dual receivers](#launch-the-dual-receivers)
- [Check the two correction links](#check-the-two-correction-links)
- [Use RTK heading in the global EKF](#use-rtk-heading-in-the-global-ekf)
  - [Check startup and fallback](#check-startup-and-fallback)
  - [Straight driving comparison](#straight-driving-comparison)
- [Monitor RTK and heading at 5 Hz](#monitor-rtk-and-heading-at-5-hz)
- [Compare GPS reception across CPU frequencies](#compare-gps-reception-across-cpu-frequencies)
- [Test moving-base output without ROS](#test-moving-base-output-without-ros)
- [What we observed on Dragger](#what-we-observed-on-dragger)
- [Test the telemetry radio baud rate](#test-the-telemetry-radio-baud-rate)
- [Capture raw telemetry on the Raspberry Pi](#capture-raw-telemetry-on-the-raspberry-pi)
- [Recover a missing serial port](#recover-a-missing-serial-port)

-------------

## What is this feature for?

A single GPS antenna can tell Dragger where it is. When Dragger stops,
its direction of travel no longer tells us which way it faces. With one
antenna behind the other, the robot can use the line between them to find
its heading even before it starts moving.

Real-time kinematic positioning (RTK) uses satellite measurements from a
second receiver to improve accuracy. Dragger uses this twice. A nearby
station helps the robot find its position on the map. The rear receiver
helps the front receiver measure the direction between the two antennas.

<img width="517" height="361" alt="moving_base_gnss" src="https://github.com/user-attachments/assets/6e677b67-fb24-4b2e-8729-3ed1e323a23d" />

> **Check out:**
> - the [RTK Base Station](https://github.com/slgrobotics/Esp32_RTK_BaseStation) project
> - the ROS2 [u-blox driver](https://github.com/slgrobotics/ublox_dgnss) - my fork (and the [original](https://github.com/aussierobots/ublox_dgnss))
> - a ZED-F9P Moving Base [Application Note](https://content.u-blox.com/sites/default/files/documents/ZED-F9P-MovingBase_AppNote_UBX-19009093.pdf)
> - SparkFun GPS-RTK-SMA ZED-F9P [Breakout](https://www.sparkfun.com/sparkfun-gps-rtk-sma-breakout-zed-f9p-qwiic.html)
> - review [this guide](https://github.com/slgrobotics/robots_bringup/blob/main/Docs/Sensors/PersistentUSB.md) for persistent serial names assignment for test scripts.

## Hardware and wiring

Dragger robot uses two SparkFun boards with u-blox ZED-F9P receivers, firmware
HPG 1.51 and protocol 27.50.

<img width="2002" height="1338" alt="Screenshot From 2026-12-27 11-14-44" src="https://github.com/user-attachments/assets/293da019-0c25-4b5d-afc6-12ad34e1bbce" />

Both receivers connect directly to the onboard computer
over USB. RTCM3 is the correction message format on the serial links.

```text
Nearby RTK Base ("reference") station
          |
     telemetry radio link (a pair of Holybro SiK 500 mW)
          |
          | RTCM3 at 57600 baud
          v
   UART2 RX   Secondary F9P ("moving base")  USB -- /dev/ttyGPS_SEC
   UART2 TX
          |
          | moving-base RTCM3 at 57600 baud
          v
   UART2 RX   Main F9P ("rover")             USB -- /dev/ttyGPS_MAIN
```

The secondary F9P generates its own moving-base messages. Its UART2 receive
and transmit lines share one baud rate, so changing the inter-receiver rate
also affects the radio input. Both receivers use 8 data bits, no parity
and one stop bit.

| Role | USB serial and chip ID | ROS frame | Antenna location |
|---|---|---|---|
| Main rover | `d84cb288de` | `gps_link` | Above `base_link`, 0.75 m above the floor |
| Secondary moving base | `bc405281dc` | `gps_secondary_link` | Centered 0.53 m behind `base_link`, at its height |

The antennas can be at different heights. On Dragger on level ground, **0.53 m is the
horizontal separation** - and ~0.4 m vertically.

> **Note:**
> - Dragger's `/etc/udev/rules.d/99-robot.rules` [assigns](https://github.com/slgrobotics/robots_bringup/blob/main/Docs/Sensors/PersistentUSB.md) the main and secondary
> aliases by physical USB port (`1.1` and `1.2` respectively). The Linux `ttyACM` numbers might swap between reboots.
> - ROS2 driver removes the device links. Use [this script](https://github.com/slgrobotics/articubot_one/blob/lyrical/scripts/u-blox/dragger_usb_rebind.sh) to rebind them.

## Identify both receivers

Run the commands on from the ROS workspace root (`~/robot_ws`). The Python tools
use the standard library and Linux utilities `fuser` and `udevadm`. Stop
both driver processes and their parent launch before opening the serial
ports. Keep the boards powered to inspect settings left in RAM.

```bash
cd ~/robot_ws
lsusb -d 1546:01a9
ls -l /dev/ttyGPS_* /dev/serial/by-id/
sudo fuser -v /dev/ttyGPS_MAIN /dev/ttyGPS_SEC
python3 src/articubot_one/scripts/u-blox/dragger_f9p_audit.py | tee ~/dragger_f9p_audit.txt
grep -E '^(===|FWVER|PROTVER|MOD=|SEC-UNIQID|RAM 0x(40530001|30210001|30210002|10750004))' ~/dragger_f9p_audit.txt
```

The [read-only audit](https://github.com/slgrobotics/articubot_one/blob/lyrical/scripts/u-blox/dragger_f9p_audit.py)
polls both receivers. Each configuration row shows the layer, key, raw
bytes and unsigned integer value:
- **RAM** is the active configuration.
- **BBR** is battery-backed RAM.
- **FLASH** survives loss of power.

> Always check the chip IDs against the table before programming a replacement board or moving a cable.

## Program USB serials once

We need to run two instances of the `ublox_dgnss` driver: one for the *Rover* receiver and another for the *Moving base*. Each instance must identify and connect to its dedicated board; 
the boards are not interchangeable. USB-to-serial adapter assignments in `udev` do not matter, as the driver uses the USB interface and ignores serial interfaces completely.

Still, you need to maintain and rebind serial names for the scripts to work, see [this guide](https://github.com/slgrobotics/robots_bringup/blob/main/Docs/Sensors/PersistentUSB.md) for persistent serial names assignment.
Use [dragger_usb_rebind.sh](https://github.com/slgrobotics/articubot_one/blob/lyrical/scripts/u-blox/dragger_usb_rebind.sh) script when the names disappear after running the driver.

> **Important:**
> - the ROS2 [u-blox driver](https://github.com/aussierobots/ublox_dgnss) relies on `DEVICE_SERIAL_STRING` values for identifying *main* and *secondary* GPS devices.
> These values must be programed into ZED-F9P `FLASH` memory.
> - As of Jan 1,2027 the recent updates for Issues [#82](https://github.com/aussierobots/ublox_dgnss/pull/82) and PR [#86](https://github.com/aussierobots/ublox_dgnss/pull/86) have not made it to the binaries.
> Use [this fork](https://github.com/slgrobotics/ublox_dgnss) or the [upstream repo](https://github.com/aussierobots/ublox_dgnss) and compile driver from sources.

Both boards originally advertised the same product name and no USB serial.
Only one u-blox entry appeared under `/dev/serial/by-id/`.

The ROS driver opens devices through `libusb` and selects by `USB serial`, so the two udev
aliases alone could not select the correct boards. See the
[driver's multi-device instructions](https://github.com/aussierobots/ublox_dgnss/blob/main/README.md#multi-device-scenarios).

The [serial utility](https://github.com/slgrobotics/articubot_one/blob/lyrical/scripts/u-blox/dragger_usb_serial.py)
handles one ZED-F9P per invocation. Supply `--port` every time.

Omitting `--serial` uses the chip ID read from that receiver. No script edit is
needed to program a replacement.

With no mode specified, the utility previews the current and proposed values without writing.

To verify the current boards, run

```bash
cd ~/robot_ws
python3 src/articubot_one/scripts/u-blox/dragger_usb_serial.py verify --port /dev/ttyGPS_MAIN
python3 src/articubot_one/scripts/u-blox/dragger_usb_serial.py verify --port /dev/ttyGPS_SEC
```

For a replacement, preview the selected port and check the displayed chip
ID before programming. For example, to use the chip ID on a new main board:

```bash
cd ~/robot_ws
python3 src/articubot_one/scripts/u-blox/dragger_usb_serial.py --port /dev/ttyGPS_MAIN
python3 src/articubot_one/scripts/u-blox/dragger_usb_serial.py program --port /dev/ttyGPS_MAIN
```

**Custom names are optional.** The following examples use `rover` and
`moving_base`. Each `program` command replaces the selected board’s saved
serial. Keep the names distinct and use 1–32 printable ASCII characters
without leading or trailing spaces.

```bash
cd ~/robot_ws
python3 src/articubot_one/scripts/u-blox/dragger_usb_serial.py preview --port /dev/ttyGPS_MAIN --serial rover
python3 src/articubot_one/scripts/u-blox/dragger_usb_serial.py preview --port /dev/ttyGPS_SEC --serial moving_base
```

The utility writes only the four USB serial fields in FLASH and BBR as
needed. Remove USB and external power from each programmed receiver, then
reconnect it and check the port mapping. Verify with the same target used
for programming. For the custom names above, run

```bash
cd ~/robot_ws
ls -l /dev/ttyGPS_* /dev/serial/by-id/
python3 src/articubot_one/scripts/u-blox/dragger_usb_serial.py verify --port /dev/ttyGPS_MAIN --serial rover
python3 src/articubot_one/scripts/u-blox/dragger_usb_serial.py verify --port /dev/ttyGPS_SEC --serial moving_base
```

`PASS` means Linux, RAM and FLASH match the target. BBR may return NAK
after a power cycle. A conflicting BBR value fails verification.

> **Before changing serials**, account for the launch file’s
> `DEVICE_SERIAL_STRING` values and the USB rebind, reset, preparation, moving-base and
> radio baud tools. These still expect the chip IDs in the hardware table.
> Custom names require updating those checks separately. To restore a board’s
> chip ID, repeat `program` without `--serial`, power-cycle and verify without `--serial`.

## Save the I2C NMEA setting

Dragger’s updated driver applies `CFG_I2COUTPROT_NMEA: false` in RAM on
both receivers at launch. Keep only the chip-ID USB serials in persistent
storage. After a reset with `dragger_f9p_reset.py`, verify both receivers
before launching ROS. The reset preserves the serials. Skip the preparation
tool with this driver.

**Legacy driver only** — With [drivers lacking the I2C parameter](https://github.com/aussierobots/ublox_dgnss/issues/81)
such as `ublox_dgnss` 0.7.5, omit the unsupported launch parameter and use
the standalone tool. The
[preparation tool](https://github.com/slgrobotics/articubot_one/blob/lyrical/scripts/u-blox/dragger_f9p_prepare.py)
sets only `CFG_I2COUTPROT_NMEA` (`0x10720002`) to zero on both F9Ps.
USB serial strings and other receiver settings stay unchanged.

Stop all GPS launches and other serial clients. The tool needs `fuser`
(from `psmisc`) and both `/dev/ttyGPS_MAIN` and `/dev/ttyGPS_SEC`.
If either is missing, [recover the serial ports](#recover-a-missing-serial-port).

```bash
cd ~/robot_ws
PREP=src/articubot_one/scripts/u-blox/dragger_f9p_prepare.py
python3 "$PREP" --preview
python3 "$PREP" --apply
```

Preview is also the default without arguments. Check both receivers before
applying. A value of 1 enables output, 0 disables it, and `NAK` means the
receiver returned no saved value. For a temporary test, use `--ram` instead
of `--apply` to leave saved settings alone.

`--apply` checks both models, chip IDs and USB serials before writing.
It skips layers already set to zero and checks RAM, battery-backed RAM
(BBR) and FLASH. The two writes are independent. If interrupted, preview
both boards and rerun `--apply`.

**Power-cycle both receivers**, then verify before starting ROS.

```bash
cd ~/robot_ws
python3 src/articubot_one/scripts/u-blox/dragger_f9p_prepare.py --verify
```

Expect `PASS` with RAM and FLASH both zero on each board. BBR may be zero
or return `NAK` after power loss. Verification is read-only.

**After a factory reset with the legacy driver**, repeat `--apply`, power-cycle and run `--verify`.
Dragger’s `dragger_f9p_reset.py` preserves USB serials but deletes this
override. Complete any factory-default checks before reapplying it.
Ordinary restarts require no preparation.

## Launch the dual receivers

The [Dragger GPS launch](https://github.com/slgrobotics/articubot_one/blob/lyrical/robots/dragger/launch/dragger.gps.launch.py)
starts two independent `ublox_dgnss_node` processes and one `ublox_nav_sat_fix_hp_node` converter.
Use a driver that supports `CFG_I2COUTPROT_NMEA`.

**Both F9Ps must start at factory defaults except for their saved USB serial strings.**
The launch sets only the required overrides and a few explicit protocol and rate
settings in RAM. The launch omits all `CFG_SIGNAL_*` parameters so both receivers
keep their factory constellation and signal selections. The launch relies on the HPG 1.51 defaults for
3D-only fixes, GPS time alignment, automatic UTC standard selection and RTK fixed mode.

When switching from the reduced PX4 profile or another RAM configuration, stop ROS
and power-cycle both receivers. Restarting the driver alone can leave old settings
in RAM. If you suspect saved overrides, check both receivers before starting ROS.
Recover missing serial ports first, then run this read-only check from `~/robot_ws`.

```bash
python3 src/articubot_one/scripts/u-blox/dragger_f9p_reset.py both --verify
```

Expect two `PASS` results. Power cycling retains FLASH overrides. If needed,
preview the reset with `both` alone before using `both --apply` to remove
non-serial overrides. Verify again after the receivers restart.

```bash
cd ~/robot_ws
source /opt/ros/lyrical/setup.bash
colcon build --packages-select articubot_one
source install/setup.bash
ros2 launch articubot_one dragger.gps.launch.py
```

For standalone troubleshooting, the command above starts only GPS components.
Both `dragger.sensors.launch.py` and the full `dragger.launch.py` already
include this GPS launch. Stop the standalone launch before starting either.

> To use the serial NMEA receiver, install `nmea_navsat_driver`, comment out the UBX `gps_nodes` line near the end of `dragger.gps.launch.py`,
> uncomment the NMEA line and rebuild. NMEA uses `/dev/ttyUSBGPS` at 115200 baud. Both choices publish `/gps/fix`. The checks below assume dual UBX.

The UBX launch selects both receivers directly by USB serial. It never
runs the preparation tool or checks the saved I2C setting. The serial
aliases may disappear while the drivers claim USB. They are unnecessary
for ROS startup. 

ROS disables NMEA output on UART1, UART2, USB and I2C in RAM at startup.

The launch leaves the programmed serials in place.

> The `d84cb288de` and `bc405281dc` represent Dragger's F9P chip numbers - yours will be different. 

| Setting | Main | Secondary |
|---|---|---|
| USB selector | `d84cb288de` | `bc405281dc` |
| Navigation | Automotive, 200 ms, 5 Hz | Same |
| Signals | Factory GPS, GLONASS, Galileo, BeiDou, SBAS and QZSS (L1 C/A + L2C) | Same |
| NMEA output | Disabled on UART1, UART2, USB and I2C | Same |
| Fixed station or survey-in mode | Disabled | Disabled |
| UART2 RTCM3 input | From secondary | From radio |
| UART2 RTCM3 output | Disabled | MSM4 1074, 1084, 1094, 1124 plus 1230 and 4072.0 |
| USB diagnostics | NAV-PVT, RXM-RTCM, MON-COMMS, NAV-SIG | Same |

For tracked constellations, expect GPS 1074, GLONASS 1084, Galileo 1094
and BeiDou 1124 observations on the moving-base link.
Message 4072.0 supplies the moving reference position each epoch. The
[ZED-F9P integration manual](https://content.u-blox.com/sites/default/files/ZED-F9P_IntegrationManual_UBX-18010802.pdf)
describes the moving-base protocol and communication port IDs.

## Check the two correction links

Start outdoors with Dragger stationary and both antennas in clear view of
the sky. Check the launch terminal for the two expected `ubx sec unique_id` values.
Run these checks in a second sourced terminal, adding the robot namespace
prefix if set.

```bash
ros2 node list | grep ublox
for role in main secondary; do
    timeout 8 ros2 topic echo /gps/$role/ubx_nav_pvt --once
    timeout 8 ros2 topic echo /gps/$role/ubx_rxm_rtcm --once
    timeout 8 ros2 topic echo /gps/$role/ubx_mon_comms --once
done
timeout 8 ros2 topic echo /gps/main/ubx_nav_rel_pos_ned --once
timeout 8 ros2 topic echo /gps/fix --once
```

A listed topic can have no messages. With `CFG_MSGOUT_UBX_MON_COMMS_USB=5`, Dragger
reported MON-COMMS every five seconds (0.2 Hz). Compare consecutive reports. Use the complete port ID **513 (0x0201)** for physical
UART2. IDs 0x0200 and 0x0101 are reserved. We initially mistook their
large mirrored byte counts for external traffic.

1. **Radio to secondary.** Look for increasing received bytes, valid
   RXM-RTCM messages with `crc_failed: false` and observations marked
   `msg_used: 2`. Check `/gps/secondary/ubx_nav_sig` for the correction
   source. A NAV-PVT `diff_soln` flag can come from satellite-based
   augmentation (SBAS). Check the secondary's `carr_soln.status` separately
   for RTK float (1) or fixed (2).
2. **Secondary to main.** Check the main's RXM-RTCM for observations and
   4072 subtype 0. On NAV-RELPOSNED, look for `is_moving` (moving-base
   mode), `gnss_fix_ok`, `rel_pos_valid`, `rel_pos_heading_valid` and
   `carr_soln.status: 2`. Check that `ref_pos_miss` and `ref_obs_miss`
   are false. A fixed relative solution can exist without absolute RTK.

For a level-ground check, compute north in meters as
`0.01 * rel_pos_n + 0.0001 * rel_pos_hp_n`, and east the same way using
the east fields. Check that `hypot(north, east)` is close to 0.53 m.
The vector runs from the rear antenna to the front, so no 180° reversal
is needed. Multiply `rel_pos_heading` by 0.00001 for degrees clockwise
from true north. Check it against a known direction while stationary.

The converter combines the main receiver's high-precision position,
covariance and fix status into `/gps/fix`. The GPS-only launch publishes
raw heading. The localizers launch starts the conversion for the global EKF.

## Use RTK heading in the global EKF

On hardware, [Dragger’s localizers](https://github.com/slgrobotics/articubot_one/blob/lyrical/robots/dragger/launch/dragger.localizers.launch.py)
default to `use_rtk_heading:=true`. The
[heading node](https://github.com/slgrobotics/articubot_one/blob/lyrical/articubot_one/dragger_rtk_heading.py)
converts the rear-to-front antenna vector to a yaw-only `sensor_msgs/Imu`
in `base_footprint`. It preserves the measurement timestamp. The antennas
must be aligned with the robot’s forward axis. The conversion is
`yaw = 90° - heading`, with east at zero and positive yaw counterclockwise.

| Consumer | Inputs in hardware RTK mode |
|---|---|
| Local EKF, `/odometry/local` | Unchanged wheel and BNO08x inputs, including BNO08x yaw |
| Global EKF, `/odometry/global` | Wheel odometry, GPS X/Y, BNO08x yaw rate and absolute yaw from `/gps/heading` |
| `navsat_transform` | GPS fix, global odometry and `/gps/heading_aligned` for initial map alignment, with zero magnetic declination |

The launch adjusts the [global EKF configuration](https://github.com/slgrobotics/articubot_one/blob/lyrical/robots/dragger/config/ekf_navsat_params.yaml)
at runtime. It clears the yaw bit in `imu0_config` and enables `imu1`
for yaw only. The BNO08x remains the source of IMU turn rate.

The node requires a fixed differential moving-base solution, valid GNSS,
relative position and heading, and no missing reference position or
observations. It skips repeated epochs, non-increasing timestamps, future
samples and messages older than `max_age_sec` (0.5 s). Reported heading
accuracy must be positive and at most `max_accuracy_deg` (3°). Yaw variance
is the square of the reported accuracy in radians with a standard
deviation floor of `sigma_floor_deg` (1.5°). These are initial tuning values.

### Check startup and fallback

Rebuild and source the workspace as described under
[Launch the dual receivers](#launch-the-dual-receivers). Stop any standalone
GPS launch first. Start stationary with both antennas in clear view of the sky.

```bash
ros2 launch articubot_one dragger.launch.py use_rtk_heading:=true
```

In another sourced terminal, check the active filter and topics. Add the
robot namespace if used.

```bash
ros2 param get /ekf_filter_node_navsat imu0_config
ros2 param get /ekf_filter_node_navsat imu1
ros2 topic hz /gps/heading
# Stop the rate check with Ctrl+C before continuing.
ros2 topic echo /gps/heading_aligned --once
ros2 topic echo /odometry/gps --once
ros2 topic echo /odometry/global --once
```

Expect up to 5 Hz of accepted yaw. The global EKF gets each accepted
measurement immediately. To avoid initializing the geographic transform
with wheel-only yaw, the node forwards heading to `navsat_transform` only
when recent global yaw agrees within `alignment_tolerance_deg` (2°).
Wait for GPS odometry and verify map orientation before driving.

If RTK heading is unavailable at startup, GPS map alignment waits. During
a later outage the global filter keeps predicting yaw from turn rates.
The node never republishes an old heading or switches automatically to
magnetic yaw. The local EKF continues independently.

For the previous BNO08x setup, including single-receiver NMEA operation,
restart with the following option. This restores the configured magnetic
declination for hardware. Gazebo uses the simulated IMU automatically.

```bash
ros2 launch articubot_one dragger.launch.py use_rtk_heading:=false
```

### Straight driving comparison

On December 25, 2026, before enabling RTK fusion, we recorded five minutes
of GPS, IMU and wheel data. We compared 32 non-overlapping four-second
windows (640 matched epochs, about 39.2 m). Forward speed was at least
0.25 m/s, smoothed wheel and gyro turn rates were below 3°/s in magnitude,
and each fitted track was at least 1 m long with at most 2.5 cm of lateral
scatter. Only fixed headings and fixed main positions were included.

Mean absolute angular differences from the direction of travel were as follows.

| Course reference | RTK heading | Raw BNO08x | BNO08x with 4.18° declination correction |
|---|---:|---:|---:|
| Main GPS position track | 1.43° | 11.80° | 7.62° |
| Secondary GPS position track | 1.55° | 11.74° | 7.56° |
| Main GPS velocity vector | 1.40° | 11.95° | 7.77° |

RTK heading was closer to the main position track in all 32 windows.
The adjusted compass read clockwise of travel in all 32. A stricter
2°/s turn limit gave similar results over 30 windows. Both GNSS course
and heading share receiver observations, so this comparison cannot
establish absolute heading error or validate the new EKF in motion.

## Monitor RTK and heading at 5 Hz

Leave the dual UBX launch running. In another terminal on Dragger or a
workstation that can see its ROS 2 topics, run the
[RTK monitor](https://github.com/slgrobotics/articubot_one/blob/lyrical/scripts/u-blox/dragger_rtk_monitor.py).
It uses `rclpy` and `ublox_ubx_msgs` and only subscribes to ROS topics.
It leaves the USB ports and receiver settings alone.

```bash
cd ~/robot_ws
source install/setup.bash
MON=src/articubot_one/scripts/u-blox/dragger_rtk_monitor.py
python3 -u "$MON" | tee ~/dragger-rtk.log
```

The default run lasts 1,800 seconds with a report every 300 seconds and
a final summary. Ctrl+C prints totals so far. For a short check or a robot
launched under a namespace, use one of these alternatives.

```bash
python3 -u "$MON" --seconds 60 --interval 15
python3 -u "$MON" --gps-ns /dragger/gps --seconds 600 --interval 60
```

- **Availability.** Each stream has its own count. The denominator is
  elapsed seconds × 5, including time lost to discovery or missing data.
  Each receiver needs a valid differential NAV-PVT fix with carrier status 2.
  The monitor ignores duplicate and out-of-order navigation epochs.
- **Heading.** Compare the rover's raw `heading_valid` count with `fixed`.
  Fixed heading also requires a valid GNSS fix, moving-base mode, valid
  relative position, fixed ambiguities and neither reference missing flag.
  All heading, geometry and relative accuracy summaries use only these
  samples. For stationary tests near north, angles wrap around the first
  fixed heading so that 359° and 1° stay close together.
- **Timing.** A gap is a GPS time step over 300 ms between received epochs.
  `longest_step_ms` includes steps across report boundaries. A silent stream
  has no new steps, so check `received` and `NO DATA` too.
- **Corrections.** `used` counts CRC-valid RXM-RTCM notifications marked
  used by each receiver. Expect about 1,500 main `4072.0` notifications per
  five minutes. Arrival timing can shift counts between intervals. ROS
  observations alone cannot locate a loss on the receiver, USB or network.
  Exit code 1 means at least one NAV-PVT stream or the rover's RELPOSNED
  stream was absent for the entire run. Exit code 0 does not certify RTK.

**Reading the baseline statistics.** Each interval and the final summary
show minimum, median and maximum for each field when fixed headings exist.
The monitor uses the high-precision parts of NAV-RELPOSNED for distances.

| Field | Meaning |
|---|---|
| `heading_deg`, `accuracy_deg` | Heading clockwise from true north and estimated heading accuracy, in degrees |
| `horizontal_m` | Horizontal distance between antennas, computed from North and East for each epoch |
| `vertical_m` | Main antenna height relative to the secondary, in meters. Positive means the main is higher (negative Down). |
| `baseline_m` | Receiver-reported 3D distance between antenna phase centers, in meters |
| `acc_n_mm`, `acc_e_mm`, `acc_d_mm` | Estimated relative position accuracy along North, East and Down, in millimeters |
| `acc_length_mm` | Estimated 3D baseline length accuracy, in millimeters |

For a stationary test, compare the spread of `vertical_m` with that of
`horizontal_m`. The accuracy fields are receiver estimates, not measured
errors. During a drive, pitch and roll can change both components while
the 3D length of a rigid baseline stays constant. The extrema for different
fields can occur at different times. Use shorter intervals to narrow down
when a large excursion happened.

**Outdoor test on December 25, 2026.** With all constellations enabled,
NMEA output disabled and a temporary baseline of about 1.82 m, the
30-minute test produced the following results.

| Stream | Received | Fixed out of 9,000 expected | Longest step |
|---|---:|---:|---:|
| Main NAV-PVT | 8,861 | 8,401 (93.3%) | 1.4 s |
| Secondary NAV-PVT | 8,993 | 8,755 (97.3%) | 1.2 s |
| Main RELPOSNED | 8,861 | 8,358 (92.9%) | 1.4 s |

The heading flag was true 8,777 times. The stricter check yielded 4.64
fixed headings per second. Five-minute availability ranged from 84.1%
to 99.4%. Typical reported heading accuracy was about 0.32°.

The main receiver reported using 8,995 of 9,000 expected 4072.0 messages
(99.94%). Neither receiver reported CRC errors. Main navigation gaps
occurred even in intervals with all 1,500 reference messages. Check
heading quality independently of correction delivery.

## Compare GPS reception across CPU frequencies

Use `dragger_cpu_rf_sweep.py` on Dragger to see whether changes in reception
repeat when the CPU frequencies run in a different order. Keep the robot
stationary and leave the antennas, cables and powered devices unchanged
between runs. Stop both GPS drivers first. The script needs root access to
CPU policy 0 and uses `vcgencmd` for Pi telemetry.

```bash
cd ~/robot_ws
TOOLS=src/articubot_one/scripts/u-blox
sudo "$TOOLS/dragger_usb_rebind.sh"
sudo python3 -u "$TOOLS/dragger_cpu_rf_sweep.py" --check
sudo python3 -u "$TOOLS/dragger_cpu_rf_sweep.py" --shuffle
```

The default order runs from 1500 to 2400 MHz in 100 MHz steps. Choose
`--reverse` for descending order or `--shuffle` for a random permutation.
The script prints the order before starting. Either option works with
`--check`, which briefly changes the CPU limits and samples Pi telemetry
at each step without opening the receivers.

A full sweep takes about 21 minutes. After three seconds at each target,
`dragger_mon_rf.py` polls RF and jamming status for about a minute, then
navigation and satellite signals for another minute. The sweep samples
the Pi about once a second throughout both stages. It attempts to restore
and verify the starting CPU limits on completion, error or Ctrl+C.
The governor stays unchanged. Check the final restoration message.

Each full run creates a `cpu-rf-*` directory in the current directory.

- `comparison.txt` lists RF results for both receivers in test order.
  The CPU range comes from Linux. The second table shows sample count,
  minimum/median/maximum measured ARM and core clocks in MHz, CPU
  temperature in °C and distinct raw `get_throttled` masks.
- `1500.log`, etc. contain the original receiver reports.
- `1500.csv`, etc. record UTC timestamps, Linux CPU frequency, ARM and core
  clocks, temperature and the throttling mask for each sample. Compare
  masks against the initial reading printed at startup. A nonzero mask
  can include historical flags. Check the CSV for when values changed.

Compare the same receiver at the same frequency across runs. In two
ascending tests the front antenna on SEC showed an L1 CW peak near
1600–1700 MHz and a lower value at 2400 MHz. Both tests ran the highest
frequencies last. Changing the order helps separate clock effects from
changes over time. Only the CPU limits are controlled.

## Test moving-base output without ROS

> **Use `--no-nmea` at 5 Hz.** With factory NMEA output enabled and
> radio input disabled, Test C delivered 0/300 reference messages despite
> all 1,500 expected MSM4 and 1230 frames. With all constellations,
> `--radio` and `--no-nmea`, we captured **899/900 RTCM 4072.0 frames**.
> These runs differed in radio input too. They do not isolate a single
> port or prove why the receiver skipped messages.

The [moving-base test](https://github.com/slgrobotics/articubot_one/blob/lyrical/scripts/u-blox/dragger_moving_base.py)
configures only the secondary F9P in RAM. Stop ROS and free both
`/dev/ttyGPS_SEC` and `/dev/ttyAMA0`. With power off, tap secondary TX2
at Pi GPIO15 (physical pin 10, 3.3 V, common ground). Leave the main RX2
connected. Disconnect any previous radio tap from GPIO15 and leave Pi TX
unconnected. The radio can stay connected to secondary RX2. Give the
secondary antenna a clear view of the sky.

| `--gnss` | Signal selection |
| --- | --- |
| `default` | Keep current signal settings. After reset these include GPS, GLONASS, Galileo and BeiDou. |
| `gps-only` | GPS with SBAS and QZSS. Disable GLONASS, Galileo and BeiDou. |
| `gps-glo` | GPS and GLONASS only. Disable Galileo, BeiDou, SBAS and QZSS. |
| `px4` | Reproduce the lawnmower’s GNSS mask 19 with GPS, GLONASS, SBAS and QZSS. Other PX4 settings are outside this test. |

From Dragger’s workspace, preview the changes and run a 60-second baseline.
Use the reset verification below only when testing from factory defaults.
It will flag the saved I2C override as a difference. For a prepared receiver,
use `dragger_f9p_prepare.py --verify` instead. Only legacy drivers require
[reapplying the I2C setting](#save-the-i2c-nmea-setting) after a reset.

```bash
cd ~/robot_ws
TOOLS=src/articubot_one/scripts/u-blox
python3 "$TOOLS/dragger_f9p_reset.py" secondary --verify
MB="$TOOLS/dragger_moving_base.py"
python3 "$MB" --gnss gps-glo --hz 5
python3 -u "$MB" --run --gnss default --hz 1
```

Run one comparison at a time. Check restoration after each run.
Omitting `--radio` disables RTCM input on RX2 during the test.
The script holds TX2 at 57600 baud and requests the same MSM4 messages
for every profile. Only tracked constellations should supply observations.

```bash
python3 -u "$MB" --run --gnss default --hz 1 --radio  # B
python3 -u "$MB" --run --gnss default --hz 5          # C
python3 -u "$MB" --run --gnss default --hz 5 --radio  # D
python3 -u "$MB" --run --gnss gps-glo --hz 5          # E
python3 -u "$MB" --run --gnss gps-glo --hz 5 --radio  # F
python3 -u "$MB" --run --gnss px4 --hz 5 --radio      # G
```

With the PX4 signal profile, radio input and factory NMEA output enabled,
Dragger delivered 60/60
reference messages at 1 Hz but 0/300 at 5 Hz. The 1 Hz run had only 49 GPS
and 49 GLONASS observation messages. Check both MSM4 counts as well as
4072.0 before judging the stream usable for heading.

To narrow down the rate dependence, keep the same profile and radio input.
Run each command separately and check RAM restoration before continuing.

```bash
python3 -u "$MB" --run --gnss px4 --hz 2 --radio    # 500 ms, expect 120 per minute
python3 -u "$MB" --run --gnss px4 --hz 2.5 --radio  # 400 ms, expect 150 per minute
python3 -u "$MB" --run --gnss px4 --hz 4 --radio    # 250 ms, expect 240 per minute
```

To isolate GLONASS tracking, repeat the PX4 tests with only the GLONASS
group disabled. GPS, SBAS and QZSS stay enabled. Keep the radio connected
and check that the script prints `GNSS gps-only: GPS, SBAS, QZSS`.

```bash
python3 -u "$MB" --run --gnss gps-only --hz 4 --radio
python3 -u "$MB" --run --gnss gps-only --hz 5 --radio
```

For 60 seconds, look for 240 GPS 1074 and 240 reference 4072.0 frames at
4 Hz, then 300 of each at 5 Hz. The profile keeps the same output requests
as `px4`. Exclude GLONASS 1084 and 1230 from the success criteria.

**Wait for a valid 3D fix.** After applying and verifying the test settings,
the script polls NAV-PVT over USB. It waits for a new GPS time of week
(`iTOW`) with `fix_type=3` and `fix_ok=true`. This avoids starting with a
cached fix from the previous signal profile. RTK float or fixed is optional.
The acquisition wait is separate from the capture duration.

For example, allow up to three minutes to acquire a fix, then record a
full minute at 5 Hz.

```bash
python3 -u "$MB" --run --gnss gps-only --hz 5 --radio --no-nmea --fix-timeout 180 --seconds 60
```

The default `--fix-timeout` is 120 seconds. If it expires, the script skips
capture, attempts to restore RAM and exits with code 2. Check `summary.json`
for `fix_wait_seconds`, the last available `last_wait_pvt`, `capture_complete`
and `restored`. A timeout creates no `57600.bin`. The start check does not
guarantee that the fix lasts throughout the capture.

**Test the effect of NMEA output.** By default, the test leaves NMEA
output on UART1, USB and I2C unchanged. Add `--no-nmea` to disable it
on all three ports in secondary RAM during the test. USB stays available
for UBX commands. UART2 still carries RTCM output only. The option leaves
input protocols unchanged relative to the same test without the flag.

Run this pair at 4 Hz, then repeat both commands at 5 Hz. Wait for verified
restoration between runs. Keep the same GNSS profile and radio input so
the only variable in each pair is NMEA output.

```bash
python3 -u "$MB" --run --gnss gps-only --hz 4 --radio
python3 -u "$MB" --run --gnss gps-only --hz 4 --radio --no-nmea
```

Both JSON files record `no_nmea`. With the option enabled, `settings.json`
also records the original and test values for UART1 (`0x10740002`), USB
(`0x10780002`) and I2C (`0x10720002`). The script restores each port to its
own previous value, including outputs that were already disabled.

**Reproduce the 5 Hz moving-base test.** Start with factory signal
settings. The `default` profile preserves the current selection.

```bash
python3 -u "$MB" --run --hz 5 --gnss default --radio --no-nmea --seconds 180
```

On the secondary F9P (HPG 1.51), GPIO15 captured 5,399 CRC-valid frames
at 57600 baud. Messages 1074, 1084, 1094, 1124 and 1230 each appeared
900 times. Message 4072.0 appeared 899 times (99.89%, 4.994 Hz).
The capture left 187 bytes unparsed. We cannot tell from the totals
whether the missing frame fell at a capture boundary. The secondary
started with 31 satellites and no carrier solution and ended RTK fixed
with 32 satellites. RAM restoration passed. This measures secondary TX2.
[Check the main receiver](#check-the-two-correction-links) for a valid
fixed heading under ROS.

Compare `received_4072_0` with `expected_4072_0` (60 at 1 Hz or 300 at
5 Hz for the default duration). Check the start and end fixes. A single
valid 4072.0 proves transmission only. Confirm heading on the main receiver
separately. Use `--seconds` to change the duration.

If a write acknowledgment times out, the script checks RAM directly.
Restoration allows three attempts if readback times out or differs.
Each run stores `settings.json`, raw `57600.bin` and `summary.json` under
`~/moving-base-captures/`. A completed capture is analyzed even when
restoration fails. If `restored` is false, stop testing and check the
secondary with the read-only verification command above. A receiver restart
reloads saved settings and discards temporary RAM changes.

## What we observed on Dragger

These measurements came from the initial **1 Hz CLI tests** before we
prepared the 5 Hz launch for field testing.

- Both drivers delivered 24 matching GPS epochs in one sample. The main
  used 6–9 satellites and the secondary used 31–32. Median horizontal
  accuracy estimates were 6.82 m and 1.10 m respectively. Recheck sky
  visibility and antenna connections if this disparity persists outdoors.
- On the secondary, signal records showed SBAS corrections. After we set
  UART2 to 57600 and enabled RTCM3 input, all 25,739 bytes received in
  30 seconds were skipped. There were no overruns or RXM-RTCM notifications.
  After the base station antenna repair, the later outdoor test confirmed
  the secondary used corrections and achieved RTK fixed at 57600 baud.
- ROS startup readback showed 232 for the measurement interval and 0 for
  UART2 baud. A direct RAM audit found 1000 ms on both boards and 38400
  (main) and 57600 (secondary). The ROS values match the low bytes
  of the hardware values. We suspect truncation during readback. To verify the new launch,
  stop the drivers without cycling power and audit again. Expect
  `0x30210001 = 200`, `0x30210002 = 1` and `0x40530001 = 57600` on both.
- The secondary disappeared from the ROS graph once during parameter
  changes. After restarting both processes, both published diagnostics.
  We did not establish the cause.

## Test the telemetry radio baud rate

Use the [baud sweep](https://github.com/slgrobotics/articubot_one/blob/lyrical/scripts/u-blox/dragger_radio_baud.py)
when the secondary F9P receives bytes on UART2 but skips them. Our first
30-second tests at 57600, 38400 and 115200 baud each produced zero parsed
RTCM3 frames. The expanded test checks eight rates without changing the radio.

Keep Dragger stationary and the reference station and radio transmitting.
Stop GPS bringup, including the parent launch. The secondary shares one
UART2 baud rate for RX and TX, so changing it temporarily interrupts the
moving-base link to the main receiver. If `/dev/ttyGPS_SEC` is missing,
[recover the serial port](#recover-a-missing-serial-port) first.

Run the read-only preflight on Dragger. It verifies the secondary USB serial,
chip ID and RTCM3 input setting, then prints the starting rate and counters.

```bash
cd ~/robot_ws
python3 -u src/articubot_one/scripts/u-blox/dragger_radio_baud.py
```

To start the sweep, add `--run`.

```bash
python3 -u src/articubot_one/scripts/u-blox/dragger_radio_baud.py --run
```

The script tests 9600, 19200, 38400, 57600, 115200, 230400, 460800 and
921600 baud in order. Each rate gets 3 seconds to settle and 30 seconds
of measurement, about 4 minutes 24 seconds total. Each row shows changes
in the secondary's physical UART2 counters during that sample.

- Look for a rising `RTCM3` count with few skipped bytes and no overruns.
  Repeat a promising result with the radio link active before changing the
  launch configuration. Byte counts alone cannot identify the baud rate.
- If every row shows zero parsed frames, check the radio link and inspect
  the raw radio output. A garage test can check framing even without an RTK fix.

Only the secondary's UART2 baud setting in RAM changes. On completion or
Ctrl+C, the script attempts to restore the original rate, even if another
rate worked. Look for `Verified restored UART2` before restarting GPS.
If power or USB is lost or the process is forcibly killed, run the read-only
preflight again and compare the rate with the starting value.

## Capture raw telemetry on the Raspberry Pi

All eight rates in the secondary F9P sweep returned zero parsed RTCM3
frames on Dragger. The [telemetry capture tool](https://github.com/slgrobotics/articubot_one/blob/lyrical/scripts/u-blox/telemetry_radio_capture.py)
listens directly to the radio TX wire. It changes only the Pi UART settings,
so the F9Ps can keep running while you capture. It requires Python 3 on
Linux and read access to the UART.

**Check the voltage first.** With power off, connect a compatible 3.3 V
radio TX to GPIO15 (physical pin 10, RXD0) in parallel with the secondary
F9P RX. Connect common ground to pin 6. Leave Pi TX and power pins
disconnected. Use a suitable level shifter for 5 V signals. See the
[Raspberry Pi UART guide](https://www.raspberrypi.com/documentation/computers/configuration.html#configure-uarts).

On Dragger's Pi 5, GPIO15 maps to `/dev/ttyAMA0`. Check the mapping and
make sure the port is free before starting.

```bash
sudo pinctrl get 15
cat /sys/class/tty/console/active
cat /proc/cmdline
systemctl is-active serial-getty@ttyAMA0.service
sudo fuser -v /dev/ttyAMA0
```

The script refuses an active kernel console. Dragger originally had
`console=ttyAMA0,115200`. With SSH or another login available, disable
the UART login console and keep the UART hardware enabled. If editing
`/boot/firmware/cmdline.txt`, back it up, remove only the console argument
for that UART and preserve the single line and `console=tty1`. Reboot
and repeat the checks. Stop any other readers to avoid splitting the data.

From the workspace root, run the full sweep or select one rate for a longer
capture. No ROS build or ROS environment is required.

```bash
cd ~/robot_ws
python3 -u src/articubot_one/scripts/u-blox/telemetry_radio_capture.py
```

```bash
python3 -u src/articubot_one/scripts/u-blox/telemetry_radio_capture.py \
    --port /dev/ttyAMA0 --baud 57600 --seconds 60 --output ~/radio-captures
```

The default sweep samples 9600, 19200, 38400, 57600, 115200, 230400,
460800 and 921600 baud at 8N1 for 30 seconds each, about four minutes.
The tool discards 250 ms of settling traffic per rate. It prints a new
timestamped directory under the working directory or `--output` parent.
Each `<baud>.bin` preserves the received bytes. `summary.json` records
byte counts, the first 32 bytes in hex, valid frames by protocol and
message, and station IDs for supported RTCM layouts. Ctrl+C keeps the
partial binary file. The summary covers completed rates only.

To decode a file again, supply its actual path. This works without the Pi.

```bash
python3 src/articubot_one/scripts/u-blox/telemetry_radio_capture.py --analyze /path/to/57600.bin
```

- Look for repeated CRC-24Q-valid RTCM3 frames, especially station and
  observation messages. A high byte count alone proves little.
- UBX and NMEA counts require valid checksums. MAVLink 1 and 2 detection
  checks frame CRCs for common telemetry IDs, including 109 (RADIO_STATUS),
  123 (GPS_INJECT_DATA) and 233 (GPS_RTCM_DATA). If installed, `pymavlink`
  extends coverage to its common dialect. MAVLink signatures are not verified.
- A MAVLink correction packet is encapsulated. The tool counts the outer
  frame without forwarding or reassembling corrections. Unknown protocols,
  bad checksums and incomplete frames remain available in the raw capture.

## Recover a missing serial port

After stopping the GPS launch, we sometimes saw both F9Ps in `lsusb` while
`/dev/ttyGPS_MAIN` was missing. The audit then failed at `os.path.samefile`.
The main USB interface showed `Driver=[none]` in `lsusb -t`. Reattaching
`cdc_acm` restored the serial port without power-cycling the receivers.

Stop the parent launch first so it cannot respawn the drivers. Keep both
boards powered if you want to audit the settings left in RAM. Run on Dragger
with both boards connected, `fuser` (from `psmisc`) and `udevadm` installed.

```bash
cd ~/robot_ws
ps -ef | grep '[u]blox_dgnss'
lsusb -t
sudo src/articubot_one/scripts/u-blox/dragger_usb_rebind.sh
```

The [rebind helper](https://github.com/slgrobotics/articubot_one/blob/lyrical/scripts/u-blox/dragger_usb_rebind.sh)
finds the two `1546:01a9` devices by the programmed serials in the hardware
table. It checks both boards before binding an unclaimed control interface
to `cdc_acm`. It leaves existing bindings in place and sends no UBX commands.
Expect an `OK` line for each alias. The `ttyACM` numbers can change.

- **Busy device.** Run `sudo fuser -v` with the printed `/dev/bus/usb/...`
  path. Stop the owning application and retry.
- **Missing receiver.** Check `lsusb -d 1546:01a9`. If a board was replaced,
  update the expected serial in the helper, serial utility and GPS launch.
- **Missing or swapped alias.** Check the physical USB ports and the
  `ID_PATH` rules in `/etc/udev/rules.d/99-robot.rules`. Rebinding cannot
  repair incorrect udev rules.

Once both aliases pass, repeat the [receiver audit](#identify-both-receivers)
before restarting ROS.

-----------------------

Back to [Main Project Home](https://github.com/slgrobotics/articubot_one/wiki)
