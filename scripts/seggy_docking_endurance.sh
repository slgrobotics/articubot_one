#!/usr/bin/env bash

# Created by OpenAI GPT-6 (Codex). This code was generated
# by AI and likely has not been reviewed by a human.

# Exercise repeated docking and undocking cycles for Seggy's real_v_bay.
#
# From the workspace root, preview three sampled staging goals with:
#
#     cd /home/sergei/robot_ws
#     bash src/articubot_one/scripts/seggy_docking_endurance.sh 3 --dry-run
#
#     bash src/articubot_one/scripts/seggy_docking_endurance.sh 10
#
# The preview prints the seed and one JSON goal per cycle, without ROS.
# For a live run, source the workspace, bring up Seggy with Nav2 and docking
# available, and omit --dry-run. The live run commands robot motion and
# records phase results and charging outcomes in a new run directory under
# --log-dir (the current directory by default).

set -euo pipefail

exec python3 - "$@" <<'PY'
import argparse
import csv
import json
import math
from pathlib import Path
import random
import secrets
import signal
import tempfile
import time


def count(value):
    number = int(value)
    if number < 0:
        raise argparse.ArgumentTypeError("must be nonnegative")
    return number


parser = argparse.ArgumentParser(description="Run Seggy real_v_bay docking endurance cycles.")
parser.add_argument("iterations", type=count)
parser.add_argument("--retries", type=count, default=2, help="extra attempts per cycle (default 2)")
parser.add_argument("--seed", type=int, help="replay the same pre-staging goals")
parser.add_argument("--log-dir", type=Path, default=Path.cwd(), help="parent directory for run logs")
parser.add_argument("--dry-run", action="store_true", help="print sampled goals without connecting to ROS")
parser.add_argument(
    "--allow-unconfirmed-charge", action="store_true",
    help="continue after insertion stopped without confirmed charging",
)
args = parser.parse_args()
if args.iterations == 0:
    parser.error("iterations must be positive")

seed = args.seed if args.seed is not None else secrets.randbits(64)
rng = random.Random(seed)
start = (-0.164, 0.011)
end = (-0.988, 2.321)
start_yaw = 1.694
end_yaw = 0.916
yaw_span = math.remainder(end_yaw - start_yaw, 2 * math.pi)


def sample_goal():
    fraction = rng.random()
    yaw = start_yaw + fraction * yaw_span
    return dict(
        t=fraction, x=start[0] + fraction * (end[0] - start[0]),
        y=start[1] + fraction * (end[1] - start[1]), yaw_rad=yaw,
        qz=math.sin(yaw / 2), qw=math.cos(yaw / 2),
    )


print(f"Seed {seed}", flush=True)
if args.dry_run:
    for cycle in range(1, args.iterations + 1):
        print(json.dumps(dict(cycle=cycle, frame_id="map", **sample_goal())))
    raise SystemExit(0)

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from nav2_msgs.action import DockRobot, NavigateToPose, UndockRobot
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import Log
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_action_status_default, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rosidl_runtime_py.convert import message_to_ordereddict
from sensor_msgs.msg import BatteryState


class RunStopped(Exception):
    """A condition that requires ending the run before sending another goal."""


stop_signal = None


def request_stop(signum, _frame):
    global stop_signal
    stop_signal = signum


signal.signal(signal.SIGINT, request_stop)
signal.signal(signal.SIGTERM, request_stop)
args.log_dir.mkdir(parents=True, exist_ok=True)
directory = Path(tempfile.mkdtemp(prefix="seggy-docking-", dir=args.log_dir))
print(f"Logs: {directory}", flush=True)

rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
node = rclpy.create_node("seggy_docking_endurance")
clients = {
    "navigate": ActionClient(node, NavigateToPose, "/navigate_to_pose"),
    "dock": ActionClient(node, DockRobot, "/dock_robot"),
    "undock": ActionClient(node, UndockRobot, "/undock_robot"),
}
events = (directory / "events.jsonl").open("w", buffering=1)
summary = (directory / "attempts.csv").open("w", newline="", buffering=1)
csv_rows = csv.DictWriter(summary, fieldnames=[
    "cycle", "attempt", "t", "x", "y", "yaw_rad", "outcome", "phase",
    "status", "error_code", "elapsed_s", "nav_s", "dock_s", "undock_s",
    "charging_dwell_s", "noncharging_dwell_s", "unknown_dwell_s", "charge_confirmation_waived",
    "recovery_undock_s", "detail",
])
csv_rows.writeheader()
cycle_summary = (directory / "cycles.csv").open("w", newline="", buffering=1)
cycle_rows = csv.DictWriter(cycle_summary, fieldnames=[
    "cycle", "t", "x", "y", "yaw_rad", "outcome", "attempts", "phase",
    "status", "error_code", "detail", "recovered",
])
cycle_rows.writeheader()
cycle = attempt = 0
odometry = battery = None
active_actions = {}
latest_odom_pose = None


def record(event, **data):
    events.write(json.dumps(dict(
        wall_time=time.time(), cycle=cycle, attempt=attempt, event=event, **data,
    )) + "\n")


def on_odometry(msg):
    global odometry, latest_odom_pose
    odometry = (time.monotonic(), msg.twist.twist)
    latest_odom_pose = msg


def on_status(msg, name):
    active_actions[name] = any(entry.status in (
        GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING, GoalStatus.STATUS_CANCELING
    ) for entry in msg.status_list)


def record_pose(event, **data):
    if latest_odom_pose is not None:
        data["odometry"] = message_to_ordereddict(latest_odom_pose)
        data["odometry_age_s"] = round(time.monotonic() - odometry[0], 3)
    record(event, **data)


def on_battery(msg):
    global battery
    battery = (time.monotonic(), msg)
    measurements = {}
    for name in ("voltage", "current", "percentage"):
        value = getattr(msg, name)
        measurements[name] = value if math.isfinite(value) else None
    record("battery", status=msg.power_supply_status, **measurements)


def on_log(msg):
    dock_line = ("LiDAR dock " in msg.msg or msg.msg.startswith(("ALIGN:", "DOCK:")))
    dock_logger = msg.name.rsplit(".", 1)[-1] == "docking_server"
    dock_detail = dock_logger and (msg.level >= Log.WARN or msg.msg.lstrip().startswith("xy_cm="))
    if (dock_line and "id=real_v_bay" in msg.msg) or dock_detail:
        record("dock_trace", logger=msg.name, stamp=message_to_ordereddict(msg.stamp),
               message=msg.msg)
        if " arrival " in msg.msg or msg.msg.startswith("ALIGN: result"):
            print(msg.msg, flush=True)


subscriptions = [
    node.create_subscription(Odometry, "/odometry/local", on_odometry, qos_profile_sensor_data),
    node.create_subscription(BatteryState, "/battery/battery_state", on_battery, qos_profile_sensor_data),
    node.create_subscription(Log, "/rosout", on_log, 100),
]


for name in ("/navigate_to_pose", "/navigate_through_poses", "/follow_waypoints",
             "/follow_path", "/dock_robot", "/dock_robot_position", "/undock_robot",
             "/spin", "/backup", "/drive_on_heading", "/assisted_teleop"):
    subscriptions.append(node.create_subscription(
        GoalStatusArray, name + "/_action/status",
        lambda msg, name=name: on_status(msg, name), qos_profile_action_status_default))


def spin():
    rclpy.spin_once(node, timeout_sec=.05)


def check_stop():
    if stop_signal is not None:
        raise RunStopped("Interrupted by signal")


def wait_stationary():
    deadline = time.monotonic() + 8
    still_since = None
    while time.monotonic() < deadline:
        check_stop()
        spin()
        now = time.monotonic()
        if (odometry is not None and now - odometry[0] < .5
                and not any(active_actions.values())):
            twist = odometry[1]
            if math.hypot(twist.linear.x, twist.linear.y) <= .005 and abs(twist.angular.z) <= .01:
                still_since = still_since or now
                if now - still_since >= .5:
                    return
                continue
        still_since = None
    busy = [name for name, active in active_actions.items() if active]
    raise RunStopped(f"Could not confirm idle actions and stationary odometry; active={busy}")


def action(phase, goal, timeout):
    check_stop()
    client = clients["undock" if phase == "recovery_undock" else phase]
    started = time.monotonic()
    deadline = started + timeout
    handle = result_future = None
    cancel_deadline = None
    last_feedback = 0.0
    last_state = None

    def feedback(message):
        nonlocal last_feedback, last_state
        now = time.monotonic()
        state = getattr(message.feedback, "state", None)
        if state != last_state or now - last_feedback >= 1:
            record("feedback", phase=phase, data=message_to_ordereddict(message.feedback))
            last_state, last_feedback = state, now

    print(f"--- Cycle {cycle}/{args.iterations}, attempt {attempt}: {phase}", flush=True)
    record("goal", phase=phase, data=message_to_ordereddict(goal))
    pending = client.send_goal_async(goal, feedback_callback=feedback)
    cancel_requested = False
    rejections = 0
    while True:
        spin()
        now = time.monotonic()
        if handle is None and pending.done():
            handle = pending.result()
            if not handle.accepted:
                rejections += 1
                record("goal_rejected", phase=phase, rejection=rejections)
                check_stop()
                if cancel_deadline is not None or rejections > args.retries:
                    outcome = dict(
                        phase=phase, status=GoalStatus.STATUS_UNKNOWN, error_code=1,
                        detail="Action goal rejected and retry budget exhausted",
                        elapsed_s=round(now - started, 3), success=False, rejected=True,
                        timed_out=cancel_deadline is not None,
                    )
                    record_pose("result", **outcome)
                    return outcome
                print(f"{phase}: action goal rejected. Retrying in 10 seconds "
                      f"({rejections}/{args.retries}).", flush=True)
                retry_at = time.monotonic() + 10
                while time.monotonic() < retry_at:
                    check_stop()
                    spin()
                check_stop()
                if hasattr(goal, "pose"):
                    goal.pose.header.stamp = node.get_clock().now().to_msg()
                record("goal", phase=phase, retry_after_rejection=rejections,
                       data=message_to_ordereddict(goal))
                pending = client.send_goal_async(goal, feedback_callback=feedback)
                deadline = time.monotonic() + timeout
                handle = None
                continue
            result_future = handle.get_result_async()
        if result_future is not None and result_future.done():
            response = result_future.result()
            result = response.result
            if response.status not in (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_ABORTED,
                                       GoalStatus.STATUS_CANCELED):
                raise RunStopped(f"{phase}: nonterminal result status {response.status}")
            outcome = dict(
                phase=phase, status=response.status, error_code=result.error_code,
                detail=result.error_msg, elapsed_s=round(now - started, 3),
                success=(response.status == GoalStatus.STATUS_SUCCEEDED
                         and result.error_code == 0 and getattr(result, "success", True)),
                timed_out=cancel_deadline is not None and stop_signal is None,
                rejected=False,
            )
            record_pose("result", **outcome, result=message_to_ordereddict(result))
            print(f"{phase}: status={outcome['status']} error={outcome['error_code']} "
                  f"elapsed={outcome['elapsed_s']:.1f}s {outcome['detail']}", flush=True)
            return outcome
        if cancel_deadline is None and (stop_signal is not None or now >= deadline):
            cancel_deadline = now + 15
            record("cancel_pending", phase=phase, reason="signal" if stop_signal else "deadline")
            print(f"{phase}: requesting cancellation and waiting for terminal result", flush=True)
        if cancel_deadline is not None:
            if handle is not None and not cancel_requested:
                handle.cancel_goal_async()
                cancel_requested = True
            if now >= cancel_deadline:
                raise RunStopped(f"{phase}: action termination could not be confirmed")


def dwell():
    start = previous = time.monotonic()
    counts = dict(charging=0., noncharging=0., unknown=0.)
    while previous < start + 60:
        check_stop()
        spin()
        now = min(time.monotonic(), start + 60)
        status = "unknown"
        if battery is not None and now - battery[0] <= 3:
            supply = battery[1].power_supply_status
            if supply != BatteryState.POWER_SUPPLY_STATUS_UNKNOWN:
                status = ("charging" if supply == BatteryState.POWER_SUPPLY_STATUS_CHARGING
                          else "noncharging")
        counts[status] += now - previous
        previous = now
    return {f"{status}_dwell_s": round(seconds, 3) for status, seconds in counts.items()}


def pre_approach_failure(result):
    return (result["phase"] == "navigate" or result["rejected"] or (
        not result["timed_out"] and result["status"] == GoalStatus.STATUS_ABORTED
        and (result["error_code"] == DockRobot.Result.FAILED_TO_STAGE
             or (result["error_code"] == DockRobot.Result.FAILED_TO_DETECT_DOCK
                 and result["detail"].startswith("Failed initial dock detection:")))
    ))


def recover(result, row):
    if (result["detail"].startswith("Nav2 state unconfirmed:")
            or (result["phase"] == "dock" and result["error_code"] == DockRobot.Result.TIMEOUT
                and result["detail"] == "ROS request timed out")):
        raise RunStopped("Docking wrapper could not confirm Nav2 state")
    wait_stationary()
    if result["phase"] == "undock" or not pre_approach_failure(result):
        record_pose("recovery_start", failed_action=result)
        retreat = action("recovery_undock", UndockRobot.Goal(
            dock_type="lidar_dock", max_undocking_time=60.
        ), 75)
        row["recovery_undock_s"] = retreat["elapsed_s"]
        check_stop()
        if not retreat["success"] or retreat["timed_out"]:
            raise RunStopped("Recovery undock failed; clearance from the bay is unconfirmed")
        wait_stationary()
        record_pose("recovery_complete")


completed = first_attempt = failed = 0
exit_code = 0
try:
    record("run_start", seed=seed, iterations=args.iterations, retries=args.retries,
           allow_unconfirmed_charge=args.allow_unconfirmed_charge)
    for phase, client in clients.items():
        deadline = time.monotonic() + 10
        while not client.wait_for_server(timeout_sec=.2):
            check_stop()
            if time.monotonic() >= deadline:
                raise RunStopped(f"{phase}: action server unavailable")
    for cycle in range(1, args.iterations + 1):
        pose = sample_goal()
        attempt = 0
        record("cycle_start", pose=dict(frame_id="map", **pose))
        recovered = False
        for attempt in range(1, args.retries + 2):
            row = dict(cycle=cycle, attempt=attempt, **{
                key: pose[key] for key in ("t", "x", "y", "yaw_rad")
            })
            try:
                wait_stationary()
                nav = NavigateToPose.Goal()
                nav.pose.header.frame_id = "map"
                nav.pose.header.stamp = node.get_clock().now().to_msg()
                nav.pose.pose.position.x, nav.pose.pose.position.y = pose["x"], pose["y"]
                nav.pose.pose.orientation.z, nav.pose.pose.orientation.w = pose["qz"], pose["qw"]
                result = action("navigate", nav, 120)
                row["nav_s"] = result["elapsed_s"]
                check_stop()
                if result["success"] and not result["timed_out"]:
                    goal = DockRobot.Goal(
                        use_dock_id=True, dock_id="real_v_bay",
                        navigate_to_staging_pose=True, max_staging_time=90.,
                    )
                    result = action("dock", goal, 240)
                    row["dock_s"] = result["elapsed_s"]
                check_stop()
                waived = (
                    args.allow_unconfirmed_charge
                    and result["phase"] == "dock" and not result["timed_out"]
                    and result["status"] == GoalStatus.STATUS_ABORTED
                    and result["error_code"] == DockRobot.Result.FAILED_TO_CHARGE
                    and result["detail"] == "Charging not confirmed after stopping insertion"
                )
                row["charge_confirmation_waived"] = waived
                if (result["success"] and not result["timed_out"]) or waived:
                    wait_stationary()
                    if waived:
                        record("charge_confirmation_waived", **result)
                        print("Insertion stopped. Charging confirmation waived for this cycle.",
                              flush=True)
                    print("Monitoring charging for 60 seconds.", flush=True)
                    row["phase"] = "dwell"
                    row.update(dwell())
                    result = action("undock", UndockRobot.Goal(
                        dock_type="lidar_dock", max_undocking_time=60.
                    ), 75)
                    row["undock_s"] = result["elapsed_s"]
                row.update({key: result[key] for key in (
                    "phase", "status", "error_code", "elapsed_s", "detail"
                )})
                check_stop()
                if result["success"] and not result["timed_out"]:
                    wait_stationary()
                    row["outcome"] = "completed"
                    completed += 1
                    first_attempt += attempt == 1
                    break
                if (result["phase"] != "undock" and pre_approach_failure(result)
                        and attempt <= args.retries):
                    row["outcome"] = "retry"
                    continue
                record_pose("cycle_failure", failed_action=result)
                failed += 1
                recover(result, row)
                recovered = "recovery_undock_s" in row
                row["outcome"] = "failed"
                print(f"Cycle {cycle} failed during {result['phase']}. "
                      "Continuing with the next sampled pre-staging goal.", flush=True)
                break
            except RunStopped as error:
                row["outcome"] = "stopped"
                row["detail"] = f"{row.get('detail', '')} {error}".strip()
                raise
            finally:
                csv_rows.writerow(row)
                if row.get("outcome") != "retry":
                    report = {key: row[key] for key in (
                        "cycle", "t", "x", "y", "yaw_rad", "outcome", "phase",
                        "status", "error_code", "detail"
                    ) if key in row}
                    report.update(attempts=attempt, recovered=recovered)
                    cycle_rows.writerow(report)
                    record_pose("cycle_end", summary=report)
    exit_code = int(failed > 0)
except (RunStopped, KeyboardInterrupt) as error:
    print(f"Stopped: {error}", flush=True)
    record("run_stopped", reason=str(error))
    exit_code = 128 + stop_signal if stop_signal is not None else 1
finally:
    record("run_end", completed=completed, failed=failed,
           first_attempt=first_attempt, scheduled=args.iterations)
    print(f"Completed {completed}/{args.iterations} cycles, {failed} failed, "
          f"{first_attempt} completed on first attempt.",
          flush=True)
    events.close()
    summary.close()
    cycle_summary.close()
    node.destroy_node()
    rclpy.try_shutdown()
raise SystemExit(exit_code)
PY
