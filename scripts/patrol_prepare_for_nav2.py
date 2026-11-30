#!/usr/bin/env python3
"""
Stow the arm before a commander-owned move, or succeed in explicit stub mode.

Set executable to "articubot_one patrol_prepare_for_nav2.py" in the
prepare_for_nav2 task entry. Set stub: true on a robot without an arm.
Real mode requires arm_action and arm_action_type for a ROS 2 named-operation
action. The script sets operation_field (default: operation) to operation
(default: stow) and waits for the controller to report successful completion.
The arm action server owns the fold trajectory and its safety checks.
During patrol preparation, a failed or unconfirmed stow is logged as a warning
and travel can proceed. Other invocations report the stow result directly.

With the ROS workspace sourced, run this from a stationary robot:

    ros2 run articubot_one patrol_prepare_for_nav2.py /path/to/tasks.yaml prepare_for_nav2 1

The one-based task index defaults to 1. Stdout contains patrol JSON events.
Exit 0 releases patrol preparation or confirms a successful on-demand stow.
Exit 1 reports an on-demand operation failure, 2 reports invalid configuration,
3 reports an unconfirmed arm stop on demand, and 130 reports cancellation.

Export the MCP capability YAML without running the task:

    python3 scripts/patrol_prepare_for_nav2.py --mcp-describe

Run from the repository root. Describe mode needs no task YAML, stop, or ROS graph.
It writes one YAML document to stdout.
"""

import argparse
from datetime import datetime
import json
import math
from pathlib import Path
import signal
import sys
import time

import yaml


MCP_DESCRIPTION = """\
mcp:
  - tool: stow_arm
    description: Run the configured arm stow operation and wait for confirmation.
    required: [arm_action, arm_action_type]
    parameters:
      stub: {type: boolean, value: false}
      arm_action: {from_task: true, type: string, minLength: 1, description: ROS 2 named-operation action endpoint.}
      arm_action_type: {from_task: true, type: string, minLength: 1, description: ROS 2 action interface in package/action/ActionName format.}
      operation: {type: string, value: stow}
      operation_field: {from_task: true, type: string, default: operation, description: Goal string field that receives the operation name.}
      timeout_s: {type: number, exclusiveMinimum: 0, default: 20, description: Time limit for the stow operation in seconds.}

  - tool: prepare_for_nav2_stub
    configured_only: true
    description: Confirm preparation immediately in an armless test setup.
    parameters:
      stub: {type: boolean, value: true}
      timeout_s: {type: number, exclusiveMinimum: 0, default: 20, description: Time limit in seconds.}
"""


def timestamp():
    now = datetime.now().astimezone()
    return f'{now:%Y-%m-%d} {now.hour % 12 or 12}:{now:%M:%S %p %Z}'


def emit(event, stop, name, log, **fields):
    record = {'event': event, 'version': 1, 'stop': stop, 'name': name, 'log': log, **fields}
    print(json.dumps(record, separators=(',', ':'), allow_nan=False), flush=True)


def load_task(path, stop, index):
    task = yaml.safe_load(path.read_text(encoding='utf-8'))['stops'][stop]
    if isinstance(task, list):
        if not 1 <= index <= len(task):
            raise ValueError(f'task_index must be between 1 and {len(task)}')
        task = task[index - 1]
    elif index != 1:
        raise ValueError('a single-task mapping only supports task_index 1')

    settings = {
        'name': task.get('name', stop),
        'stub': task.get('stub', False),
        'timeout_s': task.get('timeout_s', 20),
    }
    if type(settings['stub']) is not bool:
        raise ValueError('stub must be a boolean')
    timeout = settings['timeout_s']
    if type(timeout) not in (int, float) or not math.isfinite(timeout) or timeout <= 0:
        raise ValueError('timeout_s must be a finite positive number')
    if not settings['stub']:
        settings.update(
            arm_action=task['arm_action'],
            arm_action_type=task['arm_action_type'],
            operation_field=task.get('operation_field', 'operation'),
            operation=task.get('operation', 'stow'),
        )
    for key, value in settings.items():
        if key not in ('stub', 'timeout_s') and (
            not isinstance(value, str) or not value.strip() or '\x00' in value
        ):
            raise ValueError(f'{key} must be a nonempty string without NUL characters')
    return settings


def wait_for(executor, condition, deadline, interrupted):
    while not condition():
        remaining = deadline - time.monotonic()
        if interrupted() or remaining <= 0:
            return False
        executor.spin_once(timeout_sec=min(remaining, 0.1))
    return not interrupted() and time.monotonic() < deadline


def stow(settings, deadline, interrupted, progress):
    import rclpy
    from action_msgs.msg import GoalStatus
    from rclpy.action import ActionClient
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.signals import SignalHandlerOptions
    from rosidl_runtime_py.utilities import get_action

    action_type = get_action(settings['arm_action_type'])
    goal = action_type.Goal()
    field = settings['operation_field']
    if goal.get_fields_and_field_types().get(field) != 'string':
        raise ValueError(f'{field!r} must be a string field in the arm action goal')
    setattr(goal, field, settings['operation'])

    node = None
    executor = None
    response = None
    result = None
    try:
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        node = rclpy.create_node('patrol_prepare_for_nav2')
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        client = ActionClient(node, action_type, settings['arm_action'])
        progress(f"waiting for arm action {settings['arm_action']}")
        if not wait_for(executor, client.server_is_ready, deadline, interrupted):
            return ((130, 'canceled', 'arm preparation canceled') if interrupted() else
                    (1, 'arm_unavailable', 'arm action unavailable before timeout'))

        progress(f"requesting arm operation {settings['operation']!r}")
        response = client.send_goal_async(goal)
        if wait_for(executor, response.done, deadline, interrupted):
            handle = response.result()
            if not handle.accepted:
                return 1, 'arm_goal_rejected', 'arm controller rejected the operation'
            result = handle.get_result_async()
            if wait_for(executor, result.done, deadline, interrupted):
                completed = result.result()
                if (completed.status == GoalStatus.STATUS_SUCCEEDED and
                        getattr(completed.result, 'success', True)):
                    return 0, None, 'arm stow completed'
                if completed.status in (GoalStatus.STATUS_ABORTED, GoalStatus.STATUS_CANCELED,
                                        GoalStatus.STATUS_SUCCEEDED):
                    return 1, 'stow_failed', f'arm operation failed (status {completed.status})'

        progress('waiting for the arm operation to stop')
        cleanup_deadline = time.monotonic() + 2.5
        if wait_for(executor, response.done, cleanup_deadline, lambda: False):
            handle = response.result()
            if handle.accepted:
                if result is None:
                    result = handle.get_result_async()
                if not result.done():
                    handle.cancel_goal_async()
                if (not wait_for(executor, result.done, cleanup_deadline, lambda: False) or
                        result.result().status not in (
                            GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_CANCELED,
                            GoalStatus.STATUS_ABORTED)):
                    return 3, 'arm_stop_unconfirmed', 'arm operation stop was not confirmed'
        else:
            return 3, 'arm_stop_unconfirmed', 'arm goal response was not received'
        if interrupted():
            return 130, 'canceled', 'arm preparation canceled'
        return 1, 'stow_timeout', 'arm operation did not complete before timeout'
    except Exception as error:
        if response is not None:
            return 3, 'arm_stop_unconfirmed', f'arm operation state unknown: {error}'
        return 1, 'arm_action_failed', str(error)
    finally:
        if executor is not None:
            executor.shutdown()
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--mcp-describe', action='store_true',
                        help='Print the MCP capability YAML and exit')
    parser.add_argument('tasks_file', nargs='?', type=Path)
    parser.add_argument('stop', nargs='?')
    parser.add_argument('task_index', nargs='?', type=int, default=1)
    args = parser.parse_args()
    if args.mcp_describe:
        if args.tasks_file is not None:
            parser.error('--mcp-describe must be used by itself')
        print(MCP_DESCRIPTION, end='')
        return 0
    if args.tasks_file is None or args.stop is None:
        parser.error('tasks_file and stop are required unless using --mcp-describe')
    cli_log = (f'CLI arguments: tasks_file={str(args.tasks_file)!r}, stop={args.stop!r}, '
               f'task_index={args.task_index}')
    try:
        settings = load_task(args.tasks_file, args.stop, args.task_index)
    except (AttributeError, KeyError, OSError, OverflowError, TypeError, ValueError, yaml.YAMLError) as error:
        message = f'{args.tasks_file}, stop {args.stop!r}: {error}'
        emit('patrol_task_finish', args.stop, None, f'{cli_log}\n{message}',
             elapsed_s=0.0, exit_code=2, error_code='invalid_configuration', error_message=message)
        return 2

    canceled = False

    def interrupt(_signum, _frame):
        nonlocal canceled
        canceled = True

    signal.signal(signal.SIGTERM, interrupt)
    signal.signal(signal.SIGINT, interrupt)
    started = time.monotonic()
    name = settings['name']
    effective = ', '.join(f'{key}={value!r}' for key, value in settings.items())
    emit('patrol_task_start', args.stop, name,
         f'{cli_log}\nYAML settings for {args.stop!r}: {effective}\n{timestamp()} {name} — started',
         elapsed_s=0.0)

    def progress(message, complete=None):
        emit('patrol_task_progress', args.stop, name, f'{name} — {message}',
             elapsed_s=round(time.monotonic() - started, 3),
             eta_s=0 if complete == 100 else None, percent_complete=complete)

    if settings['stub']:
        code, error, message = 0, None, 'Arm preparation skipped: stub mode enabled'
    else:
        try:
            code, error, message = stow(
                settings, started + settings['timeout_s'], lambda: canceled, progress)
        except (ImportError, AttributeError, ValueError) as exc:
            code, error, message = 2, 'invalid_arm_interface', str(exc)
    stow_confirmed = code == 0 and not settings['stub']
    warning = None
    if args.stop == 'prepare_for_nav2' and code in (1, 3):
        warning = error
        if canceled:
            code, error = 130, 'canceled'
            message = f'Stow interrupted ({message})'
        else:
            code, error = 0, None
            message = f'WARNING: Continuing without stow confirmation ({message})'
    if code == 0:
        progress(message, None if warning else 100)
    emit('patrol_task_finish', args.stop, name, f'{timestamp()} {name} — {message}',
         elapsed_s=round(time.monotonic() - started, 3), exit_code=code, error_code=error,
         error_message=message if error else None, warning_code=warning,
         stow_confirmed=stow_confirmed)
    return code


if __name__ == '__main__':
    sys.exit(main())
