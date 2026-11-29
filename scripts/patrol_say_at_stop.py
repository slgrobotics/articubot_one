#!/usr/bin/env python3
"""
Speak a configured message at a patrol stop using eSpeak NG.

Set executable to "articubot_one patrol_say_at_stop.py" and set text in the task YAML.
Optional settings are voice (en-us), words_per_minute (175), pitch (50),
amplitude (100), audio_device (system default), and timeout_s (60 seconds).
With the ROS workspace sourced, run:

    ros2 run articubot_one patrol_say_at_stop.py /path/to/tasks.yaml south_yard 1

The last argument selects a one-based task position and defaults to 1.
Install espeak-ng on the host running Patrol Commander and give that process
access to the audio device. The task uses real time and needs no robot.
Success means eSpeak NG played the message and exited with code 0.
Stdout contains only patrol JSON records. Exit codes 1, 2, and 130 indicate
speech failure, invalid configuration, and cancellation, respectively.
"""

import argparse
from datetime import datetime
import json
import math
from pathlib import Path
import signal
import subprocess
import sys
import time

import yaml


def timestamp():
    now = datetime.now().astimezone()
    return f'{now:%Y-%m-%d} {now.hour % 12 or 12}:{now:%M:%S %p %Z}'


def emit_event(event, stop, name, log, **fields):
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
        'text': task['text'],
        'voice': task.get('voice', 'en-us'),
        'words_per_minute': task.get('words_per_minute', 175),
        'pitch': task.get('pitch', 50),
        'amplitude': task.get('amplitude', 100),
        'audio_device': task.get('audio_device'),
        'timeout_s': task.get('timeout_s', 60),
    }
    for key in ('name', 'text', 'voice', 'audio_device'):
        value = settings[key]
        if key == 'audio_device' and value is None:
            continue
        if not isinstance(value, str) or not value.strip() or '\x00' in value:
            raise ValueError(f'{key} must be a nonempty string without NUL characters')

    for key, lower, upper in (
        ('words_per_minute', 80, 450), ('pitch', 0, 99), ('amplitude', 0, 200)
    ):
        value = settings[key]
        if type(value) is not int or not lower <= value <= upper:
            raise ValueError(f'{key} must be an integer from {lower} to {upper}')
    timeout = settings['timeout_s']
    if type(timeout) not in (int, float) or not math.isfinite(timeout) or timeout <= 0:
        raise ValueError('timeout_s must be a finite positive number')
    return settings


def stop_speech(process):
    if process.poll() is None:
        process.terminate()
        try:
            process.wait(timeout=1)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()


def speak(settings, canceled, progress):
    command = [
        'espeak-ng', '-b', '1', '--stdin',
        '-v', settings['voice'],
        '-s', str(settings['words_per_minute']),
        '-p', str(settings['pitch']),
        '-a', str(settings['amplitude']),
    ]
    if settings['audio_device'] is not None:
        command.extend(['-d', settings['audio_device']])

    timeout = settings['timeout_s']
    if canceled():
        return 130, 'canceled', 'speech canceled'
    with subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.DEVNULL,
                          stderr=subprocess.PIPE) as process:
        deadline = time.monotonic() + timeout
        next_report = time.monotonic() + 2.0
        text = settings['text'].encode('utf-8')
        try:
            while True:
                if canceled():
                    return 130, 'canceled', 'speech canceled'
                now = time.monotonic()
                if now >= deadline:
                    return 1, 'timeout', f'speech exceeded timeout_s={timeout:g}'
                try:
                    _, stderr = process.communicate(input=text, timeout=min(0.2, deadline - now))
                except subprocess.TimeoutExpired:
                    text = None
                    if time.monotonic() >= next_report:
                        progress('speaking')
                        next_report = time.monotonic() + 2.0
                    continue
                if canceled():
                    return 130, 'canceled', 'speech canceled'
                if process.returncode != 0:
                    detail = stderr.decode('utf-8', errors='replace').strip()
                    message = f'espeak-ng exited with code {process.returncode}'
                    return 1, 'espeak_failed', f'{message}: {detail}' if detail else message
                return 0, None, None
        finally:
            stop_speech(process)


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('tasks_file', type=Path)
    parser.add_argument('stop', help='Stop name under stops in the YAML')
    parser.add_argument('task_index', nargs='?', type=int, default=1,
                        help='One-based task position at the stop (default: 1)')
    args = parser.parse_args()
    cli_log = (f'CLI arguments: tasks_file={str(args.tasks_file)!r}, stop={args.stop!r}, '
               f'task_index={args.task_index}')
    try:
        settings = load_task(args.tasks_file, args.stop, args.task_index)
    except (AttributeError, KeyError, OSError, OverflowError, TypeError, ValueError, yaml.YAMLError) as error:
        message = f'{args.tasks_file}, stop {args.stop!r}: {error}'
        emit_event('patrol_task_finish', args.stop, None, f'{cli_log}\n{message}',
                   elapsed_s=0.0, exit_code=2, error_code='invalid_configuration',
                   error_message=message)
        return 2

    canceled = False

    def interrupt(_signum, _frame):
        nonlocal canceled
        canceled = True

    signal.signal(signal.SIGINT, interrupt)
    signal.signal(signal.SIGTERM, interrupt)
    name = settings['name']
    label = f'{args.stop}: {name}'
    started = time.monotonic()
    effective = ', '.join(f'{key}={value!r}' for key, value in settings.items())
    log = (f'{cli_log}\nYAML settings for {args.stop!r}: {effective}\n'
           f'{timestamp()} {label} — started speech')
    emit_event('patrol_task_start', args.stop, name, log, elapsed_s=0.0)

    def progress(message, complete=None):
        elapsed = time.monotonic() - started
        emit_event('patrol_task_progress', args.stop, name,
                   f'{label} — {message} | elapsed={elapsed:.1f} s',
                   elapsed_s=round(elapsed, 3), eta_s=0 if complete == 100 else None,
                   percent_complete=complete)

    progress('starting eSpeak NG', 0.0)
    try:
        exit_code, error_code, error_message = speak(settings, lambda: canceled, progress)
    except FileNotFoundError:
        exit_code, error_code, error_message = 1, 'espeak_missing', 'espeak-ng not found on PATH'
    except OSError as error:
        exit_code, error_code, error_message = 1, 'espeak_failed', str(error)

    if exit_code == 0:
        progress('speech complete', 100.0)
    elapsed = time.monotonic() - started
    log = f'{timestamp()} {label} — {error_message or "speech complete"} | elapsed={elapsed:.1f} s'
    emit_event('patrol_task_finish', args.stop, name, log, elapsed_s=round(elapsed, 3),
               exit_code=exit_code, error_code=error_code, error_message=error_message)
    return exit_code


if __name__ == '__main__':
    sys.exit(main())
