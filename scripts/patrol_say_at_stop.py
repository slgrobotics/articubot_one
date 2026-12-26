#!/usr/bin/env python3

"""
Created by OpenAI GPT-6 (Codex). This code was generated
by AI and likely has not been reviewed by a human.

Play speech or a prerecorded WAV at a patrol stop.

Set executable to "articubot_one patrol_say_at_stop.py" in the task YAML.
Set backend to espeak-ng (default), flite, piper, or aplay. The speech
backends require text. Piper requires piper_model and defaults to Python
from ~/piper-env/bin/python. The aplay backend requires audio_file.
With the ROS workspace sourced, run:

    ros2 run articubot_one patrol_say_at_stop.py /path/to/tasks.yaml south_yard 1

The last argument is a one-based task index and defaults to 1. Install the
selected backend on the host running Patrol Commander and give it access to
the audio device. Piper and Flite render temporary WAV files for aplay.
Success means the playback command exits with code 0. Stdout contains only
patrol JSON records. Exit codes 1, 2, and 130 indicate an audio task failure,
invalid configuration, and cancellation, respectively.

Export the MCP capability YAML without running the task:

    python3 scripts/patrol_say_at_stop.py --mcp-describe

Run from the repository root. Describe mode needs no task YAML, stop, or ROS graph.
It writes one YAML document to stdout.
"""

import argparse
from datetime import datetime
import json
import math
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time

import yaml


MCP_DESCRIPTION = """\
mcp:
  - tool: say_with_espeak_ng
    description: Speak text using eSpeak NG on the Patrol Commander host.
    controls_motion: false
    required: [text]
    parameters:
      backend: {type: string, value: espeak-ng}
      text: {type: string, minLength: 1, description: Text to speak.}
      voice: {type: string, default: en-us, description: eSpeak NG voice.}
      words_per_minute: {type: integer, minimum: 80, maximum: 450, default: 175}
      pitch: {type: integer, minimum: 0, maximum: 99, default: 50}
      amplitude: {type: integer, minimum: 0, maximum: 200, default: 100}
      audio_device: {from_task: true, type: [string, "null"], default: null, description: Output device. Null uses the host default.}
      timeout_s: {type: number, exclusiveMinimum: 0, default: 60, description: Maximum speech time in seconds.}

  - tool: say_with_flite
    description: Synthesize speech with Flite and play it through the host speaker.
    controls_motion: false
    required: [text]
    parameters:
      backend: {type: string, value: flite}
      text: {type: string, minLength: 1, description: Text to speak.}
      voice: {type: [string, "null"], default: null, description: Flite voice. Null uses the Flite default.}
      audio_device: {from_task: true, type: [string, "null"], default: null, description: ALSA output device. Null uses the host default.}
      timeout_s: {type: number, exclusiveMinimum: 0, default: 60, description: Maximum synthesis and playback time in seconds.}

  - tool: say_with_piper
    description: Synthesize speech with Piper and play it through the host speaker.
    controls_motion: false
    required: [text, piper_model]
    parameters:
      backend: {type: string, value: piper}
      text: {type: string, minLength: 1, description: Text to speak.}
      piper_python: {from_task: true, path: true, type: string, default: "~/piper-env/bin/python", description: Interpreter with Piper installed.}
      piper_model: {from_task: true, path: true, type: string, minLength: 1, description: Path to the ONNX voice model.}
      audio_device: {from_task: true, type: [string, "null"], default: null, description: ALSA output device. Null uses the host default.}
      timeout_s: {type: number, exclusiveMinimum: 0, default: 60, description: Maximum synthesis and playback time in seconds.}

  - tool: play_with_aplay
    description: Play a prerecorded WAV through the host speaker.
    controls_motion: false
    required: [audio_file]
    parameters:
      backend: {type: string, value: aplay}
      audio_file: {from_task: true, path: true, type: string, minLength: 1, description: Path to the WAV file.}
      audio_device: {from_task: true, type: [string, "null"], default: null, description: ALSA output device. Null uses the host default.}
      timeout_s: {type: number, exclusiveMinimum: 0, default: 60, description: Maximum playback time in seconds.}
"""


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

    backend = task.get('backend', 'espeak-ng')
    if backend not in ('espeak-ng', 'flite', 'piper', 'aplay'):
        raise ValueError('backend must be espeak-ng, flite, piper, or aplay')
    settings = {
        'name': task.get('name', stop),
        'backend': backend,
        'audio_device': task.get('audio_device'),
        'timeout_s': task.get('timeout_s', 60),
    }
    if backend != 'aplay':
        settings['text'] = task['text']
    if backend == 'espeak-ng':
        settings.update(
            voice=task.get('voice', 'en-us'),
            words_per_minute=task.get('words_per_minute', 175),
            pitch=task.get('pitch', 50),
            amplitude=task.get('amplitude', 100),
        )
    elif backend == 'flite':
        settings['voice'] = task.get('voice')
    elif backend == 'piper':
        settings['piper_python'] = task.get('piper_python', '~/piper-env/bin/python')
        settings['piper_model'] = task['piper_model']
    else:
        settings['audio_file'] = task['audio_file']

    optional_strings = {'audio_device'}
    if backend == 'flite':
        optional_strings.add('voice')
    for key in ('name', 'text', 'voice', 'audio_device', 'piper_python', 'piper_model', 'audio_file'):
        if key not in settings or (key in optional_strings and settings[key] is None):
            continue
        value = settings[key]
        if not isinstance(value, str) or not value.strip() or '\x00' in value:
            raise ValueError(f'{key} must be a nonempty string without NUL characters')

    for key in ('piper_python', 'piper_model', 'audio_file'):
        if key in settings:
            expanded = Path(settings[key]).expanduser()
            settings[key] = str(path.absolute().parent / expanded)

    if backend == 'espeak-ng':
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


class AudioError(Exception):
    def __init__(self, code, message):
        super().__init__(message)
        self.code = code


def run_stage(command, tool, stage, deadline, canceled, progress, text=None):
    if canceled():
        raise AudioError('canceled', 'audio task canceled')
    if time.monotonic() >= deadline:
        raise AudioError('timeout', 'audio task exceeded timeout_s')
    progress(stage)
    try:
        process = subprocess.Popen(
            command, stdin=subprocess.PIPE if text is not None else subprocess.DEVNULL,
            stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
    except FileNotFoundError:
        raise AudioError(f'{tool}_missing', f'{command[0]} not found') from None
    with process:
        next_report = time.monotonic() + 2.0
        try:
            while True:
                if canceled():
                    raise AudioError('canceled', 'audio task canceled')
                now = time.monotonic()
                if now >= deadline:
                    raise AudioError('timeout', 'audio task exceeded timeout_s')
                try:
                    _, stderr = process.communicate(input=text, timeout=min(0.2, deadline - now))
                except subprocess.TimeoutExpired:
                    text = None
                    if time.monotonic() >= next_report:
                        progress(stage)
                        next_report = time.monotonic() + 2.0
                    continue
                if canceled():
                    raise AudioError('canceled', 'audio task canceled')
                if process.returncode != 0:
                    detail = stderr.decode('utf-8', errors='replace').strip()
                    message = f'{tool} exited with code {process.returncode}'
                    raise AudioError(f'{tool}_failed', f'{message}: {detail}' if detail else message)
                return
        finally:
            stop_speech(process)


def play_audio(settings, deadline, canceled, progress):
    backend = settings['backend']
    device = settings['audio_device']
    text = settings.get('text', '').encode('utf-8')

    def play_file(filename):
        command = ['aplay', '-q']
        if device is not None:
            command.extend(['-D', device])
        command.append(str(filename))
        run_stage(command, 'aplay', 'playing audio', deadline, canceled, progress)

    if backend == 'espeak-ng':
        command = [
            'espeak-ng', '-b', '1', '--stdin', '-v', settings['voice'],
            '-s', str(settings['words_per_minute']), '-p', str(settings['pitch']),
            '-a', str(settings['amplitude']),
        ]
        if device is not None:
            command.extend(['-d', device])
        run_stage(command, 'espeak', 'speaking with eSpeak NG', deadline, canceled, progress, text)
    elif backend == 'aplay':
        play_file(settings['audio_file'])
    else:
        with tempfile.TemporaryDirectory(prefix='patrol-speech-') as directory:
            wav = Path(directory) / 'speech.wav'
            if backend == 'piper':
                command = [settings['piper_python'], '-m', 'piper', '-m',
                           settings['piper_model'], '-f', str(wav)]
                run_stage(command, 'piper', 'synthesizing with Piper', deadline, canceled,
                          progress, text + b'\n')
            else:
                source = Path(directory) / 'speech.txt'
                source.write_bytes(text)
                command = ['flite']
                if settings['voice'] is not None:
                    command.extend(['-voice', settings['voice']])
                command.extend(['-f', str(source), '-o', str(wav)])
                run_stage(command, 'flite', 'synthesizing with Flite', deadline, canceled, progress)
            play_file(wav)


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--mcp-describe', action='store_true',
                        help='Print the MCP capability YAML and exit')
    parser.add_argument('tasks_file', nargs='?', type=Path)
    parser.add_argument('stop', nargs='?', help='Stop name under stops in the YAML')
    parser.add_argument('task_index', nargs='?', type=int, default=1,
                        help='One-based task position at the stop (default: 1)')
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
    except (AttributeError, KeyError, OSError, OverflowError, RuntimeError, TypeError, ValueError, yaml.YAMLError) as error:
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
           f'{timestamp()} {label} — started audio task')
    emit_event('patrol_task_start', args.stop, name, log, elapsed_s=0.0)

    def progress(message, complete=None):
        elapsed = time.monotonic() - started
        emit_event('patrol_task_progress', args.stop, name,
                   f'{label} — {message} | elapsed={elapsed:.1f} s',
                   elapsed_s=round(elapsed, 3), eta_s=0 if complete == 100 else None,
                   percent_complete=complete)

    progress(f"starting {settings['backend']}", 0.0)
    exit_code, error_code, error_message = 0, None, None
    try:
        play_audio(settings, started + settings['timeout_s'], lambda: canceled, progress)
    except AudioError as error:
        exit_code = 130 if error.code == 'canceled' else 1
        error_code, error_message = error.code, str(error)
    except OSError as error:
        exit_code, error_code, error_message = 1, 'audio_failed', str(error)

    if exit_code == 0:
        progress('audio complete', 100.0)
    elapsed = time.monotonic() - started
    log = f'{timestamp()} {label} — {error_message or "audio complete"} | elapsed={elapsed:.1f} s'
    emit_event('patrol_task_finish', args.stop, name, log, elapsed_s=round(elapsed, 3),
               exit_code=exit_code, error_code=error_code, error_message=error_message)
    return exit_code


if __name__ == '__main__':
    sys.exit(main())
