"""Optional named docking integration; merge fresh from persistent source YAMLs."""
import json
import math
import sys
from pathlib import Path
import os
import tempfile
import yaml
from launch.actions import (EmitEvent, ExecuteProcess, GroupAction, SetLaunchConfiguration,
                            RegisterEventHandler, OpaqueFunction)
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start_navigation(context, navigation_actions):
    """Defer the Nav2 dock database until GPS priors have been resolved."""
    if LaunchConfiguration('enable_docking').perform(context).lower() != 'true':
        return navigation_actions
    catalogue_path = LaunchConfiguration('docking_catalogue').perform(context)
    with open(catalogue_path) as stream:
        catalogue = yaml.safe_load(stream)
    mode = catalogue['dock_detector']['ros__parameters'].get('coordinate_mode', 'xy')
    if mode == 'xy':
        return prepare_docking(context) + navigation_actions
    if mode != 'gps':
        raise ValueError(f'Unknown docking coordinate_mode: {mode}')

    # Process-exit handlers run outside the parent launch's namespace scope.
    launch_configurations = dict(context.launch_configurations)
    namespace = LaunchConfiguration('namespace', default='').perform(context).strip('/')
    directory = tempfile.TemporaryDirectory(prefix='gps-docking-')
    output = Path(directory.name) / 'catalogue.yaml'
    resolver = ExecuteProcess(
        cmd=[sys.executable, '-m', 'dock_detector.resolve_gps_docks', catalogue_path, str(output),
             '--namespace', '/' + namespace],
        output='screen')

    def cleanup(_context):
        directory.cleanup()
        return []

    def resolved(event, resolved_context):
        if resolved_context.is_shutdown:
            return []
        if event.returncode or not output.is_file():
            return [EmitEvent(event=Shutdown(reason='GPS dock catalogue resolution failed'))]
        return [GroupAction(
            [OpaqueFunction(function=prepare_docking, args=[output]), *navigation_actions],
            launch_configurations=launch_configurations,
        )]

    return [
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
        RegisterEventHandler(OnProcessExit(target_action=resolver, on_exit=resolved)),
        resolver,
    ]


def prepare_docking(context, resolved_catalogue=None):
    if LaunchConfiguration('enable_docking').perform(context).lower() != 'true':
        return []
    # Optional dependency: other robot bringups do not need detector packages.
    from dock_detector.nav2_config_merger import merge_nav2
    base_path = LaunchConfiguration('nav2_params_file').perform(context)
    catalogue_path = LaunchConfiguration('docking_catalogue').perform(context)
    settings_path = LaunchConfiguration('docking_params_file').perform(context)
    with open(base_path) as stream:
        base = yaml.safe_load(stream)
    with open(resolved_catalogue or catalogue_path) as stream:
        catalogue = yaml.safe_load(stream)
    with open(settings_path) as stream:
        settings = yaml.safe_load(stream)
    merged = merge_nav2(base, catalogue, settings, gps_resolved=resolved_catalogue is not None)
    alignment = settings.get('docking_alignment')
    if alignment is not None:
        server = merged['docking_server']['ros__parameters']
        dock = server['lidar_dock']
        alignment = dict(alignment['ros__parameters'])
        alignment['dock_ids'] = server['docks']
        unknown_docks = alignment.get('docks', {}).keys() - set(server['docks'])
        if unknown_docks:
            raise ValueError(f'Unknown docking alignment overrides: {sorted(unknown_docks)}')
        catalogue_docks = catalogue['dock_detector']['ros__parameters']['docks']
        for dock_id in server['docks']:
            entry = catalogue_docks[dock_id]
            for parameter in ('insertion_max_travel', 'charging_to_stop_delay'):
                if parameter in entry:
                    overrides = alignment.setdefault('docks', {}).setdefault(dock_id, {})
                    overrides[parameter] = entry[parameter]
        for name in ('dock_direction', 'docking_threshold', 'docking_threshold_yaw',
                     'external_detection_timeout', 'selection_timeout',
                     'selection_service', 'detection_topic'):
            alignment[name] = dock[name]
        for name, default in (('fixed_frame', 'odom'), ('base_frame', 'base_link'),
                              ('odom_topic', 'odometry/local')):
            alignment[name] = server.get(name, default)
        alignment['trace_enabled'] = dock.get('trace_enabled', False)
        for name in server['dock_plugins']:
            plugin = server[name]
            plugin['trace_final_yaw_deg'] = plugin['docking_threshold_yaw']
            plugin['docking_threshold_yaw'] = 180.0
    # A runtime launch artifact, not a separately maintained full Nav2 snapshot.
    with tempfile.NamedTemporaryFile(mode='w', prefix='seggy-nav2-docking-', suffix='.yaml', delete=False) as stream:
        yaml.safe_dump(json.loads(json.dumps(merged)), stream, sort_keys=False)
        path = stream.name

    def cleanup(_context):
        if os.path.exists(path):
            os.unlink(path)
        return []

    parameters = dict(catalogue['dock_detector']['ros__parameters'])
    parameters['dock_ids'] = list(parameters['docks'])
    if resolved_catalogue is not None:
        server = merged['docking_server']['ros__parameters']
        staging = {}
        for dock_id in server['docks']:
            dock = server[dock_id]
            plugin = server[dock['type']]
            offset = plugin['staging_x_offset']
            yaw_offset = plugin['staging_yaw_offset']
            x, y, yaw = dock['pose']
            staging[dock_id] = [
                x + offset * math.cos(yaw), y + offset * math.sin(yaw), yaw + yaw_offset]
        parameters['resolved_staging_poses_json'] = json.dumps(staging, allow_nan=False)
    parameters['use_sim_time'] = LaunchConfiguration('use_sim_time').perform(context).lower() == 'true'
    namespace = LaunchConfiguration('namespace', default='').perform(context).strip('/')
    actions = [
        SetLaunchConfiguration('nav2_params_file', path),
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
        Node(package='dock_detector', executable='dock_detector', name='dock_detector',
             namespace='/'+namespace if namespace else '/', parameters=[parameters], output='screen',
             remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')]),
    ]
    if alignment is not None:
        alignment['use_sim_time'] = parameters['use_sim_time']
        actions.extend([
            SetLaunchConfiguration('nav2_dock_action', 'dock_robot_position'),
            Node(package='dock_detector', executable='docking_alignment', name='docking_alignment',
                 namespace='/'+namespace if namespace else '/', parameters=[alignment],
                 output='screen', remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')]),
        ])
    return actions
