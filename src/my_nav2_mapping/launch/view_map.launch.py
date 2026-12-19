"""View a saved PCD/snapshot without Gazebo, TF publishers or live mapping."""
import json
import os
from pathlib import Path
import re

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import OpaqueFunction, SetEnvironmentVariable
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


_JSONC_TOKEN = re.compile(r'"(?:\\.|[^"\\])*"|//[^\n]*|/\*[\s\S]*?\*/')


def _strip_json_comments(text):
    def replace(match):
        token = match.group(0)
        return token if token.startswith('"') else '\n' * token.count('\n')

    return _JSONC_TOKEN.sub(replace, text)


def _view_setup(context):
    share = Path(get_package_share_directory('my_nav2_mapping'))
    config = Path(
        context.environment.get('MY_NAV2_LAUNCH_CONFIG') or share / 'config/launch.json').resolve()
    try:
        settings = json.loads(_strip_json_comments(config.read_text(encoding='utf-8-sig')))
    except (OSError, ValueError) as error:
        raise RuntimeError(f'Cannot read {config}: {error}') from error
    if not isinstance(settings, dict):
        raise RuntimeError(f'{config} must contain a JSON object.')
    map_file = settings.get('view_map_file')
    frame = settings.get('view_map_frame')
    rviz = settings.get('rviz')
    local_only = settings.get('local_only')
    if not isinstance(map_file, str) or not map_file.strip():
        raise RuntimeError(f'{config}: set "view_map_file" to a snapshot directory or a PCD file.')
    if not isinstance(frame, str) or not frame.strip() or not isinstance(rviz, bool):
        raise RuntimeError(f'{config}: set "view_map_frame" to a nonempty string and "rviz" to true or false.')
    if not isinstance(local_only, bool):
        raise RuntimeError(f'{config}: "local_only" must be a JSON boolean.')
    path = config.parent / Path(os.path.expandvars(map_file.strip())).expanduser()
    if not path.exists():
        raise RuntimeError(f'{config}: map path does not exist: {path}')
    if path.is_dir():
        metadata = path / 'metadata.yaml'
        if not metadata.exists():
            metadata = path / 'session.yaml'
        with metadata.open(encoding='utf-8') as stream:
            frame = yaml.safe_load(stream)['frame_id']
    actions = [
        SetEnvironmentVariable('ROS_LOCALHOST_ONLY', '1' if local_only else '0'),
        Node(package='my_nav2_mapping', executable='cloud_mapper', name='cloud_mapper',
             parameters=[{'load_path': str(path), 'map_frame': ParameterValue(frame, value_type=str),
                          'localize_on_load': False, 'max_voxels': 5000000, 'use_sim_time': False}],
             output='screen'),
    ]
    if rviz:
        actions.append(Node(package='rviz2', executable='rviz2',
                            arguments=['-d', str(share / 'rviz/mapping.rviz'), '-f', frame],
                            output='screen'))
    return actions


def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=_view_setup)])
