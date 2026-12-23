"""Standalone launch file for replaying M2DGR real-vehicle bags with GICP + IMU + Dynamic Filter + 3D Mapper."""

import math
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler, Shutdown, TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _as_bool(value: str) -> bool:
    return value.strip().lower() in ('1', 'true', 'yes', 'on')


_DATASET_PRESETS = {
    'm2dgr': {
        'params_file': 'm2dgr_params.yaml',
        'points_topic': '/velodyne_points',
        'imu_topic': '/handsfree/imu',
        'lidar_frame': 'velodyne',
        'imu_frame': 'imu_link',
        'deskew': True,
        # M2DGR 官方外参静态 TF 树：
        #   base_footprint (地面 z=0) -> imu_link (z=0.72 m) -> velodyne ([0.27255, -0.00053, 0.17954]，离地 ~0.90 m)
        'base_to_imu_args': ['--x', '0.0', '--y', '0.0', '--z', '0.72', '--roll', '0.0', '--pitch', '0.0', '--yaw', '0.0'],
        'imu_to_lidar_args': [
            '--x', '0.27255', '--y', '-0.00053', '--z', '0.17954',
            '--roll', '0.0', '--pitch', '0.0', '--yaw', '0.0',
        ],
        'base_to_lidar_xyz': [0.27255, -0.00053, 0.72 + 0.17954],
    },
    'kitti': {
        'params_file': 'kitti_params.yaml',
        'points_topic': '/velodyne_points',
        'imu_topic': '/kitti/imu',
        'lidar_frame': 'velodyne',
        'imu_frame': 'imu_link',
        'deskew': False,
        # KITTI 2011_09_30 官方外参（calib_imu_to_velo.txt 的逆变换），velodyne 离地 ~1.73 m
        'base_to_imu_args': ['--x', '0.0', '--y', '0.0', '--z', '0.93', '--roll', '0.0', '--pitch', '0.0', '--yaw', '0.0'],
        'imu_to_lidar_args': [
            '--x', '0.810544', '--y', '-0.307054', '--z', '0.802724',
            '--roll', '-0.014824', '--pitch', '0.002036', '--yaw', '0.000755',
        ],
        'base_to_lidar_xyz': [0.810544, -0.307054, 0.93 + 0.802724],
    },
    'hilti': {
        'params_file': 'hilti_params.yaml',
        'points_topic': '/hesai/pandar',
        'imu_topic': '/alphasense/imu',
        'lidar_frame': 'PandarXT-32',
        'imu_frame': 'imu_sensor_frame',
        'deskew': True,
        # Hilti 2022 官方标定外参：旋转将 +Z_base 对齐世界垂向 (+Z_lidar)，零平移使 base_footprint 与官方 IMU 真值原点重合
        'base_to_imu_args': [
            '--x', '0.0', '--y', '0.0', '--z', '0.0',
            '--qx', '0.7071068', '--qy', '-0.7071068', '--qz', '0.0', '--qw', '0.0',
        ],
        'imu_to_lidar_args': [
            '--x', '-0.001', '--y', '-0.00855', '--z', '0.055',
            '--qx', '0.7071068', '--qy', '-0.7071068', '--qz', '0.0', '--qw', '0.0',
        ],
        'base_to_lidar_xyz': [0.00855, 0.001, -0.055],
    },
}


def _launch_setup(context):
    share = Path(get_package_share_directory('my_m2dgr_bringup'))
    dataset = LaunchConfiguration('dataset').perform(context).strip().lower() or 'm2dgr'
    if dataset not in _DATASET_PRESETS:
        raise ValueError(f'dataset must be one of {tuple(_DATASET_PRESETS)}, got {dataset!r}')
    preset = _DATASET_PRESETS[dataset]
    frontend = LaunchConfiguration('frontend').perform(context).strip().lower()
    if frontend not in ('', 'gicp', 'ieskf'):
        raise ValueError('frontend must be gicp or ieskf')
    config_dir = Path(LaunchConfiguration('config_dir').perform(context) or share / 'config')
    default_params = config_dir / preset['params_file']
    params_override = LaunchConfiguration('params_file').perform(context).strip()
    params_file = params_override or str(default_params)
    bag_path = LaunchConfiguration('bag').perform(context).strip()
    frontend_params = [params_file]
    mapper_params = [params_file]
    planar = _as_bool(LaunchConfiguration('planar').perform(context))
    use_imu = _as_bool(LaunchConfiguration('use_imu').perform(context))
    yaml_cfg = yaml.safe_load(Path(params_file).read_text()) or {}
    yaml_frontend = yaml_cfg.get('gicp_frontend', {}).get('ros__parameters', {}).get('frontend', 'gicp')
    if not frontend and yaml_frontend == 'ieskf' and (not use_imu or planar):
        frontend = 'gicp'
        print(
            f'[m2dgr_replay] Auto-switched frontend from ieskf to gicp '
            f'(use_imu={use_imu}, planar={planar})',
            flush=True,
        )
    selected_frontend = frontend or yaml_frontend
    if not params_override and dataset == 'm2dgr' and Path(bag_path).name == 'gate_01_ros2':
        if selected_frontend == 'ieskf':
            gate_preset = str(config_dir / 'gate_01_ieskf.yaml')
            frontend_params.append(gate_preset)
            mapper_params.append(gate_preset)
    gt_file = LaunchConfiguration('gt_file').perform(context).strip()
    output_traj = LaunchConfiguration('output_traj').perform(context).strip()
    archive_dir = LaunchConfiguration('archive_dir').perform(context).strip()
    if archive_dir:
        archive_dir = str(Path(archive_dir).expanduser().resolve())
    reference = LaunchConfiguration('load_path').perform(context).strip()
    if not reference:
        reference = yaml_cfg.get(
            'cloud_mapper', {}).get('ros__parameters', {}).get('load_path', '')
    if reference:
        reference = str(Path(reference).expanduser().resolve())
        if not Path(reference).exists():
            raise ValueError(f'Historical map does not exist: {reference}')
    start_offset = float(LaunchConfiguration('start_offset').perform(context))
    if not math.isfinite(start_offset) or start_offset < 0:
        raise ValueError('start_offset must be finite and nonnegative')
    rate = LaunchConfiguration('rate').perform(context).strip() or '1.0'
    deskew_arg = LaunchConfiguration('deskew').perform(context).strip()
    deskew = _as_bool(deskew_arg) if deskew_arg else preset['deskew']
    enable_dynamic_filter = _as_bool(LaunchConfiguration('dynamic_filter').perform(context))
    enable_loop_closure = _as_bool(LaunchConfiguration('loop_closure').perform(context))
    use_rviz = _as_bool(LaunchConfiguration('rviz').perform(context))
    points_topic = LaunchConfiguration('points_topic').perform(context).strip() or preset['points_topic']
    imu_topic_arg = LaunchConfiguration('imu_topic').perform(context).strip()
    imu_topic = imu_topic_arg or preset['imu_topic']
    lidar_frame = LaunchConfiguration('lidar_frame').perform(context).strip() or preset['lidar_frame']
    imu_frame = LaunchConfiguration('imu_frame').perform(context).strip() or preset['imu_frame']

    base_to_imu_args = preset['base_to_imu_args']
    imu_to_lidar_args = preset['imu_to_lidar_args']

    actions = [
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='tf_base_to_imu',
            arguments=base_to_imu_args + ['--frame-id', 'base_footprint', '--child-frame-id', imu_frame],
            parameters=[{'use_sim_time': True}],
            output='screen',
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='tf_imu_to_lidar',
            arguments=imu_to_lidar_args + ['--frame-id', imu_frame, '--child-frame-id', lidar_frame],
            parameters=[{'use_sim_time': True}],
            output='screen',
        ),
        Node(
            package='my_nav2_frontend',
            executable='gicp_frontend',
            name='gicp_frontend',
            parameters=frontend_params + [
                {
                    'use_sim_time': True,
                    'points_topic': points_topic,
                    'imu_topic': imu_topic,
                    **({'frontend': frontend} if frontend else {}),
                    'use_imu': use_imu,
                    'deskew_points': deskew,
                    'planar_motion_constraint': planar,
                },
            ],
            output='screen',
        ),
        Node(
            package='my_nav2_mapping',
            executable='cloud_mapper',
            name='cloud_mapper',
            # Allow the mapper to drain numbered frames and finish the last PCD.
            sigterm_timeout='120',
            on_exit=Shutdown(reason='Map server stopped'),
            parameters=mapper_params + [
                {
                    'use_sim_time': True,
                    'archive_directory': archive_dir,
                    'map_frame': 'map',
                    'odom_frame': 'odom',
                    'localize_on_load': True,
                    'load_path': reference,
                    'enable_loop_closure': enable_loop_closure and not reference,
                },
            ],
            output='screen',
        ),
    ]

    if enable_dynamic_filter:
        actions.append(
            Node(
                package='my_nav2_costmap',
                executable='dynamic_point_filter',
                name='dynamic_point_filter',
                parameters=[
                    params_file,
                    {
                        'use_sim_time': True,
                        'points_topic': points_topic,
                    },
                ],
                output='screen',
            )
        )

    if gt_file or output_traj:
        base_to_lidar_xyz = preset['base_to_lidar_xyz']
        actions.append(
            Node(
                package='my_m2dgr_bringup',
                executable='m2dgr_gt_eval.py',
                name='m2dgr_gt_eval',
                sigterm_timeout='100',
                parameters=[
                    {
                        'use_sim_time': True,
                        'gt_file': gt_file,
                        'output_traj': output_traj,
                        'mapping_archive': archive_dir if (
                            archive_dir and not reference and not Path(archive_dir).exists()) else '',
                        'odom_topic': '/odom',
                        'slam_path_topic': '/mapping/trajectory',
                        'localization_mode': bool(reference),
                        'base_to_lidar_xyz': base_to_lidar_xyz,
                        'rtk_reference': LaunchConfiguration('rtk_reference').perform(context),
                        'gt_diagnostic_offset_sec': float(
                            LaunchConfiguration('gt_diagnostic_offset_sec').perform(context)),
                    }
                ],
                output='screen',
            )
        )

    if use_rviz:
        actions.append(
            Node(
                package='rviz2',
                executable='rviz2',
                name='rviz2',
                arguments=['-d', str(share / 'rviz/m2dgr_3d.rviz')],
                parameters=[{'use_sim_time': True}],
                output='screen',
            )
        )

    if bag_path:
        bag_resolved = str(Path(bag_path).expanduser().resolve())
        play = ExecuteProcess(cmd=[
            'ros2', 'bag', 'play', bag_resolved, '--clock', '--rate', rate, '--delay', '1.0',
            '--start-offset', str(start_offset),
        ], output='screen')
        if reference:
            # Indexing a full archive can outlast a fixed launch delay. Wait for the
            # latched readiness message before consuming even the first LiDAR scan.
            ready = ExecuteProcess(cmd=[
                'ros2', 'topic', 'echo', '/localization/status', 'std_msgs/msg/String',
                '--once', '--qos-durability', 'transient_local', '--qos-reliability', 'reliable',
            ], output='screen')
            actions.append(RegisterEventHandler(OnProcessExit(
                target_action=ready, on_exit=lambda event, ctx: (
                    [play] if event.returncode == 0 and not ctx.is_shutdown else
                    [Shutdown(reason='Localization readiness check failed')]))))
            actions.append(ready)
        else:
            actions.append(TimerAction(period=2.0, actions=[play]))

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('dataset', default_value='m2dgr', description='Dataset preset: m2dgr, kitti, or hilti'),
        DeclareLaunchArgument('frontend', default_value='', description='gicp or ieskf, default from YAML'),
        DeclareLaunchArgument('bag', default_value='', description='Path to ROS 2 bag directory to replay'),
        DeclareLaunchArgument('gt_file', default_value='', description='Optional TUM ground-truth .txt file'),
        DeclareLaunchArgument('rtk_reference', default_value='xsens_imu',
                              description='RTK/INS position origin: xsens_imu or gnss_antenna'),
        DeclareLaunchArgument('gt_diagnostic_offset_sec', default_value='0.0',
                              description='Additional timing diagnostic querying GT at odom time + offset (seconds)'),
        DeclareLaunchArgument('output_traj', default_value='', description='Optional output path to save TUM trajectory'),
        DeclareLaunchArgument('archive_dir', default_value='', description='Optional directory for 3D map archives'),
        DeclareLaunchArgument('config_dir', default_value='', description='Source YAML directory for run_m2dgr.sh'),
        DeclareLaunchArgument('load_path', default_value='',
                              description='Read-only localization against an archive, snapshot or PCD'),
        DeclareLaunchArgument('start_offset', default_value='0.0', description='Start playback this many seconds into the bag'),
        DeclareLaunchArgument('params_file', default_value='',
                              description='Explicit YAML params file; bypasses automatic gate_01 IESKF preset'),
        DeclareLaunchArgument('rate', default_value='1.0', description='Bag playback rate multiplier'),
        DeclareLaunchArgument('planar', default_value='false', description='Enforce SE(2) planar motion (true for flat indoor halls)'),
        DeclareLaunchArgument('use_imu', default_value='true', description='Enable IMU rotation prediction'),
        DeclareLaunchArgument('deskew', default_value='', description='Enable per-point IMU motion deskewing (default: true for m2dgr, false for kitti)'),
        DeclareLaunchArgument('dynamic_filter', default_value='true', description='Enable source-level StaticDynamicFilter'),
        DeclareLaunchArgument('loop_closure', default_value='true', description='Enable 3D loop closure + 6-DoF PGO + global map rebuild'),
        DeclareLaunchArgument('rviz', default_value='true', description='Launch RViz2 3D mapping view'),
        DeclareLaunchArgument('points_topic', default_value='', description='Input 3D LiDAR PointCloud2 topic (default depends on dataset preset)'),
        DeclareLaunchArgument('imu_topic', default_value='', description='Input IMU topic (default depends on dataset preset)'),
        DeclareLaunchArgument('lidar_frame', default_value='', description='LiDAR sensor frame_id in the bag (default depends on dataset preset)'),
        DeclareLaunchArgument('imu_frame', default_value='', description='IMU sensor frame_id in the bag (default depends on dataset preset)'),
        OpaqueFunction(function=_launch_setup),
    ])
