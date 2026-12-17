"""Standalone launch file for replaying M2DGR real-vehicle bags with GICP + IMU + Dynamic Filter + 3D Mapper."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _as_bool(value: str) -> bool:
    return value.strip().lower() in ('1', 'true', 'yes', 'on')


def _launch_setup(context):
    share = Path(get_package_share_directory('my_m2dgr_bringup'))
    dataset = LaunchConfiguration('dataset').perform(context).strip().lower() or 'm2dgr'
    is_kitti = dataset == 'kitti'
    default_params = share / ('config/kitti_params.yaml' if is_kitti else 'config/m2dgr_params.yaml')
    params_file = LaunchConfiguration('params_file').perform(context) or str(default_params)
    bag_path = LaunchConfiguration('bag').perform(context).strip()
    gt_file = LaunchConfiguration('gt_file').perform(context).strip()
    output_traj = LaunchConfiguration('output_traj').perform(context).strip()
    archive_dir = LaunchConfiguration('archive_dir').perform(context).strip()
    rate = LaunchConfiguration('rate').perform(context).strip() or '1.0'
    planar = _as_bool(LaunchConfiguration('planar').perform(context))
    use_imu = _as_bool(LaunchConfiguration('use_imu').perform(context))
    deskew_arg = LaunchConfiguration('deskew').perform(context).strip()
    deskew = _as_bool(deskew_arg) if deskew_arg else (not is_kitti)
    enable_dynamic_filter = _as_bool(LaunchConfiguration('dynamic_filter').perform(context))
    enable_loop_closure = _as_bool(LaunchConfiguration('loop_closure').perform(context))
    use_rviz = _as_bool(LaunchConfiguration('rviz').perform(context))
    points_topic = LaunchConfiguration('points_topic').perform(context).strip() or '/velodyne_points'
    imu_topic_arg = LaunchConfiguration('imu_topic').perform(context).strip()
    imu_topic = imu_topic_arg or ('/kitti/imu' if is_kitti else '/handsfree/imu')
    lidar_frame = LaunchConfiguration('lidar_frame').perform(context).strip() or 'velodyne'
    imu_frame = LaunchConfiguration('imu_frame').perform(context).strip() or 'imu_link'

    if is_kitti:
        # KITTI 2011_09_30 官方外参（calib_imu_to_velo.txt 的逆变换），velodyne 离地 ~1.73 m
        base_to_imu_args = ['--x', '0.0', '--y', '0.0', '--z', '0.93', '--roll', '0.0', '--pitch', '0.0', '--yaw', '0.0']
        imu_to_lidar_args = [
            '--x', '0.810544', '--y', '-0.307054', '--z', '0.802724',
            '--roll', '-0.014824', '--pitch', '0.002036', '--yaw', '0.000755',
        ]
    else:
        # M2DGR 官方外参静态 TF 树：
        #   base_footprint (地面 z=0) -> imu_link (z=0.72 m) -> velodyne ([0.27255, -0.00053, 0.17954]，离地 ~0.90 m)
        base_to_imu_args = ['--x', '0.0', '--y', '0.0', '--z', '0.72', '--roll', '0.0', '--pitch', '0.0', '--yaw', '0.0']
        imu_to_lidar_args = [
            '--x', '0.27255', '--y', '-0.00053', '--z', '0.17954',
            '--roll', '0.0', '--pitch', '0.0', '--yaw', '0.0',
        ]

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
            parameters=[
                params_file,
                {
                    'use_sim_time': True,
                    'points_topic': points_topic,
                    'imu_topic': imu_topic,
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
            parameters=[
                params_file,
                {
                    'use_sim_time': True,
                    'archive_directory': archive_dir,
                    'enable_loop_closure': enable_loop_closure,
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
        base_to_lidar_xyz = (
            [0.810544, -0.307054, 0.93 + 0.802724] if is_kitti
            else [0.27255, -0.00053, 0.72 + 0.17954]
        )
        actions.append(
            Node(
                package='my_m2dgr_bringup',
                executable='m2dgr_gt_eval.py',
                name='m2dgr_gt_eval',
                parameters=[
                    {
                        'use_sim_time': True,
                        'gt_file': gt_file,
                        'output_traj': output_traj,
                        'odom_topic': '/odom',
                        'slam_path_topic': '/mapping/trajectory',
                        'base_to_lidar_xyz': base_to_lidar_xyz,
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
        actions.append(
            TimerAction(
                period=2.0,
                actions=[
                    ExecuteProcess(
                        cmd=[
                            'ros2', 'bag', 'play', bag_resolved,
                            '--clock', '--rate', rate, '--delay', '1.0',
                        ],
                        output='screen',
                    )
                ],
            )
        )

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('dataset', default_value='m2dgr', description='Dataset preset: m2dgr or kitti'),
        DeclareLaunchArgument('bag', default_value='', description='Path to ROS 2 bag directory to replay'),
        DeclareLaunchArgument('gt_file', default_value='', description='Optional TUM ground-truth .txt file'),
        DeclareLaunchArgument('output_traj', default_value='', description='Optional output path to save TUM trajectory'),
        DeclareLaunchArgument('archive_dir', default_value='', description='Optional directory for 3D map archives'),
        DeclareLaunchArgument('params_file', default_value='', description='Override YAML params file'),
        DeclareLaunchArgument('rate', default_value='1.0', description='Bag playback rate multiplier'),
        DeclareLaunchArgument('planar', default_value='false', description='Enforce SE(2) planar motion (true for flat indoor halls)'),
        DeclareLaunchArgument('use_imu', default_value='true', description='Enable IMU rotation prediction'),
        DeclareLaunchArgument('deskew', default_value='', description='Enable per-point IMU motion deskewing (default: true for m2dgr, false for kitti)'),
        DeclareLaunchArgument('dynamic_filter', default_value='true', description='Enable source-level StaticDynamicFilter'),
        DeclareLaunchArgument('loop_closure', default_value='true', description='Enable 3D loop closure + 6-DoF PGO + global map rebuild'),
        DeclareLaunchArgument('rviz', default_value='true', description='Launch RViz2 3D mapping view'),
        DeclareLaunchArgument('points_topic', default_value='/velodyne_points', description='Input 3D LiDAR PointCloud2 topic'),
        DeclareLaunchArgument('imu_topic', default_value='', description='Input IMU topic (default depends on dataset preset)'),
        DeclareLaunchArgument('lidar_frame', default_value='velodyne', description='LiDAR sensor frame_id in the bag'),
        DeclareLaunchArgument('imu_frame', default_value='imu_link', description='IMU sensor frame_id in the bag'),
        OpaqueFunction(function=_launch_setup),
    ])
