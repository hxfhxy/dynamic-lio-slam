#!/usr/bin/env python3
"""Exercise the real IESKF lio_frontend node with synthetic point clouds and IMU data.

Run after sourcing ROS and this workspace. All test topics are isolated by remapping.
"""
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time
import unittest

import numpy as np
import rclpy
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import TransformStamped
from my_nav2_interfaces.msg import MappingKeyframe
from nav_msgs.msg import Odometry, Path as NavPath
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Imu, PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_msgs.msg import TFMessage
from tf2_ros import StaticTransformBroadcaster


def pose(x, y, yaw, z=0.0):
    value = np.eye(4)
    c, s = math.cos(yaw), math.sin(yaw)
    value[:3, :3] = [[c, -s, 0], [s, c, 0], [0, 0, 1]]
    value[:3, 3] = [x, y, z]
    return value


class LioOdometryTest(unittest.TestCase):
    def _launch_harness(self, extra_params=None, with_ceiling=False):
        namespace = f'/lio_regression_{os.getpid()}_{time.monotonic_ns()}'
        ros_args = ['--ros-args']
        for topic in ('points', 'imu', 'odom', 'lidar_odom', 'tf', 'tf_static',
                      'frontend/local_submap', 'frontend/keyframes', 'frontend/mapping_keyframe'):
            ros_args.extend(['-r', f'/{topic}:={namespace}/{topic}'])
        rclpy.init(args=ros_args)
        node = rclpy.create_node('lio_regression')
        received, transforms, submaps, paths, mapping_frames = [], [], [], [], []
        node.create_subscription(Odometry, '/odom', received.append, 10)
        node.create_subscription(TFMessage, '/tf', transforms.append, 10)
        debug_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(PointCloud2, '/frontend/local_submap', submaps.append, debug_qos)
        node.create_subscription(NavPath, '/frontend/keyframes', paths.append, debug_qos)
        node.create_subscription(
            MappingKeyframe, '/frontend/mapping_keyframe', mapping_frames.append,
            QoSProfile(depth=20, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        publisher = node.create_publisher(PointCloud2, '/points', 10)
        imu_pub = node.create_publisher(Imu, '/imu', 200)
        broadcaster = StaticTransformBroadcaster(node)
        static = TransformStamped()
        static.header.frame_id = 'base_footprint'
        static.child_frame_id = 'test_laser'
        static.transform.translation.x = 0.2
        static.transform.translation.z = 0.3
        static.transform.rotation.z = math.sin(0.35 / 2)
        static.transform.rotation.w = math.cos(0.35 / 2)
        broadcaster.sendTransform(static)
        extrinsic = pose(0.2, 0.0, 0.35, 0.3)

        # Asymmetric perpendicular planes constrain 6-DoF translation and rotation.
        points = []
        for a in np.linspace(-1.5, 1.5, 25):
            for b in np.linspace(0.0, 2.0, 20):
                points.extend(((3.0, a, b, 1.0), (a, -2.0, b, 1.0), (a, b, 0.0, 1.0)))
                if with_ceiling:
                    points.append((a, b, 2.0, 1.0))
        world = np.asarray(points, dtype=np.float64)

        log = tempfile.TemporaryFile(mode='w+')
        executable = Path(get_package_prefix('my_nav2_frontend')) / 'lib/my_nav2_frontend/lio_frontend'
        env = dict(os.environ, ROS_LOG_DIR=tempfile.mkdtemp(prefix='lio_test_logs_'))
        parameters = [
            '-p', 'publish_mapping_keyframes:=true',
            '-p', 'keyframe_translation:=0.12',
            '-p', 'keyframe_rotation:=0.16',
            '-p', 'keyframe_max_count:=4',
            '-p', 'submap_max_keyframes:=2',
            '-p', 'lio_init_samples:=20',
            '-p', 'reliable_replay:=true',
            '-p', 'min_registration_height:=-0.2',
            '-p', 'deskew_points:=true',
            '-p', 'point_time_unit:=s',
        ]
        if extra_params:
            parameters.extend(extra_params)
        process = subprocess.Popen(
            [str(executable)] + ros_args + parameters,
            stdout=log, stderr=log, env=env, start_new_session=True)
        return {
            'node': node,
            'received': received,
            'transforms': transforms,
            'submaps': submaps,
            'paths': paths,
            'mapping_frames': mapping_frames,
            'publisher': publisher,
            'imu_pub': imu_pub,
            'broadcaster': broadcaster,
            'static': static,
            'extrinsic': extrinsic,
            'world': world,
            'log': log,
            'process': process,
        }

    def _teardown(self, ctx):
        process = ctx['process']
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()
        ctx['node'].destroy_node()
        rclpy.shutdown()
        ctx['log'].close()

    @staticmethod
    def _stamp_ns(message):
        return message.header.stamp.sec * 10**9 + message.header.stamp.nanosec

    def _wait_for(self, ctx, predicate, timeout=8.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(ctx['node'], timeout_sec=0.05)
            if predicate():
                return
            if ctx['process'].poll() is not None:
                break
        ctx['log'].seek(0)
        self.fail('Timed out waiting for lio_frontend\n' + ctx['log'].read())

    @staticmethod
    def _spin_for(ctx, seconds):
        until = time.monotonic() + seconds
        while time.monotonic() < until:
            rclpy.spin_once(ctx['node'], timeout_sec=0.05)

    @staticmethod
    def _make_cloud(world, extrinsic, stamp_ns, base, bad=False, with_time=True):
        xyz = (np.linalg.inv(base @ extrinsic) @ world.T).T[:, :3]
        # A return fixed on the robot must be removed from both mapping and registration.
        self_point = (np.linalg.inv(extrinsic) @ np.array([0.0, 0.0, 0.15, 1.0]))[:3]
        xyz = np.vstack([xyz, self_point, [np.nan, 0.0, 0.0], [np.inf, 0.0, 0.0]])
        if bad:
            xyz += 100.0
        header = Header(frame_id='test_laser')
        header.stamp.sec, header.stamp.nanosec = divmod(stamp_ns, 10**9)
        if with_time:
            fields = [
                PointField(name=name, offset=i * 4, datatype=PointField.FLOAT32, count=1)
                for i, name in enumerate(('x', 'y', 'z', 'time'))
            ]
            rel = np.linspace(-0.09, 0.005, len(xyz))
            # Both the self-return and an actual environment return lie past the header stamp.
            rel[-3] = 0.005
            rel[-4] = 0.005
            return point_cloud2.create_cloud(
                header, fields, np.column_stack((xyz, rel)).astype(np.float32).tolist())
        return point_cloud2.create_cloud_xyz32(header, xyz.astype(np.float32).tolist())

    def test_ieskf_waits_for_imu_and_recovers_after_bad_scan(self):
        ctx = self._launch_harness()
        try:
            self._wait_for(ctx, lambda: ctx['publisher'].get_subscription_count() > 0)
            self._wait_for(ctx, lambda: ctx['imu_pub'].get_subscription_count() > 0)
            ctx['broadcaster'].sendTransform(ctx['static'])

            def send_imu(start, end):
                for k in range(start, end):
                    msg = Imu()
                    msg.header.frame_id = 'base_footprint'
                    ns = 10 * 10**9 + k * 10**7
                    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(ns, 10**9)
                    msg.linear_acceleration.z = 9.81
                    ctx['imu_pub'].publish(msg)

            self._spin_for(ctx, 0.2)
            send_imu(-30, 0)
            ctx['publisher'].publish(
                self._make_cloud(ctx['world'], ctx['extrinsic'], 10 * 10**9, pose(0, 0, 0)))
            self._spin_for(ctx, 0.15)
            self.assertFalse(ctx['received'])
            send_imu(0, 1)
            self._spin_for(ctx, 0.15)
            self.assertFalse(ctx['received'], 'Deskew must wait for points after the header')
            send_imu(1, 2)
            self._wait_for(ctx, lambda: ctx['received'] and ctx['mapping_frames'])
            self.assertEqual(self._stamp_ns(ctx['received'][0]), 10 * 10**9)

            send_imu(2, 22)
            # A valid-sized cloud with no nearby planes must not release a pose.
            ctx['publisher'].publish(
                self._make_cloud(ctx['world'], ctx['extrinsic'], 10200000000, pose(-12, 0, 0)))
            self._spin_for(ctx, 0.15)
            self.assertEqual(len(ctx['received']), 1)

            ctx['publisher'].publish(
                self._make_cloud(ctx['world'], ctx['extrinsic'], 10300000000, pose(0.04, 0, 0)))
            send_imu(22, 31)
            self._spin_for(ctx, 0.15)
            self.assertEqual(len(ctx['received']), 1)
            send_imu(31, 32)
            self._wait_for(ctx, lambda: len(ctx['received']) >= 2)
            self.assertEqual(self._stamp_ns(ctx['received'][-1]), 10300000000)
            self.assertAlmostEqual(ctx['received'][-1].pose.pose.position.x, 0.04, delta=0.012)
            cov = np.asarray(ctx['received'][-1].pose.covariance).reshape(6, 6)
            self.assertTrue(np.all(np.linalg.eigvalsh(cov) > 0))
            self.assertLess(cov[2, 2], 1.0)
            self.assertEqual(len(ctx['mapping_frames']), 1)

            # Drop IMU for 290 ms. A scan in the gap and then a bad
            # registration must both leave odom and the submap untouched.
            ctx['publisher'].publish(
                self._make_cloud(ctx['world'], ctx['extrinsic'], 10500000000, pose(0.06, 0, 0)))
            send_imu(60, 82)
            ctx['publisher'].publish(
                self._make_cloud(ctx['world'], ctx['extrinsic'], 10700000000, pose(-12, 0, 0)))
            self._spin_for(ctx, 0.25)
            self.assertEqual(len(ctx['received']), 2)
            self.assertEqual(len(ctx['mapping_frames']), 1)
            ctx['publisher'].publish(
                self._make_cloud(ctx['world'], ctx['extrinsic'], 10800000000, pose(0.09, 0, 0)))
            self._wait_for(ctx, lambda: len(ctx['received']) >= 3)
            self.assertEqual(self._stamp_ns(ctx['received'][-1]), 10800000000)
            self.assertAlmostEqual(ctx['received'][-1].pose.pose.position.x, 0.09, delta=0.015)
            send_imu(82, 92)
            ctx['publisher'].publish(
                self._make_cloud(ctx['world'], ctx['extrinsic'], 10900000000, pose(0.10, 0, 0)))
            self._wait_for(ctx, lambda: len(ctx['received']) >= 4)
            self.assertEqual(self._stamp_ns(ctx['received'][-1]), 10900000000)
            self.assertAlmostEqual(ctx['received'][-1].pose.pose.position.x, 0.10, delta=0.015)
        finally:
            self._teardown(ctx)

    def test_ieskf_submap_keyframes_jump_gate_and_self_filter(self):
        # Use a ceiling + floor so registration keeps 3D Z constraints while
        # min_registration_height=0.05 filters the floor out of registration but retains it in mapping.
        ctx = self._launch_harness(
            extra_params=[
                '-p', 'min_registration_height:=0.05',
                '-p', 'deskew_points:=false',
                '-p', 'max_jump_z_speed:=1.0',
                '-p', 'max_jump_z_margin:=0.08',
                '-p', 'max_jump_z:=0.20',
            ],
            with_ceiling=True,
        )
        try:
            self._wait_for(ctx, lambda: ctx['publisher'].get_subscription_count() > 0)
            self._wait_for(ctx, lambda: ctx['imu_pub'].get_subscription_count() > 0)
            ctx['broadcaster'].sendTransform(ctx['static'])

            t0 = 10 * 10**9
            step_ns = 100_000_000  # 0.1 s

            def send_imu_range(start_k, end_k, wz=0.0, accel=(0.0, 0.0, 9.81)):
                for k in range(start_k, end_k):
                    msg = Imu()
                    msg.header.frame_id = 'base_footprint'
                    ns = t0 + k * 10_000_000  # 100 Hz
                    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(ns, 10**9)
                    msg.angular_velocity.z = float(wz)
                    msg.linear_acceleration.x = float(accel[0])
                    msg.linear_acceleration.y = float(accel[1])
                    msg.linear_acceleration.z = float(accel[2])
                    ctx['imu_pub'].publish(msg)

            self._spin_for(ctx, 0.2)
            # Stationary initialization window [-0.30 s, 0.01 s]
            send_imu_range(-30, 2)
            ctx['publisher'].publish(
                self._make_cloud(ctx['world'], ctx['extrinsic'], t0, pose(0, 0, 0), with_time=False))
            self._wait_for(ctx, lambda: ctx['received'] and ctx['mapping_frames'])
            self.assertEqual(self._stamp_ns(ctx['received'][0]), t0)

            expected_by_stamp = {t0: pose(0, 0, 0)}
            # Smooth 12-step trajectory: vx=0.6 m/s, vy=0.15 m/s, wz=0.25 rad/s -> >0.7 m & 0.3 rad
            # Exercises >4 keyframes (eviction in keyframe_max_count=4) while staying well inside the room.
            vx, vy, wz = 0.6, 0.15, 0.25
            for step in range(1, 13):
                stamp = t0 + step * step_ns
                k_prev = (step - 1) * 10 + 2
                k_end = step * 10 + 2
                send_imu_range(k_prev, k_end, wz=wz)

                dt_total = step * 0.1
                expected = pose(vx * dt_total, vy * dt_total, wz * dt_total)
                expected_by_stamp[stamp] = expected
                ctx['publisher'].publish(
                    self._make_cloud(ctx['world'], ctx['extrinsic'], stamp, expected, with_time=False))
                self._wait_for(ctx, lambda s=stamp: self._stamp_ns(ctx['received'][-1]) == s)
                odom = ctx['received'][-1]
                self.assertEqual((odom.header.frame_id, odom.child_frame_id), ('odom', 'base_footprint'))
                self.assertAlmostEqual(odom.pose.pose.position.x, expected[0, 3], delta=0.03)
                self.assertAlmostEqual(odom.pose.pose.position.y, expected[1, 3], delta=0.03)
                self.assertAlmostEqual(odom.pose.pose.position.z, 0.0, delta=0.03)
                q = odom.pose.pose.orientation
                self.assertAlmostEqual(2.0 * math.atan2(q.z, q.w), wz * dt_total, delta=0.03)

            last_stamp = t0 + 12 * step_ns
            self._wait_for(
                ctx,
                lambda: any(
                    t.child_frame_id == 'base_footprint' and t.header.frame_id == 'odom'
                    and self._stamp_ns(t) == last_stamp
                    for message in ctx['transforms'] for t in message.transforms))
            final_tf = next(
                t for message in ctx['transforms'] for t in message.transforms
                if t.child_frame_id == 'base_footprint' and self._stamp_ns(t) == last_stamp)
            self.assertAlmostEqual(
                final_tf.transform.translation.x, ctx['received'][-1].pose.pose.position.x, delta=1e-9)
            self.assertAlmostEqual(
                final_tf.transform.translation.y, ctx['received'][-1].pose.pose.position.y, delta=1e-9)

            # Duplicate and out-of-order timestamps must not produce fresh odometry.
            count = len(ctx['received'])
            ctx['publisher'].publish(
                self._make_cloud(ctx['world'], ctx['extrinsic'], last_stamp, pose(1, 1, 1), with_time=False))
            ctx['publisher'].publish(
                self._make_cloud(ctx['world'], ctx['extrinsic'], last_stamp - step_ns, pose(1, 1, 1), with_time=False))
            self._spin_for(ctx, 0.25)
            self.assertEqual(len(ctx['received']), count)

            # Inject a physically-consistent 0.25 m jump over 0.05 s (exceeding max_step=0.175 m)
            # and verify the frontend jump gate rejects it without releasing odom or mapping frames.
            mapping_count = len(ctx['mapping_frames'])
            jump_stamp = last_stamp + step_ns // 2
            jump_pose = expected_by_stamp[last_stamp].copy()
            jump_pose[0, 3] += 0.25
            send_imu_range(122, 128, wz=0.0, accel=(200.0, 0.0, 9.81))
            ctx['publisher'].publish(
                self._make_cloud(ctx['world'], ctx['extrinsic'], jump_stamp, jump_pose, with_time=False))
            self._spin_for(ctx, 0.25)
            self.assertEqual(len(ctx['received']), count)
            self.assertEqual(len(ctx['mapping_frames']), mapping_count)
            ctx['log'].seek(0)
            self.assertIn('Reject ieskf step', ctx['log'].read())

            # Verify bounded keyframe submap eviction, pose accuracy, self-filter, and floor retention.
            self._wait_for(ctx, lambda: ctx['paths'] and ctx['submaps'] and len(ctx['paths'][-1].poses) == 4)
            self.assertTrue(all(len(path.poses) <= 4 for path in ctx['paths']))
            self.assertGreater(self._stamp_ns(ctx['paths'][-1].poses[0]), t0)
            for keyframe in ctx['paths'][-1].poses:
                self.assertEqual(keyframe.header.frame_id, 'odom')
                expected = expected_by_stamp[self._stamp_ns(keyframe)]
                self.assertAlmostEqual(keyframe.pose.position.x, expected[0, 3], delta=0.035)
                self.assertAlmostEqual(keyframe.pose.position.y, expected[1, 3], delta=0.035)

            self.assertEqual(ctx['submaps'][-1].header.frame_id, 'odom')
            submap_xyz = np.asarray([
                tuple(pt) for pt in point_cloud2.read_points(
                    ctx['submaps'][-1], field_names=('x', 'y', 'z'), skip_nans=True)
            ], dtype=float)
            self.assertGreater(len(submap_xyz), 50)

            self.assertGreater(len(ctx['mapping_frames']), 4)
            self.assertEqual([m.id for m in ctx['mapping_frames']], list(range(len(ctx['mapping_frames']))))
            for frame in ctx['mapping_frames']:
                expected = expected_by_stamp[self._stamp_ns(frame)] @ ctx['extrinsic']
                self.assertEqual(frame.header.frame_id, 'odom')
                self.assertEqual(frame.cloud.header.frame_id, 'test_laser')
                self.assertEqual(frame.header.stamp, frame.cloud.header.stamp)
                p = frame.pose.position
                np.testing.assert_allclose([p.x, p.y, p.z], expected[:3, 3], atol=0.04)
                pts = np.asarray([
                    tuple(pt) for pt in point_cloud2.read_points(
                        frame.cloud, field_names=('x', 'y', 'z'), skip_nans=True)
                ])
                base_points = (ctx['extrinsic'] @ np.column_stack([pts, np.ones(len(pts))]).T).T[:, :3]
                self.assertFalse(np.any(np.all(
                    (base_points >= [-0.3, -0.21, -0.05]) & (base_points <= [0.22, 0.21, 0.25]), axis=1)))

            # Initial mapping cloud retains the floor (z=0), unlike the registration submap.
            first_points = np.asarray([
                tuple(pt) for pt in point_cloud2.read_points(
                    ctx['mapping_frames'][0].cloud, field_names=('x', 'y', 'z'), skip_nans=True)
            ])
            world_points = (ctx['extrinsic'] @ np.column_stack([first_points, np.ones(len(first_points))]).T).T
            self.assertGreater(np.count_nonzero(np.abs(world_points[:, 2]) < 0.01), 100)
        finally:
            self._teardown(ctx)

    def test_tilted_startup_gravity_levels_odom_z(self):
        ctx = self._launch_harness(
            extra_params=['-p', 'deskew_points:=false'],
            with_ceiling=True,
        )
        try:
            self._wait_for(ctx, lambda: ctx['publisher'].get_subscription_count() > 0)
            self._wait_for(ctx, lambda: ctx['imu_pub'].get_subscription_count() > 0)
            ctx['broadcaster'].sendTransform(ctx['static'])

            # Robot sits pitched nose-down by +5 deg in a level world (+Z opposite gravity).
            pitch = math.radians(5.0)
            cp, sp = math.cos(pitch), math.sin(pitch)
            rot_y = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
            # Specific force in body frame when stationary: R_world_body^T * [0, 0, +9.81]
            accel_body = rot_y.T @ np.array([0.0, 0.0, 9.81])

            def tilted_base(x):
                T = np.eye(4)
                T[:3, :3] = rot_y
                T[:3, 3] = [x, 0.0, 0.0]
                return T

            t0 = 10 * 10**9

            def send_imu_range(start_k, end_k):
                for k in range(start_k, end_k):
                    msg = Imu()
                    msg.header.frame_id = 'base_footprint'
                    ns = t0 + k * 10_000_000
                    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(ns, 10**9)
                    msg.linear_acceleration.x = float(accel_body[0])
                    msg.linear_acceleration.y = float(accel_body[1])
                    msg.linear_acceleration.z = float(accel_body[2])
                    ctx['imu_pub'].publish(msg)

            self._spin_for(ctx, 0.2)
            send_imu_range(-30, 2)
            ctx['publisher'].publish(
                self._make_cloud(ctx['world'], ctx['extrinsic'], t0, tilted_base(0.0), with_time=False))
            self._wait_for(ctx, lambda: ctx['received'] and ctx['mapping_frames'])

            # Initial odom starts at (0,0,0) with true +5 deg pitch (qy = sin(pitch/2)).
            o0 = ctx['received'][0].pose.pose
            self.assertAlmostEqual(o0.position.z, 0.0, delta=1e-9)
            self.assertAlmostEqual(o0.orientation.y, math.sin(pitch / 2.0), delta=1e-4)

            # Move strictly horizontally (dz_true = 0) along +X in 5 steps (total 0.50 m).
            # Without gravity leveling, z would drift upward by 0.50 * sin(5 deg) = +0.0436 m.
            for step in range(1, 6):
                stamp = t0 + step * 100_000_000
                send_imu_range((step - 1) * 10 + 2, step * 10 + 2)
                ctx['publisher'].publish(
                    self._make_cloud(ctx['world'], ctx['extrinsic'], stamp, tilted_base(0.1 * step), with_time=False))
                self._wait_for(ctx, lambda s=stamp: self._stamp_ns(ctx['received'][-1]) == s)

            final_pos = ctx['received'][-1].pose.pose.position
            self.assertAlmostEqual(final_pos.x, 0.50, delta=0.025)
            self.assertAlmostEqual(final_pos.z, 0.0, delta=0.015)
        finally:
            self._teardown(ctx)

    def test_degenerate_corridor_complementary_intensity(self):
        ctx = self._launch_harness(
            extra_params=[
                '-p', 'deskew_points:=false',
                '-p', 'min_registration_height:=-0.5',
                '-p', 'voxel_leaf:=0.15',
                '-p', 'submap_voxel_leaf:=0.15',
                '-p', 'lio_enable_complementary_intensity:=true',
            ],
            with_ceiling=False,
        )
        try:
            self._wait_for(ctx, lambda: ctx['publisher'].get_subscription_count() > 0)
            self._wait_for(ctx, lambda: ctx['imu_pub'].get_subscription_count() > 0)
            ctx['broadcaster'].sendTransform(ctx['static'])

            # Smooth 4-wall corridor parallel to X (geometrically degenerate along X)
            # with periodic Lambertian wall reflectivity stripes along X.
            pts = []
            intensities = []
            for x in np.linspace(-4.0, 4.0, 41):
                inten = 30.0 + 25.0 * math.sin(2.0 * math.pi * x / 1.6)
                for y in np.linspace(-2.0, 2.0, 21):
                    for z in (0.0, 2.4):
                        pts.append((x, y, z, 1.0))
                        intensities.append(inten)
                for z in np.linspace(0.2, 2.2, 11):
                    for y in (-2.0, 2.0):
                        pts.append((x, y, z, 1.0))
                        intensities.append(inten)
            corridor = np.asarray(pts, dtype=np.float64)
            corridor_i = np.asarray(intensities, dtype=np.float32)

            def make_corridor_cloud(stamp_ns, base):
                xyz = (np.linalg.inv(base @ ctx['extrinsic']) @ corridor.T).T[:, :3]
                header = Header(frame_id='test_laser')
                header.stamp.sec, header.stamp.nanosec = divmod(stamp_ns, 10**9)
                fields = [
                    PointField(name=name, offset=i * 4, datatype=PointField.FLOAT32, count=1)
                    for i, name in enumerate(('x', 'y', 'z', 'intensity'))
                ]
                return point_cloud2.create_cloud(
                    header, fields, np.column_stack((xyz, corridor_i)).astype(np.float32).tolist())

            t0 = 10 * 10**9

            def send_imu_range(start_k, end_k):
                for k in range(start_k, end_k):
                    msg = Imu()
                    msg.header.frame_id = 'base_footprint'
                    ns = t0 + k * 10_000_000
                    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(ns, 10**9)
                    msg.linear_acceleration.z = 9.81
                    ctx['imu_pub'].publish(msg)

            self._spin_for(ctx, 0.2)
            send_imu_range(-30, 2)
            ctx['publisher'].publish(make_corridor_cloud(t0, pose(0.0, 0.0, 0.0)))
            self._wait_for(ctx, lambda: ctx['received'] and ctx['mapping_frames'])

            for step in range(1, 6):
                stamp = t0 + step * 100_000_000
                send_imu_range((step - 1) * 10 + 2, step * 10 + 2)
                ctx['publisher'].publish(make_corridor_cloud(stamp, pose(0.06 * step, 0.0, 0.0)))
                self._wait_for(ctx, lambda s=stamp: self._stamp_ns(ctx['received'][-1]) == s)

            final_pos = ctx['received'][-1].pose.pose.position
            self.assertAlmostEqual(final_pos.x, 0.30, delta=0.05)
            self.assertAlmostEqual(final_pos.y, 0.0, delta=0.02)
            self.assertAlmostEqual(final_pos.z, 0.0, delta=0.02)
        finally:
            self._teardown(ctx)


if __name__ == '__main__':
    unittest.main()
