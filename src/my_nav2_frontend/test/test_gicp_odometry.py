#!/usr/bin/env python3
"""Exercise the real frontend with known point clouds and no ground-truth input.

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


class GicpOdometryTest(unittest.TestCase):
    def test_scan_to_scan(self):
        self.exercise_frontend('scan_to_scan')

    def test_scan_to_submap(self):
        self.exercise_frontend('scan_to_submap')

    def test_ieskf_waits_for_imu_and_recovers_after_bad_scan(self):
        self.exercise_frontend('scan_to_submap', tight=True)

    def exercise_frontend(self, mode, tight=False):
        namespace = f'/gicp_regression_{os.getpid()}'
        ros_args = ['--ros-args']
        for topic in ('points', 'imu', 'odom', 'lidar_odom', 'ground_truth', 'tf', 'tf_static',
                      'frontend/local_submap', 'frontend/keyframes', 'frontend/mapping_keyframe'):
            ros_args.extend(['-r', f'/{topic}:={namespace}/{topic}'])
        rclpy.init(args=ros_args)
        node = rclpy.create_node('gicp_regression')
        received, transforms, submaps, paths = [], [], [], []
        mapping_frames = []
        node.create_subscription(Odometry, '/odom', received.append, 10)
        node.create_subscription(TFMessage, '/tf', transforms.append, 10)
        debug_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(PointCloud2, '/frontend/local_submap', submaps.append, debug_qos)
        node.create_subscription(NavPath, '/frontend/keyframes', paths.append, debug_qos)
        node.create_subscription(MappingKeyframe, '/frontend/mapping_keyframe', mapping_frames.append,
                                 QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        publisher = node.create_publisher(PointCloud2, '/points', 10)
        imu_pub = node.create_publisher(Imu, '/imu', 100) if tight else None
        broadcaster = StaticTransformBroadcaster(node)
        static = TransformStamped()
        static.header.frame_id = 'base_footprint'
        static.child_frame_id = 'test_laser'
        static.transform.translation.x = 0.2
        static.transform.translation.z = 0.3
        static.transform.rotation.z = math.sin(0.35 / 2)
        static.transform.rotation.w = math.cos(0.35 / 2)
        broadcaster.sendTransform(static)
        extrinsic = pose(0.2, 0, 0.35, 0.3)
        # Three asymmetric perpendicular planes constrain translation and rotation.
        points = []
        for a in np.linspace(-1.5, 1.5, 25):
            for b in np.linspace(0.0, 2.0, 20):
                points.extend(((3, a, b, 1), (a, -2, b, 1), (a, b, 0, 1)))
        world = np.asarray(points, dtype=np.float64)
        log = tempfile.TemporaryFile(mode='w+')
        executable = Path(get_package_prefix('my_nav2_frontend')) / 'lib/my_nav2_frontend/gicp_frontend'
        env = dict(os.environ, ROS_LOG_DIR=tempfile.mkdtemp(prefix='gicp_test_logs_'))
        parameters = ['-p', f'alignment_mode:={mode}',
                      '-p', f'publish_mapping_keyframes:={str(mode == "scan_to_submap").lower()}',
                      '-p', 'keyframe_translation:=0.12', '-p', 'keyframe_rotation:=0.16',
                      '-p', 'keyframe_max_count:=4', '-p', 'submap_max_keyframes:=2']
        if tight:
            parameters += ['-p', 'frontend:=ieskf', '-p', 'use_imu:=true',
                           '-p', 'planar_motion_constraint:=false', '-p', 'imu_bias_samples:=20',
                           '-p', 'reliable_replay:=true', '-p', 'min_registration_height:=-0.2',
                           '-p', 'deskew_points:=true', '-p', 'point_time_unit:=s']
        process = subprocess.Popen([str(executable)] + ros_args + parameters, stdout=log, stderr=log,
                                   env=env, start_new_session=True)

        def wait_for(predicate, timeout=8.0):
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.05)
                if predicate():
                    return
                if process.poll() is not None:
                    break
            log.seek(0)
            self.fail('Timed out waiting for frontend\n' + log.read())

        def cloud(stamp_ns, base, bad=False, step=0):
            visible = world
            if mode == 'scan_to_submap':
                remote = world + np.array([10, 10, 0, 0])
                # A -> A+B -> B -> A: the last transition has no adjacent overlap.
                # It requires the bridge keyframe retained in the local submap.
                if step == 2:
                    visible = remote
                elif step == 1 or step >= 4:
                    visible = np.vstack([world, remote])
            xyz = (np.linalg.inv(base @ extrinsic) @ visible.T).T[:, :3]
            # A return fixed on the robot must be removed from both mapping and registration.
            self_point = (np.linalg.inv(extrinsic) @ np.array([0, 0, .15, 1]))[:3]
            xyz = np.vstack([xyz, self_point, [np.nan, 0, 0], [np.inf, 0, 0]])
            if bad:
                xyz += 100.0  # no correspondences; must not replace the accepted reference
            header = Header(frame_id='test_laser')
            header.stamp.sec, header.stamp.nanosec = divmod(stamp_ns, 10**9)
            if tight:
                fields = [PointField(name=name, offset=i*4,
                          datatype=PointField.FLOAT32, count=1)
                          for i, name in enumerate(('x', 'y', 'z', 'time'))]
                rel = np.linspace(-0.09, 0.005, len(xyz))
                # The last finite point must be measured after the frame header.
                rel[-3] = 0.005
                # The self-return is removed before deskew; include one actual
                # environment return beyond the header as well.
                rel[-4] = 0.005
                return point_cloud2.create_cloud(header, fields,
                    np.column_stack((xyz, rel)).astype(np.float32).tolist())
            return point_cloud2.create_cloud_xyz32(header, xyz.astype(np.float32).tolist())

        def stamp_ns(message):
            return message.header.stamp.sec * 10**9 + message.header.stamp.nanosec

        def spin_for(seconds):
            until = time.monotonic() + seconds
            while time.monotonic() < until:
                rclpy.spin_once(node, timeout_sec=0.05)

        try:
            wait_for(lambda: publisher.get_subscription_count() > 0)
            broadcaster.sendTransform(static)
            first = cloud(10 * 10**9, pose(0, 0, 0))
            if tight:
                wait_for(lambda: imu_pub.get_subscription_count() > 0)

                def send_imu(start, end):
                    for k in range(start, end):
                        msg = Imu()
                        msg.header.frame_id = 'base_footprint'
                        ns = 10 * 10**9 + k * 10**7
                        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(ns, 10**9)
                        msg.linear_acceleration.z = 9.81
                        imu_pub.publish(msg)

                spin_for(0.2)
                send_imu(-30, 0)
                publisher.publish(first)
                spin_for(0.15)
                self.assertFalse(received)
                send_imu(0, 1)
                spin_for(0.15)
                self.assertFalse(received, 'Deskew must wait for points after the header')
                send_imu(1, 2)
                wait_for(lambda: received and mapping_frames)
                self.assertEqual(stamp_ns(received[0]), 10 * 10**9)
                send_imu(2, 22)
                # A valid-sized cloud with no nearby planes must not release a pose.
                broken = cloud(10200000000, pose(-12, 0, 0))
                publisher.publish(broken)
                spin_for(0.15)
                self.assertEqual(len(received), 1)
                publisher.publish(cloud(10300000000, pose(.04, 0, 0)))
                send_imu(22, 31)
                spin_for(0.15)
                self.assertEqual(len(received), 1)
                send_imu(31, 32)
                wait_for(lambda: len(received) >= 2)
                self.assertEqual(stamp_ns(received[-1]), 10300000000)
                self.assertAlmostEqual(received[-1].pose.pose.position.x, .04, delta=.012)
                cov = np.asarray(received[-1].pose.covariance).reshape(6, 6)
                self.assertTrue(np.all(np.linalg.eigvalsh(cov) > 0))
                self.assertLess(cov[2, 2], 1.)
                self.assertEqual(len(mapping_frames), 1)
                # Drop IMU for 290 ms. A scan in the gap and then a bad
                # registration must both leave odom and the submap untouched.
                publisher.publish(cloud(10500000000, pose(.06, 0, 0)))
                send_imu(60, 82)
                publisher.publish(cloud(10700000000, pose(-12, 0, 0)))
                spin_for(.25)
                self.assertEqual(len(received), 2)
                self.assertEqual(len(mapping_frames), 1)
                publisher.publish(cloud(10800000000, pose(.09, 0, 0)))
                wait_for(lambda: len(received) >= 3)
                self.assertEqual(stamp_ns(received[-1]), 10800000000)
                self.assertAlmostEqual(received[-1].pose.pose.position.x, .09, delta=.015)
                send_imu(82, 92)
                publisher.publish(cloud(10900000000, pose(.10, 0, 0)))
                wait_for(lambda: len(received) >= 4)
                self.assertEqual(stamp_ns(received[-1]), 10900000000)
                self.assertAlmostEqual(received[-1].pose.pose.position.x, .10, delta=.015)
                return
            deadline = time.monotonic() + 8
            while not received and time.monotonic() < deadline:
                publisher.publish(first)
                rclpy.spin_once(node, timeout_sec=0.15)
            self.assertTrue(received, 'No initial odometry')
            self.assertAlmostEqual(received[-1].pose.pose.position.x, 0.0, delta=0.01)
            submap_mode = mode == 'scan_to_submap'
            steps = 22 if submap_mode else 5
            interval_ns = 100000000 if submap_mode else 10**9
            interval = interval_ns / 10**9
            expected_by_stamp = {10 * 10**9: pose(0, 0, 0)}
            previous_u = 0
            for i in range(1, steps + 1):
                stamp = 10 * 10**9 + i * interval_ns
                if i == 3:
                    spin_for(0.1)
                    path_count = len(paths)
                    mapping_count = len(mapping_frames)
                    publisher.publish(cloud(stamp - interval_ns // 2, pose(0, 0, 0), bad=True))
                    spin_for(0.3)
                    self.assertEqual(stamp_ns(received[-1]), stamp - interval_ns)
                    self.assertEqual(len(paths), path_count)
                    self.assertEqual(len(mapping_frames), mapping_count)
                if submap_mode and i == 5:
                    # A 0.50 m jump in 0.05 s (previously below the 1.0 m fixed threshold) must be rejected.
                    spin_for(0.1)
                    jump_stamp = stamp - interval_ns // 2
                    jump_pose = expected_by_stamp[stamp - interval_ns].copy()
                    jump_pose[0, 3] += 0.50
                    mapping_count = len(mapping_frames)
                    publisher.publish(cloud(jump_stamp, jump_pose, step=i))
                    spin_for(0.3)
                    self.assertEqual(stamp_ns(received[-1]), stamp - interval_ns)
                    self.assertEqual(len(mapping_frames), mapping_count)
                # Return through the same area, exercising absolute submap poses and eviction.
                if submap_mode:
                    u = 2 * i if i <= 3 else i + 3 if i <= 10 else 23 - i
                else:
                    u = i
                expected = pose(0.06 * u, 0.02 * u, 0.05 * u)
                expected_by_stamp[stamp] = expected
                publisher.publish(cloud(stamp, expected, step=i))
                wait_for(lambda: stamp_ns(received[-1]) == stamp)
                odom = received[-1]
                self.assertEqual((odom.header.frame_id, odom.child_frame_id),
                                 ('odom', 'base_footprint'))
                self.assertAlmostEqual(odom.pose.pose.position.x, expected[0, 3], delta=0.015)
                self.assertAlmostEqual(odom.pose.pose.position.y, expected[1, 3], delta=0.015)
                self.assertAlmostEqual(odom.pose.pose.position.z, 0.0, delta=1e-9)
                q = odom.pose.pose.orientation
                self.assertAlmostEqual(2 * math.atan2(q.z, q.w), 0.05 * u, delta=0.015)
                direction = u - previous_u
                self.assertAlmostEqual(odom.twist.twist.angular.z,
                                       0.05 * direction / interval, delta=0.1)
                velocity = expected[:3, :3].T @ np.array([0.06, 0.02, 0.0]) * direction / interval
                self.assertAlmostEqual(odom.twist.twist.linear.x, velocity[0], delta=0.1)
                self.assertGreater(odom.pose.covariance[0], 0)
                previous_u = u
            wait_for(lambda: any(t.child_frame_id == 'base_footprint' and
                                 t.header.frame_id == 'odom' and stamp_ns(t) == stamp
                                 for message in transforms for t in message.transforms))
            final_tf = next(t for message in transforms for t in message.transforms
                            if t.child_frame_id == 'base_footprint' and stamp_ns(t) == stamp)
            self.assertAlmostEqual(final_tf.transform.translation.x,
                                   received[-1].pose.pose.position.x, delta=1e-9)
            self.assertAlmostEqual(final_tf.transform.translation.y,
                                   received[-1].pose.pose.position.y, delta=1e-9)
            self.assertAlmostEqual(final_tf.transform.translation.z, 0.0, delta=1e-9)
            # Duplicate timestamps must not produce fresh odometry.
            count = len(received)
            publisher.publish(cloud(stamp, pose(1, 1, 1)))
            publisher.publish(cloud(stamp - interval_ns, pose(1, 1, 1)))
            spin_for(0.3)
            self.assertEqual(len(received), count)
            if submap_mode:
                wait_for(lambda: paths and submaps and len(paths[-1].poses) == 4)
                self.assertTrue(all(len(path.poses) <= 4 for path in paths))
                self.assertGreater(stamp_ns(paths[-1].poses[0]), 10 * 10**9)
                for keyframe in paths[-1].poses:
                    self.assertEqual(keyframe.header.frame_id, 'odom')
                    expected = expected_by_stamp[stamp_ns(keyframe)]
                    self.assertAlmostEqual(keyframe.pose.position.x, expected[0, 3], delta=0.02)
                    self.assertAlmostEqual(keyframe.pose.position.y, expected[1, 3], delta=0.02)
                    self.assertAlmostEqual(keyframe.pose.position.z, 0.0, delta=0.02)
                self.assertEqual(submaps[-1].header.frame_id, 'odom')
                xyz = np.asarray([tuple(point) for point in point_cloud2.read_points(
                    submaps[-1], field_names=('x', 'y', 'z'), skip_nans=True)], dtype=float)
                self.assertGreater(len(xyz), 50)
                residual = np.min(np.stack([np.abs(xyz[:, 0] - 3.0), np.abs(xyz[:, 1] + 2.0),
                                            np.abs(xyz[:, 0] - 13.0), np.abs(xyz[:, 1] - 8.0)]),
                                  axis=0)
                self.assertLess(np.quantile(residual, 0.99), 0.04)
                self.assertGreater(len(mapping_frames), 4)
                self.assertEqual([m.id for m in mapping_frames], list(range(len(mapping_frames))))
                for frame in mapping_frames:
                    expected = expected_by_stamp[stamp_ns(frame)] @ extrinsic
                    self.assertEqual(frame.header.frame_id, 'odom')
                    self.assertEqual(frame.cloud.header.frame_id, 'test_laser')
                    self.assertEqual(frame.header.stamp, frame.cloud.header.stamp)
                    p = frame.pose.position
                    np.testing.assert_allclose([p.x, p.y, p.z], expected[:3, 3], atol=.02)
                    points = np.asarray([tuple(p) for p in point_cloud2.read_points(
                        frame.cloud, field_names=('x', 'y', 'z'), skip_nans=True)])
                    base_points = (extrinsic @ np.column_stack([points, np.ones(len(points))]).T).T[:, :3]
                    self.assertFalse(np.any(np.all((base_points >= [-.3, -.21, -.05]) &
                                                   (base_points <= [.22, .21, .25]), axis=1)))
                # Initial mapping cloud retains the floor, unlike the registration submap.
                first_points = np.asarray([tuple(p) for p in point_cloud2.read_points(
                    mapping_frames[0].cloud, field_names=('x', 'y', 'z'), skip_nans=True)])
                world_points = (extrinsic @ np.column_stack([first_points, np.ones(len(first_points))]).T).T
                self.assertGreater(np.count_nonzero(np.abs(world_points[:, 2]) < .01), 100)
            else:
                self.assertFalse(paths)
                self.assertFalse(submaps)
                self.assertFalse(mapping_frames)
        finally:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()
            node.destroy_node()
            rclpy.shutdown()
            log.close()


if __name__ == '__main__':
    unittest.main()
