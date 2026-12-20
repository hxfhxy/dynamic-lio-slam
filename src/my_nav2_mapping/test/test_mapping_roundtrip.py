#!/usr/bin/env python3
"""Run the mapper: 80 archived frames, full SE(3), concurrent save/load and failures."""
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
from my_nav2_interfaces.msg import MappingKeyframe
from my_nav2_interfaces.srv import MapFile
from nav_msgs.msg import Path as NavPath
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header


class MapperRoundTrip(unittest.TestCase):
    def test_shutdown_before_first_map_timer(self):
        """A burst must produce a complete final map even with no timer tick."""
        executable = Path(get_package_prefix('my_nav2_mapping')) / 'lib/my_nav2_mapping/cloud_mapper'
        with tempfile.TemporaryDirectory() as temp:
            archive = Path(temp) / 'burst'
            process = subprocess.Popen([str(executable), '--ros-args',
                '-p', f'archive_directory:={archive}', '-p', 'publish_rate:=0.01',
                '-p', 'map_frame:=odom', '-p', 'map_voxel_leaf:=0.05'])
            rclpy.init()
            node = rclpy.create_node('shutdown_regression')
            qos = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            publisher = node.create_publisher(MappingKeyframe, '/frontend/mapping_keyframe', qos)
            counts = []
            node.create_subscription(NavPath, '/mapping/trajectory',
                                     lambda path: counts.append(len(path.poses)), qos)
            try:
                deadline = time.monotonic() + 8
                while not publisher.get_subscription_count() and time.monotonic() < deadline:
                    rclpy.spin_once(node, timeout_sec=.02)
                self.assertTrue(publisher.get_subscription_count())
                for i in range(80):
                    msg = MappingKeyframe()
                    msg.id = i
                    msg.header.frame_id = 'odom'
                    msg.header.stamp.sec = i + 1
                    msg.pose.orientation.w = 1.
                    msg.pose.position.x = float(i)
                    msg.cloud = point_cloud2.create_cloud_xyz32(
                        Header(frame_id='laser', stamp=msg.header.stamp), [(1., 0., 0.)])
                    publisher.publish(msg)
                while counts[-1:] != [80] and time.monotonic() < deadline:
                    rclpy.spin_once(node, timeout_sec=.02)
                self.assertEqual(counts[-1:], [80])
            finally:
                if process.poll() is None:
                    process.send_signal(signal.SIGINT)
                process.wait(timeout=5)
                node.destroy_node()
                rclpy.shutdown()
            self.assertEqual(process.returncode, 0)
            rows = (archive / 'trajectory_lidar_ns.txt').read_text().splitlines()
            self.assertEqual([int(row.split()[0]) for row in rows],
                             [(i + 1) * 10**9 for i in range(80)])
            self.assertEqual(len(list((archive / 'keyframes').glob('*/cloud.pcd'))), 80)
            self.assertIn(b'POINTS 80\n', (archive / 'map.pcd').read_bytes()[:300])

    def test_archive_save_reload_and_failures(self):
        namespace = f'/mapping_test_{os.getpid()}'
        args = ['--ros-args']
        for topic in ('frontend/mapping_keyframe', 'mapping/map', 'mapping/trajectory',
                      'mapping/save_map', 'mapping/load_map'):
            args += ['-r', f'/{topic}:={namespace}/{topic}']
        rclpy.init(args=args)
        node = rclpy.create_node('mapping_regression')
        maps, paths = [], []
        qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(PointCloud2, '/mapping/map', maps.append, qos)
        node.create_subscription(NavPath, '/mapping/trajectory', paths.append, qos)
        publisher = node.create_publisher(MappingKeyframe, '/frontend/mapping_keyframe', qos)
        save = node.create_client(MapFile, '/mapping/save_map')
        load = node.create_client(MapFile, '/mapping/load_map')
        temporary = tempfile.TemporaryDirectory(prefix='mapping_ros_test_')
        root = Path(temporary.name)
        log = tempfile.TemporaryFile(mode='w+')
        executable = Path(get_package_prefix('my_nav2_mapping')) / 'lib/my_nav2_mapping/cloud_mapper'
        process = subprocess.Popen([str(executable)] + args + [
            '-p', 'map_frame:=mapping_odom', '-p', 'map_voxel_leaf:=0.05',
            '-p', 'publish_rate:=20.0', '-p', f'archive_directory:={root}/live'],
            stdout=log, stderr=log, start_new_session=True)

        def wait(predicate, timeout=8):
            until = time.monotonic() + timeout
            while time.monotonic() < until:
                rclpy.spin_once(node, timeout_sec=.02)
                if predicate():
                    return
                if process.poll() is not None:
                    break
            log.seek(0)
            self.fail('Mapper timeout\n' + log.read())

        def spin_for(seconds):
            until = time.monotonic() + seconds
            while time.monotonic() < until:
                rclpy.spin_once(node, timeout_sec=.02)

        def request(client, path):
            self.assertTrue(client.wait_for_service(timeout_sec=5))
            future = client.call_async(MapFile.Request(path=str(path)))
            wait(future.done)
            return future.result()

        def xyz(msg):
            points = np.array([tuple(p) for p in point_cloud2.read_points(
                msg, field_names=('x', 'y', 'z'), skip_nans=True)])
            return points[np.lexsort((points[:, 2], points[:, 1], points[:, 0]))]

        try:
            wait(lambda: publisher.get_subscription_count() == 1)
            expected = []
            for i in range(70):
                msg = MappingKeyframe()
                msg.id = i
                msg.header = Header(frame_id='mapping_odom')
                msg.header.stamp.sec = 10 + i
                msg.pose.position.x = .2 * i
                msg.pose.position.z = .3
                msg.pose.orientation.x = math.sin(.3/2)
                msg.pose.orientation.w = math.cos(.3/2)
                header = Header(frame_id='laser', stamp=msg.header.stamp)
                msg.cloud = point_cloud2.create_cloud_xyz32(header, [(1.01, .02, 0), (1.01, .02, 1)])
                publisher.publish(msg)
                wait(lambda: paths and len(paths[-1].poses) == i + 1)
                for z in (0, 1):
                    expected.append([.2*i+1.01, math.cos(.3)*.02-math.sin(.3)*z,
                                     .3+math.sin(.3)*.02+math.cos(.3)*z])
            wait(lambda: maps and maps[-1].width == 140)
            self.assertEqual(maps[-1].header.frame_id, 'mapping_odom')
            expected = np.asarray(expected)
            expected = expected[np.lexsort((expected[:, 2], expected[:, 1], expected[:, 0]))]
            np.testing.assert_allclose(xyz(maps[-1]), expected, atol=2e-6)
            self.assertEqual(len(list((root/'live/keyframes').glob('*/cloud.pcd'))), 70)
            self.assertTrue((root/'live/keyframes/000000000000/pose.yaml').exists())
            self.assertEqual(node.count_publishers('/tf'), 0)
            # Save a consistent snapshot while later keyframes keep arriving.
            self.assertTrue(save.wait_for_service(timeout_sec=5))
            concurrent = save.call_async(MapFile.Request(path=str(root/'during_input')))
            for i in range(70, 80):
                msg.id = i
                msg.header.stamp.sec = 10 + i
                msg.cloud.header.stamp = msg.header.stamp
                msg.pose.position.x = .2 * i
                publisher.publish(msg)
                wait(lambda: paths and len(paths[-1].poses) == i + 1)
            wait(concurrent.done)
            snapshot = concurrent.result()
            self.assertTrue(snapshot.success, snapshot.message)
            self.assertGreaterEqual(snapshot.keyframes, 70)
            self.assertLessEqual(snapshot.keyframes, 80)
            self.assertEqual(snapshot.points, snapshot.keyframes * 2)
            self.assertEqual(len(list((root/'during_input/keyframes').glob('*/cloud.pcd'))),
                             snapshot.keyframes)
            # Invalid frame cannot alter map/history; a failed load preserves live state.
            msg.id = 80
            msg.header.stamp.sec = 90
            msg.cloud.header.stamp = msg.header.stamp
            msg.pose.orientation.w = 0.0
            msg.pose.orientation.x = 0.0
            publisher.publish(msg)
            spin_for(.1)
            self.assertFalse((root/'live/keyframes/000000000080').exists())
            saved = request(save, root/'saved')
            self.assertTrue(saved.success, saved.message)
            self.assertEqual((saved.points, saved.keyframes), (160, 80))
            self.assertFalse(request(save, root/'saved').success)
            self.assertFalse(request(load, root/'missing.pcd').success)
            self.assertEqual(len(paths[-1].poses), 80)
            before = xyz(maps[-1])
            self.assertTrue(request(load, root/'saved').success)
            wait(lambda: publisher.get_subscription_count() == 0)
            np.testing.assert_array_equal(xyz(maps[-1]), before)
            self.assertTrue(request(save, root/'copy').success)
            self.assertEqual(len(list((root/'copy/keyframes').glob('*/cloud.pcd'))), 80)
            # Standalone PCD reload replaces the map and clears the archived trajectory.
            self.assertTrue(request(load, root/'saved/map.pcd').success)
            wait(lambda: paths and not paths[-1].poses)
            np.testing.assert_array_equal(xyz(maps[-1]), before)
            # A late subscriber must receive the saved cloud without a new input frame.
            late = []
            node.create_subscription(PointCloud2, '/mapping/map', late.append, qos)
            wait(lambda: late)
            np.testing.assert_array_equal(xyz(late[-1]), before)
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
            temporary.cleanup()


if __name__ == '__main__':
    unittest.main()
