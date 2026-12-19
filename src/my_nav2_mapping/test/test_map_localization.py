"""Probe the real mapper with different archive and live odometry origins."""
from pathlib import Path
import math
import signal
import shutil
import subprocess
import tempfile
import time
import unittest

import numpy as np
import rclpy
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TransformStamped
from my_nav2_interfaces.msg import MappingKeyframe
from my_nav2_interfaces.srv import MapFile
from nav_msgs.msg import Odometry, Path as NavPath
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header, String
from tf2_msgs.msg import TFMessage
from tf2_ros import StaticTransformBroadcaster


class MapLocalization(unittest.TestCase):
    def test_runtime_switch_loss_recovery_and_seeded_pcd(self):
        with tempfile.TemporaryDirectory() as temp, tempfile.TemporaryFile('w+') as log:
            root = Path(temp)
            executable = Path(get_package_prefix('my_nav2_mapping')) / 'lib/my_nav2_mapping/cloud_mapper'
            proc = subprocess.Popen([str(executable), '--ros-args',
                '-p', 'map_frame:=map', '-p', 'odom_frame:=odom',
                '-p', 'publish_rate:=10.0', '-p', 'map_voxel_leaf:=0.05',
                '-p', f'archive_directory:={root}/archive'], stdout=log, stderr=log)
            rclpy.init()
            node = rclpy.create_node('map_loc_test')
            try:
                self.exercise(node, root, proc, log)
            finally:
                if proc.poll() is None:
                    proc.send_signal(signal.SIGINT)
                    proc.wait(timeout=5)
                node.destroy_node()
                rclpy.shutdown()

    def exercise(self, node, root, proc, log):
        qos = QoSProfile(depth=5, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        keyframes = node.create_publisher(MappingKeyframe, '/frontend/mapping_keyframe', qos)
        odom = node.create_publisher(Odometry, '/odom', 10)
        seed = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
        statuses, poses, paths, transforms = [], [], [], []
        node.create_subscription(String, '/localization/status', lambda m: statuses.append(m.data), qos)
        node.create_subscription(PoseStamped, '/localization/pose', poses.append, 10)
        node.create_subscription(NavPath, '/mapping/trajectory', paths.append, qos)
        node.create_subscription(TFMessage, '/tf', lambda m: transforms.extend(m.transforms), 10)
        save = node.create_client(MapFile, '/mapping/save_map')
        load = node.create_client(MapFile, '/mapping/load_map')
        static = StaticTransformBroadcaster(node)
        transform = TransformStamped()
        transform.header.frame_id = 'base_footprint'
        transform.child_frame_id = 'laser'
        transform.transform.translation.z = 1.0
        transform.transform.rotation.w = 1.0
        static.sendTransform(transform)

        def wait(predicate):
            deadline = time.monotonic() + 6
            while time.monotonic() < deadline and proc.poll() is None:
                rclpy.spin_once(node, timeout_sec=.02)
                if predicate():
                    return
            log.seek(0)
            self.fail(f'statuses={statuses}\n' + log.read())

        def request(client, path):
            self.assertTrue(client.wait_for_service(timeout_sec=3))
            future = client.call_async(MapFile.Request(path=str(path)))
            wait(future.done)
            return future.result()

        def scan(tick, points, archived=False):
            msg = MappingKeyframe()
            msg.id = 0 if archived else tick + 100  # no common timestamp or frame index
            msg.header = Header(frame_id='odom')
            msg.header.stamp.sec = tick
            msg.pose.orientation.w = 1.0
            msg.pose.position.x = 12.0 if archived else 0.0
            msg.pose.position.y = -7.0 if archived else 0.0
            msg.pose.position.z = 1.0
            msg.cloud = point_cloud2.create_cloud_xyz32(
                Header(frame_id='laser', stamp=msg.header.stamp), points.astype(np.float32))
            keyframes.publish(msg)

        def drive(tick):
            msg = Odometry()
            msg.header.frame_id = 'odom'
            msg.child_frame_id = 'base_footprint'
            msg.header.stamp.sec = tick
            msg.pose.pose.orientation.w = 1.0
            odom.publish(msg)

        wait(lambda: statuses == ['mapping'] and keyframes.get_subscription_count() == 1)
        rng = np.random.default_rng(17)
        scene = np.vstack([rng.normal(center, [1.2, .6, .9], size=(600, 3))
                           for center in [[-6, 4, 2], [7, 3, 1], [3, -6, 0], [-4, -3, 1]]])
        yaw = 2 * math.pi / 3
        c, s = math.cos(yaw), math.sin(yaw)
        query = scene @ np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
        scan(1, scene, True)
        wait(lambda: paths and len(paths[-1].poses) == 1)
        self.assertEqual(paths[-1].header.frame_id, 'map')
        drive(1)
        wait(lambda: transforms and poses)
        self.assertEqual(transforms[-1].transform.rotation.w, 1.0)
        self.assertTrue(request(save, root/'snapshot').success)
        self.assertTrue(request(load, root/'snapshot').success)
        wait(lambda: statuses[-1] == 'searching' and not paths[-1].poses and
             keyframes.get_subscription_count() == 1)
        drive(2)
        scan(2, query)
        wait(lambda: statuses[-1] == 'verifying')
        self.assertEqual(len(transforms), 1)
        self.assertEqual(len(poses), 1)
        scan(3, query)
        wait(lambda: statuses[-1] == 'tracking')
        drive(3)
        wait(lambda: len(transforms) == 2 and len(poses) == 2)
        tf = transforms[-1]
        self.assertEqual((tf.header.frame_id, tf.child_frame_id, tf.header.stamp.sec), ('map', 'odom', 3))
        p = poses[-1].pose.position
        np.testing.assert_allclose([p.x, p.y, p.z], [12, -7, 0], atol=.05)
        self.assertAlmostEqual(tf.transform.rotation.z, math.sin(yaw/2), delta=.015)
        self.assertFalse(request(load, root/'bad').success)
        self.assertEqual(statuses[-1], 'tracking')
        flat = query.copy()
        flat[:, 2] = -1.
        scan(4, flat)
        wait(lambda: statuses[-1] == 'degraded')
        scan(5, flat)
        scan(6, flat)
        wait(lambda: statuses[-1] == 'lost')
        drive(6)
        scan(7, query)
        wait(lambda: statuses[-1] == 'verifying')
        self.assertEqual(len(transforms), 2)
        scan(8, query)
        wait(lambda: statuses[-1] == 'tracking')
        drive(8)
        wait(lambda: len(transforms) == 3)
        drive(11)
        wait(lambda: statuses[-1] == 'lost')
        self.assertEqual(len(transforms), 3)
        self.assertEqual(len(list((root/'archive/keyframes').iterdir())), 1)
        shutil.copyfile(root/'snapshot/map.pcd', root/'bare.pcd')
        self.assertTrue(request(load, root/'bare.pcd').success)
        wait(lambda: statuses[-1] == 'waiting_for_initialpose')
        guess = PoseWithCovarianceStamped()
        guess.header.frame_id = 'map'
        guess.pose.pose.position.x = 12.1
        guess.pose.pose.position.y = -7.
        guess.pose.pose.orientation.w = math.cos(yaw/2)
        guess.pose.pose.orientation.z = math.sin(yaw/2)
        seed.publish(guess)
        wait(lambda: statuses[-1] == 'seeded')
        scan(12, query)
        wait(lambda: statuses[-1] == 'verifying')
        self.assertEqual(len(transforms), 3)
        scan(13, query)
        wait(lambda: statuses[-1] == 'tracking')
        drive(13)
        wait(lambda: len(poses) == 4)
        self.assertAlmostEqual(poses[-1].pose.position.x, 12., delta=.05)


if __name__ == '__main__':
    unittest.main()
