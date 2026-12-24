"""Check the dynamic filter with a delayed and a missing odometry transform."""
import signal
import subprocess
import sys
import time
import unittest

import rclpy
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from tf2_ros import TransformBroadcaster


class DelayedTF(unittest.TestCase):
    def test_waits_for_matching_stamp_and_passes_through_on_timeout(self):
        rclpy.init()
        self.addCleanup(rclpy.shutdown)
        node = rclpy.create_node('delayed_tf_test')
        self.addCleanup(node.destroy_node)
        points = node.create_publisher(PointCloud2, '/points', 5)
        received = []
        node.create_subscription(PointCloud2, '/static_points', received.append, 5)
        broadcaster = TransformBroadcaster(node)
        proc = subprocess.Popen([EXECUTABLE, '--ros-args', '-p', 'tf_wait_timeout:=0.55'])

        def stop():
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                proc.wait(timeout=6)

        self.addCleanup(stop)

        def wait_for(predicate, seconds):
            deadline = time.monotonic() + seconds
            while time.monotonic() < deadline:
                if predicate():
                    return True
                self.assertIsNone(proc.poll())
                rclpy.spin_once(node, timeout_sec=.01)
            return bool(predicate())

        def transform(sec):
            tf = TransformStamped()
            tf.header.frame_id = 'odom'
            tf.child_frame_id = 'base_footprint'
            tf.header.stamp.sec = sec
            tf.transform.rotation.w = 1.
            broadcaster.sendTransform(tf)

        def scan(sec):
            header = Header(frame_id='base_footprint')
            header.stamp.sec = sec
            cloud = create_cloud_xyz32(header, [(2., .1, .5), (3., .3, .7)])
            points.publish(cloud)
            return cloud

        self.assertTrue(wait_for(lambda: points.get_subscription_count() and
                                 node.count_publishers('/static_points') and
                                 node.count_subscribers('/tf'), 8.))
        transform(10)
        scan(10)
        self.assertTrue(wait_for(lambda: len(received) == 1, 2.))
        scan(11)
        self.assertFalse(wait_for(lambda: len(received) > 1, .15))
        transform(11)
        self.assertTrue(wait_for(lambda: len(received) == 2, 1.))
        self.assertEqual(received[-1].header.stamp.sec, 11)
        missing = scan(12)
        self.assertFalse(wait_for(lambda: len(received) > 2, .15))
        self.assertTrue(wait_for(lambda: len(received) == 3, 2.))
        self.assertEqual(received[-1], missing)


if __name__ == '__main__':
    EXECUTABLE = sys.argv.pop(1)
    unittest.main()
