"""Test the offline final-path evaluation without starting ROS or DDS."""
from pathlib import Path
import sys
import tempfile
import unittest

import numpy as np
import yaml
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from m2dgr_gt_eval import M2DGRGroundTruthEvaluator, fit_yaw_se3


class KeyframeATE(unittest.TestCase):
    def test_only_identical_stamps_with_truth_are_compared(self):
        evaluator = M2DGRGroundTruthEvaluator.__new__(M2DGRGroundTruthEvaluator)
        evaluator.localizing = False
        evaluator.base_to_lidar_xyz = np.array([.25, 0., .9])
        evaluator.base_from_lidar = Rotation.identity()
        evaluator.reference_offset = None
        evaluator.interpolation_gap = .05
        evaluator.est_records = []
        evaluator.slam_records = []
        evaluator.gt_stamps = []
        truth = []
        lines = []
        for i in range(9):
            sec = 1627729514 + i
            nsec = 96183777 + i * 123
            t = sec + nsec * 1e-9
            if i != 6:  # no ground truth for this time
                evaluator.gt_stamps.append(t)
                truth.append((i, i % 2, 0.))
            if i != 7:  # missing odometry
                evaluator.est_records.append((t, i + (i == 3), i % 2, 0., 0., 0., 0., 1.))
            if i != 8:  # ordinary odometry with no keyframe
                lines.append(f'{sec * 10**9 + nsec} {i + .25} {i % 2} .9 0 0 0 1')
            evaluator.est_records.append((t + .01, 500., 0., 0., 0., 0., 0., 1.))
        evaluator.gt_local_pos = np.asarray(truth)
        with tempfile.TemporaryDirectory() as temp:
            evaluator.mapping_archive = temp
            (Path(temp) / 'session.yaml').touch()
            (Path(temp) / 'trajectory_lidar_ns.txt').write_text('\n'.join(lines))
            evaluator._read_drained_path()
        raw, optimized = evaluator._paired_keyframe_stats()
        self.assertEqual((raw[0], optimized[0]), (6, 6))
        self.assertGreater(raw[1], .1)
        self.assertLess(raw[1], .5)
        self.assertLess(optimized[1], 1e-10)
        evaluator.localizing = True
        self.assertIsNone(evaluator._paired_keyframe_stats())

    def test_geode_pose_is_converted_to_base_including_rotation(self):
        calibration = yaml.safe_load((Path(__file__).parents[1] /
                                      'config/extrinsics.yaml').read_text())['geode_gamma']
        extrinsic = calibration['imu_from_lidar']
        ev = M2DGRGroundTruthEvaluator.__new__(M2DGRGroundTruthEvaluator)
        ev.base_to_lidar_xyz = np.asarray(extrinsic[:3])
        ev.base_from_lidar = Rotation.from_quat(extrinsic[3:])
        base = Rotation.from_euler('xyz', [.21, -.3, 1.1])
        position = np.array([3.5, -1.1, 2.])
        sensor_position = position + base.apply(ev.base_to_lidar_xyz)
        sensor_rotation = (base * ev.base_from_lidar).as_quat()
        record = ev._base_record(42., *sensor_position, *sensor_rotation)
        np.testing.assert_allclose(record[1:4], position, atol=1e-12)
        np.testing.assert_allclose(Rotation.from_quat(record[4:]).as_matrix(),
                                   base.as_matrix(), atol=1e-12)

    def test_hilti_first_matched_base_anchors_gt_without_inverting_z(self):
        ev = M2DGRGroundTruthEvaluator.__new__(M2DGRGroundTruthEvaluator)
        ev.gt_stamps = [10., 11.]
        ev.base_from_imu = Rotation.from_quat([.7071068, -.7071068, 0., 0.])
        world_base = Rotation.from_euler('z', 1.3)
        ev.gt_imu_rotations = Rotation.concatenate(
            [ev.base_from_imu, world_base * ev.base_from_imu])
        ref = np.array([4., 3., 1.])
        ev._anchor_imu_gt(11.002, np.zeros(3), Rotation.identity(), ref)
        rot, trans = ev.gt_display_transform
        np.testing.assert_allclose(rot @ ref + trans, np.zeros(3), atol=1e-12)
        step = world_base.apply([1., 0., -3.])
        np.testing.assert_allclose(rot @ step, [1., 0., -3.], atol=1e-12)

    def test_position_only_gt_yaw_aligns_without_roll_and_stays_anchored(self):
        class DummyClock:
            def now(self):
                class DummyTime:
                    def to_msg(self):
                        from builtin_interfaces.msg import Time
                        return Time()
                return DummyTime()

        class DummyPub:
            def __init__(self):
                self.msgs = []

            def publish(self, msg):
                self.msgs.append(msg)

        evaluator = M2DGRGroundTruthEvaluator.__new__(M2DGRGroundTruthEvaluator)
        evaluator.reference_offset = None
        evaluator.align_gt_yaw_only = True
        evaluator.gt_imu_rotations = None
        evaluator.gt_local_pos = np.array([
            [0.0, 0.0, 0.0],
            [-1.0, 10.0, -0.2],
            [-2.0, 20.0, -0.5],
            [-3.0, 30.0, -0.8],
            [-4.0, 40.0, -1.1],
            [-16.71, 251.62, -5.47],
        ], dtype=np.float64)
        evaluator.gt_path_pub = DummyPub()
        evaluator.get_clock = lambda: DummyClock()

        # Still nearly stationary -> do not publish an arbitrary heading.
        evaluator.matched_est = [[0.1 * i, 0.0, 0.0] for i in range(6)]
        evaluator.matched_gt = [[0.0, 0.0, 0.0] for _ in range(6)]
        evaluator._publish_gt_path()
        self.assertEqual(len(evaluator.gt_path_pub.msgs), 0)

        # Straight horizontal motion (+X) vs GT heading (+93.8 deg near +Y).
        gt_sub = evaluator.gt_local_pos[:5]
        # True tunnel azimuth ~95.7 deg in this synthetic sample.
        yaw = np.arctan2(40.0, -4.0)
        ct, st = np.cos(-yaw), np.sin(-yaw)
        rz_inv = np.array([[ct, -st, 0.0], [st, ct, 0.0], [0.0, 0.0, 1.0]])
        evaluator.matched_est = (gt_sub @ rz_inv.T).tolist()
        evaluator.matched_gt = gt_sub.tolist()
        evaluator._publish_gt_path()
        self.assertEqual(len(evaluator.gt_path_pub.msgs), 1)
        poses = evaluator.gt_path_pub.msgs[-1].poses
        pts = np.array([[p.pose.position.x, p.pose.position.y, p.pose.position.z] for p in poses])
        np.testing.assert_allclose(pts[0], [0.0, 0.0, 0.0], atol=1e-9)
        self.assertGreater(pts[-1, 0], 250.0)
        self.assertLess(abs(pts[-1, 1]), 10.0)
        np.testing.assert_allclose(pts[:, 2], evaluator.gt_local_pos[:, 2], atol=1e-9)

        # Overshoot straight beyond the far end -> start remains anchored at origin.
        evaluator.matched_est.append([400.0, 0.0, 0.0])
        evaluator.matched_gt.append([0.0, 0.0, 0.0])
        rot, trans = fit_yaw_se3(np.asarray(evaluator.matched_est), np.asarray(evaluator.matched_gt))
        aligned = (evaluator.gt_local_pos - trans) @ rot
        np.testing.assert_allclose(aligned[0], [0.0, 0.0, 0.0], atol=1e-9)


if __name__ == '__main__':
    unittest.main()
