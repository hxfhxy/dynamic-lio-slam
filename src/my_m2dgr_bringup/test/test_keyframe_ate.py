"""Test the offline final-path evaluation without starting ROS or DDS."""
from pathlib import Path
import sys
import tempfile
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from m2dgr_gt_eval import M2DGRGroundTruthEvaluator


class KeyframeATE(unittest.TestCase):
    def test_only_identical_stamps_with_truth_are_compared(self):
        evaluator = M2DGRGroundTruthEvaluator.__new__(M2DGRGroundTruthEvaluator)
        evaluator.localizing = False
        evaluator.base_to_lidar_xyz = np.array([.25, 0., .9])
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


if __name__ == '__main__':
    unittest.main()
