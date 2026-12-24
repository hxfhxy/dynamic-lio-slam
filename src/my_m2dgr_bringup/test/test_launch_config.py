#!/usr/bin/env python3
"""Unit tests for config/launch.json parsing, validation, and CLI override precedence."""

import os
from pathlib import Path
import sys
import tempfile
import unittest
import subprocess

SCRIPT_DIR = Path(__file__).resolve().parents[1] / 'scripts'
sys.path.insert(0, str(SCRIPT_DIR))

from resolve_launch_config import (  # noqa: E402
    load_launch_json,
    resolve_launch_plan,
    strip_json_comments,
)


class LaunchConfigTest(unittest.TestCase):
    def test_generator_preserves_existing_bag_and_gt(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            bag, gt = root / 'bag', root / 'gt.txt'
            bag.mkdir()
            sentinel = bag / 'keep.txt'
            sentinel.write_text('keep')
            gt.write_text('existing')
            cmd = [sys.executable, str(SCRIPT_DIR / 'generate_m2dgr_smoke_bag.py'),
                   '--gt-out', str(gt), '--duration', '0.2', '--bag-out']
            first = subprocess.run(cmd + [str(bag)], capture_output=True, text=True)
            self.assertNotEqual(first.returncode, 0)
            self.assertIn('Refusing to replace', first.stderr)
            self.assertEqual(sentinel.read_text(), 'keep')
            fresh = root / 'fresh'
            second = subprocess.run(cmd + [str(fresh)], capture_output=True, text=True)
            self.assertNotEqual(second.returncode, 0)
            self.assertIn('Refusing to overwrite', second.stderr)
            self.assertFalse(fresh.exists())
            self.assertEqual(gt.read_text(), 'existing')

    def test_repo_default_launch_json_is_valid(self):
        repo_root = Path(__file__).resolve().parents[3]
        cfg_path = repo_root / 'config' / 'launch.json'
        self.assertTrue(cfg_path.is_file(), f'Missing {cfg_path}')
        settings = load_launch_json(cfg_path)
        self.assertEqual(settings['dataset'], '')
        self.assertTrue(settings['dynamic_filter'])
        self.assertTrue(settings['loop_closure'])
        self.assertEqual(settings['rate'], 1.0)

    def test_strip_comments_preserves_urls_in_strings(self):
        raw = '// header comment\n{\n  "bag": "http://example.com/a/*b*/", /* block */ "rate": 1.5\n}\n'
        cleaned = strip_json_comments(raw)
        self.assertIn('http://example.com/a/*b*/', cleaned)
        self.assertNotIn('header comment', cleaned)
        self.assertNotIn('block', cleaned)

    def test_json_paths_and_cli_overrides(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / 'config').mkdir()
            (root / 'bags' / 'gate_01_ros2').mkdir(parents=True)
            (root / 'bags' / 'gate_01_ros2' / 'metadata.yaml').write_text('x', encoding='utf-8')
            (root / 'bags' / 'door_02_ros2').mkdir(parents=True)
            (root / 'bags' / 'door_02_ros2' / 'metadata.yaml').write_text('x', encoding='utf-8')
            (root / 'bags' / 'exp14_basement_2_ros2').mkdir(parents=True)
            (root / 'bags' / 'exp14_basement_2_ros2' / 'metadata.yaml').write_text('x', encoding='utf-8')
            (root / 'bags' / 'shield_tunnel3_gamma_ros2').mkdir(parents=True)
            (root / 'bags' / 'shield_tunnel3_gamma_ros2' / 'metadata.yaml').write_text('x', encoding='utf-8')
            (root / 'gt').mkdir()
            (root / 'gt' / 'gate_01.txt').write_text('0 0 0 0 0 0 0 1\n', encoding='utf-8')
            (root / 'gt' / 'door_02.txt').write_text('0 0 0 0 0 0 0 1\n', encoding='utf-8')
            (root / 'gt' / 'exp14_basement_2.txt').write_text('0 0 0 0 0 0 0 1\n', encoding='utf-8')
            (root / 'gt' / 'shield_tunnel3_gamma.txt').write_text('0 0 0 0 0 0 0 1\n', encoding='utf-8')

            cfg = root / 'config' / 'launch.json'
            cfg.write_text(
                '// test config\n'
                '{\n'
                '  "bag": "bags/gate_01_ros2",\n'
                '  "gt_file": "gt/gate_01.txt",\n'
                '  "rviz": false,\n'
                '  "rate": 1.5\n'
                '}\n',
                encoding='utf-8',
            )

            # 1. Default from JSON
            plan = resolve_launch_plan(root, cfg, [], cwd=root)
            self.assertEqual(plan['bag'], str((root / 'bags' / 'gate_01_ros2').resolve()))
            self.assertEqual(plan['gt_file'], str((root / 'gt' / 'gate_01.txt').resolve()))
            self.assertEqual(plan['dataset'], 'm2dgr')
            self.assertIn('rviz:=false', plan['launch_args'])
            self.assertIn('rate:=1.5', plan['launch_args'])

            # 2. Positional bag override should NOT leak gate_01.txt GT from JSON; auto-matches door_02.txt
            plan2 = resolve_launch_plan(
                root, cfg, ['bags/door_02_ros2', 'deskew:=false', 'rviz:=true'], cwd=root)
            self.assertEqual(plan2['bag'], str((root / 'bags' / 'door_02_ros2').resolve()))
            self.assertEqual(plan2['gt_file'], str((root / 'gt' / 'door_02.txt').resolve()))
            self.assertIn('deskew:=false', plan2['launch_args'])
            self.assertIn('rviz:=true', plan2['launch_args'])

            # 3. Explicit empty gt_file:= disables auto GT matching
            plan3 = resolve_launch_plan(root, cfg, ['bags/door_02_ros2', 'gt_file:='], cwd=root)
            self.assertEqual(plan3['gt_file'], '')
            self.assertFalse(any(a.startswith('gt_file:=') for a in plan3['launch_args']))

            # 4. Positional Hilti bag auto-switches dataset to hilti, matches exp14 GT, and leaves sensor topics/frames to preset
            plan4 = resolve_launch_plan(root, cfg, ['bags/exp14_basement_2_ros2'], cwd=root)
            self.assertEqual(plan4['dataset'], 'hilti')
            self.assertEqual(plan4['gt_file'], str((root / 'gt' / 'exp14_basement_2.txt').resolve()))
            self.assertFalse(any(a.startswith('points_topic:=') for a in plan4['launch_args']))
            self.assertFalse(any(a.startswith('lidar_frame:=') for a in plan4['launch_args']))
            self.assertFalse(any(a.startswith('imu_frame:=') for a in plan4['launch_args']))

            # 5. Positional GEODE gamma bag auto-switches dataset to geode_gamma and matches GT
            plan5 = resolve_launch_plan(root, cfg, ['bags/shield_tunnel3_gamma_ros2'], cwd=root)
            self.assertEqual(plan5['dataset'], 'geode_gamma')
            self.assertEqual(plan5['gt_file'], str((root / 'gt' / 'shield_tunnel3_gamma.txt').resolve()))

    def test_invalid_keys_and_types_rejected(self):
        with tempfile.TemporaryDirectory() as tmp:
            cfg = Path(tmp) / 'bad.json'
            for bad_json in (
                '{"unknown_key": 1}',
                '{"rate": -1.0}',
                '{"frontend": "gicp"}',
                '{"use_imu": true}',
                '{"planar": false}',
                '{"dataset": "kitti"}',
                '{"dynamic_filter": "yes"}',
            ):
                cfg.write_text(bad_json, encoding='utf-8')
                with self.assertRaises(ValueError, msg=bad_json):
                    load_launch_json(cfg)


if __name__ == '__main__':
    os.environ.pop('LAUNCH_CONFIG', None)
    unittest.main()
