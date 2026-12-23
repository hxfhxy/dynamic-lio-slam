#!/usr/bin/env python3
"""Parse config/launch.json (with // and /* */ comments) and merge CLI overrides for run_m2dgr.sh."""

from __future__ import annotations

import datetime
import json
import math
import os
from pathlib import Path
import re
import shlex
import sys
from typing import Any


_JSONC_TOKEN = re.compile(r'"(?:\\.|[^"\\])*"|//[^\n]*|/\*[\s\S]*?\*/')

_CHOICES: dict[str, tuple[str, ...]] = {
    'dataset': ('', 'm2dgr', 'kitti', 'hilti'),
    'frontend': ('', 'gicp', 'ieskf'),
    'rtk_reference': ('xsens_imu', 'gnss_antenna'),
}
_BOOLEANS = ('use_imu', 'planar', 'dynamic_filter', 'loop_closure', 'rviz')
_OPT_BOOLEANS = ('deskew',)
_PATHS = ('bag', 'gt_file', 'load_path', 'archive_dir', 'output_traj', 'params_file')
_STRINGS = ('points_topic', 'imu_topic', 'lidar_frame', 'imu_frame')
_NUMBERS = ('rate', 'start_offset', 'gt_diagnostic_offset_sec')

_ALL_KEYS = (
    set(_CHOICES) | set(_BOOLEANS) | set(_OPT_BOOLEANS) | set(_PATHS) | set(_STRINGS) | set(_NUMBERS)
)


def strip_json_comments(text: str) -> str:
    def _replace(match: re.Match[str]) -> str:
        token = match.group(0)
        return token if token.startswith('"') else '\n' * token.count('\n')

    return _JSONC_TOKEN.sub(_replace, text)


def _as_bool_str(value: bool) -> str:
    return 'true' if value else 'false'


def _parse_cli_bool(key: str, raw: str) -> bool:
    v = raw.strip().lower()
    if v in ('1', 'true', 'yes', 'on'):
        return True
    if v in ('0', 'false', 'no', 'off'):
        return False
    raise ValueError(f'CLI override "{key}:={raw}" must be a boolean (true/false).')


def resolve_path(value: str, base_dir: Path) -> str:
    stripped = value.strip()
    if not stripped:
        return ''
    path = Path(os.path.expandvars(stripped)).expanduser()
    if not path.is_absolute():
        path = base_dir / path
    return str(path.resolve())


def load_launch_json(config_path: Path) -> dict[str, Any]:
    try:
        raw = config_path.read_text(encoding='utf-8-sig')
        data = json.loads(strip_json_comments(raw))
    except (OSError, ValueError) as exc:
        raise ValueError(f'Cannot read launch config {config_path}: {exc}') from exc

    if not isinstance(data, dict):
        raise ValueError(f'{config_path}: root must be a JSON object.')

    unknown = data.keys() - _ALL_KEYS
    if unknown:
        raise ValueError(f'{config_path}: unknown keys: {", ".join(sorted(unknown))}')

    settings: dict[str, Any] = {
        'dataset': '',
        'bag': '',
        'gt_file': '',
        'frontend': '',
        'use_imu': True,
        'deskew': '',
        'planar': False,
        'dynamic_filter': True,
        'loop_closure': True,
        'load_path': '',
        'archive_dir': '',
        'output_traj': '',
        'params_file': '',
        'rate': 1.0,
        'start_offset': 0.0,
        'rviz': True,
        'rtk_reference': 'xsens_imu',
        'gt_diagnostic_offset_sec': 0.0,
        'points_topic': '',
        'imu_topic': '',
        'lidar_frame': '',
        'imu_frame': '',
    }
    settings.update(data)
    validate_settings(settings, source=str(config_path))
    return settings


def validate_settings(settings: dict[str, Any], source: str) -> None:
    for key, choices in _CHOICES.items():
        val = settings.get(key)
        if not isinstance(val, str) or val.strip().lower() not in choices:
            raise ValueError(f'{source}: "{key}" must be one of {list(choices)}.')
        settings[key] = val.strip().lower()

    for key in _BOOLEANS:
        if not isinstance(settings.get(key), bool):
            raise ValueError(f'{source}: "{key}" must be a JSON boolean (true/false).')

    for key in _OPT_BOOLEANS:
        val = settings.get(key)
        if isinstance(val, bool):
            continue
        if isinstance(val, str):
            low = val.strip().lower()
            if low in ('', 'auto'):
                settings[key] = ''
                continue
            if low in ('true', 'false'):
                settings[key] = (low == 'true')
                continue
        raise ValueError(f'{source}: "{key}" must be true, false, or "" (auto).')

    for key in _PATHS:
        if not isinstance(settings.get(key), str):
            raise ValueError(f'{source}: "{key}" must be a string path (or "").')

    for key in _STRINGS:
        val = settings.get(key)
        if not isinstance(val, str):
            raise ValueError(f'{source}: "{key}" must be a string.')
        settings[key] = val.strip()

    for key in _NUMBERS:
        val = settings.get(key)
        if type(val) not in (int, float) or not math.isfinite(val):
            raise ValueError(f'{source}: "{key}" must be a finite number.')
        settings[key] = float(val)

    if settings['rate'] <= 0.0:
        raise ValueError(f'{source}: "rate" must be > 0.')
    if settings['start_offset'] < 0.0:
        raise ValueError(f'{source}: "start_offset" must be >= 0.')


def apply_cli_overrides(
    settings: dict[str, Any],
    cli_args: list[str],
    cwd: Path,
) -> tuple[dict[str, Any], list[str], set[str]]:
    """Apply positional [bag [gt_file]] and key:=value overrides; return (merged, passthrough, explicit)."""
    merged = dict(settings)
    passthrough: list[str] = []
    positional: list[str] = []
    explicit_keys: set[str] = set()

    idx = 0
    while idx < len(cli_args) and ':=' not in cli_args[idx] and len(positional) < 2:
        positional.append(cli_args[idx])
        idx += 1

    if len(positional) >= 1 and positional[0].strip():
        merged['bag'] = resolve_path(positional[0], cwd)
        explicit_keys.add('bag')
    if len(positional) >= 2 and positional[1].strip():
        merged['gt_file'] = resolve_path(positional[1], cwd)
        explicit_keys.add('gt_file')

    for raw_arg in cli_args[idx:]:
        if ':=' not in raw_arg:
            passthrough.append(raw_arg)
            continue
        key, val = raw_arg.split(':=', 1)
        key = key.strip()
        if key not in _ALL_KEYS:
            passthrough.append(raw_arg)
            continue
        explicit_keys.add(key)
        if key in _BOOLEANS:
            merged[key] = _parse_cli_bool(key, val)
        elif key in _OPT_BOOLEANS:
            low = val.strip().lower()
            merged[key] = '' if low in ('', 'auto') else _parse_cli_bool(key, val)
        elif key in _NUMBERS:
            try:
                merged[key] = float(val)
            except ValueError as exc:
                raise ValueError(f'CLI override "{raw_arg}" must be a finite number.') from exc
        elif key in _PATHS:
            merged[key] = resolve_path(val, cwd) if val.strip() else ''
        else:
            merged[key] = val.strip()

    # If the user overrode bag on CLI without overriding gt_file/dataset, avoid stale pairings from JSON.
    if 'bag' in explicit_keys and 'gt_file' not in explicit_keys:
        merged['gt_file'] = ''
    if 'bag' in explicit_keys and 'dataset' not in explicit_keys:
        merged['dataset'] = ''

    validate_settings(merged, source='CLI overrides')
    return merged, passthrough, explicit_keys


def resolve_launch_plan(
    root_dir: Path,
    config_path: Path | None,
    cli_args: list[str],
    cwd: Path | None = None,
) -> dict[str, Any]:
    cwd = cwd or Path.cwd()
    if config_path is not None and config_path.exists():
        settings = load_launch_json(config_path)
    elif config_path is not None:
        raise ValueError(f'Launch config not found: {config_path}')
    else:
        settings = {
            'dataset': '', 'bag': '', 'gt_file': '', 'frontend': '',
            'use_imu': True, 'deskew': '', 'planar': False,
            'dynamic_filter': True, 'loop_closure': True, 'load_path': '',
            'archive_dir': '', 'output_traj': '', 'params_file': '',
            'rate': 1.0, 'start_offset': 0.0, 'rviz': True,
            'rtk_reference': 'xsens_imu', 'gt_diagnostic_offset_sec': 0.0,
            'points_topic': '', 'imu_topic': '',
            'lidar_frame': '', 'imu_frame': '',
        }

    # Resolve JSON paths relative to repository root before merging CLI overrides (which resolve to cwd).
    for key in _PATHS:
        if settings[key]:
            settings[key] = resolve_path(settings[key], root_dir)

    merged, passthrough, explicit_keys = apply_cli_overrides(settings, cli_args, cwd)

    # Auto-select bag if left empty.
    smoke_bag = str((root_dir / 'bags' / 'm2dgr_smoke_test').resolve())
    if not merged['bag']:
        if (root_dir / 'bags' / 'gate_01_ros2' / 'metadata.yaml').is_file():
            merged['bag'] = str((root_dir / 'bags' / 'gate_01_ros2').resolve())
        elif (root_dir / 'bags' / 'door_02_ros2' / 'metadata.yaml').is_file():
            merged['bag'] = str((root_dir / 'bags' / 'door_02_ros2').resolve())
        else:
            merged['bag'] = smoke_bag

    need_smoke_gen = (merged['bag'] == smoke_bag and not Path(smoke_bag).is_dir())
    bag_name = Path(merged['bag']).name

    if not merged['gt_file'] and 'gt_file' not in explicit_keys:
        if merged['bag'] == smoke_bag:
            smoke_gt = root_dir / 'gt' / 'm2dgr_smoke_test_gt.txt'
            if need_smoke_gen or smoke_gt.is_file():
                merged['gt_file'] = str(smoke_gt.resolve())
        else:
            stem = bag_name[:-5] if bag_name.endswith('_ros2') else bag_name
            candidate_gt = root_dir / 'gt' / f'{stem}.txt'
            if candidate_gt.is_file():
                merged['gt_file'] = str(candidate_gt.resolve())

    if not merged['dataset']:
        if bag_name.startswith('kitti'):
            merged['dataset'] = 'kitti'
        elif bag_name.startswith(('hilti', 'exp')):
            merged['dataset'] = 'hilti'
        else:
            merged['dataset'] = 'm2dgr'

    session = bag_name
    default_archive = root_dir / 'maps' / session
    default_traj = root_dir / 'results' / f'{session}_traj_est.txt'
    if default_archive.exists() or default_traj.exists():
        ts = datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f')
        session = f'{bag_name}_{ts}'
        default_archive = root_dir / 'maps' / session
        default_traj = root_dir / 'results' / f'{session}_traj_est.txt'

    archive_dir = merged['archive_dir'] or str(default_archive.resolve())
    output_traj = merged['output_traj'] or str(default_traj.resolve())

    launch_args: list[str] = [
        f"dataset:={merged['dataset']}",
        f"bag:={merged['bag']}",
        f"config_dir:={(root_dir / 'src' / 'my_m2dgr_bringup' / 'config').resolve()}",
        f"output_traj:={output_traj}",
        f"archive_dir:={archive_dir}",
        f"use_imu:={_as_bool_str(merged['use_imu'])}",
        f"planar:={_as_bool_str(merged['planar'])}",
        f"dynamic_filter:={_as_bool_str(merged['dynamic_filter'])}",
        f"loop_closure:={_as_bool_str(merged['loop_closure'])}",
        f"rviz:={_as_bool_str(merged['rviz'])}",
        f"rate:={merged['rate']:g}",
        f"start_offset:={merged['start_offset']:g}",
        f"rtk_reference:={merged['rtk_reference']}",
        f"gt_diagnostic_offset_sec:={merged['gt_diagnostic_offset_sec']:g}",
    ]
    if merged['gt_file']:
        launch_args.append(f"gt_file:={merged['gt_file']}")
    if merged['frontend']:
        launch_args.append(f"frontend:={merged['frontend']}")
    if isinstance(merged['deskew'], bool):
        launch_args.append(f"deskew:={_as_bool_str(merged['deskew'])}")
    if merged['load_path']:
        launch_args.append(f"load_path:={merged['load_path']}")
    if merged['params_file']:
        launch_args.append(f"params_file:={merged['params_file']}")
    if merged['points_topic']:
        launch_args.append(f"points_topic:={merged['points_topic']}")
    if merged['imu_topic']:
        launch_args.append(f"imu_topic:={merged['imu_topic']}")
    if merged['lidar_frame']:
        launch_args.append(f"lidar_frame:={merged['lidar_frame']}")
    if merged['imu_frame']:
        launch_args.append(f"imu_frame:={merged['imu_frame']}")
    launch_args.extend(passthrough)

    return {
        'config_path': str(config_path) if config_path else '',
        'bag': merged['bag'],
        'gt_file': merged['gt_file'],
        'dataset': merged['dataset'],
        'frontend': merged['frontend'] or '<YAML默认>',
        'load_path': merged['load_path'],
        'output_traj': output_traj,
        'archive_dir': archive_dir,
        'need_smoke_gen': need_smoke_gen,
        'launch_args': launch_args,
    }


def _emit_shell_eval(plan: dict[str, Any]) -> str:
    lines = [
        f"RESOLVED_CONFIG={shlex.quote(plan['config_path'])}",
        f"BAG_PATH={shlex.quote(plan['bag'])}",
        f"GT_PATH={shlex.quote(plan['gt_file'])}",
        f"DATASET_NAME={shlex.quote(plan['dataset'])}",
        f"FRONTEND_LABEL={shlex.quote(plan['frontend'])}",
        f"LOAD_PATH={shlex.quote(plan['load_path'])}",
        f"OUT_TRAJ={shlex.quote(plan['output_traj'])}",
        f"ARCHIVE_DIR={shlex.quote(plan['archive_dir'])}",
        f"NEED_SMOKE_GEN={1 if plan['need_smoke_gen'] else 0}",
        'LAUNCH_ARGS=(' + ' '.join(shlex.quote(a) for a in plan['launch_args']) + ')',
    ]
    return '\n'.join(lines) + '\n'


def main(argv: list[str] | None = None) -> int:
    args = list(sys.argv[1:] if argv is None else argv)
    root_dir: Path | None = None
    config_path: Path | None = None
    output_format = 'shell'
    cli_args: list[str] = []

    i = 0
    while i < len(args):
        tok = args[i]
        if tok == '--':
            cli_args.extend(args[i + 1:])
            break
        if tok == '--root' and i + 1 < len(args):
            root_dir = Path(args[i + 1]).resolve()
            i += 2
        elif tok == '--config' and i + 1 < len(args):
            config_path = Path(args[i + 1]).resolve()
            i += 2
        elif tok == '--json':
            output_format = 'json'
            i += 1
        else:
            cli_args.append(tok)
            i += 1

    if root_dir is None:
        root_dir = Path(__file__).resolve().parents[3]
    if config_path is None:
        default_cfg = root_dir / 'config' / 'launch.json'
        if default_cfg.is_file():
            config_path = default_cfg

    try:
        plan = resolve_launch_plan(root_dir, config_path, cli_args)
    except ValueError as exc:
        print(f'[M2DGR] 启动配置错误: {exc}', file=sys.stderr)
        return 1

    if output_format == 'json':
        print(json.dumps(plan, indent=2, ensure_ascii=False))
    else:
        sys.stdout.write(_emit_shell_eval(plan))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
