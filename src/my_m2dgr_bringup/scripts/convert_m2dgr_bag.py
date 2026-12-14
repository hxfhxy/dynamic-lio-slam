#!/usr/bin/env python3
"""Convert a full ROS 1 M2DGR .bag (16~75 GB with raw cameras) into a compact ROS 2 LiDAR+IMU bag (~300~600 MB)."""

import argparse
from pathlib import Path
import shutil
import sys


DEFAULT_TOPICS = {
    '/velodyne_points',
    '/rslidar_points',
    '/handsfree/imu',
    '/imu',
    '/scan',
}


def main():
    parser = argparse.ArgumentParser(
        description='Trim & convert ROS 1 M2DGR .bag to compact ROS 2 SQLite3 bag (LiDAR + IMU only).')
    parser.add_argument('input_bag', help='Path to input ROS 1 .bag file (e.g. gate_01.bag)')
    parser.add_argument('output_bag', help='Output ROS 2 bag directory (e.g. bags/gate_01_ros2)')
    parser.add_argument(
        '--topics', nargs='+', default=sorted(DEFAULT_TOPICS),
        help='Topics to keep (default: LiDAR + IMU topics, dropping heavy raw cameras)')
    parser.add_argument(
        '--duration', type=float, default=0.0,
        help='Optional max duration in seconds from bag start (0 = convert full sequence)')
    parser.add_argument(
        '--lidar-frame', default='velodyne',
        help='Normalized frame_id for 3D LiDAR point clouds (empty = keep original)')
    parser.add_argument(
        '--imu-frame', default='imu_link',
        help='Normalized frame_id for IMU messages (empty = keep original)')
    parser.add_argument('--overwrite', action='store_true', help='Overwrite existing output bag directory')
    args = parser.parse_args()

    try:
        from rosbags.rosbag1 import Reader as Bag1Reader
        from rosbags.typesys import Stores, get_typestore
    except ImportError:
        print(
            '[ERROR] Missing Python package "rosbags" for reading ROS 1 .bag files.\n'
            'Install it once with:\n'
            '  pip install --user rosbags\n'
            'Then re-run this converter!',
            file=sys.stderr,
        )
        sys.exit(2)

    import rosbag2_py

    in_path = Path(args.input_bag).expanduser().resolve()
    out_path = Path(args.output_bag).expanduser().resolve()
    if not in_path.is_file():
        print(f'[ERROR] Input bag file not found: {in_path}', file=sys.stderr)
        sys.exit(1)
    if out_path.exists():
        if args.overwrite:
            shutil.rmtree(out_path)
        else:
            print(f'[ERROR] Output directory already exists (use --overwrite): {out_path}', file=sys.stderr)
            sys.exit(1)
    out_path.parent.mkdir(parents=True, exist_ok=True)

    keep_set = set(args.topics)
    typestore = get_typestore(Stores.ROS2_HUMBLE)
    ros1_to_cdr = typestore.ros1_to_cdr
    deserialize_cdr = typestore.deserialize_cdr
    serialize_cdr = typestore.serialize_cdr

    writer = rosbag2_py.SequentialWriter()
    storage_opts = rosbag2_py.StorageOptions(uri=str(out_path), storage_id='sqlite3')
    converter_opts = rosbag2_py.ConverterOptions(
        input_serialization_format='cdr', output_serialization_format='cdr')
    writer.open(storage_opts, converter_opts)

    counts: dict[str, int] = {}
    frames: dict[str, str] = {}
    start_ns = None
    end_ns = None
    max_ns = int(args.duration * 1e9) if args.duration > 0.0 else None

    print(f'[M2DGR Convert] Reading {in_path} ({in_path.stat().st_size / (1024 ** 3):.2f} GB)...')
    with Bag1Reader(in_path) as reader:
        selected_conns = []
        print('[M2DGR Convert] Topics found in ROS 1 bag:')
        for c in reader.connections:
            marker = 'KEEP' if c.topic in keep_set else 'skip'
            print(f'  [{marker}] {c.topic} ({c.msgtype}, {c.msgcount} msgs)')
            if c.topic in keep_set:
                selected_conns.append(c)

        if not selected_conns:
            print('[ERROR] None of the requested topics were found in this bag!', file=sys.stderr)
            sys.exit(1)

        for idx, c in enumerate(selected_conns):
            writer.create_topic(
                rosbag2_py.TopicMetadata(
                    name=c.topic,
                    type=c.msgtype,
                    serialization_format='cdr',
                )
            )
            counts[c.topic] = 0

        for conn, ts_ns, raw_ros1 in reader.messages(connections=selected_conns):
            if start_ns is None:
                start_ns = ts_ns
            if max_ns is not None and (ts_ns - start_ns) > max_ns:
                break
            end_ns = ts_ns

            cdr_bytes = ros1_to_cdr(raw_ros1, conn.msgtype)
            # 统一清理 frame_id 并确保 IMU 协方差不为 -1，避免不同子序列命名差异导致 TF 匹配失败
            if conn.msgtype == 'sensor_msgs/msg/PointCloud2' and args.lidar_frame:
                msg = deserialize_cdr(cdr_bytes, conn.msgtype)
                frames.setdefault(conn.topic, msg.header.frame_id)
                msg.header.frame_id = args.lidar_frame
                cdr_bytes = serialize_cdr(msg, conn.msgtype)
            elif conn.msgtype == 'sensor_msgs/msg/Imu':
                msg = deserialize_cdr(cdr_bytes, conn.msgtype)
                frames.setdefault(conn.topic, msg.header.frame_id)
                if args.imu_frame:
                    msg.header.frame_id = args.imu_frame
                if len(msg.angular_velocity_covariance) > 0 and msg.angular_velocity_covariance[0] < 0.0:
                    msg.angular_velocity_covariance[0] = 0.0
                cdr_bytes = serialize_cdr(msg, conn.msgtype)

            writer.write(conn.topic, bytes(cdr_bytes), ts_ns)
            counts[conn.topic] += 1

    del writer

    dur_s = ((end_ns - start_ns) * 1e-9) if (start_ns is not None and end_ns is not None) else 0.0
    out_bytes = sum(p.stat().st_size for p in out_path.rglob('*') if p.is_file())
    print('\n[M2DGR Convert] Done!')
    print(f'  Output bag : {out_path} ({out_bytes / (1024 ** 2):.1f} MB, duration={dur_s:.1f} s)')
    for topic, cnt in counts.items():
        orig_f = frames.get(topic, '')
        print(f'  {topic}: {cnt} msgs (original frame_id="{orig_f}")')


if __name__ == '__main__':
    main()
