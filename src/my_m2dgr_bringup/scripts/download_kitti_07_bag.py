#!/usr/bin/env python3
"""Stream-download KITTI Odometry seq 07 (Velodyne HDL-64E + 100 Hz OXTS IMU + GT) into ROS 2 bag + TUM GT.

Uses HTTP Range requests on official KITTI S3 ZIP archives so we skip ~2.3 GB of camera images
and avoid keeping huge raw .zip files on disk.
"""

import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
from datetime import datetime, timezone
import http.client
import io
import math
from pathlib import Path
import shutil
import struct
import time
import urllib.parse
import urllib.request
import zipfile

import numpy as np
from builtin_interfaces.msg import Time
from rclpy.serialization import serialize_message
import rosbag2_py
from sensor_msgs.msg import Imu, PointCloud2, PointField

SYNC_URL = 'https://s3.eu-central-1.amazonaws.com/avg-kitti/raw_data/2011_09_30_drive_0027/2011_09_30_drive_0027_sync.zip'
EXTRACT_URL = 'https://s3.eu-central-1.amazonaws.com/avg-kitti/raw_data/2011_09_30_drive_0027/2011_09_30_drive_0027_extract.zip'
CALIB_URL = 'https://s3.eu-central-1.amazonaws.com/avg-kitti/raw_data/2011_09_30_calib.zip'
POSES_URL = 'https://s3.eu-central-1.amazonaws.com/avg-kitti/data_odometry_poses.zip'

# KITTI Odometry sequence 07 corresponds to frames 0..1100 (1101 frames) of 2011_09_30_drive_0027_sync.
NUM_ODOM_FRAMES = 1101


class HTTPRangeFile(io.RawIOBase):
    """Seekable read-only file backed by HTTP Range requests (used only for ZIP central directory)."""

    def __init__(self, url: str):
        self.url = url
        with urllib.request.urlopen(urllib.request.Request(url, method='HEAD'), timeout=20) as r:
            self.size = int(r.headers['Content-Length'])
        self.pos = 0

    def readable(self):
        return True

    def seekable(self):
        return True

    def tell(self):
        return self.pos

    def seek(self, offset: int, whence: int = io.SEEK_SET):
        if whence == io.SEEK_SET:
            self.pos = offset
        elif whence == io.SEEK_CUR:
            self.pos += offset
        elif whence == io.SEEK_END:
            self.pos = self.size + offset
        return self.pos

    def read(self, n: int = -1) -> bytes:
        if self.pos >= self.size:
            return b''
        end = self.size - 1 if n < 0 else min(self.size - 1, self.pos + n - 1)
        for attempt in range(5):
            try:
                req = urllib.request.Request(self.url, headers={'Range': f'bytes={self.pos}-{end}'})
                with urllib.request.urlopen(req, timeout=30) as r:
                    data = r.read()
                self.pos += len(data)
                return data
            except Exception:
                if attempt == 4:
                    raise
                time.sleep(1.0 + attempt)
        return b''


def fetch_range(url: str, start: int, end: int, retries: int = 6) -> bytes:
    parsed = urllib.parse.urlparse(url)
    expected = end - start + 1
    for attempt in range(retries):
        conn = None
        try:
            conn = http.client.HTTPSConnection(parsed.netloc, timeout=45)
            conn.request('GET', parsed.path, headers={'Range': f'bytes={start}-{end}'})
            resp = conn.getresponse()
            if resp.status not in (200, 206):
                raise RuntimeError(f'HTTP {resp.status} for bytes {start}-{end}')
            data = resp.read()
            if len(data) != expected:
                raise RuntimeError(f'Short read: got {len(data)}, expected {expected}')
            return data
        except Exception:
            if attempt == retries - 1:
                raise
            time.sleep(1.0 + attempt * 1.5)
        finally:
            if conn is not None:
                conn.close()
    raise RuntimeError('unreachable')


def parse_kitti_timestamp_ns(ts_str: str) -> int:
    # Example: "2011-09-30 12:40:25.557814394"
    date_part, frac_part = ts_str.strip().split('.')
    dt = datetime.strptime(date_part, '%Y-%m-%d %H:%M:%S').replace(tzinfo=timezone.utc)
    ns_frac = int((frac_part + '000000000')[:9])
    return int(dt.timestamp()) * 1_000_000_000 + ns_frac


def parse_calib_rt(text: str) -> np.ndarray:
    r_vals, t_vals = None, None
    for line in text.splitlines():
        if line.startswith('R:'):
            r_vals = [float(x) for x in line.split()[1:]]
        elif line.startswith('T:'):
            t_vals = [float(x) for x in line.split()[1:]]
    mat = np.eye(4, dtype=np.float64)
    mat[:3, :3] = np.array(r_vals, dtype=np.float64).reshape(3, 3)
    mat[:3, 3] = np.array(t_vals, dtype=np.float64)
    return mat


def rot_to_quat(rot: np.ndarray) -> tuple[float, float, float, float]:
    """Return (qx, qy, qz, qw)."""
    tr = rot[0, 0] + rot[1, 1] + rot[2, 2]
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        qw = 0.25 * s
        qx = (rot[2, 1] - rot[1, 2]) / s
        qy = (rot[0, 2] - rot[2, 0]) / s
        qz = (rot[1, 0] - rot[0, 1]) / s
    elif rot[0, 0] > rot[1, 1] and rot[0, 0] > rot[2, 2]:
        s = math.sqrt(1.0 + rot[0, 0] - rot[1, 1] - rot[2, 2]) * 2.0
        qw = (rot[2, 1] - rot[1, 2]) / s
        qx = 0.25 * s
        qy = (rot[0, 1] + rot[1, 0]) / s
        qz = (rot[0, 2] + rot[2, 0]) / s
    elif rot[1, 1] > rot[2, 2]:
        s = math.sqrt(1.0 + rot[1, 1] - rot[0, 0] - rot[2, 2]) * 2.0
        qw = (rot[0, 2] - rot[2, 0]) / s
        qx = (rot[0, 1] + rot[1, 0]) / s
        qy = 0.25 * s
        qz = (rot[1, 2] + rot[2, 1]) / s
    else:
        s = math.sqrt(1.0 + rot[2, 2] - rot[0, 0] - rot[1, 1]) * 2.0
        qw = (rot[1, 0] - rot[0, 1]) / s
        qx = (rot[0, 2] + rot[2, 0]) / s
        qy = (rot[1, 2] + rot[2, 1]) / s
        qz = 0.25 * s
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    return qx / norm, qy / norm, qz / norm, qw / norm


def extract_stored_entries(url: str, infos: list[zipfile.ZipInfo], workers: int, chunk_mb: float, label: str) -> dict[str, bytes]:
    """Batch contiguous stored ZipInfo entries into ~chunk_mb HTTP Range downloads in parallel."""
    ordered = sorted(infos, key=lambda i: i.header_offset)
    max_chunk_bytes = int(chunk_mb * 1024 * 1024)
    # Conservative extra header margin per entry (local header is 30 + fname + extra)
    batches: list[list[zipfile.ZipInfo]] = []
    cur: list[zipfile.ZipInfo] = []
    cur_start = 0
    for info in ordered:
        if info.compress_type != zipfile.ZIP_STORED:
            raise RuntimeError(f'Unexpected compressed entry {info.filename}')
        entry_end = info.header_offset + 30 + len(info.filename.encode('utf-8')) + 256 + info.compress_size
        if cur and (entry_end - cur_start > max_chunk_bytes or info.header_offset - prev_end > 256 * 1024):
            batches.append(cur)
            cur = []
        if not cur:
            cur_start = info.header_offset
        cur.append(info)
        prev_end = entry_end
    if cur:
        batches.append(cur)

    # Get total size once so we clamp the final entry margin cleanly
    with urllib.request.urlopen(urllib.request.Request(url, method='HEAD'), timeout=20) as r:
        total_zip_size = int(r.headers['Content-Length'])

    def download_batch(batch_idx: int, batch: list[zipfile.ZipInfo]):
        b_start = batch[0].header_offset
        last = batch[-1]
        b_end = min(
            total_zip_size - 1,
            last.header_offset + 30 + len(last.filename.encode('utf-8')) + 512 + last.compress_size,
        )
        raw = fetch_range(url, b_start, b_end)
        out = {}
        for info in batch:
            rel = info.header_offset - b_start
            if raw[rel:rel + 4] != b'PK\x03\x04':
                raise RuntimeError(f'Invalid ZIP local header signature for {info.filename}')
            fn_len, ex_len = struct.unpack_from('<HH', raw, rel + 26)
            data_start = rel + 30 + fn_len + ex_len
            data_end = data_start + info.file_size
            out[info.filename] = raw[data_start:data_end]
        return batch_idx, len(raw), out

    results: dict[str, bytes] = {}
    total_bytes = 0
    t0 = time.monotonic()
    print(f'[KITTI 07] Downloading {label}: {len(ordered)} files in {len(batches)} batches ({workers} workers)...', flush=True)
    with ThreadPoolExecutor(max_workers=workers) as pool:
        futs = [pool.submit(download_batch, i, b) for i, b in enumerate(batches)]
        done = 0
        for fut in as_completed(futs):
            _, nbytes, part = fut.result()
            results.update(part)
            total_bytes += nbytes
            done += 1
            if done % max(1, len(batches) // 10) == 0 or done == len(batches):
                elapsed = max(0.01, time.monotonic() - t0)
                mb = total_bytes / (1024 * 1024)
                speed = mb / elapsed
                print(f'  [{label}] {done}/{len(batches)} batches ({mb:.1f} MB, {speed:.2f} MB/s)', flush=True)
    return results


def make_kitti_cloud_msg(stamp_ns: int, raw_bin: bytes) -> PointCloud2:
    n_pts = len(raw_bin) // 16
    msg = PointCloud2()
    msg.header.stamp = Time(sec=int(stamp_ns // 1_000_000_000), nanosec=int(stamp_ns % 1_000_000_000))
    msg.header.frame_id = 'velodyne'
    msg.height = 1
    msg.width = n_pts
    msg.is_bigendian = False
    msg.is_dense = True
    msg.point_step = 16
    msg.row_step = 16 * n_pts
    msg.fields = [
        PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
        PointField(name='intensity', offset=12, datatype=PointField.FLOAT32, count=1),
    ]
    msg.data = raw_bin[:n_pts * 16]
    return msg


def make_imu_msg(stamp_ns: int, oxts_line: str) -> Imu:
    vals = [float(x) for x in oxts_line.strip().split()]
    msg = Imu()
    msg.header.stamp = Time(sec=int(stamp_ns // 1_000_000_000), nanosec=int(stamp_ns % 1_000_000_000))
    msg.header.frame_id = 'imu_link'
    # KITTI OXTS columns: ax=11, ay=12, az=13 (body forward/left/up); wx=17, wy=18, wz=19 (body rad/s)
    msg.linear_acceleration.x = vals[11]
    msg.linear_acceleration.y = vals[12]
    msg.linear_acceleration.z = vals[13]
    msg.angular_velocity.x = vals[17]
    msg.angular_velocity.y = vals[18]
    msg.angular_velocity.z = vals[19]
    msg.orientation_covariance[0] = -1.0
    return msg


def main():
    parser = argparse.ArgumentParser(description='Download KITTI 07 LiDAR + 100 Hz IMU + GT directly into ROS 2 bag.')
    parser.add_argument('--bag-out', default='bags/kitti_07_ros2', help='Output ROS 2 bag directory')
    parser.add_argument('--gt-out', default='gt/kitti_07.txt', help='Output TUM GT path')
    parser.add_argument('--workers', type=int, default=8, help='Parallel HTTP Range worker threads')
    parser.add_argument('--overwrite', action='store_true', help='Overwrite existing bag directory')
    args = parser.parse_args()

    bag_dir = Path(args.bag_out).expanduser().resolve()
    gt_path = Path(args.gt_out).expanduser().resolve()
    if bag_dir.exists():
        if args.overwrite:
            shutil.rmtree(bag_dir)
        else:
            raise SystemExit(f'Bag directory already exists: {bag_dir} (pass --overwrite to replace)')
    bag_dir.parent.mkdir(parents=True, exist_ok=True)
    gt_path.parent.mkdir(parents=True, exist_ok=True)

    # 1. Fetch calib and official Odometry 07 poses
    print('[KITTI 07] Fetching official calibration & 07.txt ground truth...', flush=True)
    cal_bytes = urllib.request.urlopen(CALIB_URL, timeout=30).read()
    with zipfile.ZipFile(io.BytesIO(cal_bytes)) as zf:
        t_velo_from_imu = parse_calib_rt(zf.read('2011_09_30/calib_imu_to_velo.txt').decode())
        t_cam0_from_velo = parse_calib_rt(zf.read('2011_09_30/calib_velo_to_cam.txt').decode())
    t_imu_from_velo = np.linalg.inv(t_velo_from_imu)
    t_base_from_imu = np.eye(4, dtype=np.float64)
    t_base_from_imu[2, 3] = 0.93
    t_base_from_velo = t_base_from_imu @ t_imu_from_velo
    t_velo_from_base = np.linalg.inv(t_base_from_velo)
    t_velo_from_cam0 = np.linalg.inv(t_cam0_from_velo)

    poses_bytes = urllib.request.urlopen(POSES_URL, timeout=30).read()
    with zipfile.ZipFile(io.BytesIO(poses_bytes)) as zf:
        pose_lines = [l.strip() for l in zf.read('dataset/poses/07.txt').decode().splitlines() if l.strip()]
    assert len(pose_lines) == NUM_ODOM_FRAMES, f'Expected {NUM_ODOM_FRAMES} poses, got {len(pose_lines)}'

    # 2. Read ZIP central directories for sync (velodyne) & extract (100 Hz oxts IMU)
    print('[KITTI 07] Reading ZIP indices for Velodyne & 100 Hz OXTS IMU...', flush=True)
    with zipfile.ZipFile(HTTPRangeFile(SYNC_URL)) as zf:
        velo_ts_raw = zf.read('2011_09_30/2011_09_30_drive_0027_sync/velodyne_points/timestamps.txt').decode()
        velo_ts_ns = [parse_kitti_timestamp_ns(l) for l in velo_ts_raw.splitlines() if l.strip()]
        velo_infos = sorted(
            [i for i in zf.infolist() if '/velodyne_points/data/' in i.filename and i.filename.endswith('.bin')],
            key=lambda i: i.filename,
        )[:NUM_ODOM_FRAMES]
        velo_ts_ns = velo_ts_ns[:NUM_ODOM_FRAMES]

    with zipfile.ZipFile(HTTPRangeFile(EXTRACT_URL)) as zf:
        oxts_ts_raw = zf.read('2011_09_30/2011_09_30_drive_0027_extract/oxts/timestamps.txt').decode()
        oxts_ts_ns = [parse_kitti_timestamp_ns(l) for l in oxts_ts_raw.splitlines() if l.strip()]
        oxts_infos = sorted(
            [i for i in zf.infolist() if '/oxts/data/' in i.filename and i.filename.endswith('.txt')],
            key=lambda i: i.filename,
        )

    t_start_ns = velo_ts_ns[0] - 500_000_000
    t_end_ns = velo_ts_ns[-1] + 500_000_000
    keep_oxts = [
        (ts, info) for ts, info in zip(oxts_ts_ns, oxts_infos)
        if t_start_ns <= ts <= t_end_ns
    ]
    print(f'[KITTI 07] Selected {len(velo_infos)} Velodyne scans + {len(keep_oxts)} 100 Hz IMU samples.', flush=True)

    # 3. Export exact TUM GT in base_footprint frame (matching /odom)
    gt_lines = ['# KITTI Odometry 07 (2011_09_30_drive_0027) TUM GT in base_footprint frame\n']
    for k, line in enumerate(pose_lines):
        vals = [float(x) for x in line.split()]
        t_cam0_k = np.eye(4, dtype=np.float64)
        t_cam0_k[:3, :] = np.array(vals, dtype=np.float64).reshape(3, 4)
        t_velo_k = t_velo_from_cam0 @ t_cam0_k @ t_cam0_from_velo
        t_base_k = t_base_from_velo @ t_velo_k @ t_velo_from_base
        qx, qy, qz, qw = rot_to_quat(t_base_k[:3, :3])
        p = t_base_k[:3, 3]
        gt_lines.append(
            f'{velo_ts_ns[k] * 1e-9:.9f} {p[0]:.6f} {p[1]:.6f} {p[2]:.6f} '
            f'{qx:.6f} {qy:.6f} {qz:.6f} {qw:.6f}\n'
        )
    gt_path.write_text(''.join(gt_lines), encoding='utf-8')
    print(f'[KITTI 07] Wrote TUM GT: {gt_path} ({len(pose_lines)} poses)', flush=True)

    # 4. Download 100 Hz OXTS IMU (~5.3 MB) first
    oxts_data = extract_stored_entries(
        EXTRACT_URL, [info for _, info in keep_oxts], workers=min(4, args.workers), chunk_mb=2.0, label='OXTS-IMU')

    # 5. Stream-download Velodyne scans in parallel (~2.1 GB) and write ROS 2 bag in timestamp order
    #    Download in sequential super-chunks of ~160 MB so peak RAM stays modest (~250 MB) while using 8 workers!
    writer = rosbag2_py.SequentialWriter()
    writer.open(
        rosbag2_py.StorageOptions(uri=str(bag_dir), storage_id='sqlite3'),
        rosbag2_py.ConverterOptions(input_serialization_format='cdr', output_serialization_format='cdr'),
    )
    writer.create_topic(rosbag2_py.TopicMetadata(
        name='/velodyne_points', type='sensor_msgs/msg/PointCloud2', serialization_format='cdr'))
    writer.create_topic(rosbag2_py.TopicMetadata(
        name='/kitti/imu', type='sensor_msgs/msg/Imu', serialization_format='cdr'))

    imu_idx = 0
    n_imu_written = 0
    n_lidar_written = 0
    super_batch = 100  # ~195 MB per super-batch
    t0_all = time.monotonic()

    for start_i in range(0, len(velo_infos), super_batch):
        sub_infos = velo_infos[start_i:start_i + super_batch]
        sub_ts = velo_ts_ns[start_i:start_i + super_batch]
        velo_data = extract_stored_entries(
            SYNC_URL, sub_infos, workers=args.workers, chunk_mb=16.0,
            label=f'Velodyne {start_i}..{start_i + len(sub_infos) - 1}')
        for ts_ns, info in zip(sub_ts, sub_infos):
            while imu_idx < len(keep_oxts) and keep_oxts[imu_idx][0] <= ts_ns:
                its, iinfo = keep_oxts[imu_idx]
                imu_msg = make_imu_msg(its, oxts_data[iinfo.filename].decode('ascii'))
                writer.write('/kitti/imu', serialize_message(imu_msg), its)
                n_imu_written += 1
                imu_idx += 1
            cloud_msg = make_kitti_cloud_msg(ts_ns, velo_data[info.filename])
            writer.write('/velodyne_points', serialize_message(cloud_msg), ts_ns)
            n_lidar_written += 1

    while imu_idx < len(keep_oxts):
        its, iinfo = keep_oxts[imu_idx]
        imu_msg = make_imu_msg(its, oxts_data[iinfo.filename].decode('ascii'))
        writer.write('/kitti/imu', serialize_message(imu_msg), its)
        n_imu_written += 1
        imu_idx += 1

    del writer
    elapsed = time.monotonic() - t0_all
    print(
        f'[KITTI 07] Done in {elapsed:.1f}s! Bag={bag_dir} '
        f'({n_lidar_written} Velodyne scans, {n_imu_written} IMU msgs), GT={gt_path}',
        flush=True,
    )


if __name__ == '__main__':
    main()
