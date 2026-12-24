#!/usr/bin/env python3
"""Generate a realistic M2DGR-format ROS 2 smoke-test bag (VLP-32C PointXYZIRT + 150Hz biased IMU + TUM GT)."""

import argparse
import math
from pathlib import Path
import tempfile
import struct

import numpy as np
import yaml
from scipy.spatial.transform import Rotation
from builtin_interfaces.msg import Time
from rclpy.serialization import serialize_message
import rosbag2_py
from sensor_msgs.msg import Imu, PointCloud2, PointField


def rot_z(yaw: float) -> np.ndarray:
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)


def build_static_campus_world() -> np.ndarray:
    """Build an outdoor campus street with buildings, pillars, trees, curb & ground."""
    pts = []
    # Ground road (x in [-4, 24], y in [-6, 18])
    gx = np.linspace(-4.0, 24.0, 85)
    gy = np.linspace(-6.0, 18.0, 75)
    xx, yy = np.meshgrid(gx, gy)
    pts.append(np.column_stack([xx.ravel(), yy.ravel(), np.zeros(xx.size)]))

    def add_box_surface(x0, x1, y0, y1, z0, z1, step=0.28):
        # Vertical faces
        xs = np.arange(x0, x1 + 1e-6, step)
        ys = np.arange(y0, y1 + 1e-6, step)
        zs = np.arange(z0, z1 + 1e-6, step)
        for yv in (y0, y1):
            a, b = np.meshgrid(xs, zs)
            pts.append(np.column_stack([a.ravel(), np.full(a.size, yv), b.ravel()]))
        for xv in (x0, x1):
            a, b = np.meshgrid(ys, zs)
            pts.append(np.column_stack([np.full(a.size, xv), a.ravel(), b.ravel()]))

    # Left & right building facades along street + corner turn + arches/pillars
    add_box_surface(-2.0, 14.0, 3.6, 5.0, 0.0, 4.2, 0.28)
    add_box_surface(-2.0, 18.5, -4.6, -3.6, 0.0, 4.0, 0.28)
    add_box_surface(18.0, 19.2, -4.6, 14.0, 0.0, 4.5, 0.28)
    add_box_surface(10.5, 11.8, 4.8, 14.0, 0.0, 4.0, 0.28)

    # Roadside trees / pillars with rich 3D geometric features for GICP
    for px, py in [(2.0, 2.8), (6.0, -2.7), (9.5, 2.8), (13.0, -2.7), (16.2, 1.5), (16.5, 6.5), (12.8, 8.8)]:
        angles = np.linspace(0.0, 2.0 * math.pi, 16, endpoint=False)
        zs = np.linspace(0.0, 3.2, 16)
        aa, zz = np.meshgrid(angles, zs)
        r = 0.24
        pts.append(np.column_stack([
            px + r * np.cos(aa.ravel()),
            py + r * np.sin(aa.ravel()),
            zz.ravel(),
        ]))
        # Tree canopy cluster
        rng = np.random.default_rng(int(abs(px * 100 + py * 10)))
        canopy = rng.normal(loc=[px, py, 2.9], scale=[0.65, 0.65, 0.45], size=(120, 3))
        pts.append(canopy)

    return np.vstack(pts).astype(np.float64)


def add_pedestrian_points(cx: float, cy: float) -> np.ndarray:
    angles = np.linspace(0.0, 2.0 * math.pi, 28, endpoint=False)
    zs = np.linspace(0.08, 1.65, 14)
    aa, zz = np.meshgrid(angles, zs)
    r = 0.22
    return np.column_stack([
        cx + r * np.cos(aa.ravel()),
        cy + r * np.sin(aa.ravel()),
        zz.ravel(),
    ])


def robot_trajectory(t: float) -> tuple[np.ndarray, float, float, float]:
    """Return (base_pos [x,y,z], yaw, vx_body, wz_body) for t in [0, 20]."""
    # 0~1.6s: stationary for IMU gyro bias calibration
    if t < 1.6:
        return np.array([0.0, 0.0, 0.0]), 0.0, 0.0, 0.0
    s = t - 1.6
    # 1.6~11.6s: drive straight along +x at 1.2 m/s (with gentle 0.15m campus hill bump!)
    if s < 10.0:
        x = 1.2 * s
        z = 0.12 * math.sin(math.pi * s / 10.0)
        return np.array([x, 0.0, z]), 0.0, 1.2, 0.0
    # 11.6~15.6s: smooth 90-deg left turn (R = 3.0m, wz = pi/8 rad/s)
    st = s - 10.0
    if st < 4.0:
        wz = (math.pi * 0.5) / 4.0
        yaw = wz * st
        r = 3.0
        x = 12.0 + r * math.sin(yaw)
        y = r * (1.0 - math.cos(yaw))
        return np.array([x, y, 0.0]), yaw, r * wz, wz
    # 15.6~20.0s: drive north along +y at 1.2 m/s
    sn = st - 4.0
    return np.array([15.0, 3.0 + 1.2 * sn, 0.0]), math.pi * 0.5, 1.2, 0.0


def make_velodyne_msg(stamp_ns: int, frame_id: str, pts_xyzrt: np.ndarray) -> PointCloud2:
    msg = PointCloud2()
    msg.header.stamp = Time(sec=int(stamp_ns // 1_000_000_000), nanosec=int(stamp_ns % 1_000_000_000))
    msg.header.frame_id = frame_id
    msg.height = 1
    msg.width = len(pts_xyzrt)
    msg.is_bigendian = False
    msg.is_dense = True
    # Official Velodyne PointXYZIRT layout: x(0), y(4), z(8), intensity(12), ring(16 uint16), time(18 float32) -> 22 bytes
    msg.point_step = 22
    msg.row_step = msg.point_step * msg.width
    msg.fields = [
        PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
        PointField(name='intensity', offset=12, datatype=PointField.FLOAT32, count=1),
        PointField(name='ring', offset=16, datatype=PointField.UINT16, count=1),
        PointField(name='time', offset=18, datatype=PointField.FLOAT32, count=1),
    ]
    buf = bytearray(msg.row_step)
    pack = struct.Struct('<ffffHf').pack_into
    for i, row in enumerate(pts_xyzrt):
        pack(buf, i * 22, float(row[0]), float(row[1]), float(row[2]), 100.0, int(row[3]), float(row[4]))
    msg.data = bytes(buf)
    return msg


def main():
    parser = argparse.ArgumentParser(description='Generate synthetic M2DGR-format ROS 2 bag + TUM GT.')
    parser.add_argument('--bag-out', required=True, help='Output ROS 2 bag directory')
    parser.add_argument('--gt-out', required=True, help='Output TUM GT .txt path')
    parser.add_argument('--duration', type=float, default=19.5, help='Duration in seconds')
    parser.add_argument('--extrinsics', type=Path, help='Path to the shared extrinsics.yaml')
    args = parser.parse_args()
    if not math.isfinite(args.duration) or args.duration < 0.1:
        parser.error('duration must be finite and at least 0.1 s')

    bag_dir = Path(args.bag_out).expanduser().absolute()
    gt_path = Path(args.gt_out).expanduser().absolute()
    if bag_dir.exists() or bag_dir.is_symlink():
        parser.error(f'Refusing to replace an existing bag or directory: {bag_dir}')
    if gt_path.is_symlink() or (gt_path.exists() and not gt_path.is_file()):
        parser.error(f'Invalid ground truth destination: {gt_path}')
    if gt_path.resolve().is_relative_to(bag_dir.resolve()):
        parser.error('Store ground truth outside the bag directory')
    calibration = args.extrinsics or Path(__file__).resolve().parents[1] / 'config/extrinsics.yaml'
    if not args.extrinsics and not calibration.is_file():
        from ament_index_python.packages import get_package_share_directory
        calibration = Path(get_package_share_directory('my_m2dgr_bringup')) / 'config/extrinsics.yaml'
    sensors = yaml.safe_load(calibration.read_text())['m2dgr']
    bag_dir.parent.mkdir(parents=True, exist_ok=True)
    gt_path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=bag_dir.parent, prefix='.smoke-') as temp:
        staging = Path(temp) / bag_dir.name
        gt = generate(staging, args.duration, sensors)
        if gt_path.exists():
            if gt_path.read_text(encoding='utf-8') != gt:
                parser.error(f'Refusing to overwrite different ground truth: {gt_path}')
        else:
            with gt_path.open('x', encoding='utf-8') as f:
                f.write(gt)
        if bag_dir.exists() or bag_dir.is_symlink():
            parser.error(f'Output appeared during generation: {bag_dir}')
        staging.rename(bag_dir)
    print(f'[SmokeBag] Generated {bag_dir} and verified {gt_path}')


def generate(bag_dir: Path, duration: float, sensors: dict) -> str:
    base_imu = sensors['base_from_imu']
    imu_lidar = sensors['imu_from_lidar']
    r_bi = Rotation.from_quat(base_imu[3:])
    lidar_in_base = r_bi.apply(imu_lidar[:3]) + base_imu[:3]
    r_bl = (r_bi * Rotation.from_quat(imu_lidar[3:])).as_matrix()
    gyro_bias = np.array([0.008, -0.006, 0.015], dtype=np.float64)

    static_world = build_static_campus_world()
    t0_ns = 1_628_000_000_000_000_000  # realistic M2DGR August 2021 Unix epoch ns

    writer = rosbag2_py.SequentialWriter()
    writer.open(
        rosbag2_py.StorageOptions(uri=str(bag_dir), storage_id='sqlite3'),
        rosbag2_py.ConverterOptions(input_serialization_format='cdr', output_serialization_format='cdr'),
    )
    writer.create_topic(rosbag2_py.TopicMetadata(
        name='/velodyne_points', type='sensor_msgs/msg/PointCloud2', serialization_format='cdr'))
    writer.create_topic(rosbag2_py.TopicMetadata(
        name='/handsfree/imu', type='sensor_msgs/msg/Imu', serialization_format='cdr'))

    rng = np.random.default_rng(42)
    gt_lines = ['# timestamp tx ty tz qx qy qz qw\n']

    # Interleave 150 Hz IMU and 10 Hz Velodyne VLP-32C scans in strict timestamp order
    events = []
    imu_dt = 1.0 / 150.0
    n_imu = int(duration / imu_dt)
    for k in range(n_imu):
        events.append((k * imu_dt, 'imu'))
    n_lidar = int(duration / 0.1)
    for k in range(n_lidar):
        events.append((k * 0.1 + 0.002, 'lidar'))
    events.sort(key=lambda e: e[0])

    for t, kind in events:
        ts_ns = t0_ns + int(round(t * 1e9))
        base_pos, yaw, _, wz = robot_trajectory(t)

        if kind == 'imu':
            msg = Imu()
            msg.header.stamp = Time(sec=int(ts_ns // 1_000_000_000), nanosec=int(ts_ns % 1_000_000_000))
            msg.header.frame_id = 'imu_link'
            noise = rng.normal(0.0, 0.0005, size=3)
            msg.angular_velocity.x = float(gyro_bias[0] + noise[0])
            msg.angular_velocity.y = float(gyro_bias[1] + noise[1])
            msg.angular_velocity.z = float(wz + gyro_bias[2] + noise[2])
            msg.linear_acceleration.z = 9.81
            writer.write('/handsfree/imu', serialize_message(msg), ts_ns)
        else:
            # Record TUM ground truth (base_footprint pose)
            qz = math.sin(0.5 * yaw)
            qw = math.cos(0.5 * yaw)
            gt_lines.append(
                f'{ts_ns * 1e-9:.6f} {base_pos[0]:.6f} {base_pos[1]:.6f} {base_pos[2]:.6f} '
                f'0.000000 0.000000 {qz:.6f} {qw:.6f}\n'
            )

            # Moving pedestrian crossing street at x=6.0, y in [-2.0, +2.0]
            ped_y = -2.0 + 0.40 * (t % 10.0) if (t % 20.0) < 10.0 else 2.0 - 0.40 * (t % 10.0)
            ped_pts = add_pedestrian_points(6.0, ped_y)
            world_pts = np.vstack([static_world, ped_pts])

            r_wb = rot_z(yaw)
            lidar_w = base_pos + r_wb @ lidar_in_base
            rel_w = world_pts - lidar_w
            dists = np.linalg.norm(rel_w, axis=1)
            mask = (dists >= 0.8) & (dists <= 30.0)
            rel_l = ((r_wb @ r_bl).T @ rel_w[mask].T).T

            # Assign azimuth-proportional per-point time in [-0.095, 0.0] and inject realistic rotational distortion!
            az = np.arctan2(rel_l[:, 1], rel_l[:, 0])
            rel_t = -0.095 * ((az + math.pi) / (2.0 * math.pi))
            if abs(wz) > 1e-4:
                # Point observed at t + rel_t saw the world rotated by -wz * rel_t relative to frame stamp
                ang = -wz * rel_t
                ca, sa = np.cos(ang), np.sin(ang)
                nx = ca * rel_l[:, 0] - sa * rel_l[:, 1]
                ny = sa * rel_l[:, 0] + ca * rel_l[:, 1]
                rel_l[:, 0] = nx
                rel_l[:, 1] = ny

            elev = np.arctan2(rel_l[:, 2], np.hypot(rel_l[:, 0], rel_l[:, 1]))
            rings = np.clip(((elev + 0.436) / 0.698 * 31.0).astype(np.int32), 0, 31)
            pts_xyzrt = np.column_stack([rel_l, rings, rel_t])
            msg = make_velodyne_msg(ts_ns, 'velodyne', pts_xyzrt)
            writer.write('/velodyne_points', serialize_message(msg), ts_ns)

    del writer
    return ''.join(gt_lines)


if __name__ == '__main__':
    main()
