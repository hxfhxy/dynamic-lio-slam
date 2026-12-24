#!/usr/bin/env python3
"""Live TUM Ground-Truth publisher, SE(3) Umeyama ATE evaluator, and TUM trajectory exporter for M2DGR."""

import bisect
import math
import signal
import time
from pathlib import Path

import numpy as np
import rclpy
from scipy.spatial.transform import Rotation
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path as NavPath
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


def quat_to_rot(qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
    n = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if n < 1e-12:
        return np.eye(3)
    x, y, z, w = qx / n, qy / n, qz / n, qw / n
    return np.array([
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
        [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
        [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
    ], dtype=np.float64)


def fit_se3(est: np.ndarray, gt: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Rigid estimate-to-reference transform, with fixed metric scale."""
    mu_e = est.mean(axis=0)
    mu_g = gt.mean(axis=0)
    e0 = est - mu_e
    g0 = gt - mu_g
    cov = (g0.T @ e0) / float(len(est))
    u, _, vt = np.linalg.svd(cov)
    d = np.eye(3)
    if np.linalg.det(u @ vt) < 0.0:
        d[2, 2] = -1.0
    rot = u @ d @ vt
    trans = mu_g - rot @ mu_e
    return rot, trans


def fit_yaw_se3(est: np.ndarray, gt: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Z-axis yaw + 3D translation mapping est -> gt, anchored at the first matched pair."""
    mu_e = est.mean(axis=0)
    mu_g = gt.mean(axis=0)
    e0 = est[:, :2] - mu_e[:2]
    g0 = gt[:, :2] - mu_g[:2]
    c = float(np.sum(g0[:, 0] * e0[:, 0] + g0[:, 1] * e0[:, 1]))
    s = float(np.sum(g0[:, 1] * e0[:, 0] - g0[:, 0] * e0[:, 1]))
    theta = math.atan2(s, c)
    ct, st = math.cos(theta), math.sin(theta)
    rot = np.array([
        [ct, -st, 0.0],
        [st, ct, 0.0],
        [0.0, 0.0, 1.0],
    ], dtype=np.float64)
    trans = gt[0] - rot @ est[0]
    return rot, trans


def ecef_to_enu(positions: np.ndarray) -> np.ndarray:
    """Convert WGS84 ECEF positions to local east, north, up at the first fix."""
    origin = positions[0]
    x, y, z = origin
    radius = math.hypot(x, y)
    lon = math.atan2(y, x)
    a = 6378137.0
    eccentricity_squared = 6.6943799901413165e-3
    lat = math.atan2(z, radius * (1.0 - eccentricity_squared))
    for _ in range(10):
        normal_radius = a / math.sqrt(1.0 - eccentricity_squared * math.sin(lat)**2)
        lat = math.atan2(z + eccentricity_squared * normal_radius * math.sin(lat), radius)
    slon, clon = math.sin(lon), math.cos(lon)
    slat, clat = math.sin(lat), math.cos(lat)
    enu_from_ecef = np.array([
        [-slon, clon, 0],
        [-slat * clon, -slat * slon, clat],
        [clat * clon, clat * slon, slat],
    ])
    return (positions - origin) @ enu_from_ecef.T


def umeyama_se3_ate(est: np.ndarray, gt: np.ndarray) -> tuple[float, float, float]:
    """Compute SE(3)-aligned 3D ATE RMSE, 2D XY ATE RMSE, and max 3D error."""
    if len(est) < 3:
        return 0.0, 0.0, 0.0
    rot, trans = fit_se3(est, gt)
    aligned = (rot @ est.T).T + trans
    diff = aligned - gt
    err3 = np.linalg.norm(diff, axis=1)
    err2 = np.linalg.norm(diff[:, :2], axis=1)
    return float(np.sqrt(np.mean(err3 ** 2))), float(np.sqrt(np.mean(err2 ** 2))), float(np.max(err3))


def load_tum_gt(path: Path) -> tuple[list[float], np.ndarray, np.ndarray]:
    stamps: list[float] = []
    positions: list[list[float]] = []
    quats: list[list[float]] = []
    with path.open('r', encoding='utf-8') as f:
        for line in f:
            s = line.strip()
            if not s or s.startswith('#'):
                continue
            parts = s.replace(',', ' ').split()
            if len(parts) < 8:
                continue
            try:
                t = float(parts[0])
                tx, ty, tz = float(parts[1]), float(parts[2]), float(parts[3])
                qx, qy, qz, qw = float(parts[4]), float(parts[5]), float(parts[6]), float(parts[7])
            except ValueError:
                continue
            stamps.append(t)
            positions.append([tx, ty, tz])
            quats.append([qx, qy, qz, qw])
    if not stamps:
        return [], np.zeros((0, 3)), np.zeros((0, 4))
    return stamps, np.asarray(positions, dtype=np.float64), np.asarray(quats, dtype=np.float64)


class M2DGRGroundTruthEvaluator(Node):
    def __init__(self):
        super().__init__('m2dgr_gt_eval')
        self.gt_file = self.declare_parameter('gt_file', '').value
        self.output_traj = self.declare_parameter('output_traj', '').value
        self.mapping_archive = self.declare_parameter('mapping_archive', '').value
        self.localizing = self.declare_parameter('localization_mode', False).value
        self.map_records = []
        odom_topic = self.declare_parameter('odom_topic', '/odom').value
        slam_path_topic = self.declare_parameter('slam_path_topic', '/mapping/trajectory').value
        b2l = self.declare_parameter('base_to_lidar_xyz', [0.27255, -0.00053, 0.72 + 0.17954]).value
        self.base_to_lidar_xyz = np.asarray(b2l, dtype=np.float64)
        self.base_from_lidar = Rotation.from_quat(self.declare_parameter(
            'base_from_lidar_xyzw', [0., 0., 0., 1.]).value)
        self.base_from_imu = Rotation.from_quat(self.declare_parameter(
            'base_from_imu_xyzw', [0., 0., 0., 1.]).value)
        self.gt_is_imu_pose = self.declare_parameter('gt_is_imu_pose', False).value
        self.gt_imu_rotations = None
        self.gt_display_transform = None
        self.max_sync_diff = float(self.declare_parameter('max_sync_diff', 0.05).value)
        self.gt_diagnostic_offset_sec = float(
            self.declare_parameter('gt_diagnostic_offset_sec', 0.0).value)
        if not math.isfinite(self.gt_diagnostic_offset_sec):
            raise ValueError('gt_diagnostic_offset_sec must be finite')
        rtk_reference = self.declare_parameter('rtk_reference', 'xsens_imu').value
        rtk_lidar_offsets = {
            'xsens_imu': np.array([0.15905, 0.00067, -0.16824]),
            'gnss_antenna': np.array([-0.09825, 0.00582, 0.72673]),
        }
        if rtk_reference not in rtk_lidar_offsets:
            raise ValueError('rtk_reference must be xsens_imu or gnss_antenna')
        self.reference_offset = None
        self.align_gt_yaw_only = False
        self.interpolation_gap = 0.0

        self.gt_stamps: list[float] = []
        self.gt_pos = np.zeros((0, 3))
        self.gt_local_pos = np.zeros((0, 3))
        self.est_records: list[tuple[float, float, float, float, float, float, float, float]] = []
        self.slam_records: list[tuple[float, float, float, float, float, float, float, float]] = []
        self.matched_est: list[np.ndarray] = []
        self.matched_gt: list[np.ndarray] = []
        self.path_length = 0.0
        self._last_est_pos = None

        path_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.gt_path_pub = self.create_publisher(NavPath, '/m2dgr/gt_path', path_qos)

        if self.gt_file:
            p = Path(self.gt_file).expanduser().resolve()
            if p.is_file():
                self.gt_stamps, self.gt_pos, gt_quats = load_tum_gt(p)
                if self.gt_stamps:
                    is_leica_pos_only = (
                        p.stem.startswith(('door_', 'hall_', 'lift_')) and not np.any(gt_quats)
                    )
                    is_rtk_ecef = (
                        p.stem.lower().startswith(('gate_', 'street_', 'circle_', 'walk_'))
                        and 6.0e6 < np.linalg.norm(self.gt_pos[0]) < 7.0e6
                    )
                    if is_leica_pos_only:
                        # M2DGR Leica 全站仪真值列序为左手系 (N, E, H)，交换前两列还原为右手系 ENU (E, N, H)
                        self.gt_pos = self.gt_pos[:, [1, 0, 2]]
                        # 车体底盘 -> IMU -> Velodyne 平移，叠加经轨迹反演验证的棱镜杆臂偏移（Velodyne 前向 +X）
                        self.reference_offset = self.base_to_lidar_xyz + np.array(
                            [0.21374, -0.00146, 0.68356])
                        self.interpolation_gap = 0.5
                        self.get_logger().info(
                            'Leica position-only GT: converted (N,E,H)->ENU and evaluating prism positions')
                    if is_rtk_ecef:
                        # Both offsets are from the official calibration. The fused RTK/INS
                        # solution defaults to the MTi origin; allow antenna-origin evaluation
                        # because the dataset does not publish the receiver lever-arm setting.
                        self.reference_offset = self.base_to_lidar_xyz + rtk_lidar_offsets[rtk_reference]
                        self.interpolation_gap = 0.05
                        self.gt_local_pos = ecef_to_enu(self.gt_pos)
                        self.get_logger().info(
                            'RTK/INS ECEF GT: converted to local ENU, '
                            f'assumed {rtk_reference} origin; '
                            f'base-to-reference translation={self.reference_offset.tolist()} m')
                    else:
                        r0 = quat_to_rot(*gt_quats[0])
                        if self.gt_is_imu_pose and np.any(gt_quats):
                            # Keep the GT world's up axis. Hilti's IMU points down.
                            self.gt_imu_rotations = Rotation.from_quat(gt_quats)
                            r0 = np.eye(3)
                        p0 = self.gt_pos[0]
                        self.gt_local_pos = (r0.T @ (self.gt_pos - p0).T).T
                    self.align_gt_yaw_only = (
                        self.reference_offset is None and not np.any(gt_quats)
                    )
                    if self.reference_offset is None and not self.align_gt_yaw_only:
                        self._publish_gt_path()
                    self.get_logger().info(
                        f'Loaded M2DGR TUM GT ({len(self.gt_stamps)} poses) from {p}')
                else:
                    self.get_logger().warn(f'GT file {p} had no valid TUM rows')
            else:
                self.get_logger().warn(f'GT file not found: {p}')

        self.odom_sub = self.create_subscription(Odometry, odom_topic, self._on_odom, 50)
        self.slam_path_sub = self.create_subscription(
            NavPath, slam_path_topic, self._on_slam_path, path_qos)
        self.status_sub = self.create_subscription(
            String, '/localization/status', self._on_status, path_qos)
        self.map_pose_sub = self.create_subscription(
            PoseStamped, '/localization/pose', self._on_map_pose, 50)
        self.timer = self.create_timer(3.0, self._report_and_flush)

    def _on_status(self, msg):
        self.localizing = msg.data not in ('mapping', 'viewing')

    def _on_map_pose(self, msg):
        if self.localizing:
            t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            p, q = msg.pose.position, msg.pose.orientation
            self.map_records.append((t, p.x, p.y, p.z, q.x, q.y, q.z, q.w))

    def _publish_gt_path(self):
        if len(self.gt_local_pos) == 0:
            return
        positions = self.gt_local_pos
        if self.gt_imu_rotations is not None:
            if self.gt_display_transform is None:
                return
            rot, trans = self.gt_display_transform
            positions = positions @ rot.T + trans
        elif self.reference_offset is not None:
            # Fit the reference trajectory to odom once the motion constrains the alignment.
            if len(self.matched_est) < 5:
                return
            est = np.asarray(self.matched_est)
            if np.linalg.svd(est - est.mean(axis=0), compute_uv=False)[1] < 0.5:
                return
            rot, trans = fit_se3(est, np.asarray(self.matched_gt))
            positions = (positions - trans) @ rot
        elif getattr(self, 'align_gt_yaw_only', False):
            # Position-only GT without an explicit lever-arm offset (e.g. GEODE tunnels):
            # align gravity-up yaw to odom once horizontal travel is observable, avoiding
            # straight-line roll/pitch degeneracy and keeping the start anchored.
            if len(self.matched_est) < 5:
                return
            est = np.asarray(self.matched_est)
            if float(np.max(np.linalg.norm(est[:, :2] - est[0, :2], axis=1))) < 2.0:
                return
            rot, trans = fit_yaw_se3(est, np.asarray(self.matched_gt))
            positions = (positions - trans) @ rot
        msg = NavPath()
        msg.header.frame_id = 'odom'
        msg.header.stamp = self.get_clock().now().to_msg()
        stride = max(1, len(self.gt_local_pos) // 2000)
        for idx in range(0, len(self.gt_local_pos), stride):
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x = float(positions[idx, 0])
            ps.pose.position.y = float(positions[idx, 1])
            ps.pose.position.z = float(positions[idx, 2])
            ps.pose.orientation.w = 1.0
            msg.poses.append(ps)
        self.gt_path_pub.publish(msg)

    def _match_reference(self, t):
        if not self.gt_stamps:
            return None
        idx = bisect.bisect_left(self.gt_stamps, t)
        if self.interpolation_gap > 0.0:
            if idx < len(self.gt_stamps) and self.gt_stamps[idx] == t:
                return self.gt_local_pos[idx]
            if not 0 < idx < len(self.gt_stamps):
                return None
            gap = self.gt_stamps[idx] - self.gt_stamps[idx - 1]
            if not 0.0 < gap <= self.interpolation_gap:
                return None
            alpha = (t - self.gt_stamps[idx - 1]) / gap
            return (1.0 - alpha) * self.gt_local_pos[idx - 1] + alpha * self.gt_local_pos[idx]
        best_i = -1
        best_dt = self.max_sync_diff
        for cand in (idx - 1, idx):
            if 0 <= cand < len(self.gt_stamps):
                dt = abs(self.gt_stamps[cand] - t)
                if dt < best_dt:
                    best_dt = dt
                    best_i = cand
        return self.gt_local_pos[best_i] if best_i >= 0 else None

    def _anchor_imu_gt(self, t, pos, odom_from_base, reference):
        # Use the first synchronized base pose to anchor heading and origin,
        # without applying an upside-down IMU rotation to the GT positions.
        idx = bisect.bisect_left(self.gt_stamps, t)
        i = min((k for k in (idx - 1, idx) if 0 <= k < len(self.gt_stamps)),
                key=lambda k: abs(self.gt_stamps[k] - t))
        alignment = odom_from_base * self.base_from_imu * self.gt_imu_rotations[i].inv()
        forward = alignment.apply([1., 0., 0.])
        yaw = math.atan2(forward[1], forward[0])
        rot = Rotation.from_euler('z', yaw).as_matrix()
        self.gt_display_transform = (rot, pos - rot @ reference)

    def _on_odom(self, msg: Odometry):
        t = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.est_records.append((t, p.x, p.y, p.z, q.x, q.y, q.z, q.w))

        pos = np.array([p.x, p.y, p.z], dtype=np.float64)
        if self._last_est_pos is not None:
            self.path_length += float(np.linalg.norm(pos - self._last_est_pos))
        self._last_est_pos = pos

        reference = self._match_reference(t)
        if reference is not None:
            if self.gt_imu_rotations is not None and self.gt_display_transform is None:
                self._anchor_imu_gt(t, pos, Rotation.from_quat([q.x, q.y, q.z, q.w]), reference)
                self._publish_gt_path()
            if self.reference_offset is not None:
                pos = pos + quat_to_rot(q.x, q.y, q.z, q.w) @ self.reference_offset
            self.matched_est.append(pos)
            self.matched_gt.append(reference)

    def _on_slam_path(self, msg: NavPath):
        if self.localizing:
            return
        records = []
        for ps in msg.poses:
            t = float(ps.header.stamp.sec) + float(ps.header.stamp.nanosec) * 1e-9
            p = ps.pose.position
            q = ps.pose.orientation
            records.append(self._base_record(t, p.x, p.y, p.z, q.x, q.y, q.z, q.w))
        self.slam_records = records

    def _base_record(self, t, x, y, z, qx, qy, qz, qw):
        # Both live Path and the drained archive describe the lidar origin.
        world_from_base = Rotation.from_quat([qx, qy, qz, qw]) * self.base_from_lidar.inv()
        pos = np.array([x, y, z]) - world_from_base.apply(self.base_to_lidar_xyz)
        return (t, *pos, *world_from_base.as_quat())

    def _read_drained_path(self):
        if self.localizing or not self.mapping_archive:
            return
        root = Path(self.mapping_archive)
        if not (root / 'session.yaml').is_file():
            return
        final = root / 'trajectory_lidar_ns.txt'
        deadline = time.monotonic() + 90
        try:
            while not final.is_file():
                if time.monotonic() >= deadline:
                    raise TimeoutError('mapping drain timed out')
                time.sleep(0.05)
            records = []
            previous = -1
            for line in final.read_text().splitlines():
                stamp, *values = line.split()
                ns = int(stamp)
                pose = list(map(float, values))
                if ns <= previous or len(pose) != 7 or not all(map(math.isfinite, pose)):
                    raise ValueError('invalid archived pose')
                # Use exactly the same conversion as the live Odometry/Path callbacks.
                # Multiplying the epoch nanoseconds by 1e-9 can differ by one float ULP.
                sec, nsec = divmod(ns, 10**9)
                records.append(self._base_record(sec + nsec * 1e-9, *pose))
                previous = ns
            if len(records) < len(self.slam_records):
                raise ValueError('drained path shorter than live path')
            self.slam_records = records
            print(f'[M2DGR Eval] drained trajectory kfs={len(records)}', flush=True)
        except (OSError, ValueError) as exc:
            print(f'[M2DGR Eval WARNING] {exc}, using last live trajectory', flush=True)

    def _eval_records(self, records, gt_query_offset_sec=0.0):
        if not self.gt_stamps or len(records) < 5:
            return None
        est_pts = []
        gt_pts = []
        for rec in records:
            # Only a separate diagnostic queries shifted reference time.
            # Raw odometry and the primary time association remain intact.
            t = rec[0] + gt_query_offset_sec
            pos = np.array([rec[1], rec[2], rec[3]], dtype=np.float64)
            rot = quat_to_rot(rec[4], rec[5], rec[6], rec[7])
            reference = self._match_reference(t)
            if reference is None:
                continue
            if self.reference_offset is not None:
                pos = pos + rot @ self.reference_offset
            est_pts.append(pos)
            gt_pts.append(reference)
        if len(est_pts) < 5:
            return None
        est_arr = np.asarray(est_pts)
        gt_arr = np.asarray(gt_pts)
        rot, trans = fit_se3(est_arr, gt_arr)
        diff = (rot @ est_arr.T).T + trans - gt_arr
        err3 = np.linalg.norm(diff, axis=1)
        err2 = np.linalg.norm(diff[:, :2], axis=1)
        errz = np.abs(diff[:, 2])
        return (
            len(est_pts),
            float(np.sqrt(np.mean(err3 ** 2))),
            float(np.sqrt(np.mean(err2 ** 2))),
            float(np.sqrt(np.mean(errz ** 2))),
            float(np.max(err3)),
        )

    def _paired_keyframe_stats(self):
        """Compare the same lidar timestamps, with separate fixed-scale SE(3) fits."""
        if self.localizing or not self.gt_stamps or not self.slam_records:
            return None
        by_stamp = {rec[0]: rec for rec in self.est_records}
        after = [rec for rec in self.slam_records if rec[0] in by_stamp]
        before = [by_stamp[rec[0]] for rec in after]
        raw = self._eval_records(before)
        optimized = self._eval_records(after)
        if raw is None or optimized is None:
            return None
        return raw, optimized

    def _save_traj(self):
        if not self.output_traj:
            return
        out = Path(self.output_traj).expanduser().resolve()
        out.parent.mkdir(parents=True, exist_ok=True)
        if self.est_records:
            with out.open('w', encoding='utf-8') as f:
                for rec in self.est_records:
                    f.write(
                        f'{rec[0]:.6f} {rec[1]:.6f} {rec[2]:.6f} {rec[3]:.6f} '
                        f'{rec[4]:.6f} {rec[5]:.6f} {rec[6]:.6f} {rec[7]:.6f}\n'
                    )
        if self.map_records:
            map_out = out.with_name(out.stem + '_map' + out.suffix)
            np.savetxt(map_out, self.map_records, fmt='%.9f')
        if self.slam_records and not self.localizing:
            slam_out = out.with_name(out.stem + '_slam' + out.suffix)
            with slam_out.open('w', encoding='utf-8') as f:
                for rec in self.slam_records:
                    f.write(
                        f'{rec[0]:.6f} {rec[1]:.6f} {rec[2]:.6f} {rec[3]:.6f} '
                        f'{rec[4]:.6f} {rec[5]:.6f} {rec[6]:.6f} {rec[7]:.6f}\n'
                    )

    def _report_and_flush(self):
        self._save_traj()
        if self.gt_local_pos.shape[0] > 0:
            self._publish_gt_path()
        if len(self.matched_est) >= 5:
            ate3, ate2, max3 = umeyama_se3_ate(
                np.asarray(self.matched_est), np.asarray(self.matched_gt))
            slam_suffix = ''
            slam_stats = self._eval_records(self.map_records if self.localizing else self.slam_records)
            if slam_stats is not None:
                sk, s3, s2, sz, smax = slam_stats
                label = f'Map localization({sk} poses)' if self.localizing else f'SLAM({sk} KFs)'
                slam_suffix = f' || {label} RMSE={s3:.3f}m (XY={s2:.3f}m, Z={sz:.3f}m, max={smax:.3f}m)'
            paired = self._paired_keyframe_stats()
            if paired:
                raw, optimized = paired
                slam_suffix += (f' || same {raw[0]} KFs RMSE '
                                f'{raw[1]:.5f}m -> {optimized[1]:.5f}m')
            self.get_logger().info(
                f'[M2DGR Eval] poses={len(self.est_records)} matched={len(self.matched_est)} '
                f'dist={self.path_length:.2f}m | Odom RMSE={ate3:.3f}m (XY={ate2:.3f}m, max={max3:.3f}m)'
                f'{slam_suffix}'
            )
        elif self.est_records:
            self.get_logger().info(
                f'[M2DGR Eval] poses={len(self.est_records)} dist={self.path_length:.2f}m '
                f'(no TUM GT matched yet)'
            )

    def finalize(self):
        self._read_drained_path()
        self._save_traj()
        if len(self.matched_est) >= 5:
            ate3, ate2, max3 = umeyama_se3_ate(
                np.asarray(self.matched_est), np.asarray(self.matched_gt))
            print(
                f'[M2DGR Eval Final] (Open-Loop /odom) poses={len(self.est_records)} matched={len(self.matched_est)} '
                f'dist={self.path_length:.2f}m | SE3 ATE RMSE={ate3:.3f}m (XY={ate2:.3f}m, '
                f'max={max3:.3f}m)',
                flush=True,
            )
        slam_stats = self._eval_records(self.map_records if self.localizing else self.slam_records)
        if slam_stats is not None:
            sk, s3, s2, sz, smax = slam_stats
            label = '(Map localization) poses' if self.localizing else '(Closed-Loop SLAM) kfs'
            print(
                f'[M2DGR Eval Final] {label}={sk} | '
                f'SE3 ATE RMSE={s3:.3f}m (XY={s2:.3f}m, Z={sz:.3f}m, max={smax:.3f}m)',
                flush=True,
            )
        paired = self._paired_keyframe_stats()
        if paired:
            raw, optimized = paired
            print(
                f'[M2DGR Eval Final] (Same keyframes) matched={raw[0]}/{len(self.slam_records)} '
                f'odom -> SLAM | SE3 ATE RMSE={raw[1]:.6f}m -> {optimized[1]:.6f}m '
                f'XY={raw[2]:.6f}m -> {optimized[2]:.6f}m '
                f'Z={raw[3]:.6f}m -> {optimized[3]:.6f}m '
                f'max={raw[4]:.6f}m -> {optimized[4]:.6f}m',
                flush=True,
            )
        if self.gt_diagnostic_offset_sec != 0.0:
            stats = self._eval_records(self.est_records, self.gt_diagnostic_offset_sec)
            if stats is not None:
                count, ate3, ate2, atez, peak = stats
                print(
                    f'[M2DGR Timing Diagnostic] gt_query_offset={self.gt_diagnostic_offset_sec:+.6f}s '
                    f'poses={count} | SE3 ATE RMSE={ate3:.3f}m '
                    f'(XY={ate2:.3f}m, Z={atez:.3f}m, max={peak:.3f}m)', flush=True)


def main():
    rclpy.init()
    node = M2DGRGroundTruthEvaluator()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Launch can forward SIGINT again after a process-group interrupt.
        # Allow the mapper to drain before saving the final TUM files.
        previous = signal.signal(signal.SIGINT, signal.SIG_IGN)
        try:
            node.finalize()
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
            signal.signal(signal.SIGINT, previous)


if __name__ == '__main__':
    main()
