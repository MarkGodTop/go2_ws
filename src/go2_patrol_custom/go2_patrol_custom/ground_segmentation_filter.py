#!/usr/bin/env python3
"""Sensor-agnostic 3D ground segmentation & obstacle cloud filter (ROS 2 Foxy).

Designed for Stage 1 (Unitree Go2 4D LiDAR L2 on /utlidar/cloud_deskewed) and
Stage 2 drop-in upgrade (Livox Mid-360 on /livox/lidar, optionally fused with
L2 near-field blind-spot coverage via aux_cloud_topic).

Core pipeline (all vectorized in pure NumPy, ~2-5 ms per frame on Jetson):
1. Transform incoming PointCloud2 from any sensor/odom frame into `base_link`
   using latest TF2 (immune to /utlidar/cloud_deskewed host clock lag).
2. Accumulate a sliding window of `max_clouds` frames in `base_link` (default 3
   for non-repetitive L2; set to 1 for dense Mid-360).
3. Estimate adaptive local ground elevation per polar `(sector, ring)` cell
   with slope-continuity clamping (`max_slope_deg`), preventing false ground
   obstacles on park hills, stone bridges, and quadruped pitch motion.
4. Publish:
   - `/perception/obstacle_cloud` (sensor_msgs/PointCloud2 in `base_link`) for
     Nav2 3D VoxelLayer / ObstacleLayer.
   - `/perception/obstacle_scan` (or remapped `/scan`, sensor_msgs/LaserScan)
     synthesized from the ground-filtered obstacle points for `cmd_vel_safety_filter`.
"""

from __future__ import annotations

from array import array
from collections import deque
import math
from typing import Deque, Optional, Tuple

import numpy as np

from go2_patrol_custom.voxel_grid_mapper import extract_xyz_from_pointcloud2

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan, PointCloud2, PointField
    from tf2_ros import Buffer, TransformException, TransformListener

    _ROS_AVAILABLE = True
except ImportError:  # pragma: no cover - allow pure-Python unit tests off-robot
    _ROS_AVAILABLE = False


def quaternion_to_rotation_matrix(
    qx: float, qy: float, qz: float, qw: float
) -> np.ndarray:
    """Convert unit quaternion (x, y, z, w) to a 3x3 float32 rotation matrix."""
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm <= 1e-12:
        return np.eye(3, dtype=np.float32)
    x = qx / norm
    y = qy / norm
    z = qz / norm
    w = qw / norm
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=np.float32,
    )


def transform_xyz(
    xyz: np.ndarray,
    translation: Tuple[float, float, float],
    quaternion: Tuple[float, float, float, float],
) -> np.ndarray:
    """Apply rigid transform (R * p + t) to an (N, 3) float32 point array."""
    if xyz.size == 0:
        return xyz.reshape((0, 3)).astype(np.float32, copy=False)
    rot = quaternion_to_rotation_matrix(*quaternion)
    t = np.asarray(translation, dtype=np.float32)
    return (xyz.astype(np.float32, copy=False) @ rot.T) + t


def pack_xyz_to_pointcloud2(
    xyz: np.ndarray,
    frame_id: str,
    stamp: object,
) -> 'PointCloud2':
    """Pack an (N, 3) float32 array into a compact ROS 2 PointCloud2 message."""
    pts = np.ascontiguousarray(xyz.reshape((-1, 3)), dtype=np.float32)
    msg = PointCloud2()
    msg.header.frame_id = frame_id
    msg.header.stamp = stamp
    msg.height = 1
    msg.width = int(pts.shape[0])
    msg.is_bigendian = False
    msg.is_dense = True
    msg.point_step = 12
    msg.row_step = 12 * msg.width
    msg.fields = [
        PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
    ]
    raw_bytes = pts.tobytes()
    try:
        buf = array('B')
        buf.frombytes(raw_bytes)
        msg.data = buf
    except Exception:
        msg.data = list(raw_bytes)
    return msg


class RadialGroundSegmenter:
    """Pure-NumPy slope-aware polar radial-ring ground/obstacle classifier.

    Operates in the robot body frame (`base_link`) where +X is forward, +Y is
    left, and +Z is upward. Ground elevation is estimated adaptively per polar
    `(sector, ring)` cell starting from the robot's nominal ground plane
    (`robot_ground_z`) and propagating outward with slope continuity bounds.
    """

    def __init__(
        self,
        min_range: float = 0.25,
        max_range: float = 14.0,
        robot_half_length: float = 0.42,
        robot_half_width: float = 0.26,
        robot_ground_z: float = -0.32,
        ground_init_min_z: float = -0.60,
        ground_init_max_z: float = 0.05,
        num_sectors: int = 36,
        ring_step_m: float = 1.0,
        max_slope_deg: float = 22.0,
        obstacle_min_height: float = 0.16,
        obstacle_max_height: float = 1.65,
        ground_quantile: float = 0.25,
        min_cell_points: int = 2,
        voxel_leaf_m: float = 0.08,
    ) -> None:
        self.min_range = max(0.05, float(min_range))
        self.max_range = max(self.min_range + 0.5, float(max_range))
        self.robot_half_length = max(0.0, float(robot_half_length))
        self.robot_half_width = max(0.0, float(robot_half_width))
        self.robot_ground_z = float(robot_ground_z)
        self.ground_init_min_z = float(ground_init_min_z)
        self.ground_init_max_z = float(ground_init_max_z)
        self.num_sectors = max(8, int(num_sectors))
        self.ring_step_m = max(0.25, float(ring_step_m))
        self.num_rings = max(2, int(math.ceil(self.max_range / self.ring_step_m)))
        self.max_slope_tan = math.tan(math.radians(max(1.0, min(60.0, float(max_slope_deg)))))
        self.obstacle_min_height = max(0.05, float(obstacle_min_height))
        self.obstacle_max_height = max(self.obstacle_min_height + 0.2, float(obstacle_max_height))
        self.ground_quantile = max(0.01, min(0.50, float(ground_quantile)))
        self.min_cell_points = max(1, int(min_cell_points))
        self.voxel_leaf_m = max(0.0, float(voxel_leaf_m))

    def _estimate_base_ground_z(self, r: np.ndarray, z: np.ndarray) -> float:
        near_mask = (
            (r >= 0.45)
            & (r <= 2.2)
            & (z >= self.ground_init_min_z)
            & (z <= self.ground_init_max_z)
        )
        if int(np.count_nonzero(near_mask)) < 8:
            return self.robot_ground_z
        est = float(np.quantile(z[near_mask], 0.15))
        return max(self.ground_init_min_z, min(self.ground_init_max_z, est))

    def _voxel_downsample(self, xyz: np.ndarray) -> np.ndarray:
        if self.voxel_leaf_m <= 1e-4 or xyz.shape[0] <= 1:
            return xyz
        inv = 1.0 / self.voxel_leaf_m
        keys = np.floor(xyz * inv).astype(np.int32)
        # Pack 3D integer grid indices into 1D int64 keys for fast unique deduplication
        bias = np.int64(1 << 20)
        packed = (
            (keys[:, 0].astype(np.int64) + bias)
            + ((keys[:, 1].astype(np.int64) + bias) << 21)
            + ((keys[:, 2].astype(np.int64) + bias) << 42)
        )
        _, first_idx = np.unique(packed, return_index=True)
        return xyz[first_idx]

    def segment(self, xyz_body: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        """Classify body-frame `(N, 3)` points into `(obstacles_xyz, ground_xyz)`."""
        if xyz_body is None or xyz_body.size == 0:
            empty = np.empty((0, 3), dtype=np.float32)
            return empty, empty

        pts = np.asarray(xyz_body, dtype=np.float32).reshape((-1, 3))
        finite = np.isfinite(pts).all(axis=1)
        pts = pts[finite]
        if pts.shape[0] == 0:
            empty = np.empty((0, 3), dtype=np.float32)
            return empty, empty

        x = pts[:, 0]
        y = pts[:, 1]
        z = pts[:, 2]
        r = np.hypot(x, y)

        # Exclude out-of-range hits and robot self-body box
        in_body = (np.abs(x) <= self.robot_half_length) & (np.abs(y) <= self.robot_half_width)
        valid = (r >= self.min_range) & (r <= self.max_range) & (~in_body)
        if not np.any(valid):
            empty = np.empty((0, 3), dtype=np.float32)
            return empty, empty

        pts = pts[valid]
        x = pts[:, 0]
        y = pts[:, 1]
        z = pts[:, 2]
        r = r[valid]

        base_gz = self._estimate_base_ground_z(r, z)

        angles = np.arctan2(y, x)
        sector_idx = np.floor(
            ((angles + math.pi) / (2.0 * math.pi)) * self.num_sectors
        ).astype(np.int32)
        np.clip(sector_idx, 0, self.num_sectors - 1, out=sector_idx)

        ring_idx = np.floor(r / self.ring_step_m).astype(np.int32)
        np.clip(ring_idx, 0, self.num_rings - 1, out=ring_idx)

        # Compute per-(sector, ring) candidate lowest ground elevation using sorting
        cell_id = sector_idx * self.num_rings + ring_idx
        n_cells = self.num_sectors * self.num_rings

        # Only points within plausible ground envelope relative to range can vote for ground
        max_ground_delta = r * self.max_slope_tan + 0.35
        plausible_ground = (z >= base_gz - max_ground_delta) & (z <= base_gz + max_ground_delta)

        raw_ground = np.full(n_cells, np.nan, dtype=np.float32)
        if np.any(plausible_ground):
            pg_cells = cell_id[plausible_ground]
            pg_z = z[plausible_ground]
            # Sort primarily by cell_id, secondarily by z
            order = np.lexsort((pg_z, pg_cells))
            sorted_cells = pg_cells[order]
            sorted_z = pg_z[order]
            uniq_cells, start_idx, counts = np.unique(
                sorted_cells, return_index=True, return_counts=True
            )
            ok = counts >= self.min_cell_points
            if np.any(ok):
                u_ok = uniq_cells[ok]
                s_ok = start_idx[ok]
                c_ok = counts[ok]
                q_offset = np.floor((c_ok - 1) * self.ground_quantile).astype(np.int64)
                raw_ground[u_ok] = sorted_z[s_ok + q_offset]

        ground_grid = raw_ground.reshape((self.num_sectors, self.num_rings))

        # Propagate ground surface radially outward with slope-continuity clamping
        max_ring_step_dz = self.ring_step_m * self.max_slope_tan + 0.06
        est_grid = np.empty_like(ground_grid)
        prev_z = np.full(self.num_sectors, base_gz, dtype=np.float32)

        for ring in range(self.num_rings):
            cand = ground_grid[:, ring]
            has_cand = np.isfinite(cand)
            lo = prev_z - max_ring_step_dz
            hi = prev_z + max_ring_step_dz
            # Clamp candidate so a wall/curb without ground hits in a ring cannot pull ground up
            ring_z = np.clip(np.where(has_cand, cand, prev_z), lo, hi)
            est_grid[:, ring] = ring_z
            prev_z = ring_z

        # Masked circular sector smoothing: only blend with adjacent sectors that
        # actually observed ground at this ring so FOV edges (e.g. Go2 L2 blind rear)
        # never drag sloped ground elevation downward into false obstacles.
        obs_mask = np.isfinite(ground_grid)
        w_c = np.where(obs_mask, 0.60, 0.20).astype(np.float32)
        w_l = np.where(np.roll(obs_mask, 1, axis=0), 0.20, 0.0).astype(np.float32)
        w_r = np.where(np.roll(obs_mask, -1, axis=0), 0.20, 0.0).astype(np.float32)
        w_sum = np.maximum(w_c + w_l + w_r, 1e-6)
        smooth_grid = (
            w_c * est_grid
            + w_l * np.roll(est_grid, 1, axis=0)
            + w_r * np.roll(est_grid, -1, axis=0)
        ) / w_sum

        # Linearly interpolate ground elevation radially between adjacent ring centers
        # so points near a ring's far edge on uphill/downhill slopes never leak as false obstacles.
        u = np.clip(r / self.ring_step_m - 0.5, 0.0, float(self.num_rings - 1))
        r0 = np.floor(u).astype(np.int32)
        r1 = np.minimum(r0 + 1, self.num_rings - 1)
        frac = (u - r0).astype(np.float32)
        point_gz = (
            (1.0 - frac) * smooth_grid[sector_idx, r0]
            + frac * smooth_grid[sector_idx, r1]
        )
        rel_h = z - point_gz

        obs_mask = (rel_h >= self.obstacle_min_height) & (rel_h <= self.obstacle_max_height)
        gnd_mask = np.abs(rel_h) < self.obstacle_min_height

        obstacles = self._voxel_downsample(pts[obs_mask])
        ground = pts[gnd_mask]
        return obstacles, ground

    def build_virtual_laserscan_ranges(
        self,
        obstacles_xyz: np.ndarray,
        angle_min: float = -math.pi,
        angle_max: float = math.pi,
        angle_increment: float = 0.00872665,
        scan_range_min: Optional[float] = None,
        scan_range_max: Optional[float] = None,
    ) -> np.ndarray:
        """Project 3D obstacle points in `base_link` to a 2D LaserScan range array."""
        r_min = self.min_range if scan_range_min is None else float(scan_range_min)
        r_max = self.max_range if scan_range_max is None else float(scan_range_max)
        num_bins = max(1, int(math.floor((angle_max - angle_min) / angle_increment)) + 1)
        ranges = np.full(num_bins, np.inf, dtype=np.float32)

        if obstacles_xyz is None or obstacles_xyz.size == 0:
            return ranges

        x = obstacles_xyz[:, 0]
        y = obstacles_xyz[:, 1]
        r = np.hypot(x, y)
        angles = np.arctan2(y, x)
        valid = (r >= r_min) & (r <= r_max) & (angles >= angle_min) & (angles <= angle_max)
        if not np.any(valid):
            return ranges

        idx = np.floor((angles[valid] - angle_min) / angle_increment).astype(np.int32)
        np.clip(idx, 0, num_bins - 1, out=idx)
        np.minimum.at(ranges, idx, r[valid].astype(np.float32, copy=False))
        return ranges


if _ROS_AVAILABLE:

    class GroundSegmentationFilterNode(Node):
        """ROS 2 node transforming LiDAR PointCloud2 into slope-filtered obstacle cloud & scan."""

        def __init__(self) -> None:
            super().__init__('ground_segmentation_filter')

            self.declare_parameter('input_cloud_topic', '/utlidar/cloud_deskewed')
            self.declare_parameter('aux_cloud_topic', '')
            self.declare_parameter('obstacle_cloud_topic', '/perception/obstacle_cloud')
            self.declare_parameter('obstacle_scan_topic', '/scan')
            self.declare_parameter('publish_scan', True)
            self.declare_parameter('target_frame', 'base_link')
            self.declare_parameter('max_clouds', 3)
            self.declare_parameter('aux_max_age_sec', 0.4)

            self.declare_parameter('min_range', 0.25)
            self.declare_parameter('max_range', 14.0)
            self.declare_parameter('robot_half_length', 0.42)
            self.declare_parameter('robot_half_width', 0.26)
            self.declare_parameter('robot_ground_z', -0.32)
            self.declare_parameter('num_sectors', 36)
            self.declare_parameter('ring_step_m', 1.0)
            self.declare_parameter('max_slope_deg', 22.0)
            self.declare_parameter('obstacle_min_height', 0.16)
            self.declare_parameter('obstacle_max_height', 1.65)
            self.declare_parameter('voxel_leaf_m', 0.08)

            self.declare_parameter('scan_angle_min', -math.pi)
            self.declare_parameter('scan_angle_max', math.pi)
            self.declare_parameter('scan_angle_increment', 0.00872665)

            self.input_cloud_topic = str(self.get_parameter('input_cloud_topic').value).strip()
            self.aux_cloud_topic = str(self.get_parameter('aux_cloud_topic').value).strip()
            self.obstacle_cloud_topic = str(
                self.get_parameter('obstacle_cloud_topic').value
            ).strip()
            self.obstacle_scan_topic = str(
                self.get_parameter('obstacle_scan_topic').value
            ).strip()
            self.publish_scan = bool(self.get_parameter('publish_scan').value)
            self.target_frame = str(self.get_parameter('target_frame').value).strip() or 'base_link'
            self.max_clouds = max(1, int(self.get_parameter('max_clouds').value))
            self.aux_max_age_sec = max(0.05, float(self.get_parameter('aux_max_age_sec').value))

            self.scan_angle_min = float(self.get_parameter('scan_angle_min').value)
            self.scan_angle_max = float(self.get_parameter('scan_angle_max').value)
            self.scan_angle_increment = max(
                0.001, float(self.get_parameter('scan_angle_increment').value)
            )

            self.segmenter = RadialGroundSegmenter(
                min_range=float(self.get_parameter('min_range').value),
                max_range=float(self.get_parameter('max_range').value),
                robot_half_length=float(self.get_parameter('robot_half_length').value),
                robot_half_width=float(self.get_parameter('robot_half_width').value),
                robot_ground_z=float(self.get_parameter('robot_ground_z').value),
                num_sectors=int(self.get_parameter('num_sectors').value),
                ring_step_m=float(self.get_parameter('ring_step_m').value),
                max_slope_deg=float(self.get_parameter('max_slope_deg').value),
                obstacle_min_height=float(self.get_parameter('obstacle_min_height').value),
                obstacle_max_height=float(self.get_parameter('obstacle_max_height').value),
                voxel_leaf_m=float(self.get_parameter('voxel_leaf_m').value),
            )

            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)

            self._primary_window: Deque[np.ndarray] = deque(maxlen=self.max_clouds)
            self._primary_window_frame: str = ''
            self._aux_points: Optional[np.ndarray] = None
            self._aux_stamp_sec: float = 0.0
            self._tf_warn_count: int = 0

            sensor_qos = QoSProfile(
                reliability=ReliabilityPolicy.BEST_EFFORT,
                history=HistoryPolicy.KEEP_LAST,
                depth=5,
            )
            pub_qos = QoSProfile(
                reliability=ReliabilityPolicy.RELIABLE,
                history=HistoryPolicy.KEEP_LAST,
                depth=5,
            )

            self.cloud_pub = self.create_publisher(PointCloud2, self.obstacle_cloud_topic, pub_qos)
            self.scan_pub = (
                self.create_publisher(LaserScan, self.obstacle_scan_topic, sensor_qos)
                if self.publish_scan
                else None
            )

            self.primary_sub = self.create_subscription(
                PointCloud2, self.input_cloud_topic, self._on_primary_cloud, sensor_qos
            )
            self.aux_sub = None
            if self.aux_cloud_topic:
                self.aux_sub = self.create_subscription(
                    PointCloud2, self.aux_cloud_topic, self._on_aux_cloud, sensor_qos
                )

            self.get_logger().info(
                'ground_segmentation_filter ready: in=%s (aux=%s) -> cloud=%s, scan=%s, '
                'frame=%s, max_clouds=%d, slope<=%.1fdeg'
                % (
                    self.input_cloud_topic,
                    self.aux_cloud_topic or 'none',
                    self.obstacle_cloud_topic,
                    self.obstacle_scan_topic if self.publish_scan else 'disabled',
                    self.target_frame,
                    self.max_clouds,
                    float(self.get_parameter('max_slope_deg').value),
                )
            )

        def _now_sec(self) -> float:
            return self.get_clock().now().nanoseconds * 1e-9

        def _transform_frame_to_target(
            self, xyz: np.ndarray, src_frame: str
        ) -> Optional[np.ndarray]:
            frame = (src_frame or '').strip()
            if not frame or frame == self.target_frame:
                return xyz
            try:
                tf_msg = self.tf_buffer.lookup_transform(self.target_frame, frame, Time())
                tr = tf_msg.transform.translation
                rot = tf_msg.transform.rotation
                return transform_xyz(
                    xyz,
                    (float(tr.x), float(tr.y), float(tr.z)),
                    (float(rot.x), float(rot.y), float(rot.z), float(rot.w)),
                )
            except TransformException as exc:
                self._tf_warn_count += 1
                if self._tf_warn_count == 1 or (self._tf_warn_count % 50) == 0:
                    self.get_logger().warn(
                        'Waiting for TF %s <- %s (%s)' % (self.target_frame, frame, exc)
                    )
                return None

        def _cloud_to_target_xyz(self, msg: PointCloud2) -> Optional[np.ndarray]:
            extracted = extract_xyz_from_pointcloud2(msg)
            if extracted is None:
                return None
            x, y, z = extracted
            xyz = np.column_stack((x, y, z)).astype(np.float32, copy=False)
            return self._transform_frame_to_target(xyz, msg.header.frame_id)

        def _on_aux_cloud(self, msg: PointCloud2) -> None:
            xyz = self._cloud_to_target_xyz(msg)
            if xyz is not None and xyz.shape[0] > 0:
                self._aux_points = xyz
                self._aux_stamp_sec = self._now_sec()

        def _on_primary_cloud(self, msg: PointCloud2) -> None:
            extracted = extract_xyz_from_pointcloud2(msg)
            if extracted is None:
                return
            x, y, z = extracted
            raw_xyz = np.column_stack((x, y, z)).astype(np.float32, copy=False)
            src_frame = (msg.header.frame_id or '').strip()

            # When incoming cloud is in a fixed world/odom frame (e.g. Go2 L2 /utlidar/cloud_deskewed),
            # accumulate frames in that world frame first, then transform once using latest TF to
            # eliminate motion smear during fast walking or turning.
            if src_frame and src_frame in ('odom', 'map'):
                if self._primary_window_frame != src_frame:
                    self._primary_window.clear()
                    self._primary_window_frame = src_frame
                self._primary_window.append(raw_xyz)
                accum_world = (
                    np.vstack(list(self._primary_window))
                    if len(self._primary_window) > 1
                    else self._primary_window[0]
                )
                primary_body = self._transform_frame_to_target(accum_world, src_frame)
                if primary_body is None:
                    return
            else:
                xyz_body = self._transform_frame_to_target(raw_xyz, src_frame)
                if xyz_body is None:
                    return
                if self._primary_window_frame != self.target_frame:
                    self._primary_window.clear()
                    self._primary_window_frame = self.target_frame
                self._primary_window.append(xyz_body)
                primary_body = (
                    np.vstack(list(self._primary_window))
                    if len(self._primary_window) > 1
                    else self._primary_window[0]
                )

            if (
                self._aux_points is not None
                and (self._now_sec() - self._aux_stamp_sec) <= self.aux_max_age_sec
            ):
                merged = np.vstack((primary_body, self._aux_points))
            else:
                merged = primary_body

            obstacles, _ = self.segmenter.segment(merged)

            # Stamp with host clock to eliminate /utlidar/cloud_deskewed clock offset
            now_msg = self.get_clock().now().to_msg()
            out_cloud = pack_xyz_to_pointcloud2(obstacles, self.target_frame, now_msg)
            self.cloud_pub.publish(out_cloud)

            if self.scan_pub is not None:
                ranges = self.segmenter.build_virtual_laserscan_ranges(
                    obstacles,
                    angle_min=self.scan_angle_min,
                    angle_max=self.scan_angle_max,
                    angle_increment=self.scan_angle_increment,
                )
                scan = LaserScan()
                scan.header.stamp = now_msg
                scan.header.frame_id = self.target_frame
                scan.angle_min = float(self.scan_angle_min)
                scan.angle_max = float(self.scan_angle_max)
                scan.angle_increment = float(self.scan_angle_increment)
                scan.time_increment = 0.0
                scan.scan_time = 0.065
                scan.range_min = float(self.segmenter.min_range)
                scan.range_max = float(self.segmenter.max_range)
                scan.ranges = ranges.tolist()
                self.scan_pub.publish(scan)


def main(args=None) -> None:
    if not _ROS_AVAILABLE:
        raise RuntimeError('ROS 2 rclpy is required to run ground_segmentation_filter.')
    rclpy.init(args=args)
    node = GroundSegmentationFilterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
