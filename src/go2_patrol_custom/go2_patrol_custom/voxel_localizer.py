#!/usr/bin/env python3
"""Single-hypothesis 3D scan-to-map localizer for Unitree Go2 EDU (4D LiDAR L2).

Drop-in replacement for nav2_amcl on ROS 2 Foxy designed specifically for
Go2's smooth IMU/LIO odometry (/utlidar/robot_pose) and 3D deskewed LiDAR
(/utlidar/cloud_deskewed) in semi-open venues where multi-modal particle
filters (AMCL) suffer cluster-switching teleport jumps.

Key features:
1. Builds a smooth Gaussian likelihood field (pure NumPy chamfer distance) once
   from the static /map OccupancyGrid published by map_server.
2. Uses the exact same 3D obstacle Z-slice ([0.18, 1.35] m) from
   /utlidar/cloud_deskewed that voxel_grid_mapper used to build the map.
3. Supports standard /initialpose calibration from Web Monitor or RViz2 (with
   a one-shot coarse-to-fine initial snap to lock cleanly onto walls), plus
   optional startup set_initial_pose parameters.
4. Online tracking runs bounded, smoothed SE(2) correlative alignment around
   the robot's current pose:
   - Strictly impossible to teleport-jump (hard per-step XY/yaw clamps + EMA).
   - Holds map -> odom rock-steady when passing through wall-less open areas.
   - Smoothly pulls back onto true walls whenever walls re-enter view.
"""

from __future__ import annotations

import math
import threading
import time
from typing import Optional, Tuple

import numpy as np

from go2_patrol_custom.geometry_utils import quaternion_to_yaw
from go2_patrol_custom.voxel_grid_mapper import extract_xyz_from_pointcloud2

try:
    import rclpy
    from rclpy.duration import Duration
    from rclpy.node import Node
    from rclpy.qos import (
        DurabilityPolicy,
        HistoryPolicy,
        QoSProfile,
        ReliabilityPolicy,
    )
    from geometry_msgs.msg import (
        PoseStamped,
        PoseWithCovarianceStamped,
        TransformStamped,
    )
    from nav_msgs.msg import OccupancyGrid
    from sensor_msgs.msg import PointCloud2
    from tf2_ros import TransformBroadcaster

    _ROS_AVAILABLE = True
except ImportError:  # pragma: no cover - allow pure-Python unit tests off-robot
    _ROS_AVAILABLE = False


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def build_gaussian_likelihood_field(
    grid: np.ndarray,
    resolution: float,
    occ_thresh: int = 65,
    sigma_m: float = 0.15,
    max_dist_m: float = 0.65,
) -> Tuple[np.ndarray, int]:
    """Build a smooth 0..100 float32 Gaussian wall likelihood field via pure NumPy."""
    walls = grid >= occ_thresh
    wall_count = int(np.count_nonzero(walls))
    if wall_count == 0:
        return np.zeros(grid.shape, dtype=np.float32), 0

    max_steps = max(1, int(math.ceil(max_dist_m / max(resolution, 1e-4))))
    dist = np.where(walls, 0.0, float(max_dist_m)).astype(np.float32)
    r = float(resolution)
    rd = float(resolution) * 1.41421356

    for _ in range(max_steps):
        d = dist
        d_new = d.copy()
        d_new[1:, :] = np.minimum(d_new[1:, :], d[:-1, :] + r)
        d_new[:-1, :] = np.minimum(d_new[:-1, :], d[1:, :] + r)
        d_new[:, 1:] = np.minimum(d_new[:, 1:], d[:, :-1] + r)
        d_new[:, :-1] = np.minimum(d_new[:, :-1], d[:, 1:] + r)
        d_new[1:, 1:] = np.minimum(d_new[1:, 1:], d[:-1, :-1] + rd)
        d_new[1:, :-1] = np.minimum(d_new[1:, :-1], d[:-1, 1:] + rd)
        d_new[:-1, 1:] = np.minimum(d_new[:-1, 1:], d[1:, :-1] + rd)
        d_new[:-1, :-1] = np.minimum(d_new[:-1, :-1], d[1:, 1:] + rd)
        if np.array_equal(d_new, dist):
            break
        dist = d_new

    inv_two_sig2 = 0.5 / max(sigma_m * sigma_m, 1e-4)
    field = (100.0 * np.exp(-inv_two_sig2 * (dist * dist))).astype(np.float32)
    field[dist >= max_dist_m - 1e-5] = 0.0
    return field, wall_count


class VoxelMapMatcher:
    """Single-hypothesis SE(2) correlative scan-to-map tracker (pure NumPy)."""

    def __init__(
        self,
        obstacle_min_z: float = 0.18,
        obstacle_max_z: float = 1.35,
        min_range: float = 0.25,
        max_range: float = 13.5,
        downsample_cell_m: float = 0.10,
        max_scan_points: int = 320,
        min_scan_points: int = 20,
        sigma_m: float = 0.15,
        max_likelihood_dist_m: float = 0.65,
        # Tracking search window
        track_xy_cells: int = 4,
        track_yaw_deg: float = 4.0,
        track_yaw_step_deg: float = 2.0,
        # Initial pose snap search window
        init_xy_cells: int = 12,
        init_yaw_deg: float = 16.0,
        init_yaw_step_deg: float = 2.0,
        # Regularization & smoothing
        prior_xy_weight: float = 22.0,
        prior_yaw_weight: float = 120.0,
        min_match_score: float = 30.0,
        min_score_gain: float = 1.2,
        alpha_xy: float = 0.45,
        alpha_yaw: float = 0.35,
        max_step_xy_m: float = 0.08,
        max_step_yaw_rad: float = 0.035,
    ) -> None:
        self.obstacle_min_z = float(obstacle_min_z)
        self.obstacle_max_z = float(obstacle_max_z)
        self.min_range_sq = float(min_range) ** 2
        self.max_range_sq = float(max_range) ** 2
        self.downsample_cell_m = max(0.05, float(downsample_cell_m))
        self.max_scan_points = max(64, int(max_scan_points))
        self.min_scan_points = max(8, int(min_scan_points))

        self.sigma_m = float(sigma_m)
        self.max_likelihood_dist_m = float(max_likelihood_dist_m)

        self.track_xy_cells = max(1, int(track_xy_cells))
        self.track_yaw_cands = self._build_yaw_candidates(track_yaw_deg, track_yaw_step_deg)

        self.init_xy_cells = max(2, int(init_xy_cells))
        self.init_yaw_cands = self._build_yaw_candidates(init_yaw_deg, init_yaw_step_deg)

        self.prior_xy_weight = float(prior_xy_weight)
        self.prior_yaw_weight = float(prior_yaw_weight)
        self.min_match_score = float(min_match_score)
        self.min_score_gain = float(min_score_gain)
        self.alpha_xy = max(0.05, min(1.0, float(alpha_xy)))
        self.alpha_yaw = max(0.05, min(1.0, float(alpha_yaw)))
        self.max_step_xy_m = max(0.01, float(max_step_xy_m))
        self.max_step_yaw_rad = max(0.005, float(max_step_yaw_rad))

        # Map data
        self.has_map: bool = False
        self.resolution: float = 0.05
        self.inv_res: float = 20.0
        self.origin_x: float = 0.0
        self.origin_y: float = 0.0
        self.width: int = 0
        self.height: int = 0
        self.score_field: Optional[np.ndarray] = None
        self.wall_count: int = 0

        # Current map -> odom rigid transform: p_map = R(theta) * p_odom + (tx, ty)
        self.localized: bool = False
        self.pending_initial_snap: bool = False
        self.tx: float = 0.0
        self.ty: float = 0.0
        self.theta: float = 0.0

        self.update_count: int = 0
        self.last_match_score: float = 0.0

    @staticmethod
    def _build_yaw_candidates(max_deg: float, step_deg: float) -> np.ndarray:
        step = max(0.5, float(step_deg))
        n = max(0, int(round(max_deg / step)))
        degs = np.arange(-n, n + 1, dtype=np.float64) * step
        return np.deg2rad(degs)

    def set_map(
        self,
        grid_2d: np.ndarray,
        resolution: float,
        origin_x: float,
        origin_y: float,
    ) -> int:
        self.resolution = float(resolution)
        self.inv_res = 1.0 / self.resolution
        self.origin_x = float(origin_x)
        self.origin_y = float(origin_y)
        self.height, self.width = int(grid_2d.shape[0]), int(grid_2d.shape[1])
        self.score_field, self.wall_count = build_gaussian_likelihood_field(
            grid_2d,
            resolution=self.resolution,
            occ_thresh=65,
            sigma_m=self.sigma_m,
            max_dist_m=self.max_likelihood_dist_m,
        )
        self.has_map = self.wall_count > 0
        return self.wall_count

    def set_initial_pose(
        self,
        map_x: float,
        map_y: float,
        map_yaw: float,
        odom_x: float,
        odom_y: float,
        odom_yaw: float,
        enable_snap: bool = True,
    ) -> Tuple[float, float, float]:
        """Initialize map -> odom so current odom pose maps exactly to (map_x, map_y, map_yaw)."""
        self.theta = wrap_angle(float(map_yaw) - float(odom_yaw))
        c, s = math.cos(self.theta), math.sin(self.theta)
        self.tx = float(map_x) - (float(odom_x) * c - float(odom_y) * s)
        self.ty = float(map_y) - (float(odom_x) * s + float(odom_y) * c)
        self.localized = True
        self.pending_initial_snap = bool(enable_snap)
        return self.tx, self.ty, self.theta

    def odom_to_map_pose(
        self, odom_x: float, odom_y: float, odom_yaw: float
    ) -> Tuple[float, float, float]:
        c, s = math.cos(self.theta), math.sin(self.theta)
        mx = odom_x * c - odom_y * s + self.tx
        my = odom_x * s + odom_y * c + self.ty
        myaw = wrap_angle(odom_yaw + self.theta)
        return mx, my, myaw

    def _extract_robot_centered_points(
        self,
        x_odom: np.ndarray,
        y_odom: np.ndarray,
        z_odom: np.ndarray,
        odom_x: float,
        odom_y: float,
    ) -> Optional[Tuple[np.ndarray, np.ndarray]]:
        """Filter 3D obstacle slice and downsample into robot-centered map-oriented XY points."""
        if x_odom.size == 0:
            return None

        finite = np.isfinite(x_odom) & np.isfinite(y_odom) & np.isfinite(z_odom)
        if not np.any(finite):
            return None
        x = x_odom[finite]
        y = y_odom[finite]
        z = z_odom[finite]

        dx = x - odom_x
        dy = y - odom_y
        dsq = dx * dx + dy * dy
        mask = (
            (z >= self.obstacle_min_z)
            & (z <= self.obstacle_max_z)
            & (dsq >= self.min_range_sq)
            & (dsq <= self.max_range_sq)
        )
        if not np.any(mask):
            return None

        dx = dx[mask]
        dy = dy[mask]

        # Rotate robot-relative odom vectors into current map orientation
        c, s = math.cos(self.theta), math.sin(self.theta)
        px = dx * c - dy * s
        py = dx * s + dy * c

        # Spatial voxel downsample in 2D so close walls don't outweigh mid/far walls
        inv_ds = 1.0 / self.downsample_cell_m
        ix = np.floor(px * inv_ds).astype(np.int64)
        iy = np.floor(py * inv_ds).astype(np.int64)
        keys = (ix + 100000) * 200001 + (iy + 100000)
        _, first_idx = np.unique(keys, return_index=True)

        if first_idx.size < self.min_scan_points:
            return None

        if first_idx.size > self.max_scan_points:
            step = max(1, first_idx.size // self.max_scan_points)
            first_idx = first_idx[::step][: self.max_scan_points]

        return px[first_idx].astype(np.float32), py[first_idx].astype(np.float32)

    def _search_se2(
        self,
        px: np.ndarray,
        py: np.ndarray,
        rx_map: float,
        ry_map: float,
        xy_cells: int,
        yaw_cands: np.ndarray,
        prior_xy: float,
        prior_yaw: float,
    ) -> Tuple[float, float, float, float, float, float]:
        """Evaluate correlative SE(2) grid around (rx_map, ry_map).

        Returns (best_dx, best_dy, best_dyaw, best_raw_mean, best_penalized, zero_raw_mean).
        """
        r = int(xy_cells)
        sy_g, sx_g = np.mgrid[-r : r + 1, -r : r + 1]
        shifts_x = sx_g.ravel().astype(np.int32)[:, None]  # (K, 1)
        shifts_y = sy_g.ravel().astype(np.int32)[:, None]  # (K, 1)
        dx_m_vec = shifts_x[:, 0].astype(np.float32) * self.resolution
        dy_m_vec = shifts_y[:, 0].astype(np.float32) * self.resolution
        xy_pen = prior_xy * (dx_m_vec * dx_m_vec + dy_m_vec * dy_m_vec)
        zero_xy_idx = int(
            np.nonzero((shifts_x[:, 0] == 0) & (shifts_y[:, 0] == 0))[0][0]
        )

        field = self.score_field
        w = self.width
        h = self.height
        inv_n = 1.0 / float(px.size)

        best_pen = -1e9
        best_raw = 0.0
        best_dx = 0.0
        best_dy = 0.0
        best_dyaw = 0.0
        zero_raw = 0.0

        for dyaw in yaw_cands:
            c = float(math.cos(dyaw))
            s = float(math.sin(dyaw))
            rpx = px * c - py * s
            rpy = px * s + py * c

            gx = np.floor((rx_map + rpx - self.origin_x) * self.inv_res).astype(np.int32)
            gy = np.floor((ry_map + rpy - self.origin_y) * self.inv_res).astype(np.int32)

            tx = gx[None, :] + shifts_x
            ty = gy[None, :] + shifts_y
            valid = (tx >= 0) & (tx < w) & (ty >= 0) & (ty < h)
            tx_c = np.clip(tx, 0, w - 1)
            ty_c = np.clip(ty, 0, h - 1)

            vals = field[ty_c, tx_c]
            mean_scores = np.sum(vals * valid, axis=1, dtype=np.float32) * inv_n

            if abs(float(dyaw)) < 1e-6:
                zero_raw = float(mean_scores[zero_xy_idx])

            penalized = mean_scores - xy_pen - (prior_yaw * float(dyaw * dyaw))
            idx = int(np.argmax(penalized))
            cand_pen = float(penalized[idx])
            if cand_pen > best_pen:
                best_pen = cand_pen
                best_raw = float(mean_scores[idx])
                best_dx = float(dx_m_vec[idx])
                best_dy = float(dy_m_vec[idx])
                best_dyaw = float(dyaw)

        return best_dx, best_dy, best_dyaw, best_raw, best_pen, zero_raw

    def update(
        self,
        x_odom: np.ndarray,
        y_odom: np.ndarray,
        z_odom: np.ndarray,
        odom_x: float,
        odom_y: float,
        odom_yaw: float,
    ) -> Tuple[bool, float, float, float, float]:
        """Run one scan-to-map localization update.

        Returns (updated, applied_dx, applied_dy, applied_dyaw, best_raw_score).
        """
        if not self.has_map or not self.localized or self.score_field is None:
            return False, 0.0, 0.0, 0.0, 0.0

        pts = self._extract_robot_centered_points(x_odom, y_odom, z_odom, odom_x, odom_y)
        if pts is None:
            return False, 0.0, 0.0, 0.0, 0.0
        px, py = pts

        rx_map, ry_map, yaw_map = self.odom_to_map_pose(odom_x, odom_y, odom_yaw)

        is_init_snap = self.pending_initial_snap
        if is_init_snap:
            self.pending_initial_snap = False
            bdx, bdy, bdyaw, braw, bpen, zraw = self._search_se2(
                px,
                py,
                rx_map,
                ry_map,
                xy_cells=self.init_xy_cells,
                yaw_cands=self.init_yaw_cands,
                prior_xy=2.0,
                prior_yaw=10.0,
            )
            self.last_match_score = braw
            if braw < self.min_match_score or bpen <= zraw + 0.5:
                return False, 0.0, 0.0, 0.0, braw
            apply_dx = bdx
            apply_dy = bdy
            apply_dyaw = bdyaw
        else:
            bdx, bdy, bdyaw, braw, bpen, zraw = self._search_se2(
                px,
                py,
                rx_map,
                ry_map,
                xy_cells=self.track_xy_cells,
                yaw_cands=self.track_yaw_cands,
                prior_xy=self.prior_xy_weight,
                prior_yaw=self.prior_yaw_weight,
            )
            self.last_match_score = braw
            if braw < self.min_match_score:
                return False, 0.0, 0.0, 0.0, braw
            if bpen <= zraw + self.min_score_gain:
                return False, 0.0, 0.0, 0.0, braw

            apply_dx = max(
                -self.max_step_xy_m,
                min(self.max_step_xy_m, self.alpha_xy * bdx),
            )
            apply_dy = max(
                -self.max_step_xy_m,
                min(self.max_step_xy_m, self.alpha_xy * bdy),
            )
            apply_dyaw = max(
                -self.max_step_yaw_rad,
                min(self.max_step_yaw_rad, self.alpha_yaw * bdyaw),
            )

        if abs(apply_dx) < 1e-4 and abs(apply_dy) < 1e-4 and abs(apply_dyaw) < 1e-4:
            return False, 0.0, 0.0, 0.0, braw

        # Update map -> odom so the robot pose in map shifts smoothly by (apply_dx, apply_dy, apply_dyaw)
        new_rxm = rx_map + apply_dx
        new_rym = ry_map + apply_dy
        new_yawm = wrap_angle(yaw_map + apply_dyaw)
        self.set_initial_pose(
            new_rxm,
            new_rym,
            new_yawm,
            odom_x,
            odom_y,
            odom_yaw,
            enable_snap=False,
        )
        self.update_count += 1
        return True, apply_dx, apply_dy, apply_dyaw, braw


# ---------------------------------------------------------------------------
# ROS 2 Node
# ---------------------------------------------------------------------------

if _ROS_AVAILABLE:

    class VoxelLocalizerNode(Node):
        """ROS 2 node providing smooth, teleport-free 3D scan-to-map localization."""

        def __init__(self) -> None:
            super().__init__('voxel_localizer')

            self.declare_parameter('cloud_topic', '/utlidar/cloud_deskewed')
            self.declare_parameter('pose_topic', '/utlidar/robot_pose')
            self.declare_parameter('map_topic', '/map')
            self.declare_parameter('initialpose_topic', '/initialpose')
            self.declare_parameter('map_frame', 'map')
            self.declare_parameter('odom_frame', 'odom')

            self.declare_parameter('set_initial_pose', False)
            self.declare_parameter('initial_pose.x', 0.0)
            self.declare_parameter('initial_pose.y', 0.0)
            self.declare_parameter('initial_pose.yaw', 0.0)

            self.declare_parameter('tf_publish_rate_hz', 20.0)
            self.declare_parameter('tf_future_offset_sec', 0.15)
            self.declare_parameter('match_interval_sec', 0.20)

            self.declare_parameter('obstacle_min_z', 0.18)
            self.declare_parameter('obstacle_max_z', 1.35)
            self.declare_parameter('min_range', 0.25)
            self.declare_parameter('max_range', 13.5)
            self.declare_parameter('downsample_cell_m', 0.10)
            self.declare_parameter('max_scan_points', 320)
            self.declare_parameter('min_scan_points', 20)
            self.declare_parameter('sigma_m', 0.15)
            self.declare_parameter('max_likelihood_dist_m', 0.65)

            self.declare_parameter('track_xy_cells', 4)
            self.declare_parameter('track_yaw_deg', 4.0)
            self.declare_parameter('track_yaw_step_deg', 2.0)
            self.declare_parameter('init_xy_cells', 12)
            self.declare_parameter('init_yaw_deg', 16.0)
            self.declare_parameter('init_yaw_step_deg', 2.0)

            self.declare_parameter('prior_xy_weight', 22.0)
            self.declare_parameter('prior_yaw_weight', 120.0)
            self.declare_parameter('min_match_score', 30.0)
            self.declare_parameter('min_score_gain', 1.2)
            self.declare_parameter('alpha_xy', 0.45)
            self.declare_parameter('alpha_yaw', 0.35)
            self.declare_parameter('max_step_xy_m', 0.08)
            self.declare_parameter('max_step_yaw_rad', 0.035)

            cloud_topic = (
                str(self.get_parameter('cloud_topic').value).strip()
                or '/utlidar/cloud_deskewed'
            )
            pose_topic = (
                str(self.get_parameter('pose_topic').value).strip()
                or '/utlidar/robot_pose'
            )
            map_topic = str(self.get_parameter('map_topic').value).strip() or '/map'
            initialpose_topic = (
                str(self.get_parameter('initialpose_topic').value).strip()
                or '/initialpose'
            )
            self.map_frame = str(self.get_parameter('map_frame').value).strip() or 'map'
            self.odom_frame = str(self.get_parameter('odom_frame').value).strip() or 'odom'
            self.tf_future_offset = max(
                0.0, float(self.get_parameter('tf_future_offset_sec').value)
            )
            self.match_interval_sec = max(
                0.05, float(self.get_parameter('match_interval_sec').value)
            )

            self._auto_init_pose = bool(self.get_parameter('set_initial_pose').value)
            self._auto_init_x = float(self.get_parameter('initial_pose.x').value)
            self._auto_init_y = float(self.get_parameter('initial_pose.y').value)
            self._auto_init_yaw = float(self.get_parameter('initial_pose.yaw').value)

            self.matcher = VoxelMapMatcher(
                obstacle_min_z=float(self.get_parameter('obstacle_min_z').value),
                obstacle_max_z=float(self.get_parameter('obstacle_max_z').value),
                min_range=float(self.get_parameter('min_range').value),
                max_range=float(self.get_parameter('max_range').value),
                downsample_cell_m=float(self.get_parameter('downsample_cell_m').value),
                max_scan_points=int(self.get_parameter('max_scan_points').value),
                min_scan_points=int(self.get_parameter('min_scan_points').value),
                sigma_m=float(self.get_parameter('sigma_m').value),
                max_likelihood_dist_m=float(
                    self.get_parameter('max_likelihood_dist_m').value
                ),
                track_xy_cells=int(self.get_parameter('track_xy_cells').value),
                track_yaw_deg=float(self.get_parameter('track_yaw_deg').value),
                track_yaw_step_deg=float(self.get_parameter('track_yaw_step_deg').value),
                init_xy_cells=int(self.get_parameter('init_xy_cells').value),
                init_yaw_deg=float(self.get_parameter('init_yaw_deg').value),
                init_yaw_step_deg=float(self.get_parameter('init_yaw_step_deg').value),
                prior_xy_weight=float(self.get_parameter('prior_xy_weight').value),
                prior_yaw_weight=float(self.get_parameter('prior_yaw_weight').value),
                min_match_score=float(self.get_parameter('min_match_score').value),
                min_score_gain=float(self.get_parameter('min_score_gain').value),
                alpha_xy=float(self.get_parameter('alpha_xy').value),
                alpha_yaw=float(self.get_parameter('alpha_yaw').value),
                max_step_xy_m=float(self.get_parameter('max_step_xy_m').value),
                max_step_yaw_rad=float(self.get_parameter('max_step_yaw_rad').value),
            )

            self._lock = threading.Lock()
            self._has_odom: bool = False
            self._ox: float = 0.0
            self._oy: float = 0.0
            self._oyaw: float = 0.0
            self._pending_user_init: Optional[Tuple[float, float, float]] = None
            self._last_match_mono: float = 0.0
            self._last_log_mono: float = 0.0
            self._last_wait_warn_mono: float = 0.0

            self._tf_broadcaster = TransformBroadcaster(self)

            map_qos = QoSProfile(
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
            )
            sensor_qos = QoSProfile(
                reliability=ReliabilityPolicy.BEST_EFFORT,
                durability=DurabilityPolicy.VOLATILE,
                history=HistoryPolicy.KEEP_LAST,
                depth=5,
            )
            cmd_qos = QoSProfile(
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.VOLATILE,
                history=HistoryPolicy.KEEP_LAST,
                depth=10,
            )

            self.map_sub = self.create_subscription(
                OccupancyGrid, map_topic, self._on_map, map_qos
            )
            self.pose_sub = self.create_subscription(
                PoseStamped, pose_topic, self._on_odom_pose, 10
            )
            self.init_sub = self.create_subscription(
                PoseWithCovarianceStamped,
                initialpose_topic,
                self._on_initial_pose,
                cmd_qos,
            )
            self.cloud_sub = self.create_subscription(
                PointCloud2, cloud_topic, self._on_cloud, sensor_qos
            )

            tf_hz = max(5.0, float(self.get_parameter('tf_publish_rate_hz').value))
            self.tf_timer = self.create_timer(1.0 / tf_hz, self._on_tf_timer)

            self.get_logger().info(
                'voxel_localizer ready: cloud=%s pose=%s map=%s init=%s '
                '(auto_init=%s, z=[%.2f,%.2f], max_step=%.2fm/%.1fdeg)'
                % (
                    cloud_topic,
                    pose_topic,
                    map_topic,
                    initialpose_topic,
                    self._auto_init_pose,
                    self.matcher.obstacle_min_z,
                    self.matcher.obstacle_max_z,
                    self.matcher.max_step_xy_m,
                    math.degrees(self.matcher.max_step_yaw_rad),
                )
            )

        def _broadcast_tf(self, tx: float, ty: float, theta: float) -> None:
            now = self.get_clock().now()
            if self.tf_future_offset > 0.0:
                stamp = (now + Duration(seconds=self.tf_future_offset)).to_msg()
            else:
                stamp = now.to_msg()
            tf_msg = TransformStamped()
            tf_msg.header.stamp = stamp
            tf_msg.header.frame_id = self.map_frame
            tf_msg.child_frame_id = self.odom_frame
            tf_msg.transform.translation.x = float(tx)
            tf_msg.transform.translation.y = float(ty)
            tf_msg.transform.translation.z = 0.0
            tf_msg.transform.rotation.x = 0.0
            tf_msg.transform.rotation.y = 0.0
            tf_msg.transform.rotation.z = math.sin(0.5 * theta)
            tf_msg.transform.rotation.w = math.cos(0.5 * theta)
            self._tf_broadcaster.sendTransform(tf_msg)

        def _on_map(self, msg: OccupancyGrid) -> None:
            w = int(msg.info.width)
            h = int(msg.info.height)
            res = float(msg.info.resolution)
            if w <= 0 or h <= 0 or res <= 0.0 or len(msg.data) != w * h:
                self.get_logger().error('Malformed /map received by voxel_localizer.')
                return
            t0 = time.monotonic()
            grid = np.asarray(msg.data, dtype=np.int8).reshape((h, w))
            ox = float(msg.info.origin.position.x)
            oy = float(msg.info.origin.position.y)
            with self._lock:
                walls = self.matcher.set_map(grid, res, ox, oy)
            elapsed_ms = (time.monotonic() - t0) * 1000.0
            self.get_logger().info(
                'Built Gaussian likelihood field for /map %dx%d (res=%.3f, walls=%d, %.1f ms)'
                % (w, h, res, walls, elapsed_ms)
            )

        def _on_odom_pose(self, msg: PoseStamped) -> None:
            p = msg.pose.position
            q = msg.pose.orientation
            yaw = quaternion_to_yaw(q.x, q.y, q.z, q.w)

            tf_to_send = None
            with self._lock:
                self._ox = float(p.x)
                self._oy = float(p.y)
                self._oyaw = float(yaw)
                first_odom = not self._has_odom
                self._has_odom = True

                if self._pending_user_init is not None:
                    ix, iy, iyaw = self._pending_user_init
                    self._pending_user_init = None
                    tf_to_send = self.matcher.set_initial_pose(
                        ix, iy, iyaw, self._ox, self._oy, self._oyaw, enable_snap=True
                    )
                    self.get_logger().info(
                        'Applied deferred /initialpose: map=(%.3f, %.3f, yaw=%.3f)'
                        % (ix, iy, iyaw)
                    )
                elif first_odom and self._auto_init_pose and not self.matcher.localized:
                    tf_to_send = self.matcher.set_initial_pose(
                        self._auto_init_x,
                        self._auto_init_y,
                        self._auto_init_yaw,
                        self._ox,
                        self._oy,
                        self._oyaw,
                        enable_snap=True,
                    )
                    self.get_logger().info(
                        'Applied startup set_initial_pose: map=(%.3f, %.3f, yaw=%.3f)'
                        % (self._auto_init_x, self._auto_init_y, self._auto_init_yaw)
                    )

            if tf_to_send is not None:
                self._broadcast_tf(*tf_to_send)

        def _on_initial_pose(self, msg: PoseWithCovarianceStamped) -> None:
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            ix = float(p.x)
            iy = float(p.y)
            iyaw = float(quaternion_to_yaw(q.x, q.y, q.z, q.w))

            tf_to_send = None
            with self._lock:
                if self._has_odom:
                    tf_to_send = self.matcher.set_initial_pose(
                        ix, iy, iyaw, self._ox, self._oy, self._oyaw, enable_snap=True
                    )
                else:
                    self._pending_user_init = (ix, iy, iyaw)

            if tf_to_send is not None:
                self._broadcast_tf(*tf_to_send)
                self.get_logger().info(
                    'Initial pose set: map=(%.3f, %.3f, yaw=%.3f) -> map->odom=(%.3f, %.3f, %.3f)'
                    % (ix, iy, iyaw, tf_to_send[0], tf_to_send[1], tf_to_send[2])
                )
            else:
                self.get_logger().warn(
                    'Received /initialpose before /utlidar/robot_pose; queued until odom arrives.'
                )

        def _on_tf_timer(self) -> None:
            with self._lock:
                if not self.matcher.localized:
                    now_m = time.monotonic()
                    if now_m - self._last_wait_warn_mono >= 5.0:
                        self._last_wait_warn_mono = now_m
                        self.get_logger().info(
                            'Waiting for initial pose calibration (/initialpose)...'
                        )
                    return
                tx, ty, theta = self.matcher.tx, self.matcher.ty, self.matcher.theta
            self._broadcast_tf(tx, ty, theta)

        def _on_cloud(self, msg: PointCloud2) -> None:
            now_m = time.monotonic()
            with self._lock:
                if not self.matcher.localized or not self.matcher.has_map or not self._has_odom:
                    return
                force_now = self.matcher.pending_initial_snap
                if not force_now and (now_m - self._last_match_mono) < self.match_interval_sec:
                    return
                self._last_match_mono = now_m
                ox, oy, oyaw = self._ox, self._oy, self._oyaw

            xyz = extract_xyz_from_pointcloud2(msg)
            if xyz is None:
                return
            x, y, z = xyz

            t0 = time.monotonic()
            with self._lock:
                was_snap = self.matcher.pending_initial_snap
                updated, dx, dy, dyaw, score = self.matcher.update(x, y, z, ox, oy, oyaw)
                tx, ty, theta = self.matcher.tx, self.matcher.ty, self.matcher.theta
                mx, my, myaw = self.matcher.odom_to_map_pose(ox, oy, oyaw)
                updates = self.matcher.update_count
            elapsed_ms = (time.monotonic() - t0) * 1000.0

            if updated:
                self._broadcast_tf(tx, ty, theta)
                if was_snap:
                    self.get_logger().info(
                        'Initial pose snapped: shift=(%.2fm, %.2fm, %.1fdeg), '
                        'score=%.1f, pose=(%.2f, %.2f, %.2f) [%.1f ms]'
                        % (dx, dy, math.degrees(dyaw), score, mx, my, myaw, elapsed_ms)
                    )

            if now_m - self._last_log_mono >= 10.0:
                self._last_log_mono = now_m
                self.get_logger().info(
                    'voxel_localizer status: pose=(%.2f, %.2f, %.1fdeg) '
                    'map->odom=(%.2f, %.2f, %.1fdeg) score=%.1f updates=%d [%.1f ms]'
                    % (
                        mx,
                        my,
                        math.degrees(myaw),
                        tx,
                        ty,
                        math.degrees(theta),
                        score,
                        updates,
                        elapsed_ms,
                    )
                )


def main(args=None) -> None:
    if not _ROS_AVAILABLE:
        raise RuntimeError('ROS 2 Python dependencies (rclpy) are not installed.')
    rclpy.init(args=args)
    node = VoxelLocalizerNode()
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
