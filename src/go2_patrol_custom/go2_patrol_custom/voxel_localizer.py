#!/usr/bin/env python3
"""Single-hypothesis 3D scan-to-map localizer for Unitree Go2 EDU (4D LiDAR L2).

Drop-in replacement for nav2_amcl on ROS 2 Foxy designed specifically for
Go2's smooth IMU/LIO odometry (/utlidar/robot_pose) and 3D deskewed LiDAR
(/utlidar/cloud_deskewed) in semi-open venues where multi-modal particle
filters (AMCL) suffer cluster-switching teleport jumps.

Key features:
1. Two-level Gaussian likelihood fields (coarse 1.50 m capture basin + fine
   0.65 m sharp wall peak) built once from static /map via pure NumPy.
2. Two-stage coarse-to-fine pyramid initial pose snap (+-1.50 m / +-40 deg down
   to 5 cm / 1 deg) so rough Web UI clicks lock cleanly onto walls.
3. Adaptive open-space re-capture window: tracks wall-less travel distance and
   temporarily widens tracking capture range when walls re-enter view while
   preserving strict per-step smoothing clamps (zero teleport jumps).
4. Automatic disk pose persistence (data/last_pose.json) with map metadata and
   wall-score verification so in-place restarts recover pose hands-free while
   rejecting invalid restores if the robot was moved while powered off.
5. Publishes 2 Hz /localization/status JSON (score & health: GOOD / COASTING /
   WEAK / LOST / UNLOCALIZED) for Web UI display and kidnap safety pause.
"""

from __future__ import annotations

import json
import math
import os
import threading
import time
from typing import Any, Dict, Optional, Tuple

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
    from std_msgs.msg import String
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
        coarse_sigma_m: float = 0.42,
        coarse_max_dist_m: float = 1.55,
        # Online tracking search window
        track_xy_cells: int = 4,
        track_yaw_deg: float = 4.0,
        track_yaw_step_deg: float = 2.0,
        # Two-stage coarse-to-fine initial snap window
        init_coarse_xy_m: float = 1.50,
        init_coarse_stride_cells: int = 3,
        init_coarse_yaw_deg: float = 36.0,
        init_coarse_yaw_step_deg: float = 4.0,
        init_xy_cells: int = 6,
        init_yaw_deg: float = 6.0,
        init_yaw_step_deg: float = 1.0,
        # Regularization, smoothing & health monitoring
        prior_xy_weight: float = 30.0,
        prior_yaw_weight: float = 180.0,
        min_match_score: float = 30.0,
        min_score_gain: float = 1.2,
        alpha_xy: float = 0.25,
        alpha_yaw: float = 0.20,
        max_step_xy_m: float = 0.04,
        max_step_yaw_rad: float = 0.018,
        lost_score_threshold: float = 15.0,
        lost_streak_limit: int = 18,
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
        self.coarse_sigma_m = float(coarse_sigma_m)
        self.coarse_max_dist_m = float(coarse_max_dist_m)

        self.track_xy_cells = max(1, int(track_xy_cells))
        self.track_yaw_cands = self._build_yaw_candidates(track_yaw_deg, track_yaw_step_deg)

        self.init_coarse_xy_m = max(0.3, float(init_coarse_xy_m))
        self.init_coarse_stride_cells = max(1, int(init_coarse_stride_cells))
        self.init_coarse_yaw_cands = self._build_yaw_candidates(
            init_coarse_yaw_deg, init_coarse_yaw_step_deg
        )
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
        self.lost_score_threshold = float(lost_score_threshold)
        self.lost_streak_limit = max(5, int(lost_streak_limit))

        # Map data
        self.has_map: bool = False
        self.resolution: float = 0.05
        self.inv_res: float = 20.0
        self.origin_x: float = 0.0
        self.origin_y: float = 0.0
        self.width: int = 0
        self.height: int = 0
        self.score_field: Optional[np.ndarray] = None
        self.coarse_score_field: Optional[np.ndarray] = None
        self.wall_count: int = 0

        # Current map -> odom rigid transform: p_map = R(theta) * p_odom + (tx, ty)
        self.localized: bool = False
        self.pending_initial_snap: bool = False
        self.tx: float = 0.0
        self.ty: float = 0.0
        self.theta: float = 0.0

        # Telemetry, open-space adaptive re-capture, and health state
        self.update_count: int = 0
        self.last_match_score: float = 0.0
        self.last_scan_pts: int = 0
        self.unmatched_travel_m: float = 0.0
        self.low_score_streak: int = 0
        self.health: str = 'UNLOCALIZED'
        self._prev_odom_xy: Optional[Tuple[float, float]] = None

    @staticmethod
    def _build_yaw_candidates(max_deg: float, step_deg: float) -> np.ndarray:
        step = max(0.25, float(step_deg))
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
        if self.wall_count > 0:
            self.coarse_score_field, _ = build_gaussian_likelihood_field(
                grid_2d,
                resolution=self.resolution,
                occ_thresh=65,
                sigma_m=self.coarse_sigma_m,
                max_dist_m=self.coarse_max_dist_m,
            )
        else:
            self.coarse_score_field = np.zeros(grid_2d.shape, dtype=np.float32)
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
        """Initialize map -> odom so current odom pose maps to (map_x, map_y, map_yaw)."""
        self.theta = wrap_angle(float(map_yaw) - float(odom_yaw))
        c, s = math.cos(self.theta), math.sin(self.theta)
        self.tx = float(map_x) - (float(odom_x) * c - float(odom_y) * s)
        self.ty = float(map_y) - (float(odom_x) * s + float(odom_y) * c)
        self.localized = True
        if enable_snap:
            self.pending_initial_snap = True
            self.unmatched_travel_m = 0.0
            self.low_score_streak = 0
            self.health = 'GOOD'
            self._prev_odom_xy = (float(odom_x), float(odom_y))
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
        theta_override: Optional[float] = None,
    ) -> Tuple[Optional[Tuple[np.ndarray, np.ndarray]], int]:
        """Filter 3D obstacle slice and downsample into robot-centered map-oriented XY points."""
        if x_odom.size == 0:
            return None, 0

        finite = np.isfinite(x_odom) & np.isfinite(y_odom) & np.isfinite(z_odom)
        if not np.any(finite):
            return None, 0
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
            return None, 0

        dx = dx[mask]
        dy = dy[mask]

        th = self.theta if theta_override is None else float(theta_override)
        c, s = math.cos(th), math.sin(th)
        px = dx * c - dy * s
        py = dx * s + dy * c

        inv_ds = 1.0 / self.downsample_cell_m
        ix = np.floor(px * inv_ds).astype(np.int64)
        iy = np.floor(py * inv_ds).astype(np.int64)
        keys = (ix + 100000) * 200001 + (iy + 100000)
        _, first_idx = np.unique(keys, return_index=True)

        n_uniq = int(first_idx.size)
        if n_uniq < self.min_scan_points:
            return None, n_uniq

        if n_uniq > self.max_scan_points:
            step = max(1, n_uniq // self.max_scan_points)
            first_idx = first_idx[::step][: self.max_scan_points]

        return (px[first_idx].astype(np.float32), py[first_idx].astype(np.float32)), n_uniq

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
        stride_cells: int = 1,
        field_override: Optional[np.ndarray] = None,
    ) -> Tuple[float, float, float, float, float, float]:
        """Evaluate correlative SE(2) grid around (rx_map, ry_map)."""
        stride = max(1, int(stride_cells))
        r = max(1, int(xy_cells))
        offsets_1d = np.arange(-r, r + 1, dtype=np.int32) * stride
        sy_g, sx_g = np.meshgrid(offsets_1d, offsets_1d, indexing='ij')
        shifts_x = sx_g.ravel().astype(np.int32)[:, None]
        shifts_y = sy_g.ravel().astype(np.int32)[:, None]
        dx_m_vec = shifts_x[:, 0].astype(np.float32) * self.resolution
        dy_m_vec = shifts_y[:, 0].astype(np.float32) * self.resolution
        xy_pen = prior_xy * (dx_m_vec * dx_m_vec + dy_m_vec * dy_m_vec)
        zero_xy_idx = int(
            np.nonzero((shifts_x[:, 0] == 0) & (shifts_y[:, 0] == 0))[0][0]
        )

        field = self.score_field if field_override is None else field_override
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

    def pyramid_snap_from_pose(
        self,
        x_odom: np.ndarray,
        y_odom: np.ndarray,
        z_odom: np.ndarray,
        odom_x: float,
        odom_y: float,
        odom_yaw: float,
        seed_map_x: float,
        seed_map_y: float,
        seed_map_yaw: float,
    ) -> Tuple[float, float, float, float, int]:
        """Two-stage coarse-to-fine SE(2) snap around a candidate map pose.

        Returns (snapped_x, snapped_y, snapped_yaw, fine_score, n_scan_pts).
        """
        if not self.has_map or self.score_field is None:
            return seed_map_x, seed_map_y, seed_map_yaw, 0.0, 0

        seed_theta = wrap_angle(seed_map_yaw - odom_yaw)
        pts, n_uniq = self._extract_robot_centered_points(
            x_odom, y_odom, z_odom, odom_x, odom_y, theta_override=seed_theta
        )
        if pts is None:
            return seed_map_x, seed_map_y, seed_map_yaw, 0.0, n_uniq
        px, py = pts

        # Stage 1: Wide coarse search (+-1.50 m, +-36 deg) on broad Gaussian basin
        coarse_steps = max(
            2,
            int(
                round(
                    self.init_coarse_xy_m
                    / (self.resolution * self.init_coarse_stride_cells)
                )
            ),
        )
        cdx, cdy, cdyaw, _, _, _ = self._search_se2(
            px,
            py,
            seed_map_x,
            seed_map_y,
            xy_cells=coarse_steps,
            yaw_cands=self.init_coarse_yaw_cands,
            prior_xy=0.4,
            prior_yaw=1.5,
            stride_cells=self.init_coarse_stride_cells,
            field_override=(
                self.coarse_score_field
                if self.coarse_score_field is not None
                else self.score_field
            ),
        )

        # Rotate scan points by coarse yaw offset before Stage 2 fine refinement
        cc = float(math.cos(cdyaw))
        cs = float(math.sin(cdyaw))
        px_mid = px * cc - py * cs
        py_mid = px * cs + py * cc
        mid_x = seed_map_x + cdx
        mid_y = seed_map_y + cdy
        mid_yaw = wrap_angle(seed_map_yaw + cdyaw)

        # Stage 2: Precision fine search (+-0.30 m, +-6 deg at 5 cm / 1 deg) on sharp wall field
        fdx, fdy, fdyaw, fraw, _, _ = self._search_se2(
            px_mid,
            py_mid,
            mid_x,
            mid_y,
            xy_cells=self.init_xy_cells,
            yaw_cands=self.init_yaw_cands,
            prior_xy=1.5,
            prior_yaw=8.0,
            stride_cells=1,
            field_override=self.score_field,
        )

        return (
            mid_x + fdx,
            mid_y + fdy,
            wrap_angle(mid_yaw + fdyaw),
            fraw,
            n_uniq,
        )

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
            self.health = 'UNLOCALIZED'
            return False, 0.0, 0.0, 0.0, 0.0

        # Track incremental odom travel distance for adaptive open-space re-capture
        step_travel = 0.0
        if self._prev_odom_xy is not None:
            step_travel = math.hypot(
                odom_x - self._prev_odom_xy[0], odom_y - self._prev_odom_xy[1]
            )
        self._prev_odom_xy = (float(odom_x), float(odom_y))

        rx_map, ry_map, yaw_map = self.odom_to_map_pose(odom_x, odom_y, odom_yaw)

        # Two-stage coarse-to-fine pyramid snap immediately after manual /initialpose
        if self.pending_initial_snap:
            self.pending_initial_snap = False
            sx, sy, syaw, fraw, n_uniq = self.pyramid_snap_from_pose(
                x_odom, y_odom, z_odom, odom_x, odom_y, odom_yaw, rx_map, ry_map, yaw_map
            )
            self.last_scan_pts = n_uniq
            self.last_match_score = fraw
            if n_uniq < self.min_scan_points or fraw < self.min_match_score * 0.75:
                self.health = 'COASTING' if n_uniq < self.min_scan_points else 'WEAK'
                return False, 0.0, 0.0, 0.0, fraw
            dx = sx - rx_map
            dy = sy - ry_map
            dyaw = wrap_angle(syaw - yaw_map)
            self.set_initial_pose(
                sx, sy, syaw, odom_x, odom_y, odom_yaw, enable_snap=False
            )
            self.unmatched_travel_m = 0.0
            self.low_score_streak = 0
            self.health = 'GOOD'
            self.update_count += 1
            return True, dx, dy, dyaw, fraw

        pts, n_uniq = self._extract_robot_centered_points(
            x_odom, y_odom, z_odom, odom_x, odom_y
        )
        self.last_scan_pts = n_uniq
        if pts is None:
            # Open space with few wall points in L2 FOV: coast steadily on odom
            self.unmatched_travel_m = min(30.0, self.unmatched_travel_m + step_travel)
            self.low_score_streak = 0
            self.health = 'COASTING'
            return False, 0.0, 0.0, 0.0, 0.0
        px, py = pts

        # Adaptive re-capture window after crossing wide wall-less spaces (> 2.5 m)
        dyn_xy_cells = self.track_xy_cells
        dyn_max_step_xy = self.max_step_xy_m
        if self.unmatched_travel_m >= 2.5:
            dyn_xy_cells = min(
                10, self.track_xy_cells + int(self.unmatched_travel_m * 1.5)
            )
            dyn_max_step_xy = min(0.07, self.max_step_xy_m * 1.5)

        bdx, bdy, bdyaw, braw, bpen, zraw = self._search_se2(
            px,
            py,
            rx_map,
            ry_map,
            xy_cells=dyn_xy_cells,
            yaw_cands=self.track_yaw_cands,
            prior_xy=self.prior_xy_weight,
            prior_yaw=self.prior_yaw_weight,
        )
        self.last_match_score = braw

        # Health / kidnap detection (only counts when plenty of walls are clearly visible)
        if n_uniq >= 35 and braw < self.lost_score_threshold:
            self.low_score_streak += 1
        elif braw >= self.min_match_score:
            self.low_score_streak = 0
        else:
            self.low_score_streak = max(0, self.low_score_streak - 1)

        if self.low_score_streak >= self.lost_streak_limit:
            self.health = 'LOST'
        elif braw >= self.min_match_score:
            self.health = 'GOOD'
        else:
            self.health = 'WEAK'

        if braw < self.min_match_score:
            self.unmatched_travel_m = min(30.0, self.unmatched_travel_m + step_travel)
            return False, 0.0, 0.0, 0.0, braw

        # Walls matched well -> decay unmatched open-space travel counter
        if braw >= 45.0:
            self.unmatched_travel_m = 0.0
        else:
            self.unmatched_travel_m = max(0.0, self.unmatched_travel_m - 0.8)

        if bpen <= zraw + self.min_score_gain:
            return False, 0.0, 0.0, 0.0, braw

        apply_dx = max(
            -dyn_max_step_xy,
            min(dyn_max_step_xy, self.alpha_xy * bdx),
        )
        apply_dy = max(
            -dyn_max_step_xy,
            min(dyn_max_step_xy, self.alpha_xy * bdy),
        )
        apply_dyaw = max(
            -self.max_step_yaw_rad,
            min(self.max_step_yaw_rad, self.alpha_yaw * bdyaw),
        )

        if abs(apply_dx) < 1e-4 and abs(apply_dy) < 1e-4 and abs(apply_dyaw) < 1e-4:
            return False, 0.0, 0.0, 0.0, braw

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
            self.declare_parameter('status_topic', '/localization/status')
            self.declare_parameter('map_frame', 'map')
            self.declare_parameter('odom_frame', 'odom')

            self.declare_parameter('set_initial_pose', False)
            self.declare_parameter('initial_pose.x', 0.0)
            self.declare_parameter('initial_pose.y', 0.0)
            self.declare_parameter('initial_pose.yaw', 0.0)

            # Disk pose persistence parameters
            self.declare_parameter('data_dir', '')
            self.declare_parameter('auto_restore_pose', True)
            self.declare_parameter('auto_restore_min_score', 42.0)
            self.declare_parameter('pose_save_interval_sec', 5.0)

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
            self.declare_parameter('init_coarse_xy_m', 1.50)
            self.declare_parameter('init_coarse_yaw_deg', 36.0)
            self.declare_parameter('init_xy_cells', 6)
            self.declare_parameter('init_yaw_deg', 6.0)
            self.declare_parameter('init_yaw_step_deg', 1.0)

            self.declare_parameter('prior_xy_weight', 30.0)
            self.declare_parameter('prior_yaw_weight', 180.0)
            self.declare_parameter('min_match_score', 30.0)
            self.declare_parameter('min_score_gain', 1.2)
            self.declare_parameter('alpha_xy', 0.25)
            self.declare_parameter('alpha_yaw', 0.20)
            self.declare_parameter('max_step_xy_m', 0.04)
            self.declare_parameter('max_step_yaw_rad', 0.018)
            self.declare_parameter('lost_score_threshold', 15.0)
            self.declare_parameter('lost_streak_limit', 18)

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
            status_topic = (
                str(self.get_parameter('status_topic').value).strip()
                or '/localization/status'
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

            raw_data_dir = str(self.get_parameter('data_dir').value).strip()
            if not raw_data_dir:
                raw_data_dir = os.path.join(os.getcwd(), 'data')
            self.data_dir = raw_data_dir
            self.pose_save_path = os.path.join(self.data_dir, 'last_pose.json')
            self.auto_restore_pose = bool(self.get_parameter('auto_restore_pose').value)
            self.auto_restore_min_score = float(
                self.get_parameter('auto_restore_min_score').value
            )
            self.pose_save_interval_sec = max(
                2.0, float(self.get_parameter('pose_save_interval_sec').value)
            )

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
                init_coarse_xy_m=float(self.get_parameter('init_coarse_xy_m').value),
                init_coarse_yaw_deg=float(
                    self.get_parameter('init_coarse_yaw_deg').value
                ),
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
                lost_score_threshold=float(
                    self.get_parameter('lost_score_threshold').value
                ),
                lost_streak_limit=int(self.get_parameter('lost_streak_limit').value),
            )

            self._lock = threading.Lock()
            self._has_odom: bool = False
            self._ox: float = 0.0
            self._oy: float = 0.0
            self._oyaw: float = 0.0
            self._pending_user_init: Optional[Tuple[float, float, float]] = None
            self._restore_attempted: bool = False
            self._last_match_mono: float = 0.0
            self._last_log_mono: float = 0.0
            self._last_wait_warn_mono: float = 0.0
            self._last_save_mono: float = 0.0

            self._tf_broadcaster = TransformBroadcaster(self)

            latched_qos = QoSProfile(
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

            self.status_pub = self.create_publisher(String, status_topic, latched_qos)
            self.map_sub = self.create_subscription(
                OccupancyGrid, map_topic, self._on_map, latched_qos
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
            self.status_timer = self.create_timer(0.5, self._publish_loc_status)

            self.get_logger().info(
                'voxel_localizer ready: cloud=%s pose=%s map=%s '
                '(auto_init=%s, auto_restore=%s, save=%s, max_step=%.2fm/%.1fdeg)'
                % (
                    cloud_topic,
                    pose_topic,
                    map_topic,
                    self._auto_init_pose,
                    self.auto_restore_pose,
                    self.pose_save_path,
                    self.matcher.max_step_xy_m,
                    math.degrees(self.matcher.max_step_yaw_rad),
                )
            )

        def _publish_loc_status(self) -> None:
            with self._lock:
                payload: Dict[str, Any] = {
                    'localized': bool(self.matcher.localized),
                    'mode': 'voxel',
                    'score': round(float(self.matcher.last_match_score), 1),
                    'health': str(self.matcher.health),
                    'scan_pts': int(self.matcher.last_scan_pts),
                    'unmatched_travel_m': round(
                        float(self.matcher.unmatched_travel_m), 2
                    ),
                    'stamp': round(time.time(), 3),
                }
            msg = String()
            msg.data = json.dumps(payload, ensure_ascii=False)
            self.status_pub.publish(msg)

        def _maybe_persist_pose(
            self, mx: float, my: float, myaw: float, score: float, health: str
        ) -> None:
            now_m = time.monotonic()
            if (now_m - self._last_save_mono) < self.pose_save_interval_sec:
                return
            if health != 'GOOD' or score < 38.0:
                return
            self._last_save_mono = now_m
            with self._lock:
                if not self.matcher.has_map or not self.matcher.localized:
                    return
                payload = {
                    'x': round(float(mx), 4),
                    'y': round(float(my), 4),
                    'yaw': round(float(myaw), 4),
                    'score': round(float(score), 1),
                    'map_width': int(self.matcher.width),
                    'map_height': int(self.matcher.height),
                    'map_resolution': round(float(self.matcher.resolution), 6),
                    'map_origin_x': round(float(self.matcher.origin_x), 4),
                    'map_origin_y': round(float(self.matcher.origin_y), 4),
                    'updated_at': round(time.time(), 3),
                }
            try:
                os.makedirs(self.data_dir, exist_ok=True)
                tmp_path = self.pose_save_path + '.tmp'
                with open(tmp_path, 'w', encoding='utf-8') as f:
                    json.dump(payload, f, ensure_ascii=False, indent=2)
                os.replace(tmp_path, self.pose_save_path)
            except OSError as exc:
                self.get_logger().warn('Failed to persist last_pose.json: %s' % exc)

        def _try_auto_restore_from_disk(
            self,
            x: np.ndarray,
            y: np.ndarray,
            z: np.ndarray,
            ox: float,
            oy: float,
            oyaw: float,
        ) -> bool:
            """Validate saved last_pose.json against current map & live 3D wall points."""
            if not os.path.isfile(self.pose_save_path):
                return False
            try:
                with open(self.pose_save_path, 'r', encoding='utf-8') as f:
                    saved = json.load(f)
                if not isinstance(saved, dict):
                    return False
                with self._lock:
                    if (
                        int(saved.get('map_width', -1)) != self.matcher.width
                        or int(saved.get('map_height', -1)) != self.matcher.height
                        or abs(float(saved.get('map_resolution', 0.0)) - self.matcher.resolution) > 1e-4
                        or abs(float(saved.get('map_origin_x', 0.0)) - self.matcher.origin_x) > 0.05
                        or abs(float(saved.get('map_origin_y', 0.0)) - self.matcher.origin_y) > 0.05
                    ):
                        self.get_logger().info(
                            'last_pose.json belongs to a different map; skipping auto-restore.'
                        )
                        return False
                    seed_x = float(saved['x'])
                    seed_y = float(saved['y'])
                    seed_yaw = float(saved['yaw'])
                    sx, sy, syaw, fraw, n_uniq = self.matcher.pyramid_snap_from_pose(
                        x, y, z, ox, oy, oyaw, seed_x, seed_y, seed_yaw
                    )
                    if n_uniq < self.matcher.min_scan_points or fraw < self.auto_restore_min_score:
                        self.get_logger().warn(
                            'Auto-restore rejected (wall score=%.1f < %.1f, pts=%d); '
                            'waiting for manual /initialpose.'
                            % (fraw, self.auto_restore_min_score, n_uniq)
                        )
                        return False
                    tx, ty, theta = self.matcher.set_initial_pose(
                        sx, sy, syaw, ox, oy, oyaw, enable_snap=False
                    )
                    self.matcher.last_match_score = fraw
                    self.matcher.last_scan_pts = n_uniq
                    self.matcher.health = 'GOOD'
                self._broadcast_tf(tx, ty, theta)
                self._publish_loc_status()
                self.get_logger().info(
                    'Auto-restored pose from %s: (%.2f, %.2f, %.1fdeg) [score=%.1f]'
                    % (self.pose_save_path, sx, sy, math.degrees(syaw), fraw)
                )
                return True
            except Exception as exc:
                self.get_logger().warn('Auto-restore failed to parse last_pose.json: %s' % exc)
                return False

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
                'Built 2-level Gaussian fields for /map %dx%d (res=%.3f, walls=%d, %.1f ms)'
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
                    self._restore_attempted = True
                    tf_to_send = self.matcher.set_initial_pose(
                        ix, iy, iyaw, self._ox, self._oy, self._oyaw, enable_snap=True
                    )
                    self.get_logger().info(
                        'Applied deferred /initialpose: map=(%.3f, %.3f, yaw=%.3f)'
                        % (ix, iy, iyaw)
                    )
                elif first_odom and self._auto_init_pose and not self.matcher.localized:
                    self._restore_attempted = True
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
                self._restore_attempted = True
                if self._has_odom:
                    tf_to_send = self.matcher.set_initial_pose(
                        ix, iy, iyaw, self._ox, self._oy, self._oyaw, enable_snap=True
                    )
                else:
                    self._pending_user_init = (ix, iy, iyaw)

            if tf_to_send is not None:
                self._broadcast_tf(*tf_to_send)
                self._publish_loc_status()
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
            need_restore = False
            with self._lock:
                if not self.matcher.has_map or not self._has_odom:
                    return
                if not self.matcher.localized:
                    if (
                        self.auto_restore_pose
                        and not self._auto_init_pose
                        and not self._restore_attempted
                    ):
                        self._restore_attempted = True
                        need_restore = True
                        ox, oy, oyaw = self._ox, self._oy, self._oyaw
                    else:
                        return
                else:
                    force_now = self.matcher.pending_initial_snap
                    if not force_now and (now_m - self._last_match_mono) < self.match_interval_sec:
                        return
                    self._last_match_mono = now_m
                    ox, oy, oyaw = self._ox, self._oy, self._oyaw

            xyz = extract_xyz_from_pointcloud2(msg)
            if xyz is None:
                return
            x, y, z = xyz

            if need_restore:
                self._try_auto_restore_from_disk(x, y, z, ox, oy, oyaw)
                return

            t0 = time.monotonic()
            with self._lock:
                was_snap = self.matcher.pending_initial_snap
                prev_health = self.matcher.health
                updated, dx, dy, dyaw, score = self.matcher.update(x, y, z, ox, oy, oyaw)
                tx, ty, theta = self.matcher.tx, self.matcher.ty, self.matcher.theta
                mx, my, myaw = self.matcher.odom_to_map_pose(ox, oy, oyaw)
                updates = self.matcher.update_count
                health = self.matcher.health
            elapsed_ms = (time.monotonic() - t0) * 1000.0

            if updated:
                self._broadcast_tf(tx, ty, theta)
                if was_snap:
                    self.get_logger().info(
                        'Initial pose pyramid-snapped: shift=(%.2fm, %.2fm, %.1fdeg), '
                        'score=%.1f, pose=(%.2f, %.2f, %.2f) [%.1f ms]'
                        % (dx, dy, math.degrees(dyaw), score, mx, my, myaw, elapsed_ms)
                    )

            if health != prev_health:
                self._publish_loc_status()
                if health == 'LOST':
                    self.get_logger().error(
                        'Localization health=LOST (score=%.1f)! Recalibration required.'
                        % score
                    )

            self._maybe_persist_pose(mx, my, myaw, score, health)

            if now_m - self._last_log_mono >= 10.0:
                self._last_log_mono = now_m
                self.get_logger().info(
                    'voxel_localizer status: pose=(%.2f, %.2f, %.1fdeg) '
                    'map->odom=(%.2f, %.2f, %.1fdeg) score=%.1f health=%s updates=%d [%.1f ms]'
                    % (
                        mx,
                        my,
                        math.degrees(myaw),
                        tx,
                        ty,
                        math.degrees(theta),
                        score,
                        health,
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
