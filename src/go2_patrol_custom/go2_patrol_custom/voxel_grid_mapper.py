#!/usr/bin/env python3
"""3D pointcloud-to-2D occupancy grid mapper for Unitree Go2 EDU (4D LiDAR L2).

Directly accumulates deskewed 3D LiDAR point clouds (/utlidar/cloud_deskewed in
the odom frame) into a probabilistic Log-Odds 2D occupancy grid with lightweight
XY correlative scan-to-map alignment.

Key features:
1. Lightweight 2D XY correlative scan-to-map alignment dynamically corrects
   longitudinal odometry scale/drift in Go2's /utlidar/robot_pose by updating
   map -> odom TF, keeping walls razor-sharp instead of smearing toward the
   robot as it approaches a wall.
2. Probabilistic Log-Odds grid updates: 3D obstacle points reinforce occupied
   cells while direct 3D ground hits clear transient/ghost obstacles, so
   empty areas never stay permanently trapped as thick black blocks.
3. Direct 3D ground hits + pure-NumPy despeckling & hole filling carve wide,
   smooth white drivable space without radial ray-gap stripes or floating
   white islands in the unknown exterior.
4. Broadcasts dynamic map -> odom TF at 20 Hz and publishes TRANSIENT_LOCAL
   /map OccupancyGrid snapshots compatible with Nav2, Web Monitor, and
   map_saver_cli.
"""

from __future__ import annotations

from array import array
import math
import threading
import time
from typing import Dict, Optional, Tuple

import numpy as np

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
    from geometry_msgs.msg import PoseStamped, TransformStamped
    from nav_msgs.msg import OccupancyGrid
    from sensor_msgs.msg import PointCloud2, PointField
    from tf2_ros import TransformBroadcaster

    _ROS_AVAILABLE = True
except ImportError:  # pragma: no cover - allow pure-Python unit tests off-robot
    _ROS_AVAILABLE = False


# ---------------------------------------------------------------------------
# Pure-NumPy core (ROS-independent, unit-testable on any host)
# ---------------------------------------------------------------------------

def _neighbor_sum_3x3(mask: np.ndarray) -> np.ndarray:
    """Count 8-connected True neighbors for every cell using pure NumPy."""
    h, w = mask.shape
    if h < 3 or w < 3:
        return np.zeros((h, w), dtype=np.uint8)
    m = mask.astype(np.uint8)
    nb = np.zeros((h, w), dtype=np.uint8)
    nb[1:-1, 1:-1] = (
        m[0:-2, 0:-2] + m[0:-2, 1:-1] + m[0:-2, 2:]
        + m[1:-1, 0:-2] + m[1:-1, 2:]
        + m[2:, 0:-2] + m[2:, 1:-1] + m[2:, 2:]
    )
    return nb


def _dilate_3x3_bool(mask: np.ndarray) -> np.ndarray:
    """3x3 binary dilation using pure NumPy."""
    h, w = mask.shape
    if h < 3 or w < 3:
        return mask.copy()
    out = mask.copy()
    out[1:-1, 1:-1] = (
        mask[0:-2, 0:-2] | mask[0:-2, 1:-1] | mask[0:-2, 2:]
        | mask[1:-1, 0:-2] | mask[1:-1, 1:-1] | mask[1:-1, 2:]
        | mask[2:, 0:-2] | mask[2:, 1:-1] | mask[2:, 2:]
    )
    return out


def _opposite_pair_bridge(mask: np.ndarray) -> np.ndarray:
    """Return True where a cell sits directly between two opposite occupied cells.

    Bridges 1-pixel (5 cm) hairline pinholes in walls without dilating wall
    edges outward or closing real doorways.
    """
    h, w = mask.shape
    out = np.zeros((h, w), dtype=bool)
    if h < 3 or w < 3:
        return out
    horiz = mask[1:-1, 0:-2] & mask[1:-1, 2:]
    vert = mask[0:-2, 1:-1] & mask[2:, 1:-1]
    diag1 = mask[0:-2, 0:-2] & mask[2:, 2:]
    diag2 = mask[0:-2, 2:] & mask[2:, 0:-2]
    out[1:-1, 1:-1] = horiz | vert | diag1 | diag2
    return out


class VoxelGrid2DAccumulator:
    """Auto-expanding Log-Odds 2D grid with XY scan-to-map correlative alignment."""

    def __init__(
        self,
        resolution: float = 0.05,
        initial_size_m: float = 24.0,
        expand_step_m: float = 12.0,
        max_grid_cells: int = 4000,
        obstacle_min_z: float = 0.18,
        obstacle_max_z: float = 1.35,
        ground_min_z: float = -0.25,
        ground_max_z: float = 0.03,
        min_range: float = 0.22,
        max_occ_range: float = 8.0,
        max_free_range: float = 10.0,
        robot_clear_radius: float = 0.32,
        log_odds_occ: int = 35,
        log_odds_free: int = 8,
        log_odds_min: int = -60,
        log_odds_max: int = 120,
        occ_threshold: int = 70,
        strong_occ_threshold: int = 105,
        free_threshold: int = -20,
        min_occ_neighbors: int = 2,
        close_wall_gaps: bool = True,
        free_fill_iters: int = 2,
        crop_padding_cells: int = 20,
        track_robot_z: bool = False,
        lock_confirmed_walls: bool = True,
        free_erode_min_range: float = 0.85,
        enable_xy_alignment: bool = True,
        normal_only_alignment: bool = True,
        max_xy_corr_m: float = 0.45,
        enable_yaw_alignment: bool = False,
        max_yaw_corr_deg: float = 2.0,
        match_search_cells: int = 8,
        match_yaw_deg: float = 0.8,
        match_yaw_step_deg: float = 0.4,
        match_prior_weight: float = 0.018,
        match_yaw_prior_weight: float = 0.25,
        match_min_overlap: float = 0.25,
        match_min_gain: float = 0.15,
        match_max_step_cells: int = 2,
        match_min_map_cells: int = 40,
        match_min_scan_cells: int = 15,
        match_min_yaw_scan_cells: int = 60,
        match_max_scan_points: int = 500,
    ) -> None:
        self.resolution = float(resolution)
        self.inv_res = 1.0 / self.resolution
        self.initial_cells = max(64, int(round(initial_size_m / self.resolution)))
        self.expand_cells = max(32, int(round(expand_step_m / self.resolution)))
        self.max_grid_cells = max(256, int(max_grid_cells))

        self.obstacle_min_z = float(obstacle_min_z)
        self.obstacle_max_z = float(obstacle_max_z)
        self.ground_min_z = float(ground_min_z)
        self.ground_max_z = float(ground_max_z)

        self.min_range_sq = float(min_range) ** 2
        self.max_occ_range_sq = float(max_occ_range) ** 2
        self.max_free_range_sq = float(max_free_range) ** 2
        self.robot_clear_radius = float(robot_clear_radius)

        self.log_odds_occ = max(1, int(log_odds_occ))
        self.log_odds_free = max(1, int(log_odds_free))
        self.log_odds_min = int(log_odds_min)
        self.log_odds_max = int(log_odds_max)
        self.occ_threshold = int(occ_threshold)
        self.strong_occ_threshold = max(self.occ_threshold, int(strong_occ_threshold))
        self.free_threshold = int(free_threshold)

        self.min_occ_neighbors = max(0, int(min_occ_neighbors))
        self.close_wall_gaps = bool(close_wall_gaps)
        self.free_fill_iters = max(0, int(free_fill_iters))
        self.crop_padding_cells = max(2, int(crop_padding_cells))
        self.track_robot_z = bool(track_robot_z)
        self.lock_confirmed_walls = bool(lock_confirmed_walls)
        self.free_erode_min_range_sq = max(0.0, float(free_erode_min_range)) ** 2

        # Correlative XY + micro-yaw scan-to-map alignment parameters
        self.enable_xy_alignment = bool(enable_xy_alignment)
        self.normal_only_alignment = bool(normal_only_alignment)
        self.max_xy_corr_m = max(0.05, float(max_xy_corr_m))
        self.enable_yaw_alignment = bool(enable_yaw_alignment)
        self.max_yaw_corr_rad = math.radians(max(0.0, float(max_yaw_corr_deg)))
        self.match_search_cells = max(1, int(match_search_cells))
        self.match_prior_weight = float(match_prior_weight)
        self.match_yaw_prior_weight = float(match_yaw_prior_weight)
        self.match_min_overlap = float(match_min_overlap)
        self.match_min_gain = float(match_min_gain)
        self.match_max_step_cells = max(1, int(match_max_step_cells))
        self.match_min_map_cells = max(10, int(match_min_map_cells))
        self.match_min_scan_cells = max(5, int(match_min_scan_cells))
        self.match_min_yaw_scan_cells = max(25, int(match_min_yaw_scan_cells))
        self.match_max_scan_points = max(64, int(match_max_scan_points))

        yaw_step = max(0.2, float(match_yaw_step_deg))
        n_yaw = max(0, int(round(float(match_yaw_deg) / yaw_step)))
        self._yaw_cands_deg = np.arange(-n_yaw, n_yaw + 1, dtype=np.float64) * yaw_step
        self._yaw_cands_rad = np.deg2rad(self._yaw_cands_deg)

        # Precompute candidate (sx, sy) search offsets and quadratic prior distances
        r = self.match_search_cells
        sy_g, sx_g = np.mgrid[-r : r + 1, -r : r + 1]
        self._shifts_x = sx_g.ravel().astype(np.int32)[:, None]  # (K, 1)
        self._shifts_y = sy_g.ravel().astype(np.int32)[:, None]  # (K, 1)
        self._shifts_sq = (
            self._shifts_x[:, 0].astype(np.float32) ** 2
            + self._shifts_y[:, 0].astype(np.float32) ** 2
        )
        self._zero_shift_idx = int(
            np.nonzero((self._shifts_x[:, 0] == 0) & (self._shifts_y[:, 0] == 0))[0][0]
        )

        # Dynamic map -> odom SE(2) correction: p_map = R(corr_theta) * p_odom + (corr_x, corr_y)
        self.corr_x: float = 0.0
        self.corr_y: float = 0.0
        self.corr_theta: float = 0.0
        self.align_updates: int = 0

        self.initialized: bool = False
        self.origin_x: float = 0.0
        self.origin_y: float = 0.0
        self.width: int = 0
        self.height: int = 0
        self.log_odds: Optional[np.ndarray] = None
        self.seen: Optional[np.ndarray] = None

        self._score_field: Optional[np.ndarray] = None
        self._score_dirty: bool = True
        self._score_wall_count: int = 0
        self._score_last_build_frame: int = -100

        self.z_ref: Optional[float] = None
        self.frame_count: int = 0
        self.dirty: bool = False

        # Precompute robot footprint clearing disk offsets in cell coordinates
        rad_cells = int(math.ceil(self.robot_clear_radius * self.inv_res))
        yy, xx = np.mgrid[-rad_cells : rad_cells + 1, -rad_cells : rad_cells + 1]
        disk = (xx * xx + yy * yy) <= (rad_cells * rad_cells)
        self._disk_dx = xx[disk].astype(np.int32)
        self._disk_dy = yy[disk].astype(np.int32)

        core_cells = max(1, int(math.floor(0.15 * self.inv_res)))
        cyy, cxx = np.mgrid[-core_cells : core_cells + 1, -core_cells : core_cells + 1]
        cdisk = (cxx * cxx + cyy * cyy) <= (core_cells * core_cells)
        self._core_dx = cxx[cdisk].astype(np.int32)
        self._core_dy = cyy[cdisk].astype(np.int32)

    def _init_grid(self, center_x: float, center_y: float) -> None:
        half_m = 0.5 * self.initial_cells * self.resolution
        self.origin_x = math.floor((center_x - half_m) * self.inv_res) * self.resolution
        self.origin_y = math.floor((center_y - half_m) * self.inv_res) * self.resolution
        self.width = self.initial_cells
        self.height = self.initial_cells
        self.log_odds = np.zeros((self.height, self.width), dtype=np.int16)
        self.seen = np.zeros((self.height, self.width), dtype=np.uint8)
        self._score_field = None
        self._score_dirty = True
        self.initialized = True

    def _ensure_bounds(self, min_x: float, max_x: float, min_y: float, max_y: float) -> None:
        if not self.initialized:
            self._init_grid(0.5 * (min_x + max_x), 0.5 * (min_y + max_y))

        margin_cells = 16
        gx_min = int(math.floor((min_x - self.origin_x) * self.inv_res))
        gx_max = int(math.floor((max_x - self.origin_x) * self.inv_res))
        gy_min = int(math.floor((min_y - self.origin_y) * self.inv_res))
        gy_max = int(math.floor((max_y - self.origin_y) * self.inv_res))

        pad_left = 0
        pad_right = 0
        pad_bottom = 0
        pad_top = 0

        if gx_min < margin_cells:
            need = margin_cells - gx_min
            pad_left = int(math.ceil(need / self.expand_cells)) * self.expand_cells
        if gx_max >= self.width - margin_cells:
            need = gx_max - (self.width - margin_cells) + 1
            pad_right = int(math.ceil(need / self.expand_cells)) * self.expand_cells
        if gy_min < margin_cells:
            need = margin_cells - gy_min
            pad_bottom = int(math.ceil(need / self.expand_cells)) * self.expand_cells
        if gy_max >= self.height - margin_cells:
            need = gy_max - (self.height - margin_cells) + 1
            pad_top = int(math.ceil(need / self.expand_cells)) * self.expand_cells

        if pad_left == 0 and pad_right == 0 and pad_bottom == 0 and pad_top == 0:
            return

        new_w = self.width + pad_left + pad_right
        new_h = self.height + pad_bottom + pad_top
        if new_w > self.max_grid_cells or new_h > self.max_grid_cells:
            avail_w = max(0, self.max_grid_cells - self.width)
            avail_h = max(0, self.max_grid_cells - self.height)
            pad_left = min(pad_left, avail_w)
            pad_right = min(pad_right, avail_w - pad_left)
            pad_bottom = min(pad_bottom, avail_h)
            pad_top = min(pad_top, avail_h - pad_bottom)
            new_w = self.width + pad_left + pad_right
            new_h = self.height + pad_bottom + pad_top
            if pad_left == 0 and pad_right == 0 and pad_bottom == 0 and pad_top == 0:
                return

        new_lo = np.zeros((new_h, new_w), dtype=np.int16)
        new_seen = np.zeros((new_h, new_w), dtype=np.uint8)
        new_lo[pad_bottom : pad_bottom + self.height, pad_left : pad_left + self.width] = (
            self.log_odds
        )
        new_seen[pad_bottom : pad_bottom + self.height, pad_left : pad_left + self.width] = (
            self.seen
        )
        self.log_odds = new_lo
        self.seen = new_seen
        self.origin_x -= pad_left * self.resolution
        self.origin_y -= pad_bottom * self.resolution
        self.width = new_w
        self.height = new_h
        self._score_field = None
        self._score_dirty = True

    def _rebuild_score_field(self) -> None:
        """Build 3-level blurred wall likelihood field (4=exact, 2=1-cell, 1=2-cell)."""
        if not self.initialized or self.log_odds is None:
            self._score_field = None
            self._score_wall_count = 0
            self._score_dirty = False
            return

        occ = self.log_odds >= self.occ_threshold
        if self.min_occ_neighbors > 0:
            nb = _neighbor_sum_3x3(occ)
            walls = (occ & (nb >= self.min_occ_neighbors)) | (
                self.log_odds >= self.strong_occ_threshold
            )
        else:
            walls = occ

        self._score_wall_count = int(np.count_nonzero(walls))
        if self._score_wall_count < self.match_min_map_cells:
            self._score_field = None
            self._score_dirty = False
            self._score_last_build_frame = self.frame_count
            return

        d1 = _dilate_3x3_bool(walls)
        d2 = _dilate_3x3_bool(d1)
        field = np.zeros(walls.shape, dtype=np.uint8)
        # Assign neutral score 2 to unexplored cells (seen == 0) so newly revealed
        # corridor frontier wall tips are never pulled backward onto existing walls.
        if self.seen is not None:
            field[self.seen == 0] = 2
        field[d2] = 2
        field[d1] = 3
        field[walls] = 4

        self._score_field = field
        self._score_dirty = False
        self._score_last_build_frame = self.frame_count

    @staticmethod
    def _project_shift_to_wall_normals(
        wx: np.ndarray,
        wy: np.ndarray,
        dx_m: float,
        dy_m: float,
    ) -> Tuple[float, float]:
        """Project candidate XY shift onto observable linear wall normals.

        Suppresses unobservable tangential sliding along straight corridors and
        ignores non-linear clutter blobs (pillars, furniture, vegetation).
        """
        n = int(wx.size)
        if n < 12:
            return 0.0, 0.0
        if n > 300:
            step = max(1, n // 300)
            wx = wx[::step][:300]
            wy = wy[::step][:300]

        dx_mat = wx[:, None] - wx[None, :]
        dy_mat = wy[:, None] - wy[None, :]
        nb = (dx_mat * dx_mat + dy_mat * dy_mat) <= (0.45 * 0.45)
        counts = np.sum(nb, axis=1)
        valid_patch = counts >= 4
        if int(np.count_nonzero(valid_patch)) < 10:
            return 0.0, 0.0

        dx_v = dx_mat[valid_patch]
        dy_v = dy_mat[valid_patch]
        nb_v = nb[valid_patch]
        inv_cnt = 1.0 / counts[valid_patch].astype(np.float32)

        mx = np.sum(dx_v * nb_v, axis=1) * inv_cnt
        my = np.sum(dy_v * nb_v, axis=1) * inv_cnt
        cx = (dx_v - mx[:, None]) * nb_v
        cy = (dy_v - my[:, None]) * nb_v
        cxx = np.sum(cx * cx, axis=1) * inv_cnt
        cyy = np.sum(cy * cy, axis=1) * inv_cnt
        cxy = np.sum(cx * cy, axis=1) * inv_cnt

        tr = cxx + cyy
        diff = cxx - cyy
        rad = np.hypot(diff, 2.0 * cxy)
        lam1 = 0.5 * (tr + rad)
        lam2 = np.maximum(0.0, 0.5 * (tr - rad))

        linear = (lam1 >= 0.0025) & (lam1 >= 6.0 * np.maximum(lam2, 1e-6))
        if int(np.count_nonzero(linear)) < 10:
            return 0.0, 0.0

        theta_n = 0.5 * np.arctan2(2.0 * cxy[linear], diff[linear]) + (0.5 * math.pi)
        nx = np.cos(theta_n)
        ny = np.sin(theta_n)

        hxx = float(np.sum(nx * nx))
        hyy = float(np.sum(ny * ny))
        hxy = float(np.sum(nx * ny))

        h_tr = hxx + hyy
        h_diff = hxx - hyy
        h_rad = math.hypot(h_diff, 2.0 * hxy)
        mu1 = 0.5 * (h_tr + h_rad)
        mu2 = max(0.0, 0.5 * (h_tr - h_rad))

        if mu1 < 10.0:
            return 0.0, 0.0

        alpha1 = 0.5 * math.atan2(2.0 * hxy, h_diff)
        e1x = math.cos(alpha1)
        e1y = math.sin(alpha1)
        e2x = -e1y
        e2y = e1x

        proj1 = dx_m * e1x + dy_m * e1y
        proj2 = dx_m * e2x + dy_m * e2y

        # Zero out secondary axis unless a genuine corner / orthogonal wall is observed
        if mu2 < 10.0 or mu2 < 0.18 * mu1:
            proj2 = 0.0

        return proj1 * e1x + proj2 * e2x, proj1 * e1y + proj2 * e2y

    def _odom_to_map_xy(self, x_o: np.ndarray, y_o: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        if abs(self.corr_theta) < 1e-7:
            return x_o + self.corr_x, y_o + self.corr_y
        c = float(math.cos(self.corr_theta))
        s = float(math.sin(self.corr_theta))
        return x_o * c - y_o * s + self.corr_x, x_o * s + y_o * c + self.corr_y

    def _odom_to_map_point(self, x_o: float, y_o: float) -> Tuple[float, float]:
        if abs(self.corr_theta) < 1e-7:
            return x_o + self.corr_x, y_o + self.corr_y
        c = math.cos(self.corr_theta)
        s = math.sin(self.corr_theta)
        return x_o * c - y_o * s + self.corr_x, x_o * s + y_o * c + self.corr_y

    def _align_xy(
        self,
        ox_odom: np.ndarray,
        oy_odom: np.ndarray,
        rx_odom: float = 0.0,
        ry_odom: float = 0.0,
    ) -> Tuple[float, float, float]:
        """Estimate incremental XY (+ optional micro-yaw) map->odom correction."""
        if not self.enable_xy_alignment or not self.initialized:
            return 0.0, 0.0, 0.0

        # Rebuild likelihood field periodically (every 3 frames or right after grid expansion)
        if self._score_field is None or (
            self._score_dirty and (self.frame_count - self._score_last_build_frame) >= 3
        ):
            self._rebuild_score_field()

        if self._score_field is None or self._score_wall_count < self.match_min_map_cells:
            return 0.0, 0.0, 0.0

        rx_m, ry_m = self._odom_to_map_point(rx_odom, ry_odom)
        ox_m, oy_m = self._odom_to_map_xy(ox_odom, oy_odom)

        gx = np.floor((ox_m - self.origin_x) * self.inv_res).astype(np.int32)
        gy = np.floor((oy_m - self.origin_y) * self.inv_res).astype(np.int32)
        inb = (gx >= 0) & (gx < self.width) & (gy >= 0) & (gy < self.height)
        if not np.any(inb):
            return 0.0, 0.0, 0.0

        flat = gy[inb].astype(np.int64) * self.width + gx[inb].astype(np.int64)
        uniq, first_idx = np.unique(flat, return_index=True)
        n_pts = int(uniq.size)
        if n_pts < self.match_min_scan_cells:
            return 0.0, 0.0, 0.0

        if n_pts > self.match_max_scan_points:
            step = max(1, n_pts // self.match_max_scan_points)
            sel = slice(0, None, step)
            uniq = uniq[sel][: self.match_max_scan_points]
            first_idx = first_idx[sel][: self.match_max_scan_points]
            n_pts = int(uniq.size)

        use_yaw = (
            self.enable_yaw_alignment
            and n_pts >= self.match_min_yaw_scan_cells
            and self._yaw_cands_rad.size > 1
        )

        ox_inb = ox_m[inb][first_idx].astype(np.float32)
        oy_inb = oy_m[inb][first_idx].astype(np.float32)

        if not use_yaw:
            ux = (uniq % self.width).astype(np.int32)
            uy = (uniq // self.width).astype(np.int32)
            tx = ux[None, :] + self._shifts_x
            ty = uy[None, :] + self._shifts_y
            valid = (tx >= 0) & (tx < self.width) & (ty >= 0) & (ty < self.height)
            tx_c = np.clip(tx, 0, self.width - 1)
            ty_c = np.clip(ty, 0, self.height - 1)
            vals = np.where(valid, self._score_field[ty_c, tx_c], np.uint8(2))
            raw_scores = np.sum(vals, axis=1, dtype=np.int32).astype(np.float32)
            penalized = raw_scores - (self.match_prior_weight * float(n_pts)) * self._shifts_sq
            best_idx = int(np.argmax(penalized))
            if best_idx == self._zero_shift_idx:
                return 0.0, 0.0, 0.0
            zero_pen = float(penalized[self._zero_shift_idx])
            best_pen = float(penalized[best_idx])
            best_dyaw = 0.0
            matched_wall_mask = valid[best_idx] & (vals[best_idx] >= 3)
        else:
            px = ox_inb - float(rx_m)
            py = oy_inb - float(ry_m)
            xy_pen = (self.match_prior_weight * float(n_pts)) * self._shifts_sq

            best_pen = -1e12
            best_idx = self._zero_shift_idx
            best_dyaw = 0.0
            zero_pen = 0.0
            matched_wall_mask = np.zeros(n_pts, dtype=bool)

            for dyaw_rad, dyaw_deg in zip(self._yaw_cands_rad, self._yaw_cands_deg):
                c = float(math.cos(dyaw_rad))
                s = float(math.sin(dyaw_rad))
                rpx = px * c - py * s
                rpy = px * s + py * c
                ux = np.floor((rx_m + rpx - self.origin_x) * self.inv_res).astype(np.int32)
                uy = np.floor((ry_m + rpy - self.origin_y) * self.inv_res).astype(np.int32)
                tx = ux[None, :] + self._shifts_x
                ty = uy[None, :] + self._shifts_y
                valid = (tx >= 0) & (tx < self.width) & (ty >= 0) & (ty < self.height)
                tx_c = np.clip(tx, 0, self.width - 1)
                ty_c = np.clip(ty, 0, self.height - 1)
                vals = np.where(valid, self._score_field[ty_c, tx_c], np.uint8(2))
                raw_scores = np.sum(vals, axis=1, dtype=np.int32).astype(np.float32)
                yaw_pen = self.match_yaw_prior_weight * float(n_pts) * float(dyaw_deg * dyaw_deg)
                penalized = raw_scores - xy_pen - yaw_pen
                if abs(float(dyaw_deg)) < 1e-6:
                    zero_pen = float(penalized[self._zero_shift_idx])
                idx = int(np.argmax(penalized))
                cand_pen = float(penalized[idx])
                if cand_pen > best_pen:
                    best_pen = cand_pen
                    best_idx = idx
                    best_dyaw = float(dyaw_rad)
                    matched_wall_mask = valid[idx] & (vals[idx] >= 3)

            if best_idx == self._zero_shift_idx and abs(best_dyaw) < 1e-7:
                return 0.0, 0.0, 0.0

        # Require genuine overlap against confirmed SEEN walls (score >= 3) & clear gain
        wall_hits = int(np.count_nonzero(matched_wall_mask))
        min_wall_hits = max(
            self.match_min_scan_cells,
            int(math.ceil(self.match_min_overlap * float(n_pts))),
        )
        if wall_hits < min_wall_hits:
            return 0.0, 0.0, 0.0
        if best_pen <= zero_pen + (self.match_min_gain * float(n_pts)):
            return 0.0, 0.0, 0.0

        sx = int(self._shifts_x[best_idx, 0])
        sy = int(self._shifts_y[best_idx, 0])
        raw_dx_m = float(sx) * self.resolution
        raw_dy_m = float(sy) * self.resolution

        if self.normal_only_alignment and (sx != 0 or sy != 0):
            dx_m, dy_m = self._project_shift_to_wall_normals(
                ox_inb[matched_wall_mask],
                oy_inb[matched_wall_mask],
                raw_dx_m,
                raw_dy_m,
            )
            dx_m *= 0.6
            dy_m *= 0.6
        else:
            dx_m = raw_dx_m
            dy_m = raw_dy_m

        max_step_m = float(self.match_max_step_cells) * self.resolution
        step_norm = math.hypot(dx_m, dy_m)
        if step_norm > max_step_m:
            scale = max_step_m / step_norm
            dx_m *= scale
            dy_m *= scale

        new_theta = math.atan2(
            math.sin(self.corr_theta + best_dyaw),
            math.cos(self.corr_theta + best_dyaw),
        )
        new_theta = max(-self.max_yaw_corr_rad, min(self.max_yaw_corr_rad, new_theta))
        applied_dyaw = math.atan2(
            math.sin(new_theta - self.corr_theta),
            math.cos(new_theta - self.corr_theta),
        )
        if step_norm < 0.005 and abs(applied_dyaw) < 1e-7:
            return 0.0, 0.0, 0.0

        new_rxm = rx_m + dx_m
        new_rym = ry_m + dy_m
        cn = math.cos(new_theta)
        sn = math.sin(new_theta)
        new_corr_x = new_rxm - (rx_odom * cn - ry_odom * sn)
        new_corr_y = new_rym - (rx_odom * sn + ry_odom * cn)

        # Anchor total XY correction within max_xy_corr_m of Go2's 3D LIO odometry
        corr_norm = math.hypot(new_corr_x, new_corr_y)
        if corr_norm > self.max_xy_corr_m:
            c_scale = self.max_xy_corr_m / corr_norm
            new_corr_x *= c_scale
            new_corr_y *= c_scale

        applied_dx = (rx_odom * cn - ry_odom * sn + new_corr_x) - rx_m
        applied_dy = (rx_odom * sn + ry_odom * cn + new_corr_y) - ry_m
        self.corr_x = new_corr_x
        self.corr_y = new_corr_y
        self.corr_theta = new_theta
        self.align_updates += 1
        return applied_dx, applied_dy, applied_dyaw

    def mark_robot_footprint(self, rx_map: float, ry_map: float) -> None:
        """Mark unseen cells under the robot footprint as free without erasing nearby walls."""
        r = self.robot_clear_radius
        self._ensure_bounds(rx_map - r, rx_map + r, ry_map - r, ry_map + r)
        cx = int(math.floor((rx_map - self.origin_x) * self.inv_res))
        cy = int(math.floor((ry_map - self.origin_y) * self.inv_res))

        # Outer footprint disk: only initialize unseen/non-obstacle cells (never erode walls!)
        gx = cx + self._disk_dx
        gy = cy + self._disk_dy
        valid = (gx >= 0) & (gx < self.width) & (gy >= 0) & (gy < self.height)
        gx = gx[valid]
        gy = gy[valid]
        if gx.size > 0:
            non_occ = self.log_odds[gy, gx] <= 0
            if np.any(non_occ):
                fgx = gx[non_occ]
                fgy = gy[non_occ]
                self.seen[fgy, fgx] = 1
                self.log_odds[fgy, fgx] = np.minimum(
                    self.log_odds[fgy, fgx], np.int16(self.free_threshold)
                )
            self.dirty = True

        # Tight torso center (r <= 0.15 m): clear only non-locked cells
        cgx = cx + self._core_dx
        cgy = cy + self._core_dy
        cvalid = (cgx >= 0) & (cgx < self.width) & (cgy >= 0) & (cgy < self.height)
        cgx = cgx[cvalid]
        cgy = cgy[cvalid]
        if cgx.size > 0:
            if self.lock_confirmed_walls:
                unlocked = self.log_odds[cgy, cgx] < self.strong_occ_threshold
                cgx = cgx[unlocked]
                cgy = cgy[unlocked]
            if cgx.size > 0:
                self.seen[cgy, cgx] = 1
                self.log_odds[cgy, cgx] = self.log_odds_min
                self._score_dirty = True

    def integrate_points(
        self,
        x: np.ndarray,
        y: np.ndarray,
        z: np.ndarray,
        robot_x: float,
        robot_y: float,
        robot_z: float = 0.0,
        allow_alignment: bool = True,
    ) -> Tuple[int, int]:
        """Align and integrate one deskewed 3D pointcloud frame (in odom coordinates).

        Returns (unique_occ_cells_updated, unique_free_cells_updated).
        """
        if x.size == 0:
            return 0, 0

        if self.track_robot_z:
            if self.z_ref is None and math.isfinite(robot_z):
                self.z_ref = float(robot_z)
            z_shift = (
                (float(robot_z) - self.z_ref)
                if (self.z_ref is not None and math.isfinite(robot_z))
                else 0.0
            )
        else:
            z_shift = 0.0

        finite = np.isfinite(x) & np.isfinite(y) & np.isfinite(z)
        if not np.any(finite):
            return 0, 0
        x = x[finite]
        y = y[finite]
        z_adj = z[finite] - z_shift

        dx = x - robot_x
        dy = y - robot_y
        dist_sq = dx * dx + dy * dy

        occ_mask = (
            (z_adj >= self.obstacle_min_z)
            & (z_adj <= self.obstacle_max_z)
            & (dist_sq >= self.min_range_sq)
            & (dist_sq <= self.max_occ_range_sq)
        )
        free_mask = (
            (z_adj >= self.ground_min_z)
            & (z_adj <= self.ground_max_z)
            & (dist_sq >= self.min_range_sq)
            & (dist_sq <= self.max_free_range_sq)
        )

        # 1. Run XY (+ micro-yaw) scan-to-map alignment BEFORE fusing this frame into the grid
        if allow_alignment and np.any(occ_mask):
            self._align_xy(x[occ_mask], y[occ_mask], robot_x, robot_y)

        rx_map, ry_map = self._odom_to_map_point(robot_x, robot_y)

        any_mask = occ_mask | free_mask
        if not np.any(any_mask):
            self.mark_robot_footprint(rx_map, ry_map)
            return 0, 0

        used_x, used_y = self._odom_to_map_xy(x[any_mask], y[any_mask])
        self._ensure_bounds(
            min(float(used_x.min()), rx_map - self.robot_clear_radius),
            max(float(used_x.max()), rx_map + self.robot_clear_radius),
            min(float(used_y.min()), ry_map - self.robot_clear_radius),
            max(float(used_y.max()), ry_map + self.robot_clear_radius),
        )

        occ_count = 0
        free_count = 0
        uniq_occ = np.empty(0, dtype=np.int64)

        lo_flat = self.log_odds.ravel()
        seen_flat = self.seen.ravel()

        # 2. Integrate obstacle evidence (+L_occ per unique cell hit this frame)
        if np.any(occ_mask):
            ox_map, oy_map = self._odom_to_map_xy(x[occ_mask], y[occ_mask])
            gx = np.floor((ox_map - self.origin_x) * self.inv_res).astype(np.int64)
            gy = np.floor((oy_map - self.origin_y) * self.inv_res).astype(np.int64)
            inb = (gx >= 0) & (gx < self.width) & (gy >= 0) & (gy < self.height)
            if np.any(inb):
                flat = gy[inb] * self.width + gx[inb]
                uniq_occ = np.unique(flat)
                lo_flat[uniq_occ] = np.minimum(
                    lo_flat[uniq_occ].astype(np.int32) + self.log_odds_occ,
                    self.log_odds_max,
                ).astype(np.int16)
                seen_flat[uniq_occ] = 1
                occ_count = int(uniq_occ.size)
                self._score_dirty = True

        # 3. Integrate direct 3D ground evidence (-L_free, clears ghost/smeared cells)
        if np.any(free_mask):
            fx_map, fy_map = self._odom_to_map_xy(x[free_mask], y[free_mask])
            gx = np.floor((fx_map - self.origin_x) * self.inv_res).astype(np.int64)
            gy = np.floor((fy_map - self.origin_y) * self.inv_res).astype(np.int64)
            inb = (gx >= 0) & (gx < self.width) & (gy >= 0) & (gy < self.height)
            if np.any(inb):
                flat = gy[inb] * self.width + gx[inb]
                uniq_free = np.unique(flat)
                if uniq_occ.size > 0:
                    uniq_free = uniq_free[
                        np.isin(uniq_free, uniq_occ, assume_unique=True, invert=True)
                    ]
                if uniq_free.size > 0:
                    cur_lo = lo_flat[uniq_free]
                    # Never let ground hits erase locked confirmed walls (protects against
                    # L2 rear body occlusion when turning around next to a wall).
                    if self.lock_confirmed_walls:
                        unlocked = cur_lo < self.strong_occ_threshold
                        uniq_free = uniq_free[unlocked]
                        cur_lo = cur_lo[unlocked]
                    # Also never erode any existing obstacle (lo > 0) within close range
                    # where downward-tilted L2 rays graze wall bases.
                    if uniq_free.size > 0 and self.free_erode_min_range_sq > 0.0:
                        ux = (
                            (uniq_free % self.width).astype(np.float32) * self.resolution
                            + self.origin_x
                            + 0.5 * self.resolution
                        )
                        uy = (
                            (uniq_free // self.width).astype(np.float32) * self.resolution
                            + self.origin_y
                            + 0.5 * self.resolution
                        )
                        cell_dsq = (ux - rx_map) ** 2 + (uy - ry_map) ** 2
                        can_update = (cur_lo <= 0) | (cell_dsq >= self.free_erode_min_range_sq)
                        uniq_free = uniq_free[can_update]
                if uniq_free.size > 0:
                    prev_occ = lo_flat[uniq_free] >= self.occ_threshold
                    lo_flat[uniq_free] = np.maximum(
                        lo_flat[uniq_free].astype(np.int32) - self.log_odds_free,
                        self.log_odds_min,
                    ).astype(np.int16)
                    seen_flat[uniq_free] = 1
                    if np.any(prev_occ & (lo_flat[uniq_free] < self.occ_threshold)):
                        self._score_dirty = True
                    free_count = int(uniq_free.size)

        self.mark_robot_footprint(rx_map, ry_map)
        self.frame_count += 1
        self.dirty = True
        return occ_count, free_count

    def build_occupancy_grid(self) -> Optional[Tuple[np.ndarray, float, float]]:
        """Generate a clean, tightly-cropped int8 occupancy grid (-1, 0, 100).

        Returns (grid_2d_int8, cropped_origin_x, cropped_origin_y), or None if empty.
        """
        if not self.initialized or self.log_odds is None or self.seen is None:
            return None

        active = (self.seen > 0) & (
            (self.log_odds >= self.occ_threshold) | (self.log_odds <= self.free_threshold)
        )
        if not np.any(active):
            return None

        ys, xs = np.nonzero(active)
        pad = self.crop_padding_cells
        y0 = max(0, int(ys.min()) - pad)
        y1 = min(self.height, int(ys.max()) + pad + 1)
        x0 = max(0, int(xs.min()) - pad)
        x1 = min(self.width, int(xs.max()) + pad + 1)

        lo_sub = self.log_odds[y0:y1, x0:x1]
        seen_sub = self.seen[y0:y1, x0:x1] > 0

        occ = lo_sub >= self.occ_threshold
        occ_strong = lo_sub >= self.strong_occ_threshold

        # 1. Remove isolated/pepper obstacle speckles while keeping walls and strong poles
        if self.min_occ_neighbors > 0:
            nb = _neighbor_sum_3x3(occ)
            occ_clean = (occ & (nb >= self.min_occ_neighbors)) | occ_strong
        else:
            occ_clean = occ

        # 2. Bridge 1-pixel hairline wall gaps between opposite occupied cells
        if self.close_wall_gaps:
            occ_clean = occ_clean | _opposite_pair_bridge(occ_clean)

        # 3. Clean free space: require >= 2 free neighbors to remove floating white islands
        free_raw = seen_sub & (lo_sub <= self.free_threshold) & (~occ_clean)
        nb_free_raw = _neighbor_sum_3x3(free_raw)
        free_clean = free_raw & (nb_free_raw >= 2)

        # 4. Gentle unknown hole filling inside connected free floor (never overwrites walls)
        for _ in range(self.free_fill_iters):
            unknown = (~free_clean) & (~occ_clean)
            nb_free = _neighbor_sum_3x3(free_clean)
            fill = unknown & (nb_free >= 4)
            if not np.any(fill):
                break
            free_clean = free_clean | fill

        grid = np.full(occ_clean.shape, -1, dtype=np.int8)
        grid[free_clean] = 0
        grid[occ_clean] = 100

        crop_origin_x = self.origin_x + x0 * self.resolution
        crop_origin_y = self.origin_y + y0 * self.resolution
        return grid, crop_origin_x, crop_origin_y


# ---------------------------------------------------------------------------
# PointCloud2 fast NumPy parser
# ---------------------------------------------------------------------------

def extract_xyz_from_pointcloud2(
    msg: 'PointCloud2',
) -> Optional[Tuple[np.ndarray, np.ndarray, np.ndarray]]:
    """Zero-copy extract FLOAT32 (x, y, z) arrays from a ROS 2 PointCloud2."""
    point_step = int(msg.point_step)
    if point_step < 12:
        return None

    float32_code = PointField.FLOAT32 if _ROS_AVAILABLE else 7
    offsets: Dict[str, int] = {}
    for field in msg.fields:
        if (
            field.name in ('x', 'y', 'z')
            and int(field.datatype) == float32_code
            and (int(field.offset) + 4) <= point_step
        ):
            offsets[field.name] = int(field.offset)

    if len(offsets) != 3:
        return None

    declared = int(msg.width) * int(msg.height)
    raw = memoryview(msg.data)
    available = len(raw) // point_step
    count = min(declared, available)
    if count <= 0:
        return None

    endian = '>' if msg.is_bigendian else '<'
    f4 = endian + 'f4'
    dtype = np.dtype(
        {
            'names': ['x', 'y', 'z'],
            'formats': [f4, f4, f4],
            'offsets': [offsets['x'], offsets['y'], offsets['z']],
            'itemsize': point_step,
        }
    )
    arr = np.frombuffer(raw, dtype=dtype, count=count)
    return arr['x'], arr['y'], arr['z']


# ---------------------------------------------------------------------------
# ROS 2 Node
# ---------------------------------------------------------------------------

if _ROS_AVAILABLE:

    class VoxelGridMapperNode(Node):
        """ROS 2 node accumulating /utlidar/cloud_deskewed into /map with XY alignment."""

        def __init__(self) -> None:
            super().__init__('voxel_grid_mapper')

            self.declare_parameter('cloud_topic', '/utlidar/cloud_deskewed')
            self.declare_parameter('pose_topic', '/utlidar/robot_pose')
            self.declare_parameter('map_topic', '/map')
            self.declare_parameter('map_frame', 'map')
            self.declare_parameter('odom_frame', 'odom')
            self.declare_parameter('publish_map_odom_tf', True)
            self.declare_parameter('tf_publish_rate_hz', 20.0)
            self.declare_parameter('tf_future_offset_sec', 0.10)

            self.declare_parameter('resolution', 0.05)
            self.declare_parameter('initial_size_m', 24.0)
            self.declare_parameter('expand_step_m', 12.0)
            self.declare_parameter('max_grid_cells', 4000)

            self.declare_parameter('obstacle_min_z', 0.18)
            self.declare_parameter('obstacle_max_z', 1.35)
            self.declare_parameter('ground_min_z', -0.25)
            self.declare_parameter('ground_max_z', 0.03)

            self.declare_parameter('min_range', 0.22)
            self.declare_parameter('max_occ_range', 8.0)
            self.declare_parameter('max_free_range', 10.0)
            self.declare_parameter('robot_clear_radius', 0.32)

            self.declare_parameter('log_odds_occ', 35)
            self.declare_parameter('log_odds_free', 8)
            self.declare_parameter('log_odds_min', -60)
            self.declare_parameter('log_odds_max', 120)
            self.declare_parameter('occ_threshold', 70)
            self.declare_parameter('strong_occ_threshold', 105)
            self.declare_parameter('free_threshold', -20)
            self.declare_parameter('min_occ_neighbors', 2)
            self.declare_parameter('close_wall_gaps', True)
            self.declare_parameter('free_fill_iters', 2)
            self.declare_parameter('track_robot_z', False)
            self.declare_parameter('lock_confirmed_walls', True)
            self.declare_parameter('free_erode_min_range', 0.85)

            self.declare_parameter('enable_xy_alignment', True)
            self.declare_parameter('normal_only_alignment', True)
            self.declare_parameter('max_xy_corr_m', 0.45)
            self.declare_parameter('enable_yaw_alignment', False)
            self.declare_parameter('max_yaw_corr_deg', 2.0)
            self.declare_parameter('match_search_cells', 8)
            self.declare_parameter('match_yaw_deg', 0.8)
            self.declare_parameter('match_yaw_step_deg', 0.4)
            self.declare_parameter('match_prior_weight', 0.018)
            self.declare_parameter('match_yaw_prior_weight', 0.25)
            self.declare_parameter('match_min_overlap', 0.25)
            self.declare_parameter('match_min_gain', 0.15)
            self.declare_parameter('match_max_step_cells', 2)

            self.declare_parameter('publish_rate_hz', 1.0)
            self.declare_parameter('stationary_max_frames', 12)
            self.declare_parameter('stationary_move_thresh_m', 0.05)
            self.declare_parameter('stationary_yaw_thresh_rad', 0.05)

            cloud_topic = (
                str(self.get_parameter('cloud_topic').value).strip()
                or '/utlidar/cloud_deskewed'
            )
            pose_topic = (
                str(self.get_parameter('pose_topic').value).strip()
                or '/utlidar/robot_pose'
            )
            map_topic = str(self.get_parameter('map_topic').value).strip() or '/map'
            self.map_frame = str(self.get_parameter('map_frame').value).strip() or 'map'
            self.odom_frame = str(self.get_parameter('odom_frame').value).strip() or 'odom'
            self.publish_tf = bool(self.get_parameter('publish_map_odom_tf').value)
            self.tf_future_offset = max(
                0.0, float(self.get_parameter('tf_future_offset_sec').value)
            )

            self.stationary_max_frames = max(
                1, int(self.get_parameter('stationary_max_frames').value)
            )
            self.stationary_move_thresh = float(
                self.get_parameter('stationary_move_thresh_m').value
            )
            self.stationary_yaw_thresh = float(
                self.get_parameter('stationary_yaw_thresh_rad').value
            )

            self.acc = VoxelGrid2DAccumulator(
                resolution=float(self.get_parameter('resolution').value),
                initial_size_m=float(self.get_parameter('initial_size_m').value),
                expand_step_m=float(self.get_parameter('expand_step_m').value),
                max_grid_cells=int(self.get_parameter('max_grid_cells').value),
                obstacle_min_z=float(self.get_parameter('obstacle_min_z').value),
                obstacle_max_z=float(self.get_parameter('obstacle_max_z').value),
                ground_min_z=float(self.get_parameter('ground_min_z').value),
                ground_max_z=float(self.get_parameter('ground_max_z').value),
                min_range=float(self.get_parameter('min_range').value),
                max_occ_range=float(self.get_parameter('max_occ_range').value),
                max_free_range=float(self.get_parameter('max_free_range').value),
                robot_clear_radius=float(self.get_parameter('robot_clear_radius').value),
                log_odds_occ=int(self.get_parameter('log_odds_occ').value),
                log_odds_free=int(self.get_parameter('log_odds_free').value),
                log_odds_min=int(self.get_parameter('log_odds_min').value),
                log_odds_max=int(self.get_parameter('log_odds_max').value),
                occ_threshold=int(self.get_parameter('occ_threshold').value),
                strong_occ_threshold=int(self.get_parameter('strong_occ_threshold').value),
                free_threshold=int(self.get_parameter('free_threshold').value),
                min_occ_neighbors=int(self.get_parameter('min_occ_neighbors').value),
                close_wall_gaps=bool(self.get_parameter('close_wall_gaps').value),
                free_fill_iters=int(self.get_parameter('free_fill_iters').value),
                track_robot_z=bool(self.get_parameter('track_robot_z').value),
                lock_confirmed_walls=bool(self.get_parameter('lock_confirmed_walls').value),
                free_erode_min_range=float(self.get_parameter('free_erode_min_range').value),
                enable_xy_alignment=bool(self.get_parameter('enable_xy_alignment').value),
                normal_only_alignment=bool(self.get_parameter('normal_only_alignment').value),
                max_xy_corr_m=float(self.get_parameter('max_xy_corr_m').value),
                enable_yaw_alignment=bool(self.get_parameter('enable_yaw_alignment').value),
                max_yaw_corr_deg=float(self.get_parameter('max_yaw_corr_deg').value),
                match_search_cells=int(self.get_parameter('match_search_cells').value),
                match_yaw_deg=float(self.get_parameter('match_yaw_deg').value),
                match_yaw_step_deg=float(self.get_parameter('match_yaw_step_deg').value),
                match_prior_weight=float(self.get_parameter('match_prior_weight').value),
                match_yaw_prior_weight=float(self.get_parameter('match_yaw_prior_weight').value),
                match_min_overlap=float(self.get_parameter('match_min_overlap').value),
                match_min_gain=float(self.get_parameter('match_min_gain').value),
                match_max_step_cells=int(self.get_parameter('match_max_step_cells').value),
            )

            self._lock = threading.Lock()
            self._has_pose: bool = False
            self._rx: float = 0.0
            self._ry: float = 0.0
            self._rz: float = 0.0
            self._ryaw: float = 0.0

            self._anchor_x: float = 0.0
            self._anchor_y: float = 0.0
            self._anchor_yaw: float = 0.0
            self._stationary_frames: int = 0
            self._pose_warn_mono: float = 0.0
            self._last_log_mono: float = 0.0

            # Dynamic map -> odom TF broadcaster
            self._tf_broadcaster = None
            if self.publish_tf and self.map_frame != self.odom_frame:
                self._tf_broadcaster = TransformBroadcaster(self)
                self._broadcast_map_odom_tf(0.0, 0.0)
                tf_hz = max(5.0, float(self.get_parameter('tf_publish_rate_hz').value))
                self.tf_timer = self.create_timer(1.0 / tf_hz, self._on_tf_timer)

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

            self.map_pub = self.create_publisher(OccupancyGrid, map_topic, map_qos)
            self.pose_sub = self.create_subscription(
                PoseStamped, pose_topic, self._on_pose, 10
            )
            self.cloud_sub = self.create_subscription(
                PointCloud2, cloud_topic, self._on_cloud, sensor_qos
            )

            pub_hz = max(0.2, float(self.get_parameter('publish_rate_hz').value))
            self.publish_timer = self.create_timer(1.0 / pub_hz, self._on_publish_timer)

            self.get_logger().info(
                'voxel_grid_mapper v2.2 ready: cloud=%s pose=%s -> %s '
                '(res=%.2fm, occ_z=[%.2f,%.2f], ground_z=[%.2f,%.2f], '
                'xy_align=%s, normal_proj=%s, yaw_align=%s, max_xy=%.2fm)'
                % (
                    cloud_topic,
                    pose_topic,
                    map_topic,
                    self.acc.resolution,
                    self.acc.obstacle_min_z,
                    self.acc.obstacle_max_z,
                    self.acc.ground_min_z,
                    self.acc.ground_max_z,
                    self.acc.enable_xy_alignment,
                    self.acc.normal_only_alignment,
                    self.acc.enable_yaw_alignment,
                    self.acc.max_xy_corr_m,
                )
            )

        def _broadcast_map_odom_tf(self, cx: float, cy: float, ctheta: float = 0.0) -> None:
            if self._tf_broadcaster is None:
                return
            now = self.get_clock().now()
            if self.tf_future_offset > 0.0:
                stamp = (now + Duration(seconds=self.tf_future_offset)).to_msg()
            else:
                stamp = now.to_msg()
            tf_msg = TransformStamped()
            tf_msg.header.stamp = stamp
            tf_msg.header.frame_id = self.map_frame
            tf_msg.child_frame_id = self.odom_frame
            tf_msg.transform.translation.x = float(cx)
            tf_msg.transform.translation.y = float(cy)
            tf_msg.transform.translation.z = 0.0
            tf_msg.transform.rotation.z = math.sin(0.5 * float(ctheta))
            tf_msg.transform.rotation.w = math.cos(0.5 * float(ctheta))
            self._tf_broadcaster.sendTransform(tf_msg)

        def _on_tf_timer(self) -> None:
            with self._lock:
                cx = self.acc.corr_x
                cy = self.acc.corr_y
                ctheta = self.acc.corr_theta
            self._broadcast_map_odom_tf(cx, cy, ctheta)

        def _on_pose(self, msg: PoseStamped) -> None:
            p = msg.pose.position
            q = msg.pose.orientation
            siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
            cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
            yaw = math.atan2(siny_cosp, cosy_cosp)

            with self._lock:
                self._rx = float(p.x)
                self._ry = float(p.y)
                self._rz = float(p.z)
                self._ryaw = float(yaw)
                if not self._has_pose:
                    self._has_pose = True
                    self._anchor_x = self._rx
                    self._anchor_y = self._ry
                    self._anchor_yaw = self._ryaw
                    self._stationary_frames = 0

        def _on_cloud(self, msg: PointCloud2) -> None:
            with self._lock:
                if not self._has_pose:
                    now_m = time.monotonic()
                    if now_m - self._pose_warn_mono > 3.0:
                        self._pose_warn_mono = now_m
                        self.get_logger().warn(
                            'Waiting for /utlidar/robot_pose before integrating clouds...'
                        )
                    return

                rx, ry, rz, ryaw = self._rx, self._ry, self._rz, self._ryaw
                moved = math.hypot(rx - self._anchor_x, ry - self._anchor_y)
                dyaw = abs(
                    math.atan2(
                        math.sin(ryaw - self._anchor_yaw),
                        math.cos(ryaw - self._anchor_yaw),
                    )
                )
                is_moving = (
                    moved >= self.stationary_move_thresh
                    or dyaw >= self.stationary_yaw_thresh
                )
                if is_moving:
                    self._anchor_x = rx
                    self._anchor_y = ry
                    self._anchor_yaw = ryaw
                    self._stationary_frames = 0
                else:
                    if self._stationary_frames >= self.stationary_max_frames:
                        return
                    self._stationary_frames += 1

            xyz = extract_xyz_from_pointcloud2(msg)
            if xyz is None:
                return
            x, y, z = xyz

            with self._lock:
                prev_cx, prev_cy, prev_ct = (
                    self.acc.corr_x,
                    self.acc.corr_y,
                    self.acc.corr_theta,
                )
                self.acc.integrate_points(
                    x, y, z, rx, ry, rz, allow_alignment=True
                )
                new_cx, new_cy, new_ct = (
                    self.acc.corr_x,
                    self.acc.corr_y,
                    self.acc.corr_theta,
                )

            if new_cx != prev_cx or new_cy != prev_cy or new_ct != prev_ct:
                self._broadcast_map_odom_tf(new_cx, new_cy, new_ct)

        def _on_publish_timer(self) -> None:
            t0 = time.monotonic()
            with self._lock:
                if not self.acc.dirty:
                    return
                built = self.acc.build_occupancy_grid()
                self.acc.dirty = False
                frames = self.acc.frame_count
                cx, cy, ct = self.acc.corr_x, self.acc.corr_y, self.acc.corr_theta
                align_n = self.acc.align_updates

            if built is None:
                return

            grid, ox, oy = built
            height, width = grid.shape
            now_msg = self.get_clock().now().to_msg()

            msg = OccupancyGrid()
            msg.header.stamp = now_msg
            msg.header.frame_id = self.map_frame
            msg.info.map_load_time = now_msg
            msg.info.resolution = float(self.acc.resolution)
            msg.info.width = int(width)
            msg.info.height = int(height)
            msg.info.origin.position.x = float(ox)
            msg.info.origin.position.y = float(oy)
            msg.info.origin.position.z = 0.0
            msg.info.origin.orientation.w = 1.0

            try:
                buf = array('b')
                buf.frombytes(grid.tobytes())
                msg.data = buf
            except Exception:
                msg.data = grid.ravel().tolist()

            self.map_pub.publish(msg)

            elapsed_ms = (time.monotonic() - t0) * 1000.0
            now_m = time.monotonic()
            if now_m - self._last_log_mono >= 10.0:
                self._last_log_mono = now_m
                free_m2 = float(np.count_nonzero(grid == 0)) * (self.acc.resolution ** 2)
                occ_cells = int(np.count_nonzero(grid == 100))
                self.get_logger().info(
                    'Published /map %dx%d (free=%.1f m^2, occ=%d cells, frames=%d, '
                    'lio_corr=(%.2f,%.2f,%.1fdeg) [%d], build=%.1f ms)'
                    % (
                        width,
                        height,
                        free_m2,
                        occ_cells,
                        frames,
                        cx,
                        cy,
                        math.degrees(ct),
                        align_n,
                        elapsed_ms,
                    )
                )


def main(args=None) -> None:
    if not _ROS_AVAILABLE:
        raise RuntimeError('ROS 2 Python dependencies (rclpy) are not installed.')
    rclpy.init(args=args)
    node = VoxelGridMapperNode()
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
