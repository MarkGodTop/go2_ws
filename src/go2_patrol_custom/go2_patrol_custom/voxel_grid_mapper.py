#!/usr/bin/env python3
"""3D LiDAR Keyframe Submap + SE(2) Pose-Graph Loop-Closure Mapper for Unitree Go2 EDU.

Consumes Unitree 4D LiDAR L2 deskewed 3D point clouds (/utlidar/cloud_deskewed)
and 6-DOF LIO poses (/utlidar/robot_pose) directly in the gravity-aligned odom
frame, producing a clean, closed-loop 2D /map (nav_msgs/OccupancyGrid) and
smooth map -> odom TF for Nav2 and Web click-to-map.

Architecture (v3.1):
1. 3D Z-Slice Filtering: separates vertical obstacle structures [0.18, 1.35] m
   from true ground hits [-0.25, 0.03] m with a 15 cm baseboard deadband and
   rear-occlusion wall locking (prevents wall erasure when turning near walls).
2. Dense Multi-Frame Keyframe Accumulation (lossless rebuild after loop closure):
   accumulates ALL non-repetitive L2 scans (~15-25 frames) between consecutive
   keyframes (~0.50 m / 15 deg) with per-cell log-odds weights in the keyframe's
   body frame so global grid replay preserves 100% of mapped walls & free floor.
3. Local Sliding-Window Submap Frontend (zero wall smearing & zero corridor slide):
   matches each incoming scan in full SE(2) (XY + fine yaw) against a dense
   Gaussian likelihood field built from the most recent ~24 multi-frame keyframes,
   with unseen-neutral scoring and 2D linear wall-normal PCA observability.
4. Non-Blocking Async SE(2) Pose-Graph Loop-Closure Backend:
   runs 2-stage coarse-to-fine pyramid submap registration (+-3.0 m, +-22 deg),
   motion-weighted SE(2) Gauss-Newton optimization, and global grid rebuild in a
   background worker thread outside the main lock so map -> odom TF never stalls.
"""

from __future__ import annotations

from array import array
from dataclasses import dataclass
import math
import threading
import time
from typing import Dict, List, Optional, Tuple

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


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _neighbor_sum_3x3(mask: np.ndarray) -> np.ndarray:
    """Count 8-connected True neighbors for every cell in a 2D boolean array."""
    p = np.pad(mask.astype(np.uint8), 1, mode='constant', constant_values=0)
    return (
        p[:-2, :-2]
        + p[:-2, 1:-1]
        + p[:-2, 2:]
        + p[1:-1, :-2]
        + p[1:-1, 2:]
        + p[2:, :-2]
        + p[2:, 1:-1]
        + p[2:, 2:]
    )


def _dilate_3x3_bool(mask: np.ndarray) -> np.ndarray:
    """Single-step 8-connected binary dilation."""
    return mask | (_neighbor_sum_3x3(mask) > 0)


def _opposite_pair_bridge(mask: np.ndarray) -> np.ndarray:
    """Bridge 1-cell hairline gaps inside continuous walls."""
    p = np.pad(mask, 1, mode='constant', constant_values=False)
    horiz = p[1:-1, :-2] & p[1:-1, 2:]
    vert = p[:-2, 1:-1] & p[2:, 1:-1]
    diag1 = p[:-2, :-2] & p[2:, 2:]
    diag2 = p[:-2, 2:] & p[2:, :-2]
    return horiz | vert | diag1 | diag2


def build_wall_gaussian_field(
    walls: np.ndarray,
    seen: Optional[np.ndarray],
    resolution: float,
    sigma_m: float = 0.08,
    max_dist_m: float = 0.40,
    unseen_score: float = 22.0,
) -> np.ndarray:
    """Build a 0..100 float32 Gaussian wall field with neutral score on unseen cells."""
    if not np.any(walls):
        base = float(unseen_score) if seen is None else 0.0
        return np.full(walls.shape, base, dtype=np.float32)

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

    inv_two_sig2 = 0.5 / max(sigma_m * sigma_m, 1e-5)
    field = (100.0 * np.exp(-inv_two_sig2 * (dist * dist))).astype(np.float32)
    field[dist >= max_dist_m - 1e-5] = 0.0
    if seen is not None and unseen_score > 0.0:
        unseen_far = (seen == 0) & (field < unseen_score)
        field[unseen_far] = float(unseen_score)
    return field


def analyze_wall_observability(
    wx: np.ndarray, wy: np.ndarray
) -> Tuple[int, float, float, float]:
    """Perform 0.45 m local linear PCA on matched wall points.

    Returns (n_linear_pts, mu1, mu2, major_normal_angle_rad).
    Filters out round clutter/pillars so only true linear walls contribute.
    """
    n = int(wx.size)
    if n < 12:
        return 0, 0.0, 0.0, 0.0
    if n > 300:
        step = max(1, n // 300)
        wx = wx[::step][:300]
        wy = wy[::step][:300]

    dx_mat = wx[:, None] - wx[None, :]
    dy_mat = wy[:, None] - wy[None, :]
    nb = (dx_mat * dx_mat + dy_mat * dy_mat) <= (0.50 * 0.50)
    counts = np.sum(nb, axis=1)
    valid_patch = counts >= 3
    if int(np.count_nonzero(valid_patch)) < 6:
        return 0, 0.0, 0.0, 0.0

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

    # Realistic 3D LiDAR walls can be 10-20 cm thick; 2.5:1 eigenvalue ratio cleanly
    # separates continuous walls from isotropic clutter blobs without rejecting thick walls.
    linear = (lam1 >= 0.0020) & (lam1 >= 2.5 * np.maximum(lam2, 1e-6))
    n_lin = int(np.count_nonzero(linear))
    if n_lin < 6:
        return n_lin, 0.0, 0.0, 0.0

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
    alpha1 = 0.5 * math.atan2(2.0 * hxy, h_diff)
    return n_lin, mu1, mu2, alpha1


@dataclass
class Keyframe2D:
    x: float
    y: float
    yaw: float
    cum_dist: float
    occ_bx: np.ndarray
    occ_by: np.ndarray
    occ_w: np.ndarray
    free_bx: np.ndarray
    free_by: np.ndarray
    free_w: np.ndarray
    n_frames: int = 1


def _se2_relative(
    xa: float, ya: float, ta: float, xb: float, yb: float, tb: float
) -> Tuple[float, float, float]:
    ca, sa = math.cos(ta), math.sin(ta)
    dx, dy = xb - xa, yb - ya
    return ca * dx + sa * dy, -sa * dx + ca * dy, wrap_angle(tb - ta)


def optimize_pose_graph_se2(
    poses: np.ndarray,
    odom_edges: List[Tuple[int, int, float, float, float]],
    loop_edges: List[Tuple[int, int, float, float, float]],
    iterations: int = 5,
) -> Optional[np.ndarray]:
    """Motion-covariance-weighted SE(2) Gauss-Newton pose graph optimizer (pure NumPy)."""
    k_cnt = int(poses.shape[0])
    if k_cnt < 2 or not loop_edges:
        return poses.copy()

    x = poses.astype(np.float64).copy()
    dim = 3 * k_cnt

    # Pre-build edge list with motion-proportional stiffness so straight hallways
    # stay rigid while corner turns smoothly absorb quadruped angular slip.
    weighted_edges: List[Tuple[int, int, float, float, float, float, float]] = []
    for a, b, mx, my, mt in odom_edges:
        d_step = math.hypot(mx, my)
        a_step = abs(mt)
        w_xy = 1.0 / (0.001 + 0.025 * d_step * d_step)
        w_th = 1.0 / (0.0002 + 0.08 * a_step * a_step)
        weighted_edges.append((a, b, mx, my, mt, w_xy, w_th))
    for a, b, mx, my, mt in loop_edges:
        weighted_edges.append((a, b, mx, my, mt, 2500.0, 10000.0))

    for _ in range(max(1, int(iterations))):
        h_mat = np.eye(dim, dtype=np.float64) * 1e-3
        g_vec = np.zeros(dim, dtype=np.float64)
        # Anchor keyframe 0
        h_mat[0, 0] += 1e6
        h_mat[1, 1] += 1e6
        h_mat[2, 2] += 1e6

        for a, b, mx, my, mt, w_xy, w_th in weighted_edges:
            xa, ya, ta = x[a, 0], x[a, 1], x[a, 2]
            xb, yb, tb = x[b, 0], x[b, 1], x[b, 2]
            ca, sa = math.cos(ta), math.sin(ta)
            dx, dy = xb - xa, yb - ya
            zx = ca * dx + sa * dy
            zy = -sa * dx + ca * dy
            zt = wrap_angle(tb - ta)

            rx = zx - mx
            ry = zy - my
            rt = wrap_angle(zt - mt)

            j_a = np.array(
                [[-ca, -sa, zy], [sa, -ca, -zx], [0.0, 0.0, -1.0]], dtype=np.float64
            )
            j_b = np.array(
                [[ca, sa, 0.0], [-sa, ca, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64
            )
            w_diag = np.array([w_xy, w_xy, w_th], dtype=np.float64)
            r_vec = np.array([rx, ry, rt], dtype=np.float64)

            ja_w = j_a.T * w_diag
            jb_w = j_b.T * w_diag

            ia, ib = 3 * a, 3 * b
            g_vec[ia : ia + 3] += ja_w @ r_vec
            g_vec[ib : ib + 3] += jb_w @ r_vec

            h_mat[ia : ia + 3, ia : ia + 3] += ja_w @ j_a
            h_mat[ia : ia + 3, ib : ib + 3] += ja_w @ j_b
            h_mat[ib : ib + 3, ia : ia + 3] += jb_w @ j_a
            h_mat[ib : ib + 3, ib : ib + 3] += jb_w @ j_b

        try:
            delta = np.linalg.solve(h_mat, -g_vec)
        except np.linalg.LinAlgError:
            return None
        if not np.all(np.isfinite(delta)):
            return None

        x[:, 0] += delta[0::3]
        x[:, 1] += delta[1::3]
        x[:, 2] = np.arctan2(
            np.sin(x[:, 2] + delta[2::3]), np.cos(x[:, 2] + delta[2::3])
        )
        if float(np.max(np.abs(delta))) < 1e-4:
            break

    return x


class VoxelGrid2DAccumulator:
    """Keyframe Submap + SE(2) Pose-Graph Loop-Closure 2D Occupancy Mapper."""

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
        strong_occ_threshold: int = 115,
        free_threshold: int = -20,
        min_occ_neighbors: int = 2,
        close_wall_gaps: bool = True,
        free_fill_iters: int = 2,
        crop_padding_cells: int = 60,
        track_robot_z: bool = False,
        lock_confirmed_walls: bool = True,
        free_erode_min_range: float = 0.85,
        enable_xy_alignment: bool = True,
        normal_only_alignment: bool = True,
        enable_loop_closure: bool = True,
        keyframe_dist_m: float = 0.50,
        keyframe_yaw_deg: float = 15.0,
        local_submap_keyframes: int = 24,
        max_keyframes: int = 800,
        loop_min_travel_m: float = 12.0,
        loop_trigger_radius_m: float = 6.0,
        loop_coarse_xy_m: float = 3.00,
        loop_coarse_yaw_deg: float = 22.0,
        loop_min_score: float = 45.0,
        # Kept for backward parameter compatibility
        max_xy_corr_m: float = 50.0,
        enable_yaw_alignment: bool = True,
        max_yaw_corr_deg: float = 180.0,
        match_search_cells: int = 5,
        match_yaw_deg: float = 1.5,
        match_yaw_step_deg: float = 0.5,
        match_prior_weight: float = 80.0,
        match_yaw_prior_weight: float = 1.0,
        match_min_overlap: float = 0.25,
        match_min_gain: float = 1.0,
        match_max_step_cells: int = 2,
        match_min_map_cells: int = 35,
        match_min_scan_cells: int = 16,
        match_min_yaw_scan_cells: int = 22,
        match_max_scan_points: int = 360,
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
        self.crop_padding_cells = max(10, int(crop_padding_cells))
        self.track_robot_z = bool(track_robot_z)
        self.lock_confirmed_walls = bool(lock_confirmed_walls)
        self.free_erode_min_range_sq = max(0.0, float(free_erode_min_range)) ** 2

        # Local-submap frontend & Pose-graph loop-closure backend config
        self.enable_xy_alignment = bool(enable_xy_alignment)
        self.normal_only_alignment = bool(normal_only_alignment)
        self.enable_yaw_alignment = bool(enable_yaw_alignment)
        self.enable_loop_closure = bool(enable_loop_closure)

        self.keyframe_dist_m = max(0.15, float(keyframe_dist_m))
        self.keyframe_yaw_rad = math.radians(max(3.0, float(keyframe_yaw_deg)))
        self.local_submap_keyframes = max(10, int(local_submap_keyframes))
        self.max_keyframes = max(100, int(max_keyframes))
        self.loop_min_travel_m = max(5.0, float(loop_min_travel_m))
        self.loop_trigger_radius_m = max(1.5, float(loop_trigger_radius_m))
        self.loop_coarse_xy_m = max(1.0, float(loop_coarse_xy_m))
        self.loop_coarse_yaw_deg = max(6.0, float(loop_coarse_yaw_deg))
        self.loop_min_score = float(loop_min_score)

        self.match_search_cells = max(2, min(10, int(match_search_cells)))
        self.match_min_map_cells = max(15, int(match_min_map_cells))
        self.match_min_scan_cells = max(10, int(match_min_scan_cells))
        self.match_min_yaw_scan_cells = max(16, int(match_min_yaw_scan_cells))
        self.match_max_scan_points = max(100, int(match_max_scan_points))

        yaw_step = max(0.25, float(match_yaw_step_deg))
        n_yaw = max(1, int(round(max(0.5, float(match_yaw_deg)) / yaw_step)))
        self._yaw_cands_deg = np.arange(-n_yaw, n_yaw + 1, dtype=np.float64) * yaw_step
        self._yaw_cands_rad = np.deg2rad(self._yaw_cands_deg)

        r = self.match_search_cells
        sy_g, sx_g = np.mgrid[-r : r + 1, -r : r + 1]
        self._shifts_x = sx_g.ravel().astype(np.int32)[:, None]
        self._shifts_y = sy_g.ravel().astype(np.int32)[:, None]
        self._shifts_dx_m = self._shifts_x[:, 0].astype(np.float32) * self.resolution
        self._shifts_dy_m = self._shifts_y[:, 0].astype(np.float32) * self.resolution
        self._shifts_m_sq = self._shifts_dx_m ** 2 + self._shifts_dy_m ** 2
        self._zero_shift_idx = int(
            np.nonzero((self._shifts_x[:, 0] == 0) & (self._shifts_y[:, 0] == 0))[0][0]
        )

        # Dynamic map -> odom SE(2) transform: p_map = R(corr_theta) * p_odom + (corr_x, corr_y)
        self.corr_x: float = 0.0
        self.corr_y: float = 0.0
        self.corr_theta: float = 0.0
        self.align_updates: int = 0
        self.loop_closures: int = 0
        self.last_loop_info: str = ''
        self.last_loop_diag: str = ''

        # Global grid state
        self.initialized: bool = False
        self.origin_x: float = 0.0
        self.origin_y: float = 0.0
        self.width: int = 0
        self.height: int = 0
        self.log_odds: Optional[np.ndarray] = None
        self.seen: Optional[np.ndarray] = None

        # Active local submap Gaussian field (built ONLY from recent keyframes!)
        self._local_field: Optional[np.ndarray] = None
        self._local_origin_x: float = 0.0
        self._local_origin_y: float = 0.0
        self._local_w: int = 0
        self._local_h: int = 0
        self._local_wall_count: int = 0

        # Keyframe pose graph
        self.keyframes: List[Keyframe2D] = []
        self.odom_edges: List[Tuple[int, int, float, float, float]] = []
        self.loop_edges: List[Tuple[int, int, float, float, float]] = []
        self._last_loop_kf: int = -100
        self._last_loop_attempt_kf: int = -100
        self._pending_loop_kf_idx: int = -1

        # Dense multi-frame local accumulator for the currently open active keyframe
        max_act_r = (
            max(float(max_occ_range), float(max_free_range))
            + self.keyframe_dist_m
            + 1.5
        )
        self._act_half: int = int(math.ceil(max_act_r * self.inv_res))
        act_dim = 2 * self._act_half + 1
        self._act_occ: np.ndarray = np.zeros((act_dim, act_dim), dtype=np.int16)
        self._act_free: np.ndarray = np.zeros((act_dim, act_dim), dtype=np.int16)
        self._act_frames: int = 0

        self.z_ref: Optional[float] = None
        self.frame_count: int = 0
        self.dirty: bool = False

        # Precompute robot footprint clearing disk offsets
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

    # ------------------------------------------------------------------
    # Coordinate helpers
    # ------------------------------------------------------------------
    def odom_to_map_pose(
        self, rx_o: float, ry_o: float, ryaw_o: float
    ) -> Tuple[float, float, float]:
        c = math.cos(self.corr_theta)
        s = math.sin(self.corr_theta)
        mx = rx_o * c - ry_o * s + self.corr_x
        my = rx_o * s + ry_o * c + self.corr_y
        myaw = wrap_angle(ryaw_o + self.corr_theta)
        return mx, my, myaw

    def set_map_pose_for_odom(
        self,
        mx: float,
        my: float,
        myaw: float,
        rx_o: float,
        ry_o: float,
        ryaw_o: float,
    ) -> None:
        self.corr_theta = wrap_angle(myaw - ryaw_o)
        c = math.cos(self.corr_theta)
        s = math.sin(self.corr_theta)
        self.corr_x = mx - (rx_o * c - ry_o * s)
        self.corr_y = my - (rx_o * s + ry_o * c)

    @staticmethod
    def _body_to_world(
        bx: np.ndarray, by: np.ndarray, rx: float, ry: float, ryaw: float
    ) -> Tuple[np.ndarray, np.ndarray]:
        c = float(math.cos(ryaw))
        s = float(math.sin(ryaw))
        return rx + bx * c - by * s, ry + bx * s + by * c

    def _downsample_body_points(
        self, dx_o: np.ndarray, dy_o: np.ndarray, ryaw_o: float, cell_m: float
    ) -> Tuple[np.ndarray, np.ndarray]:
        if dx_o.size == 0:
            empty = np.empty(0, dtype=np.float32)
            return empty, empty
        c = float(math.cos(ryaw_o))
        s = float(math.sin(ryaw_o))
        bx = (dx_o * c + dy_o * s).astype(np.float32)
        by = (-dx_o * s + dy_o * c).astype(np.float32)
        inv_c = 1.0 / cell_m
        ix = np.floor(bx * inv_c).astype(np.int64)
        iy = np.floor(by * inv_c).astype(np.int64)
        keys = (ix + 100000) * 200001 + (iy + 100000)
        _, first_idx = np.unique(keys, return_index=True)
        return bx[first_idx], by[first_idx]

    # ------------------------------------------------------------------
    # Grid management & rasterization
    # ------------------------------------------------------------------
    def _init_grid(self, center_x: float, center_y: float) -> None:
        half_m = 0.5 * self.initial_cells * self.resolution
        self.origin_x = math.floor((center_x - half_m) * self.inv_res) * self.resolution
        self.origin_y = math.floor((center_y - half_m) * self.inv_res) * self.resolution
        self.width = self.initial_cells
        self.height = self.initial_cells
        self.log_odds = np.zeros((self.height, self.width), dtype=np.int16)
        self.seen = np.zeros((self.height, self.width), dtype=np.uint8)
        self.initialized = True

    def _ensure_bounds(self, min_x: float, max_x: float, min_y: float, max_y: float) -> None:
        if not self.initialized:
            self._init_grid(0.5 * (min_x + max_x), 0.5 * (min_y + max_y))

        margin_cells = 16
        gx_min = int(math.floor((min_x - self.origin_x) * self.inv_res))
        gx_max = int(math.floor((max_x - self.origin_x) * self.inv_res))
        gy_min = int(math.floor((min_y - self.origin_y) * self.inv_res))
        gy_max = int(math.floor((max_y - self.origin_y) * self.inv_res))

        pad_left = (
            int(math.ceil((margin_cells - gx_min) / self.expand_cells)) * self.expand_cells
            if gx_min < margin_cells
            else 0
        )
        pad_right = (
            int(math.ceil((gx_max - (self.width - margin_cells) + 1) / self.expand_cells))
            * self.expand_cells
            if gx_max >= self.width - margin_cells
            else 0
        )
        pad_bottom = (
            int(math.ceil((margin_cells - gy_min) / self.expand_cells)) * self.expand_cells
            if gy_min < margin_cells
            else 0
        )
        pad_top = (
            int(math.ceil((gy_max - (self.height - margin_cells) + 1) / self.expand_cells))
            * self.expand_cells
            if gy_max >= self.height - margin_cells
            else 0
        )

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

    def _stamp_footprint_on_arrays(
        self,
        lo: np.ndarray,
        seen: np.ndarray,
        origin_x: float,
        origin_y: float,
        rx_map: float,
        ry_map: float,
    ) -> None:
        h, w = lo.shape
        cx = int(math.floor((rx_map - origin_x) * self.inv_res))
        cy = int(math.floor((ry_map - origin_y) * self.inv_res))

        gx = cx + self._disk_dx
        gy = cy + self._disk_dy
        valid = (gx >= 0) & (gx < w) & (gy >= 0) & (gy < h)
        gx, gy = gx[valid], gy[valid]
        if gx.size > 0:
            non_occ = lo[gy, gx] <= 0
            if np.any(non_occ):
                fgx, fgy = gx[non_occ], gy[non_occ]
                seen[fgy, fgx] = 1
                lo[fgy, fgx] = np.minimum(lo[fgy, fgx], np.int16(self.free_threshold))

        cgx = cx + self._core_dx
        cgy = cy + self._core_dy
        cvalid = (cgx >= 0) & (cgx < w) & (cgy >= 0) & (cgy < h)
        cgx, cgy = cgx[cvalid], cgy[cvalid]
        if cgx.size > 0:
            if self.lock_confirmed_walls:
                unlocked = lo[cgy, cgx] < self.strong_occ_threshold
                cgx, cgy = cgx[unlocked], cgy[unlocked]
            if cgx.size > 0:
                seen[cgy, cgx] = 1
                lo[cgy, cgx] = self.log_odds_min

    def mark_robot_footprint(self, rx_map: float, ry_map: float) -> None:
        r = self.robot_clear_radius
        self._ensure_bounds(rx_map - r, rx_map + r, ry_map - r, ry_map + r)
        self._stamp_footprint_on_arrays(
            self.log_odds, self.seen, self.origin_x, self.origin_y, rx_map, ry_map
        )
        self.dirty = True

    def _accumulate_frame_into_active_buffer(
        self,
        kf: Keyframe2D,
        ox_map: np.ndarray,
        oy_map: np.ndarray,
        fx_map: np.ndarray,
        fy_map: np.ndarray,
    ) -> None:
        """Accumulate one aligned map-frame scan into the active keyframe's dense body grid."""
        c = float(math.cos(kf.yaw))
        s = float(math.sin(kf.yaw))
        dim = self._act_occ.shape[0]
        half = self._act_half
        occ_flat_set = np.empty(0, dtype=np.int64)

        if ox_map.size > 0:
            dx = ox_map - kf.x
            dy = oy_map - kf.y
            bx = dx * c + dy * s
            by = -dx * s + dy * c
            gx = np.floor(bx * self.inv_res).astype(np.int64) + half
            gy = np.floor(by * self.inv_res).astype(np.int64) + half
            inb = (gx >= 0) & (gx < dim) & (gy >= 0) & (gy < dim)
            if np.any(inb):
                occ_flat_set = np.unique(gy[inb] * dim + gx[inb])
                occ_flat = self._act_occ.ravel()
                occ_flat[occ_flat_set] = np.minimum(
                    occ_flat[occ_flat_set].astype(np.int32) + self.log_odds_occ,
                    self.log_odds_max,
                ).astype(np.int16)

        if fx_map.size > 0:
            dx = fx_map - kf.x
            dy = fy_map - kf.y
            bx = dx * c + dy * s
            by = -dx * s + dy * c
            gx = np.floor(bx * self.inv_res).astype(np.int64) + half
            gy = np.floor(by * self.inv_res).astype(np.int64) + half
            inb = (gx >= 0) & (gx < dim) & (gy >= 0) & (gy < dim)
            if np.any(inb):
                free_flat_set = np.unique(gy[inb] * dim + gx[inb])
                if occ_flat_set.size > 0:
                    free_flat_set = free_flat_set[
                        np.isin(
                            free_flat_set, occ_flat_set, assume_unique=True, invert=True
                        )
                    ]
                if free_flat_set.size > 0:
                    free_flat = self._act_free.ravel()
                    free_cap = abs(self.log_odds_min)
                    free_flat[free_flat_set] = np.minimum(
                        free_flat[free_flat_set].astype(np.int32) + self.log_odds_free,
                        free_cap,
                    ).astype(np.int16)

        self._act_frames += 1

    def _flush_active_buffer_to_kf(self, kf: Keyframe2D) -> None:
        """Extract dense weighted obstacle & ground cells from the active buffer into kf."""
        half = self._act_half
        occ_arr = self._act_occ
        free_arr = self._act_free

        # Preserve all confirmed walls (>= occ_threshold) and uncontradicted distant
        # single-hit walls; suppress only unconfirmed 1-hit ghosts overridden by ground.
        occ_keep = (occ_arr >= self.occ_threshold) | (
            (occ_arr > 0) & (free_arr < occ_arr)
        )
        free_keep = (free_arr > 0) & (~occ_keep)

        oy, ox = np.nonzero(occ_keep)
        if ox.size > 0:
            kf.occ_bx = ((ox - half).astype(np.float32) + 0.5) * self.resolution
            kf.occ_by = ((oy - half).astype(np.float32) + 0.5) * self.resolution
            kf.occ_w = occ_arr[oy, ox].copy()
        else:
            kf.occ_bx = np.empty(0, dtype=np.float32)
            kf.occ_by = np.empty(0, dtype=np.float32)
            kf.occ_w = np.empty(0, dtype=np.int16)

        fy, fx = np.nonzero(free_keep)
        if fx.size > 0:
            kf.free_bx = ((fx - half).astype(np.float32) + 0.5) * self.resolution
            kf.free_by = ((fy - half).astype(np.float32) + 0.5) * self.resolution
            kf.free_w = free_arr[fy, fx].copy()
        else:
            kf.free_bx = np.empty(0, dtype=np.float32)
            kf.free_by = np.empty(0, dtype=np.float32)
            kf.free_w = np.empty(0, dtype=np.int16)

        kf.n_frames = max(1, int(self._act_frames))

    def _rasterize_world_scan_into_arrays(
        self,
        lo: np.ndarray,
        seen: np.ndarray,
        origin_x: float,
        origin_y: float,
        rx_map: float,
        ry_map: float,
        ox_map: np.ndarray,
        oy_map: np.ndarray,
        fx_map: np.ndarray,
        fy_map: np.ndarray,
        l_occ: int,
        l_free: int,
        occ_w: Optional[np.ndarray] = None,
        free_w: Optional[np.ndarray] = None,
    ) -> Tuple[int, int]:
        h, w = lo.shape
        lo_flat = lo.ravel()
        seen_flat = seen.ravel()
        occ_count = 0
        free_count = 0
        uniq_occ = np.empty(0, dtype=np.int64)

        if ox_map.size > 0:
            gx = np.floor((ox_map - origin_x) * self.inv_res).astype(np.int64)
            gy = np.floor((oy_map - origin_y) * self.inv_res).astype(np.int64)
            inb = (gx >= 0) & (gx < w) & (gy >= 0) & (gy < h)
            if np.any(inb):
                flat_idx = gy[inb] * w + gx[inb]
                if occ_w is not None:
                    w_inb = occ_w[inb].astype(np.int32)
                    order = np.argsort(flat_idx)
                    s_idx = flat_idx[order]
                    s_w = w_inb[order]
                    change = np.empty(s_idx.size, dtype=bool)
                    change[0] = True
                    change[1:] = s_idx[1:] != s_idx[:-1]
                    starts = np.flatnonzero(change)
                    uniq_occ = s_idx[starts]
                    cell_occ_w = np.maximum.reduceat(s_w, starts)
                else:
                    uniq_occ = np.unique(flat_idx)
                    cell_occ_w = l_occ
                lo_flat[uniq_occ] = np.minimum(
                    lo_flat[uniq_occ].astype(np.int32) + cell_occ_w,
                    self.log_odds_max,
                ).astype(np.int16)
                seen_flat[uniq_occ] = 1
                occ_count = int(uniq_occ.size)

        if fx_map.size > 0:
            gx = np.floor((fx_map - origin_x) * self.inv_res).astype(np.int64)
            gy = np.floor((fy_map - origin_y) * self.inv_res).astype(np.int64)
            inb = (gx >= 0) & (gx < w) & (gy >= 0) & (gy < h)
            if np.any(inb):
                flat_idx = gy[inb] * w + gx[inb]
                if free_w is not None:
                    w_inb = free_w[inb].astype(np.int32)
                    order = np.argsort(flat_idx)
                    s_idx = flat_idx[order]
                    s_w = w_inb[order]
                    change = np.empty(s_idx.size, dtype=bool)
                    change[0] = True
                    change[1:] = s_idx[1:] != s_idx[:-1]
                    starts = np.flatnonzero(change)
                    uniq_free = s_idx[starts]
                    cell_free_w = np.maximum.reduceat(s_w, starts)
                else:
                    uniq_free = np.unique(flat_idx)
                    cell_free_w = None

                if uniq_occ.size > 0:
                    keep = np.isin(
                        uniq_free, uniq_occ, assume_unique=True, invert=True
                    )
                    uniq_free = uniq_free[keep]
                    if cell_free_w is not None:
                        cell_free_w = cell_free_w[keep]

                if uniq_free.size > 0:
                    cur_lo = lo_flat[uniq_free]
                    if self.lock_confirmed_walls:
                        unlocked = cur_lo < self.strong_occ_threshold
                        uniq_free = uniq_free[unlocked]
                        cur_lo = cur_lo[unlocked]
                        if cell_free_w is not None:
                            cell_free_w = cell_free_w[unlocked]
                    if uniq_free.size > 0 and self.free_erode_min_range_sq > 0.0:
                        ux = (
                            (uniq_free % w).astype(np.float32) * self.resolution
                            + origin_x
                            + 0.5 * self.resolution
                        )
                        uy = (
                            (uniq_free // w).astype(np.float32) * self.resolution
                            + origin_y
                            + 0.5 * self.resolution
                        )
                        cell_dsq = (ux - rx_map) ** 2 + (uy - ry_map) ** 2
                        can_upd = (cur_lo <= 0) | (
                            cell_dsq >= self.free_erode_min_range_sq
                        )
                        uniq_free = uniq_free[can_upd]
                        if cell_free_w is not None:
                            cell_free_w = cell_free_w[can_upd]

                if uniq_free.size > 0:
                    sub_w = cell_free_w if cell_free_w is not None else l_free
                    lo_flat[uniq_free] = np.maximum(
                        lo_flat[uniq_free].astype(np.int32) - sub_w,
                        self.log_odds_min,
                    ).astype(np.int16)
                    seen_flat[uniq_free] = 1
                    free_count = int(uniq_free.size)

        self._stamp_footprint_on_arrays(lo, seen, origin_x, origin_y, rx_map, ry_map)
        return occ_count, free_count

    def _build_submap_from_keyframes(
        self,
        kfs: List[Keyframe2D],
        pad_m: float = 1.5,
        poses_override: Optional[np.ndarray] = None,
    ) -> Optional[Tuple[np.ndarray, np.ndarray, np.ndarray, float, float]]:
        """Build (walls_bool, seen_u8, log_odds_i16, origin_x, origin_y) from keyframes."""
        if not kfs:
            return None

        world_scans = []
        if poses_override is not None:
            min_x = float(np.min(poses_override[:, 0])) - self.robot_clear_radius
            max_x = float(np.max(poses_override[:, 0])) + self.robot_clear_radius
            min_y = float(np.min(poses_override[:, 1])) - self.robot_clear_radius
            max_y = float(np.max(poses_override[:, 1])) + self.robot_clear_radius
        else:
            min_x = min(kf.x for kf in kfs) - self.robot_clear_radius
            max_x = max(kf.x for kf in kfs) + self.robot_clear_radius
            min_y = min(kf.y for kf in kfs) - self.robot_clear_radius
            max_y = max(kf.y for kf in kfs) + self.robot_clear_radius

        for idx, kf in enumerate(kfs):
            if poses_override is not None:
                kx = float(poses_override[idx, 0])
                ky = float(poses_override[idx, 1])
                kyaw = float(poses_override[idx, 2])
            else:
                kx, ky, kyaw = kf.x, kf.y, kf.yaw
            ox, oy = self._body_to_world(kf.occ_bx, kf.occ_by, kx, ky, kyaw)
            fx, fy = self._body_to_world(kf.free_bx, kf.free_by, kx, ky, kyaw)
            if ox.size > 0:
                min_x = min(min_x, float(ox.min()))
                max_x = max(max_x, float(ox.max()))
                min_y = min(min_y, float(oy.min()))
                max_y = max(max_y, float(oy.max()))
            if fx.size > 0:
                min_x = min(min_x, float(fx.min()))
                max_x = max(max_x, float(fx.max()))
                min_y = min(min_y, float(fy.min()))
                max_y = max(max_y, float(fy.max()))
            world_scans.append((kx, ky, ox, oy, kf.occ_w, fx, fy, kf.free_w))

        ox0 = math.floor((min_x - pad_m) * self.inv_res) * self.resolution
        oy0 = math.floor((min_y - pad_m) * self.inv_res) * self.resolution
        w = min(
            self.max_grid_cells,
            max(32, int(math.ceil((max_x + pad_m - ox0) * self.inv_res)) + 2),
        )
        h = min(
            self.max_grid_cells,
            max(32, int(math.ceil((max_y + pad_m - oy0) * self.inv_res)) + 2),
        )

        lo = np.zeros((h, w), dtype=np.int16)
        seen = np.zeros((h, w), dtype=np.uint8)

        for kx, ky, ox, oy, ow, fx, fy, fw in world_scans:
            self._rasterize_world_scan_into_arrays(
                lo,
                seen,
                ox0,
                oy0,
                kx,
                ky,
                ox,
                oy,
                fx,
                fy,
                self.log_odds_occ,
                self.log_odds_free,
                occ_w=ow if ow.size == ox.size else None,
                free_w=fw if fw.size == fx.size else None,
            )

        early_boot = len(kfs) == 1 and kfs[0].n_frames <= 3
        eff_occ_thresh = (
            min(self.occ_threshold, self.log_odds_occ)
            if early_boot
            else self.occ_threshold
        )
        eff_min_nb = 1 if early_boot else self.min_occ_neighbors
        occ = lo >= eff_occ_thresh
        if eff_min_nb > 0:
            nb = _neighbor_sum_3x3(occ)
            walls = (occ & (nb >= eff_min_nb)) | (lo >= self.strong_occ_threshold)
        else:
            walls = occ
        return walls, seen, lo, ox0, oy0

    def _build_local_field_from_slice(
        self,
        kfs: List[Keyframe2D],
        poses_override: Optional[np.ndarray] = None,
    ) -> Optional[Tuple[np.ndarray, float, float, int]]:
        built = self._build_submap_from_keyframes(
            kfs, pad_m=1.2, poses_override=poses_override
        )
        if built is None:
            return None
        walls, seen, _, ox0, oy0 = built
        wall_count = int(np.count_nonzero(walls))
        min_walls = 12 if len(kfs) <= 2 else self.match_min_map_cells
        if wall_count < min_walls:
            return None
        field = build_wall_gaussian_field(
            walls,
            seen,
            resolution=self.resolution,
            sigma_m=0.10,
            max_dist_m=0.45,
            unseen_score=22.0,
        )
        return field, ox0, oy0, wall_count

    def _rebuild_local_submap_field(self, include_active: bool = False) -> None:
        if not self.keyframes:
            self._local_field = None
            self._local_wall_count = 0
            return
        if include_active or len(self.keyframes) == 1:
            kfs_pool = self.keyframes
        else:
            # Exclude the still-open (nearly empty) trailing keyframe; use finalized ones.
            kfs_pool = self.keyframes[:-1]
        recent = kfs_pool[-self.local_submap_keyframes :]
        res = self._build_local_field_from_slice(recent)
        if res is None:
            self._local_field = None
            self._local_wall_count = 0
            return
        field, ox0, oy0, wall_count = res
        self._local_field = field
        self._local_origin_x = ox0
        self._local_origin_y = oy0
        self._local_h, self._local_w = field.shape
        self._local_wall_count = wall_count

    def _rebuild_global_grid_from_keyframes(self) -> None:
        built = self._build_submap_from_keyframes(self.keyframes, pad_m=2.0)
        if built is None:
            return
        _, seen, lo, ox0, oy0 = built
        self.log_odds = lo
        self.seen = seen
        self.origin_x = ox0
        self.origin_y = oy0
        self.height, self.width = lo.shape
        self.initialized = True
        self.dirty = True

    # ------------------------------------------------------------------
    # Frontend: Local Sliding-Window Submap SE(2) Matcher
    # ------------------------------------------------------------------
    def _align_to_local_submap(
        self,
        occ_bx: np.ndarray,
        occ_by: np.ndarray,
        pred_x: float,
        pred_y: float,
        pred_yaw: float,
    ) -> Tuple[float, float, float]:
        """Match body-frame obstacle scan against recent local submap Gaussian field."""
        if (
            not self.enable_xy_alignment
            or self._local_field is None
            or self._local_wall_count < 12
            or occ_bx.size < self.match_min_scan_cells
        ):
            return 0.0, 0.0, 0.0

        bx = occ_bx
        by = occ_by
        if bx.size > self.match_max_scan_points:
            step = max(1, int(bx.size) // self.match_max_scan_points)
            bx = bx[::step][: self.match_max_scan_points]
            by = by[::step][: self.match_max_scan_points]
        n_pts = int(bx.size)
        inv_n = 1.0 / float(n_pts)

        field = self._local_field
        w = self._local_w
        h = self._local_h
        ox0 = self._local_origin_x
        oy0 = self._local_origin_y

        yaw_cands_rad = (
            self._yaw_cands_rad
            if (self.enable_yaw_alignment and n_pts >= self.match_min_yaw_scan_cells)
            else np.array([0.0], dtype=np.float64)
        )
        yaw_cands_deg = (
            self._yaw_cands_deg
            if yaw_cands_rad.size > 1
            else np.array([0.0], dtype=np.float64)
        )

        xy_pen = 35.0 * self._shifts_m_sq
        best_pen = -1e9
        best_idx = self._zero_shift_idx
        best_dyaw = 0.0
        zero_pen = 0.0
        best_vals_row: Optional[np.ndarray] = None
        best_valid_row: Optional[np.ndarray] = None
        best_wx: Optional[np.ndarray] = None
        best_wy: Optional[np.ndarray] = None

        for dyaw_rad, dyaw_deg in zip(yaw_cands_rad, yaw_cands_deg):
            th = pred_yaw + float(dyaw_rad)
            c = float(math.cos(th))
            s = float(math.sin(th))
            wx = pred_x + bx * c - by * s
            wy = pred_y + bx * s + by * c

            gx = np.floor((wx - ox0) * self.inv_res).astype(np.int32)
            gy = np.floor((wy - oy0) * self.inv_res).astype(np.int32)
            tx = gx[None, :] + self._shifts_x
            ty = gy[None, :] + self._shifts_y
            valid = (tx >= 0) & (tx < w) & (ty >= 0) & (ty < h)
            tx_c = np.clip(tx, 0, w - 1)
            ty_c = np.clip(ty, 0, h - 1)
            vals = np.where(valid, field[ty_c, tx_c], np.float32(22.0))
            mean_scores = np.sum(vals, axis=1, dtype=np.float32) * inv_n

            penalized = mean_scores - xy_pen - (0.8 * float(dyaw_deg * dyaw_deg))
            if abs(float(dyaw_deg)) < 1e-6:
                zero_pen = float(penalized[self._zero_shift_idx])

            idx = int(np.argmax(penalized))
            cand_pen = float(penalized[idx])
            if cand_pen > best_pen:
                best_pen = cand_pen
                best_idx = idx
                best_dyaw = float(dyaw_rad)
                best_vals_row = vals[idx]
                best_valid_row = valid[idx]
                best_wx = wx
                best_wy = wy

        if (
            best_idx == self._zero_shift_idx
            and abs(best_dyaw) < 1e-7
        ) or best_vals_row is None:
            return 0.0, 0.0, 0.0

        if best_pen <= zero_pen + 0.4:
            return 0.0, 0.0, 0.0

        matched_mask = best_valid_row & (best_vals_row >= 45.0)
        wall_hits = int(np.count_nonzero(matched_mask))
        if wall_hits < max(12, int(0.18 * n_pts)):
            return 0.0, 0.0, 0.0

        raw_dx = float(self._shifts_dx_m[best_idx])
        raw_dy = float(self._shifts_dy_m[best_idx])

        n_lin, mu1, mu2, alpha1 = analyze_wall_observability(
            best_wx[matched_mask], best_wy[matched_mask]
        )
        if self.normal_only_alignment:
            if mu1 >= 6.0:
                e1x, e1y = math.cos(alpha1), math.sin(alpha1)
                e2x, e2y = -e1y, e1x
                p1 = raw_dx * e1x + raw_dy * e1y
                p2 = raw_dx * e2x + raw_dy * e2y
                if mu2 < 6.0 or mu2 < 0.12 * mu1:
                    p2 = 0.0
                dx_m = 0.60 * (p1 * e1x + p2 * e2x)
                dy_m = 0.60 * (p1 * e1y + p2 * e2y)
            else:
                return 0.0, 0.0, 0.0
        else:
            dx_m = 0.60 * raw_dx
            dy_m = 0.60 * raw_dy

        # Only allow yaw update when solid linear walls are observed
        dyaw = best_dyaw if (n_lin >= 16 and mu1 >= 10.0) else 0.0

        apply_dx = max(-0.08, min(0.08, dx_m))
        apply_dy = max(-0.08, min(0.08, dy_m))
        apply_dyaw = max(-math.radians(0.8), min(math.radians(0.8), 0.45 * dyaw))

        if math.hypot(apply_dx, apply_dy) < 0.004 and abs(apply_dyaw) < 1e-4:
            return 0.0, 0.0, 0.0

        self.align_updates += 1
        return apply_dx, apply_dy, apply_dyaw

    # ------------------------------------------------------------------
    # Backend: Submap Pyramid Loop-Closure & Pose-Graph Optimization
    # ------------------------------------------------------------------
    @staticmethod
    def _search_field_se2(
        bx: np.ndarray,
        by: np.ndarray,
        seed_x: float,
        seed_y: float,
        seed_yaw: float,
        field: np.ndarray,
        ox0: float,
        oy0: float,
        res: float,
        xy_radius_m: float,
        xy_step_m: float,
        yaw_max_deg: float,
        yaw_step_deg: float,
        prior_xy: float,
        prior_yaw_deg: float,
    ) -> Tuple[float, float, float, float, np.ndarray, np.ndarray]:
        h, w = field.shape
        inv_res = 1.0 / res
        n_xy = max(1, int(round(xy_radius_m / xy_step_m)))
        offs_m = np.arange(-n_xy, n_xy + 1, dtype=np.float32) * float(xy_step_m)
        sy_m, sx_m = np.meshgrid(offs_m, offs_m, indexing='ij')
        dx_vec = sx_m.ravel()
        dy_vec = sy_m.ravel()
        sx_cells = np.round(dx_vec * inv_res).astype(np.int32)[:, None]
        sy_cells = np.round(dy_vec * inv_res).astype(np.int32)[:, None]
        xy_pen = prior_xy * (dx_vec * dx_vec + dy_vec * dy_vec)

        n_yaw = max(0, int(round(yaw_max_deg / max(0.25, yaw_step_deg))))
        degs = np.arange(-n_yaw, n_yaw + 1, dtype=np.float64) * float(yaw_step_deg)
        rads = np.deg2rad(degs)

        inv_n = 1.0 / float(bx.size)
        best_pen = -1e9
        best_raw = 0.0
        best_x = seed_x
        best_y = seed_y
        best_yaw = seed_yaw
        best_wx = bx
        best_wy = by
        best_mask = np.zeros(bx.size, dtype=bool)

        for dyaw_rad, dyaw_deg in zip(rads, degs):
            th = seed_yaw + float(dyaw_rad)
            c = float(math.cos(th))
            s = float(math.sin(th))
            wx = seed_x + bx * c - by * s
            wy = seed_y + bx * s + by * c
            gx = np.floor((wx - ox0) * inv_res).astype(np.int32)
            gy = np.floor((wy - oy0) * inv_res).astype(np.int32)

            tx = gx[None, :] + sx_cells
            ty = gy[None, :] + sy_cells
            valid = (tx >= 0) & (tx < w) & (ty >= 0) & (ty < h)
            tx_c = np.clip(tx, 0, w - 1)
            ty_c = np.clip(ty, 0, h - 1)
            vals = np.where(valid, field[ty_c, tx_c], np.float32(15.0))
            raw_scores = np.sum(vals, axis=1, dtype=np.float32) * inv_n
            penalized = raw_scores - xy_pen - (prior_yaw_deg * float(dyaw_deg * dyaw_deg))

            idx = int(np.argmax(penalized))
            cand_pen = float(penalized[idx])
            if cand_pen > best_pen:
                best_pen = cand_pen
                best_raw = float(raw_scores[idx])
                best_x = seed_x + float(dx_vec[idx])
                best_y = seed_y + float(dy_vec[idx])
                best_yaw = wrap_angle(th)
                best_wx = wx + float(dx_vec[idx])
                best_wy = wy + float(dy_vec[idx])
                best_mask = valid[idx] & (vals[idx] >= 45.0)

        return best_x, best_y, best_yaw, best_raw, best_wx[best_mask], best_wy[best_mask]

    def prepare_loop_closure_job(self) -> Optional[Dict]:
        """Snapshot immutable finalized keyframes for async loop closure (< 0.5 ms under lock)."""
        k_idx = self._pending_loop_kf_idx
        self._pending_loop_kf_idx = -1
        if (
            not self.enable_loop_closure
            or k_idx < 14
            or k_idx >= len(self.keyframes)
            or (k_idx - self._last_loop_kf) < 4
            or (k_idx - self._last_loop_attempt_kf) < 2
        ):
            return None

        cur_kf = self.keyframes[k_idx]
        best_j = -1
        best_dist = self.loop_trigger_radius_m
        for j in range(0, k_idx - 10):
            old_kf = self.keyframes[j]
            if (cur_kf.cum_dist - old_kf.cum_dist) < self.loop_min_travel_m:
                continue
            d = math.hypot(cur_kf.x - old_kf.x, cur_kf.y - old_kf.y)
            if d < best_dist:
                best_dist = d
                best_j = j

        if best_j < 0:
            return None

        self._last_loop_attempt_kf = k_idx
        kfs_snap = list(self.keyframes[: k_idx + 1])
        kf_poses = np.array(
            [[kf.x, kf.y, kf.yaw] for kf in kfs_snap], dtype=np.float64
        )
        odom_snap = [e for e in self.odom_edges if e[0] <= k_idx and e[1] <= k_idx]
        loop_snap = [e for e in self.loop_edges if e[0] <= k_idx and e[1] <= k_idx]
        return {
            'k_idx': k_idx,
            'best_j': best_j,
            'kfs_snapshot': kfs_snap,
            'kf_poses': kf_poses,
            'odom_edges': odom_snap,
            'loop_edges': loop_snap,
        }

    def compute_loop_closure_job(self, job: Dict) -> Dict:
        """Run pyramid submap registration, pose-graph solve, and grid rebuild lock-free."""
        t0 = time.monotonic()
        k_idx: int = job['k_idx']
        best_j: int = job['best_j']
        kfs_snap: List[Keyframe2D] = job['kfs_snapshot']
        kf_poses: np.ndarray = job['kf_poses']
        odom_edges: List[Tuple[int, int, float, float, float]] = job['odom_edges']
        loop_edges: List[Tuple[int, int, float, float, float]] = job['loop_edges']

        cur_x = float(kf_poses[k_idx, 0])
        cur_y = float(kf_poses[k_idx, 1])
        cur_yaw = float(kf_poses[k_idx, 2])
        cur_kf = kfs_snap[k_idx]
        ref_kf = kfs_snap[best_j]

        # Build dense reference submap strictly around old visit j*
        j0 = max(0, best_j - 6)
        j1 = min(k_idx - 8, max(best_j + 7, j0 + 13))
        if j1 <= j0:
            return {'accepted': False, 'diag': ''}
        ref_built = self._build_submap_from_keyframes(
            kfs_snap[j0:j1],
            pad_m=self.loop_coarse_xy_m + 0.8,
            poses_override=kf_poses[j0:j1],
        )
        if ref_built is None:
            return {'accepted': False, 'diag': ''}
        ref_walls, ref_seen, _, ref_ox, ref_oy = ref_built
        if int(np.count_nonzero(ref_walls)) < 60:
            return {'accepted': False, 'diag': ''}

        # Assemble dense 2-keyframe query scan in cur_kf body frame
        q_xs, q_ys = [], []
        c_cur, s_cur = math.cos(cur_yaw), math.sin(cur_yaw)
        for q_idx in range(max(0, k_idx - 1), k_idx + 1):
            qkf = kfs_snap[q_idx]
            if qkf.occ_bx.size == 0:
                continue
            # Prefer confirmed walls (occ_w >= occ_threshold) for crisp matching
            strong = qkf.occ_w >= self.occ_threshold
            if int(np.count_nonzero(strong)) >= 60:
                bx_use = qkf.occ_bx[strong]
                by_use = qkf.occ_by[strong]
            else:
                bx_use = qkf.occ_bx
                by_use = qkf.occ_by
            qx, qy, qyaw = (
                float(kf_poses[q_idx, 0]),
                float(kf_poses[q_idx, 1]),
                float(kf_poses[q_idx, 2]),
            )
            wx, wy = self._body_to_world(bx_use, by_use, qx, qy, qyaw)
            dx = wx - cur_x
            dy = wy - cur_y
            q_xs.append(dx * c_cur + dy * s_cur)
            q_ys.append(-dx * s_cur + dy * c_cur)
        if not q_xs:
            return {'accepted': False, 'diag': ''}
        q_bx_all = np.concatenate(q_xs).astype(np.float32)
        q_by_all = np.concatenate(q_ys).astype(np.float32)
        if q_bx_all.size < 45:
            return {'accepted': False, 'diag': ''}

        # Downsample query: 12 cm for fast coarse search, 5 cm for precision fine search
        q_bx_coarse, q_by_coarse = self._downsample_body_points(
            q_bx_all, q_by_all, 0.0, 0.12
        )
        q_bx_fine, q_by_fine = self._downsample_body_points(
            q_bx_all, q_by_all, 0.0, 0.05
        )
        if q_bx_coarse.size > 180:
            q_bx_coarse = q_bx_coarse[:: max(1, q_bx_coarse.size // 180)][:180]
            q_by_coarse = q_by_coarse[:: max(1, q_by_coarse.size // 180)][:180]
        if q_bx_fine.size > 380:
            q_bx_fine = q_bx_fine[:: max(1, q_bx_fine.size // 380)][:380]
            q_by_fine = q_by_fine[:: max(1, q_by_fine.size // 380)][:380]

        # Build 3x-downsampled 15 cm coarse Gaussian basin (sigma=0.45 m, max_dist=2.1 m)
        h_f, w_f = ref_walls.shape
        h3, w3 = h_f // 3, w_f // 3
        if h3 < 8 or w3 < 8:
            return {'accepted': False, 'diag': ''}
        walls_3x = ref_walls[: h3 * 3, : w3 * 3].reshape(h3, 3, w3, 3).any(axis=(1, 3))
        seen_3x = (
            (ref_seen[: h3 * 3, : w3 * 3] > 0)
            .reshape(h3, 3, w3, 3)
            .any(axis=(1, 3))
            .astype(np.uint8)
        )
        coarse_field = build_wall_gaussian_field(
            walls_3x,
            seen_3x,
            resolution=self.resolution * 3.0,
            sigma_m=0.45,
            max_dist_m=2.10,
            unseen_score=15.0,
        )

        # Stage 1: Wide coarse search (+-3.00 m, +-22 deg)
        mid_x, mid_y, mid_yaw, _, _, _ = self._search_field_se2(
            q_bx_coarse,
            q_by_coarse,
            cur_x,
            cur_y,
            cur_yaw,
            coarse_field,
            ref_ox,
            ref_oy,
            res=self.resolution * 3.0,
            xy_radius_m=self.loop_coarse_xy_m,
            xy_step_m=self.resolution * 3.0,
            yaw_max_deg=self.loop_coarse_yaw_deg,
            yaw_step_deg=2.0,
            prior_xy=0.15,
            prior_yaw_deg=0.02,
        )

        # Stage 2: Precision fine search (+-0.35 m, +-3 deg) on 5 cm field
        fine_field = build_wall_gaussian_field(
            ref_walls,
            ref_seen,
            resolution=self.resolution,
            sigma_m=0.11,
            max_dist_m=0.55,
            unseen_score=18.0,
        )
        opt_x, opt_y, opt_yaw, fine_score, m_wx, m_wy = self._search_field_se2(
            q_bx_fine,
            q_by_fine,
            mid_x,
            mid_y,
            mid_yaw,
            fine_field,
            ref_ox,
            ref_oy,
            res=self.resolution,
            xy_radius_m=0.35,
            xy_step_m=self.resolution,
            yaw_max_deg=3.0,
            yaw_step_deg=0.5,
            prior_xy=1.0,
            prior_yaw_deg=0.15,
        )

        n_hits = int(m_wx.size)
        hit_ratio = float(n_hits) / float(max(1, q_bx_fine.size))
        _, mu1, mu2, _ = analyze_wall_observability(m_wx, m_wy)
        shift_xy = math.hypot(opt_x - cur_x, opt_y - cur_y)
        shift_deg = math.degrees(wrap_angle(opt_yaw - cur_yaw))

        if (
            fine_score < self.loop_min_score
            or n_hits < 35
            or hit_ratio < 0.30
            or mu1 < 12.0
            or mu2 < 4.5
            or mu2 < 0.08 * mu1
            or shift_xy > (self.loop_coarse_xy_m + 0.35)
            or abs(shift_deg) > (self.loop_coarse_yaw_deg + 3.0)
        ):
            diag = (
                'Loop cand kf %d->%d rejected: score=%.1f hits=%d (%.0f%%) '
                'mu=(%.1f,%.1f) shift=(%.2fm,%.1fdeg)'
                % (
                    k_idx,
                    best_j,
                    fine_score,
                    n_hits,
                    hit_ratio * 100.0,
                    mu1,
                    mu2,
                    shift_xy,
                    shift_deg,
                )
            )
            return {'accepted': False, 'diag': diag}

        ref_x = float(kf_poses[best_j, 0])
        ref_y = float(kf_poses[best_j, 1])
        ref_yaw = float(kf_poses[best_j, 2])
        z_lx, z_ly, z_lt = _se2_relative(
            ref_x, ref_y, ref_yaw, opt_x, opt_y, opt_yaw
        )
        candidate_loops = loop_edges + [(best_j, k_idx, z_lx, z_ly, z_lt)]
        solved = optimize_pose_graph_se2(
            kf_poses, odom_edges, candidate_loops, iterations=6
        )
        if solved is None:
            return {'accepted': False, 'diag': 'Pose-graph solver failed'}

        # Verify post-solve loop edge residual to reject contradictory constraints
        rz_x, rz_y, rz_t = _se2_relative(
            float(solved[best_j, 0]),
            float(solved[best_j, 1]),
            float(solved[best_j, 2]),
            float(solved[k_idx, 0]),
            float(solved[k_idx, 1]),
            float(solved[k_idx, 2]),
        )
        res_xy = math.hypot(rz_x - z_lx, rz_y - z_ly)
        res_deg = abs(math.degrees(wrap_angle(rz_t - z_lt)))
        if res_xy > 0.25 or res_deg > 3.5:
            return {
                'accepted': False,
                'diag': (
                    'Loop kf %d->%d rejected after solve: residual=(%.2fm, %.1fdeg)'
                    % (k_idx, best_j, res_xy, res_deg)
                ),
            }

        # Rebuild global grid & local submap lock-free using dense weighted keyframes
        rebuilt_global = self._build_submap_from_keyframes(
            kfs_snap, pad_m=2.0, poses_override=solved
        )
        if rebuilt_global is None:
            return {'accepted': False, 'diag': 'Global grid rebuild failed'}
        _, seen_new, lo_new, ox0_new, oy0_new = rebuilt_global

        recent_start = max(0, len(kfs_snap) - self.local_submap_keyframes)
        rebuilt_local = self._build_local_field_from_slice(
            kfs_snap[recent_start:], poses_override=solved[recent_start:]
        )

        elapsed_ms = (time.monotonic() - t0) * 1000.0
        return {
            'accepted': True,
            'k_idx': k_idx,
            'best_j': best_j,
            'arc_m': cur_kf.cum_dist - ref_kf.cum_dist,
            'shift_xy': shift_xy,
            'shift_deg': shift_deg,
            'fine_score': fine_score,
            'elapsed_ms': elapsed_ms,
            'old_k_pose': (cur_x, cur_y, cur_yaw),
            'solved': solved,
            'loop_edges': candidate_loops,
            'lo': lo_new,
            'seen': seen_new,
            'ox0': ox0_new,
            'oy0': oy0_new,
            'rebuilt_local': rebuilt_local,
        }

    def apply_loop_closure_result(self, res: Dict) -> bool:
        """Apply a completed loop-closure result under lock (< 2 ms)."""
        if not res.get('accepted', False):
            self.last_loop_diag = str(res.get('diag', ''))
            return False

        k_idx: int = res['k_idx']
        solved: np.ndarray = res['solved']
        old_x, old_y, old_yaw = res['old_k_pose']
        new_x = float(solved[k_idx, 0])
        new_y = float(solved[k_idx, 1])
        new_yaw = float(solved[k_idx, 2])

        # Rigid delta T = T_new * inv(T_old) for propagating to newer keyframes & map->odom
        d_theta = wrap_angle(new_yaw - old_yaw)
        c_d = math.cos(d_theta)
        s_d = math.sin(d_theta)

        # 1. Update solved poses on keyframes[0..k_idx]
        for idx in range(k_idx + 1):
            kf = self.keyframes[idx]
            kf.x = float(solved[idx, 0])
            kf.y = float(solved[idx, 1])
            kf.yaw = float(solved[idx, 2])

        # 2. Propagate delta T rigidly to any keyframes created while worker ran
        newer_kfs = self.keyframes[k_idx + 1 :]
        for kf in newer_kfs:
            dx = kf.x - old_x
            dy = kf.y - old_y
            kf.x = new_x + c_d * dx - s_d * dy
            kf.y = new_y + s_d * dx + c_d * dy
            kf.yaw = wrap_angle(kf.yaw + d_theta)

        # 3. Compose delta T on the left of map -> odom correction
        tx = self.corr_x - old_x
        ty = self.corr_y - old_y
        self.corr_x = new_x + c_d * tx - s_d * ty
        self.corr_y = new_y + s_d * tx + c_d * ty
        self.corr_theta = wrap_angle(self.corr_theta + d_theta)

        self.loop_edges = list(res['loop_edges'])

        # 4. Swap rebuilt global grid and replay ONLY the 1-2 newer keyframes + open buffer
        self.log_odds = res['lo']
        self.seen = res['seen']
        self.origin_x = float(res['ox0'])
        self.origin_y = float(res['oy0'])
        self.height, self.width = self.log_odds.shape
        self.initialized = True

        if newer_kfs:
            # Non-destructively sync currently accumulating active keyframe before replay
            if self._act_frames > 0:
                self._flush_active_buffer_to_kf(self.keyframes[-1])
            for kf in newer_kfs:
                ox, oy = self._body_to_world(kf.occ_bx, kf.occ_by, kf.x, kf.y, kf.yaw)
                fx, fy = self._body_to_world(kf.free_bx, kf.free_by, kf.x, kf.y, kf.yaw)
                min_x = kf.x - self.robot_clear_radius
                max_x = kf.x + self.robot_clear_radius
                min_y = kf.y - self.robot_clear_radius
                max_y = kf.y + self.robot_clear_radius
                if ox.size > 0:
                    min_x = min(min_x, float(ox.min()))
                    max_x = max(max_x, float(ox.max()))
                    min_y = min(min_y, float(oy.min()))
                    max_y = max(max_y, float(oy.max()))
                if fx.size > 0:
                    min_x = min(min_x, float(fx.min()))
                    max_x = max(max_x, float(fx.max()))
                    min_y = min(min_y, float(fy.min()))
                    max_y = max(max_y, float(fy.max()))
                self._ensure_bounds(min_x, max_x, min_y, max_y)
                self._rasterize_world_scan_into_arrays(
                    self.log_odds,
                    self.seen,
                    self.origin_x,
                    self.origin_y,
                    kf.x,
                    kf.y,
                    ox,
                    oy,
                    fx,
                    fy,
                    self.log_odds_occ,
                    self.log_odds_free,
                    occ_w=kf.occ_w if kf.occ_w.size == ox.size else None,
                    free_w=kf.free_w if kf.free_w.size == fx.size else None,
                )

        # 5. Swap or refresh local submap field
        if len(newer_kfs) >= 2:
            self._rebuild_local_submap_field(include_active=False)
        else:
            rebuilt_local = res.get('rebuilt_local')
            if rebuilt_local is not None:
                field, lox, loy, wc = rebuilt_local
                self._local_field = field
                self._local_origin_x = lox
                self._local_origin_y = loy
                self._local_h, self._local_w = field.shape
                self._local_wall_count = wc

        self._last_loop_kf = k_idx
        self.loop_closures += 1
        self.dirty = True
        self.last_loop_info = (
            'LOOP#%d kf %d->%d (arc=%.1fm) closed shift=(%.2fm, %.1fdeg) '
            'score=%.1f [%.1f ms, +%d new kfs]'
            % (
                self.loop_closures,
                k_idx,
                res['best_j'],
                res['arc_m'],
                res['shift_xy'],
                res['shift_deg'],
                res['fine_score'],
                res['elapsed_ms'],
                len(newer_kfs),
            )
        )
        return True

    def _try_loop_closure_sync(self) -> bool:
        """Synchronous loop-closure convenience wrapper for offline/unit tests."""
        job = self.prepare_loop_closure_job()
        if job is None:
            return False
        res = self.compute_loop_closure_job(job)
        return self.apply_loop_closure_result(res)

    # ------------------------------------------------------------------
    # Main integration entry point
    # ------------------------------------------------------------------
    def integrate_points(
        self,
        x: np.ndarray,
        y: np.ndarray,
        z: np.ndarray,
        robot_x: float,
        robot_y: float,
        robot_z: float = 0.0,
        robot_yaw: float = 0.0,
        allow_alignment: bool = True,
        defer_loop_closure: bool = False,
    ) -> Tuple[int, int]:
        """Align and integrate one deskewed 3D pointcloud frame (in odom coordinates)."""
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

        occ_bx, occ_by = self._downsample_body_points(
            dx[occ_mask], dy[occ_mask], robot_yaw, self.resolution
        )
        free_bx, free_by = self._downsample_body_points(
            dx[free_mask], dy[free_mask], robot_yaw, self.resolution
        )

        pred_x, pred_y, pred_yaw = self.odom_to_map_pose(robot_x, robot_y, robot_yaw)

        # 1. Local sliding-window submap SE(2) alignment (prevents wall smearing & drift)
        if allow_alignment and occ_bx.size >= self.match_min_scan_cells:
            adx, ady, adyaw = self._align_to_local_submap(
                occ_bx, occ_by, pred_x, pred_y, pred_yaw
            )
            if adx != 0.0 or ady != 0.0 or adyaw != 0.0:
                pred_x += adx
                pred_y += ady
                pred_yaw = wrap_angle(pred_yaw + adyaw)
                self.set_map_pose_for_odom(
                    pred_x, pred_y, pred_yaw, robot_x, robot_y, robot_yaw
                )

        if occ_bx.size == 0 and free_bx.size == 0:
            self.mark_robot_footprint(pred_x, pred_y)
            return 0, 0

        ox_map, oy_map = self._body_to_world(occ_bx, occ_by, pred_x, pred_y, pred_yaw)
        fx_map, fy_map = self._body_to_world(free_bx, free_by, pred_x, pred_y, pred_yaw)

        min_x = pred_x - self.robot_clear_radius
        max_x = pred_x + self.robot_clear_radius
        min_y = pred_y - self.robot_clear_radius
        max_y = pred_y + self.robot_clear_radius
        if ox_map.size > 0:
            min_x = min(min_x, float(ox_map.min()))
            max_x = max(max_x, float(ox_map.max()))
            min_y = min(min_y, float(oy_map.min()))
            max_y = max(max_y, float(oy_map.max()))
        if fx_map.size > 0:
            min_x = min(min_x, float(fx_map.min()))
            max_x = max(max_x, float(fx_map.max()))
            min_y = min(min_y, float(fy_map.min()))
            max_y = max(max_y, float(fy_map.max()))
        self._ensure_bounds(min_x, max_x, min_y, max_y)

        # 2. Live incremental grid update
        occ_cnt, free_cnt = self._rasterize_world_scan_into_arrays(
            self.log_odds,
            self.seen,
            self.origin_x,
            self.origin_y,
            pred_x,
            pred_y,
            ox_map,
            oy_map,
            fx_map,
            fy_map,
            self.log_odds_occ,
            self.log_odds_free,
        )

        # 3. Dense multi-frame keyframe accumulation & finalization
        empty_f = np.empty(0, dtype=np.float32)
        empty_w = np.empty(0, dtype=np.int16)
        if not self.keyframes:
            if occ_bx.size >= 8 or free_bx.size >= 20:
                kf0 = Keyframe2D(
                    x=pred_x,
                    y=pred_y,
                    yaw=pred_yaw,
                    cum_dist=0.0,
                    occ_bx=empty_f,
                    occ_by=empty_f,
                    occ_w=empty_w,
                    free_bx=empty_f,
                    free_by=empty_f,
                    free_w=empty_w,
                    n_frames=0,
                )
                self.keyframes.append(kf0)
                self._act_occ.fill(0)
                self._act_free.fill(0)
                self._act_frames = 0
                self._accumulate_frame_into_active_buffer(
                    kf0, ox_map, oy_map, fx_map, fy_map
                )
        else:
            cur_kf = self.keyframes[-1]
            d_move = math.hypot(pred_x - cur_kf.x, pred_y - cur_kf.y)
            d_turn = abs(wrap_angle(pred_yaw - cur_kf.yaw))
            if (
                len(self.keyframes) < self.max_keyframes
                and (d_move >= self.keyframe_dist_m or d_turn >= self.keyframe_yaw_rad)
            ):
                # Finalize cur_kf with ALL frames accumulated since its creation
                self._flush_active_buffer_to_kf(cur_kf)
                finalized_idx = len(self.keyframes) - 1

                # Open next active keyframe at current pose
                next_kf = Keyframe2D(
                    x=pred_x,
                    y=pred_y,
                    yaw=pred_yaw,
                    cum_dist=cur_kf.cum_dist + d_move,
                    occ_bx=empty_f,
                    occ_by=empty_f,
                    occ_w=empty_w,
                    free_bx=empty_f,
                    free_by=empty_f,
                    free_w=empty_w,
                    n_frames=0,
                )
                z_ox, z_oy, z_ot = _se2_relative(
                    cur_kf.x, cur_kf.y, cur_kf.yaw, next_kf.x, next_kf.y, next_kf.yaw
                )
                self.odom_edges.append(
                    (finalized_idx, finalized_idx + 1, z_ox, z_oy, z_ot)
                )
                self.keyframes.append(next_kf)

                # Reset active buffer & accumulate current frame into next_kf
                self._act_occ.fill(0)
                self._act_free.fill(0)
                self._act_frames = 0
                self._accumulate_frame_into_active_buffer(
                    next_kf, ox_map, oy_map, fx_map, fy_map
                )

                # Refresh local submap from dense finalized keyframes
                self._rebuild_local_submap_field(include_active=False)

                # Queue finalized_idx for async (or sync) loop closure
                self._pending_loop_kf_idx = finalized_idx
                if not defer_loop_closure:
                    self._try_loop_closure_sync()
            else:
                self._accumulate_frame_into_active_buffer(
                    cur_kf, ox_map, oy_map, fx_map, fy_map
                )
                # Early startup bootstrap: activate frontend tracking after 2-3 frames
                if len(self.keyframes) == 1 and self._act_frames in (2, 5, 10):
                    self._flush_active_buffer_to_kf(cur_kf)
                    self._rebuild_local_submap_field(include_active=True)

        self.frame_count += 1
        self.dirty = True
        return occ_cnt, free_cnt

    def build_occupancy_grid(self) -> Optional[Tuple[np.ndarray, float, float]]:
        """Generate a clean, cropped int8 occupancy grid (-1, 0, 100) with explore padding."""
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

        if self.min_occ_neighbors > 0:
            nb = _neighbor_sum_3x3(occ)
            occ_clean = (occ & (nb >= self.min_occ_neighbors)) | occ_strong
        else:
            occ_clean = occ

        if self.close_wall_gaps:
            occ_clean = occ_clean | _opposite_pair_bridge(occ_clean)

        free_raw = seen_sub & (lo_sub <= self.free_threshold) & (~occ_clean)
        nb_free_raw = _neighbor_sum_3x3(free_raw)
        free_clean = free_raw & (nb_free_raw >= 2)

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
# PointCloud2 fast NumPy parser (shared with voxel_localizer)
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
        """ROS 2 node running 3D Keyframe Submap + Pose-Graph Loop-Closure SLAM."""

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
            self.declare_parameter('initial_size_m', 32.0)
            self.declare_parameter('expand_step_m', 12.0)
            self.declare_parameter('max_grid_cells', 4000)
            self.declare_parameter('crop_padding_cells', 60)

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
            self.declare_parameter('strong_occ_threshold', 115)
            self.declare_parameter('free_threshold', -20)
            self.declare_parameter('min_occ_neighbors', 2)
            self.declare_parameter('close_wall_gaps', True)
            self.declare_parameter('free_fill_iters', 2)
            self.declare_parameter('track_robot_z', False)
            self.declare_parameter('lock_confirmed_walls', True)
            self.declare_parameter('free_erode_min_range', 0.85)

            self.declare_parameter('enable_xy_alignment', True)
            self.declare_parameter('normal_only_alignment', True)
            self.declare_parameter('enable_yaw_alignment', True)
            self.declare_parameter('enable_loop_closure', True)
            self.declare_parameter('keyframe_dist_m', 0.50)
            self.declare_parameter('keyframe_yaw_deg', 15.0)
            self.declare_parameter('local_submap_keyframes', 24)
            self.declare_parameter('max_keyframes', 800)
            self.declare_parameter('loop_min_travel_m', 12.0)
            self.declare_parameter('loop_trigger_radius_m', 6.0)
            self.declare_parameter('loop_coarse_xy_m', 3.00)
            self.declare_parameter('loop_coarse_yaw_deg', 22.0)
            self.declare_parameter('loop_min_score', 45.0)

            self.declare_parameter('match_search_cells', 5)
            self.declare_parameter('match_yaw_deg', 1.5)
            self.declare_parameter('match_yaw_step_deg', 0.5)
            # Legacy compatibility parameters
            self.declare_parameter('max_xy_corr_m', 50.0)
            self.declare_parameter('max_yaw_corr_deg', 180.0)
            self.declare_parameter('match_prior_weight', 80.0)
            self.declare_parameter('match_yaw_prior_weight', 1.0)
            self.declare_parameter('match_min_overlap', 0.25)
            self.declare_parameter('match_min_gain', 1.0)
            self.declare_parameter('match_max_step_cells', 2)

            self.declare_parameter('publish_rate_hz', 1.0)
            self.declare_parameter('stationary_max_frames', 10)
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
                crop_padding_cells=int(self.get_parameter('crop_padding_cells').value),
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
                enable_yaw_alignment=bool(self.get_parameter('enable_yaw_alignment').value),
                enable_loop_closure=bool(self.get_parameter('enable_loop_closure').value),
                keyframe_dist_m=float(self.get_parameter('keyframe_dist_m').value),
                keyframe_yaw_deg=float(self.get_parameter('keyframe_yaw_deg').value),
                local_submap_keyframes=int(self.get_parameter('local_submap_keyframes').value),
                max_keyframes=int(self.get_parameter('max_keyframes').value),
                loop_min_travel_m=float(self.get_parameter('loop_min_travel_m').value),
                loop_trigger_radius_m=float(self.get_parameter('loop_trigger_radius_m').value),
                loop_coarse_xy_m=float(self.get_parameter('loop_coarse_xy_m').value),
                loop_coarse_yaw_deg=float(self.get_parameter('loop_coarse_yaw_deg').value),
                loop_min_score=float(self.get_parameter('loop_min_score').value),
                match_search_cells=int(self.get_parameter('match_search_cells').value),
                match_yaw_deg=float(self.get_parameter('match_yaw_deg').value),
                match_yaw_step_deg=float(self.get_parameter('match_yaw_step_deg').value),
            )

            self._lock = threading.Lock()
            self._loop_busy: bool = False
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
            self._last_loop_diag_mono: float = 0.0

            self._tf_broadcaster = None
            if self.publish_tf and self.map_frame != self.odom_frame:
                self._tf_broadcaster = TransformBroadcaster(self)
                self._broadcast_map_odom_tf(0.0, 0.0, 0.0)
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
                'voxel_grid_mapper v3.1 (dense multi-frame keyframes + async loop closure) ready: '
                'cloud=%s pose=%s -> %s (kf=%.2fm/%.0fdeg, local_kfs=%d, loop_closure=%s)'
                % (
                    cloud_topic,
                    pose_topic,
                    map_topic,
                    self.acc.keyframe_dist_m,
                    math.degrees(self.acc.keyframe_yaw_rad),
                    self.acc.local_submap_keyframes,
                    self.acc.enable_loop_closure,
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
                dyaw = abs(wrap_angle(ryaw - self._anchor_yaw))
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

            loop_job = None
            with self._lock:
                prev_cx, prev_cy, prev_ct = (
                    self.acc.corr_x,
                    self.acc.corr_y,
                    self.acc.corr_theta,
                )
                self.acc.integrate_points(
                    x,
                    y,
                    z,
                    rx,
                    ry,
                    rz,
                    ryaw,
                    allow_alignment=True,
                    defer_loop_closure=True,
                )
                new_cx, new_cy, new_ct = (
                    self.acc.corr_x,
                    self.acc.corr_y,
                    self.acc.corr_theta,
                )
                if not self._loop_busy:
                    loop_job = self.acc.prepare_loop_closure_job()
                    if loop_job is not None:
                        self._loop_busy = True

            if new_cx != prev_cx or new_cy != prev_cy or new_ct != prev_ct:
                self._broadcast_map_odom_tf(new_cx, new_cy, new_ct)

            if loop_job is not None:
                worker = threading.Thread(
                    target=self._run_loop_closure_worker,
                    args=(loop_job,),
                    daemon=True,
                )
                worker.start()

        def _run_loop_closure_worker(self, job: Dict) -> None:
            try:
                res = self.acc.compute_loop_closure_job(job)
                applied = False
                loop_log = ''
                loop_diag = ''
                cx = cy = ct = 0.0
                with self._lock:
                    applied = self.acc.apply_loop_closure_result(res)
                    if applied:
                        loop_log = self.acc.last_loop_info
                        cx = self.acc.corr_x
                        cy = self.acc.corr_y
                        ct = self.acc.corr_theta
                    else:
                        loop_diag = self.acc.last_loop_diag
                    self._loop_busy = False

                if applied:
                    self._broadcast_map_odom_tf(cx, cy, ct)
                    if loop_log:
                        self.get_logger().info(loop_log)
                elif loop_diag:
                    now_m = time.monotonic()
                    if now_m - self._last_loop_diag_mono >= 5.0:
                        self._last_loop_diag_mono = now_m
                        self.get_logger().info(loop_diag)
            except Exception as exc:
                with self._lock:
                    self._loop_busy = False
                self.get_logger().error('Async loop closure worker error: %s' % exc)

        def _on_publish_timer(self) -> None:
            t0 = time.monotonic()
            with self._lock:
                if not self.acc.dirty:
                    return
                built = self.acc.build_occupancy_grid()
                self.acc.dirty = False
                frames = self.acc.frame_count
                kfs = len(self.acc.keyframes)
                loops = self.acc.loop_closures
                align_n = self.acc.align_updates
                cx, cy, ct = self.acc.corr_x, self.acc.corr_y, self.acc.corr_theta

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
                    'kfs=%d, align=%d, loops=%d, slam_corr=(%.2f,%.2f,%.1fdeg), build=%.1f ms)'
                    % (
                        width,
                        height,
                        free_m2,
                        occ_cells,
                        frames,
                        kfs,
                        align_n,
                        loops,
                        cx,
                        cy,
                        math.degrees(ct),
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
