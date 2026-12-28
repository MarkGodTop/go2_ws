#!/usr/bin/env python3
"""3D pointcloud-to-2D occupancy grid mapper for Unitree Go2 EDU (4D LiDAR L2).

Directly accumulates deskewed 3D LiDAR point clouds (/utlidar/cloud_deskewed in
the odom frame) into a 2D hit-count grid, avoiding the sparse-wall and
ray-erasure artifacts of projecting a hemispherical non-repetitive 4D LiDAR
through 1D LaserScan + 2D slam_toolbox.

Key features:
1. Direct 3D ground points (z below obstacle band) mark drivable free space
   quickly over a wide area without radial ray-gap stripes.
2. Multi-frame per-cell hit counting filters transient dynamic objects and
   long-range stray points without raytracing-erasing real walls.
3. Pure-NumPy despeckling (isolated noise removal), 1-pixel opposite-neighbor
   wall gap bridging, and free-space hole filling produce crisp, AMCL-ready
   /map OccupancyGrid snapshots compatible with map_saver_cli and Web Monitor.
4. Broadcasts static identity map -> odom TF so Nav2 click-to-map and Web
   Monitor work seamlessly with zero TF extrapolation errors.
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
    from tf2_ros import StaticTransformBroadcaster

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


def _opposite_pair_bridge(mask: np.ndarray) -> np.ndarray:
    """Return True where a cell sits directly between two opposite occupied cells.

    Bridges 1-pixel (5 cm) hairline pinholes in distant walls without dilating
    wall edges outward or closing real doorways.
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
    """Auto-expanding 2D hit-count accumulator backed by compact NumPy arrays."""

    def __init__(
        self,
        resolution: float = 0.05,
        initial_size_m: float = 24.0,
        expand_step_m: float = 12.0,
        max_grid_cells: int = 4000,
        obstacle_min_z: float = 0.25,
        obstacle_max_z: float = 1.35,
        ground_min_z: float = -0.35,
        ground_max_z: float = 0.18,
        min_range: float = 0.30,
        max_occ_range: float = 10.0,
        max_free_range: float = 12.0,
        robot_clear_radius: float = 0.55,
        min_occ_hits: int = 3,
        strong_occ_hits: int = 8,
        min_free_hits: int = 1,
        min_occ_neighbors: int = 1,
        close_wall_gaps: bool = True,
        free_fill_iters: int = 2,
        crop_padding_cells: int = 20,
        track_robot_z: bool = False,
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

        self.min_occ_hits = max(1, int(min_occ_hits))
        self.strong_occ_hits = max(self.min_occ_hits, int(strong_occ_hits))
        self.min_free_hits = max(1, int(min_free_hits))
        self.min_occ_neighbors = max(0, int(min_occ_neighbors))
        self.close_wall_gaps = bool(close_wall_gaps)
        self.free_fill_iters = max(0, int(free_fill_iters))
        self.crop_padding_cells = max(2, int(crop_padding_cells))
        self.track_robot_z = bool(track_robot_z)

        self.initialized: bool = False
        self.origin_x: float = 0.0
        self.origin_y: float = 0.0
        self.width: int = 0
        self.height: int = 0
        self.occ_hits: Optional[np.ndarray] = None
        self.free_hits: Optional[np.ndarray] = None

        self.z_ref: Optional[float] = None
        self.frame_count: int = 0
        self.dirty: bool = False

        # Precompute robot footprint clearing disk offsets in cell coordinates
        rad_cells = int(math.ceil(self.robot_clear_radius * self.inv_res))
        yy, xx = np.mgrid[-rad_cells : rad_cells + 1, -rad_cells : rad_cells + 1]
        disk = (xx * xx + yy * yy) <= (rad_cells * rad_cells)
        self._disk_dx = xx[disk].astype(np.int32)
        self._disk_dy = yy[disk].astype(np.int32)

        core_cells = max(1, int(math.floor(0.22 * self.inv_res)))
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
        self.occ_hits = np.zeros((self.height, self.width), dtype=np.uint16)
        self.free_hits = np.zeros((self.height, self.width), dtype=np.uint16)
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
            # Cap expansion safely rather than exhausting Jetson RAM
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

        new_occ = np.zeros((new_h, new_w), dtype=np.uint16)
        new_free = np.zeros((new_h, new_w), dtype=np.uint16)
        new_occ[pad_bottom : pad_bottom + self.height, pad_left : pad_left + self.width] = (
            self.occ_hits
        )
        new_free[pad_bottom : pad_bottom + self.height, pad_left : pad_left + self.width] = (
            self.free_hits
        )
        self.occ_hits = new_occ
        self.free_hits = new_free
        self.origin_x -= pad_left * self.resolution
        self.origin_y -= pad_bottom * self.resolution
        self.width = new_w
        self.height = new_h

    def mark_robot_footprint(self, rx: float, ry: float) -> None:
        """Mark a small disk around the robot as free space."""
        r = self.robot_clear_radius
        self._ensure_bounds(rx - r, rx + r, ry - r, ry + r)
        cx = int(math.floor((rx - self.origin_x) * self.inv_res))
        cy = int(math.floor((ry - self.origin_y) * self.inv_res))
        gx = cx + self._disk_dx
        gy = cy + self._disk_dy
        valid = (gx >= 0) & (gx < self.width) & (gy >= 0) & (gy < self.height)
        gx = gx[valid]
        gy = gy[valid]
        if gx.size > 0:
            vals = self.free_hits[gy, gx]
            self.free_hits[gy, gx] = np.minimum(vals.astype(np.uint32) + 1, 60000).astype(
                np.uint16
            )
            self.dirty = True

        # Clear any transient obstacle hits directly under the robot's physical body core
        cgx = cx + self._core_dx
        cgy = cy + self._core_dy
        cvalid = (cgx >= 0) & (cgx < self.width) & (cgy >= 0) & (cgy < self.height)
        cgx = cgx[cvalid]
        cgy = cgy[cvalid]
        if cgx.size > 0:
            self.occ_hits[cgy, cgx] = 0

    def integrate_points(
        self,
        x: np.ndarray,
        y: np.ndarray,
        z: np.ndarray,
        robot_x: float,
        robot_y: float,
        robot_z: float = 0.0,
    ) -> Tuple[int, int]:
        """Integrate one deskewed 3D pointcloud frame (in odom coordinates).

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

        any_mask = occ_mask | free_mask
        if not np.any(any_mask):
            self.mark_robot_footprint(robot_x, robot_y)
            return 0, 0

        used_x = x[any_mask]
        used_y = y[any_mask]
        self._ensure_bounds(
            min(float(used_x.min()), robot_x - self.robot_clear_radius),
            max(float(used_x.max()), robot_x + self.robot_clear_radius),
            min(float(used_y.min()), robot_y - self.robot_clear_radius),
            max(float(used_y.max()), robot_y + self.robot_clear_radius),
        )

        occ_count = 0
        free_count = 0
        uniq_occ = np.empty(0, dtype=np.int64)

        if np.any(occ_mask):
            gx = np.floor((x[occ_mask] - self.origin_x) * self.inv_res).astype(np.int64)
            gy = np.floor((y[occ_mask] - self.origin_y) * self.inv_res).astype(np.int64)
            inb = (gx >= 0) & (gx < self.width) & (gy >= 0) & (gy < self.height)
            if np.any(inb):
                flat = gy[inb] * self.width + gx[inb]
                uniq_occ = np.unique(flat)
                occ_flat = self.occ_hits.ravel()
                occ_flat[uniq_occ] = np.minimum(
                    occ_flat[uniq_occ].astype(np.uint32) + 1, 60000
                ).astype(np.uint16)
                occ_count = int(uniq_occ.size)

        if np.any(free_mask):
            gx = np.floor((x[free_mask] - self.origin_x) * self.inv_res).astype(np.int64)
            gy = np.floor((y[free_mask] - self.origin_y) * self.inv_res).astype(np.int64)
            inb = (gx >= 0) & (gx < self.width) & (gy >= 0) & (gy < self.height)
            if np.any(inb):
                flat = gy[inb] * self.width + gx[inb]
                uniq_free = np.unique(flat)
                if uniq_occ.size > 0:
                    uniq_free = uniq_free[
                        np.isin(uniq_free, uniq_occ, assume_unique=True, invert=True)
                    ]
                if uniq_free.size > 0:
                    free_flat = self.free_hits.ravel()
                    free_flat[uniq_free] = np.minimum(
                        free_flat[uniq_free].astype(np.uint32) + 1, 60000
                    ).astype(np.uint16)
                    free_count = int(uniq_free.size)

        self.mark_robot_footprint(robot_x, robot_y)
        self.frame_count += 1
        self.dirty = True
        return occ_count, free_count

    def build_occupancy_grid(self) -> Optional[Tuple[np.ndarray, float, float]]:
        """Generate a clean, tightly-cropped int8 occupancy grid (-1, 0, 100).

        Returns (grid_2d_int8, cropped_origin_x, cropped_origin_y), or None if empty.
        """
        if not self.initialized or self.occ_hits is None or self.free_hits is None:
            return None

        occ_raw = self.occ_hits >= self.min_occ_hits
        free_raw = self.free_hits >= self.min_free_hits
        active = occ_raw | free_raw
        if not np.any(active):
            return None

        # Crop to active bounding box + padding so morphology & ROS messages stay fast
        ys, xs = np.nonzero(active)
        pad = self.crop_padding_cells
        y0 = max(0, int(ys.min()) - pad)
        y1 = min(self.height, int(ys.max()) + pad + 1)
        x0 = max(0, int(xs.min()) - pad)
        x1 = min(self.width, int(xs.max()) + pad + 1)

        occ_sub = self.occ_hits[y0:y1, x0:x1]
        free_sub = self.free_hits[y0:y1, x0:x1]

        occ = occ_sub >= self.min_occ_hits
        occ_strong = occ_sub >= self.strong_occ_hits

        # 1. Isolated speckle removal (keep walls with neighbor support or strong hit count)
        if self.min_occ_neighbors > 0:
            nb = _neighbor_sum_3x3(occ)
            occ_clean = (occ & (nb >= self.min_occ_neighbors)) | occ_strong
        else:
            occ_clean = occ

        # 2. Bridge 1-pixel hairline wall gaps between opposite occupied cells
        if self.close_wall_gaps:
            occ_clean = occ_clean | _opposite_pair_bridge(occ_clean)

        # 3. Free space + gentle unknown hole filling (never overwrites occupied walls)
        free_clean = (free_sub >= self.min_free_hits) & (~occ_clean)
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

def extract_xyz_from_pointcloud2(msg: 'PointCloud2') -> Optional[Tuple[np.ndarray, np.ndarray, np.ndarray]]:
    """Zero-copy extract FLOAT32 (x, y, z) arrays from a ROS 2 PointCloud2."""
    point_step = int(msg.point_step)
    if point_step < 12:
        return None

    offsets: Dict[str, int] = {}
    for field in msg.fields:
        if (
            field.name in ('x', 'y', 'z')
            and field.datatype == PointField.FLOAT32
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
        """ROS 2 node accumulating /utlidar/cloud_deskewed into /map."""

        def __init__(self) -> None:
            super().__init__('voxel_grid_mapper')

            self.declare_parameter('cloud_topic', '/utlidar/cloud_deskewed')
            self.declare_parameter('pose_topic', '/utlidar/robot_pose')
            self.declare_parameter('map_topic', '/map')
            self.declare_parameter('map_frame', 'map')
            self.declare_parameter('odom_frame', 'odom')
            self.declare_parameter('publish_static_map_odom_tf', True)

            self.declare_parameter('resolution', 0.05)
            self.declare_parameter('initial_size_m', 24.0)
            self.declare_parameter('expand_step_m', 12.0)
            self.declare_parameter('max_grid_cells', 4000)

            self.declare_parameter('obstacle_min_z', 0.25)
            self.declare_parameter('obstacle_max_z', 1.35)
            self.declare_parameter('ground_min_z', -0.35)
            self.declare_parameter('ground_max_z', 0.18)

            self.declare_parameter('min_range', 0.30)
            self.declare_parameter('max_occ_range', 10.0)
            self.declare_parameter('max_free_range', 12.0)
            self.declare_parameter('robot_clear_radius', 0.55)

            self.declare_parameter('min_occ_hits', 3)
            self.declare_parameter('strong_occ_hits', 8)
            self.declare_parameter('min_free_hits', 1)
            self.declare_parameter('min_occ_neighbors', 1)
            self.declare_parameter('close_wall_gaps', True)
            self.declare_parameter('free_fill_iters', 2)
            self.declare_parameter('track_robot_z', False)

            self.declare_parameter('publish_rate_hz', 1.0)
            self.declare_parameter('stationary_max_frames', 12)
            self.declare_parameter('stationary_move_thresh_m', 0.05)
            self.declare_parameter('stationary_yaw_thresh_rad', 0.05)

            cloud_topic = str(self.get_parameter('cloud_topic').value).strip() or '/utlidar/cloud_deskewed'
            pose_topic = str(self.get_parameter('pose_topic').value).strip() or '/utlidar/robot_pose'
            map_topic = str(self.get_parameter('map_topic').value).strip() or '/map'
            self.map_frame = str(self.get_parameter('map_frame').value).strip() or 'map'
            self.odom_frame = str(self.get_parameter('odom_frame').value).strip() or 'odom'
            publish_tf = bool(self.get_parameter('publish_static_map_odom_tf').value)

            self.stationary_max_frames = max(1, int(self.get_parameter('stationary_max_frames').value))
            self.stationary_move_thresh = float(self.get_parameter('stationary_move_thresh_m').value)
            self.stationary_yaw_thresh = float(self.get_parameter('stationary_yaw_thresh_rad').value)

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
                min_occ_hits=int(self.get_parameter('min_occ_hits').value),
                strong_occ_hits=int(self.get_parameter('strong_occ_hits').value),
                min_free_hits=int(self.get_parameter('min_free_hits').value),
                min_occ_neighbors=int(self.get_parameter('min_occ_neighbors').value),
                close_wall_gaps=bool(self.get_parameter('close_wall_gaps').value),
                free_fill_iters=int(self.get_parameter('free_fill_iters').value),
                track_robot_z=bool(self.get_parameter('track_robot_z').value),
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

            # Static identity map -> odom TF (Go2 LIO already stabilizes odom)
            self._static_tf_broadcaster = None
            if publish_tf and self.map_frame != self.odom_frame:
                self._static_tf_broadcaster = StaticTransformBroadcaster(self)
                tf_msg = TransformStamped()
                tf_msg.header.stamp = self.get_clock().now().to_msg()
                tf_msg.header.frame_id = self.map_frame
                tf_msg.child_frame_id = self.odom_frame
                tf_msg.transform.rotation.w = 1.0
                self._static_tf_broadcaster.sendTransform(tf_msg)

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
                'voxel_grid_mapper ready: cloud=%s pose=%s -> %s '
                '(res=%.2fm, occ_z=[%.2f,%.2f], ground_z=[%.2f,%.2f], '
                'occ_range=%.1fm, free_range=%.1fm, min_hits=%d)'
                % (
                    cloud_topic,
                    pose_topic,
                    map_topic,
                    self.acc.resolution,
                    self.acc.obstacle_min_z,
                    self.acc.obstacle_max_z,
                    self.acc.ground_min_z,
                    self.acc.ground_max_z,
                    math.sqrt(self.acc.max_occ_range_sq),
                    math.sqrt(self.acc.max_free_range_sq),
                    self.acc.min_occ_hits,
                )
            )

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
                dyaw = abs(math.atan2(math.sin(ryaw - self._anchor_yaw), math.cos(ryaw - self._anchor_yaw)))
                if moved >= self.stationary_move_thresh or dyaw >= self.stationary_yaw_thresh:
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
                self.acc.integrate_points(x, y, z, rx, ry, rz)

        def _on_publish_timer(self) -> None:
            t0 = time.monotonic()
            with self._lock:
                if not self.acc.dirty:
                    return
                built = self.acc.build_occupancy_grid()
                self.acc.dirty = False
                frames = self.acc.frame_count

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
                    'Published /map %dx%d (free=%.1f m^2, occ=%d cells, frames=%d, build=%.1f ms)'
                    % (width, height, free_m2, occ_cells, frames, elapsed_ms)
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
