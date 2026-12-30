#!/usr/bin/env python3
"""Zero-dependency 2D polygon geometry and grid rasterization utilities.

Compatible with Python 3.8+ using only the standard library (math) and numpy.
"""

import math
from typing import Any, Dict, List, Optional, Sequence, Tuple

try:
    import numpy as np
except ImportError:  # pragma: no cover - allow pure-Python polygon helpers without numpy
    np = None  # type: ignore[assignment]


_BOUNDARY_EPS = 1e-9


def quaternion_to_yaw(qx: float, qy: float, qz: float, qw: float) -> float:
    """Convert a quaternion (x, y, z, w) into planar yaw angle in radians."""
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


def validate_polygon(points: Any) -> List[List[float]]:
    """Validate polygon vertices and return normalized [[x, y], ...] float pairs.

    Raises ValueError if fewer than 3 valid finite [x, y] vertices are provided.
    """
    if not isinstance(points, (list, tuple)) or len(points) < 3:
        raise ValueError('Polygon must be a sequence of at least 3 [x, y] vertices.')

    normalized: List[List[float]] = []
    for idx, pt in enumerate(points):
        if not isinstance(pt, (list, tuple)) or len(pt) != 2:
            raise ValueError('Polygon vertex %d must be a [x, y] pair.' % idx)
        raw_x, raw_y = pt[0], pt[1]
        if isinstance(raw_x, bool) or isinstance(raw_y, bool):
            raise ValueError('Polygon vertex %d coordinates must be numeric, not bool.' % idx)
        try:
            x = float(raw_x)
            y = float(raw_y)
        except (TypeError, ValueError) as exc:
            raise ValueError('Polygon vertex %d has non-numeric coordinates.' % idx) from exc
        if not (math.isfinite(x) and math.isfinite(y)):
            raise ValueError('Polygon vertex %d contains non-finite coordinate.' % idx)
        normalized.append([x, y])

    return normalized


def _point_on_segment(
    px: float,
    py: float,
    x1: float,
    y1: float,
    x2: float,
    y2: float,
    eps: float = _BOUNDARY_EPS,
) -> bool:
    dx = x2 - x1
    dy = y2 - y1
    seg_len2 = dx * dx + dy * dy
    if seg_len2 <= eps * eps:
        return (px - x1) ** 2 + (py - y1) ** 2 <= eps * eps
    t = ((px - x1) * dx + (py - y1) * dy) / seg_len2
    if t < 0.0:
        t = 0.0
    elif t > 1.0:
        t = 1.0
    proj_x = x1 + t * dx
    proj_y = y1 + t * dy
    return (px - proj_x) ** 2 + (py - proj_y) ** 2 <= eps * eps


def point_in_polygon(x: float, y: float, polygon: Sequence[Sequence[float]]) -> bool:
    """Return True if point (x, y) is inside or on the boundary of polygon."""
    if not (math.isfinite(x) and math.isfinite(y)):
        return False
    n = len(polygon)
    if n < 3:
        return False

    inside = False
    x1 = float(polygon[-1][0])
    y1 = float(polygon[-1][1])
    for pt in polygon:
        x2 = float(pt[0])
        y2 = float(pt[1])

        if _point_on_segment(x, y, x1, y1, x2, y2):
            return True

        if (y1 > y) != (y2 > y):
            x_intersect = x1 + (y - y1) * (x2 - x1) / (y2 - y1)
            if x < x_intersect:
                inside = not inside

        x1, y1 = x2, y2

    return inside


def _point_segment_distance_sq(
    px: float,
    py: float,
    x1: float,
    y1: float,
    x2: float,
    y2: float,
) -> float:
    dx = x2 - x1
    dy = y2 - y1
    seg_len2 = dx * dx + dy * dy
    if seg_len2 <= _BOUNDARY_EPS * _BOUNDARY_EPS:
        return (px - x1) ** 2 + (py - y1) ** 2
    t = ((px - x1) * dx + (py - y1) * dy) / seg_len2
    if t < 0.0:
        t = 0.0
    elif t > 1.0:
        t = 1.0
    proj_x = x1 + t * dx
    proj_y = y1 + t * dy
    return (px - proj_x) ** 2 + (py - proj_y) ** 2


def point_in_any_zone(x: float, y: float, zones: Sequence[Dict[str, Any]]) -> Optional[str]:
    """Return the first keepout zone id containing (x, y), or None."""
    if not (math.isfinite(x) and math.isfinite(y)):
        return None
    for zone in zones:
        if not isinstance(zone, dict):
            continue
        pts = zone.get('points')
        if not isinstance(pts, (list, tuple)) or len(pts) < 3:
            continue
        if point_in_polygon(x, y, pts):
            return str(zone.get('id', ''))
    return None


def point_near_any_zone(
    x: float,
    y: float,
    zones: Sequence[Dict[str, Any]],
    margin_m: float = 0.32,
) -> Optional[Tuple[str, float]]:
    """Check if (x, y) is inside or within margin_m of any keepout polygon.

    Returns (zone_id, distance_m) where distance_m == 0.0 means inside/on boundary,
    0.0 < distance_m <= margin_m means within inflation collision margin, or None.
    """
    if not (math.isfinite(x) and math.isfinite(y)):
        return None
    margin = max(0.0, float(margin_m))
    margin_sq = margin * margin

    best_hit: Optional[Tuple[str, float]] = None
    for zone in zones:
        if not isinstance(zone, dict):
            continue
        pts = zone.get('points')
        if not isinstance(pts, (list, tuple)) or len(pts) < 3:
            continue
        zid = str(zone.get('id', ''))
        if point_in_polygon(x, y, pts):
            return (zid, 0.0)
        if margin <= 0.0:
            continue

        min_d2 = float('inf')
        x1 = float(pts[-1][0])
        y1 = float(pts[-1][1])
        for pt in pts:
            x2 = float(pt[0])
            y2 = float(pt[1])
            d2 = _point_segment_distance_sq(x, y, x1, y1, x2, y2)
            if d2 < min_d2:
                min_d2 = d2
            x1, y1 = x2, y2

        if min_d2 <= margin_sq:
            dist = math.sqrt(max(0.0, min_d2))
            if best_hit is None or dist < best_hit[1]:
                best_hit = (zid, dist)

    return best_hit


def rasterize_zones_onto_grid(
    width: int,
    height: int,
    resolution: float,
    origin_x: float,
    origin_y: float,
    origin_yaw: float,
    zones: Sequence[Dict[str, Any]],
) -> Any:
    """Rasterize polygon keepout zones into an int8 (height, width) mask.

    Cells inside or on the boundary of any zone are set to 100; outside cells remain 0.
    Supports arbitrary map origin rotation (origin_yaw) via inverse rigid transform.
    """
    if np is None:
        raise RuntimeError('numpy is required for rasterize_zones_onto_grid.')
    mask = np.zeros((int(height), int(width)), dtype=np.int8)
    if width <= 0 or height <= 0 or resolution <= 0.0 or not zones:
        return mask

    cos_yaw = math.cos(origin_yaw)
    sin_yaw = math.sin(origin_yaw)
    inv_res = 1.0 / float(resolution)
    edge_eps2 = (1e-9 * inv_res) ** 2
    if edge_eps2 < 1e-18:
        edge_eps2 = 1e-18

    for zone in zones:
        if not isinstance(zone, dict):
            continue
        pts = zone.get('points')
        if not isinstance(pts, (list, tuple)) or len(pts) < 3:
            continue

        # Transform world polygon vertices into continuous grid coordinates (u=col, v=row).
        poly_u: List[float] = []
        poly_v: List[float] = []
        valid = True
        for pt in pts:
            if not isinstance(pt, (list, tuple)) or len(pt) != 2:
                valid = False
                break
            wx = float(pt[0])
            wy = float(pt[1])
            if not (math.isfinite(wx) and math.isfinite(wy)):
                valid = False
                break
            dx = wx - origin_x
            dy = wy - origin_y
            gx = cos_yaw * dx + sin_yaw * dy
            gy = -sin_yaw * dx + cos_yaw * dy
            poly_u.append(gx * inv_res)
            poly_v.append(gy * inv_res)

        if not valid or len(poly_u) < 3:
            continue

        col_min = max(0, int(math.floor(min(poly_u))) - 1)
        col_max = min(width - 1, int(math.ceil(max(poly_u))) + 1)
        row_min = max(0, int(math.floor(min(poly_v))) - 1)
        row_max = min(height - 1, int(math.ceil(max(poly_v))) + 1)

        if col_min > col_max or row_min > row_max:
            continue

        cols = np.arange(col_min, col_max + 1, dtype=np.float64) + 0.5
        rows = np.arange(row_min, row_max + 1, dtype=np.float64) + 0.5
        uu, vv = np.meshgrid(cols, rows)

        inside = np.zeros(uu.shape, dtype=bool)
        on_edge = np.zeros(uu.shape, dtype=bool)

        u1 = poly_u[-1]
        v1 = poly_v[-1]
        for u2, v2 in zip(poly_u, poly_v):
            du = u2 - u1
            dv = v2 - v1
            seg_len2 = du * du + dv * dv

            if seg_len2 <= 1e-18:
                dist2 = (uu - u1) ** 2 + (vv - v1) ** 2
                on_edge |= dist2 <= edge_eps2
            else:
                t = ((uu - u1) * du + (vv - v1) * dv) / seg_len2
                np.clip(t, 0.0, 1.0, out=t)
                proj_u = u1 + t * du
                proj_v = v1 + t * dv
                dist2 = (uu - proj_u) ** 2 + (vv - proj_v) ** 2
                on_edge |= dist2 <= edge_eps2

            if v1 != v2:
                cond_y = (v1 > vv) ^ (v2 > vv)
                if np.any(cond_y):
                    u_intersect = u1 + (vv - v1) * (du / dv)
                    inside ^= cond_y & (uu < u_intersect)

            u1, v1 = u2, v2

        hit = inside | on_edge
        if np.any(hit):
            sub = mask[row_min:row_max + 1, col_min:col_max + 1]
            sub[hit] = 100

    return mask


def sample_keepout_zones_as_points(
    zones: Sequence[Dict[str, Any]],
    center_xy: Optional[Tuple[float, float]] = None,
    radius_m: float = 24.0,
    edge_spacing_m: float = 0.15,
    interior_spacing_m: float = 0.80,
    z_height: float = 0.40,
    max_points: int = 4000,
) -> Any:
    """Sample polygon keepout boundaries (and sparse interior) near `center_xy` as (N, 3) float32.

    Used in map-free outdoor rolling-window Nav2 where ROS 2 Foxy StaticLayer cannot
    safely resize inside a rolling costmap: publishing nearby keepout zones as a
    compact PointCloud2 (`/keepout/cloud`) injects crisp lethal obstacles into both
    rolling `global_costmap` and `local_costmap` with negligible memory/DDS cost.
    """
    if np is None:
        raise RuntimeError('numpy is required for sample_keepout_zones_as_points.')
    if not zones:
        return np.empty((0, 3), dtype=np.float32)

    step_edge = max(0.05, float(edge_spacing_m))
    step_int = max(0.20, float(interior_spacing_m))
    r_lim = max(1.0, float(radius_m))
    r_lim2 = r_lim * r_lim
    cx = float(center_xy[0]) if center_xy is not None else None
    cy = float(center_xy[1]) if center_xy is not None else None

    xs: List[float] = []
    ys: List[float] = []

    for zone in zones:
        if not isinstance(zone, dict):
            continue
        pts = zone.get('points')
        if not isinstance(pts, (list, tuple)) or len(pts) < 3:
            continue

        poly_x = [float(p[0]) for p in pts]
        poly_y = [float(p[1]) for p in pts]
        min_x, max_x = min(poly_x), max(poly_x)
        min_y, max_y = min(poly_y), max(poly_y)

        # Fast AABB rejection if zone is completely outside crop circle
        if cx is not None and cy is not None:
            near_x = min(max(cx, min_x), max_x)
            near_y = min(max(cy, min_y), max_y)
            if (cx - near_x) ** 2 + (cy - near_y) ** 2 > r_lim2:
                continue

        # 1. Sample polygon perimeter edges densely
        n = len(pts)
        for i in range(n):
            x1, y1 = poly_x[i], poly_y[i]
            x2, y2 = poly_x[(i + 1) % n], poly_y[(i + 1) % n]
            seg_len = math.hypot(x2 - x1, y2 - y1)
            steps = max(1, int(math.ceil(seg_len / step_edge)))
            for k in range(steps):
                t = k / float(steps)
                px = x1 + t * (x2 - x1)
                py = y1 + t * (y2 - y1)
                if cx is not None and cy is not None:
                    if (px - cx) ** 2 + (py - cy) ** 2 > r_lim2:
                        continue
                xs.append(px)
                ys.append(py)
                if len(xs) >= max_points:
                    break
            if len(xs) >= max_points:
                break

        if len(xs) >= max_points:
            break

        # 2. Sample sparse interior grid clipped to crop window so planner cannot cut inside
        gx_min = max(min_x, cx - r_lim) if cx is not None else min_x
        gx_max = min(max_x, cx + r_lim) if cx is not None else max_x
        gy_min = max(min_y, cy - r_lim) if cy is not None else min_y
        gy_max = min(max_y, cy + r_lim) if cy is not None else max_y
        if gx_min <= gx_max and gy_min <= gy_max:
            gx = gx_min + 0.5 * step_int
            while gx <= gx_max and len(xs) < max_points:
                gy = gy_min + 0.5 * step_int
                while gy <= gy_max and len(xs) < max_points:
                    if cx is None or ((gx - cx) ** 2 + (gy - cy) ** 2 <= r_lim2):
                        if point_in_polygon(gx, gy, pts):
                            xs.append(gx)
                            ys.append(gy)
                    gy += step_int
                gx += step_int

    if not xs:
        return np.empty((0, 3), dtype=np.float32)

    out = np.empty((len(xs), 3), dtype=np.float32)
    out[:, 0] = np.asarray(xs, dtype=np.float32)
    out[:, 1] = np.asarray(ys, dtype=np.float32)
    out[:, 2] = float(z_height)
    return out


def world_points_to_body(
    pts_world: Any,
    robot_x: float,
    robot_y: float,
    robot_yaw: float,
) -> Any:
    """Transform (N, 3) map-frame points into planar robot `base_link` frame.

    Publishing `/keepout/cloud` in `base_link` ensures Nav2's `obstacle_range`
    is measured from the robot (not the map origin), so keepout zones work at
    any distance (e.g. 281m+ parks) from the map origin.
    """
    if np is None:
        raise RuntimeError('numpy is required for world_points_to_body.')
    arr = np.asarray(pts_world, dtype=np.float32).reshape((-1, 3))
    if arr.shape[0] == 0:
        return arr
    dx = arr[:, 0] - float(robot_x)
    dy = arr[:, 1] - float(robot_y)
    cos_y = math.cos(float(robot_yaw))
    sin_y = math.sin(float(robot_yaw))
    out = np.empty_like(arr)
    out[:, 0] = cos_y * dx + sin_y * dy
    out[:, 1] = -sin_y * dx + cos_y * dy
    out[:, 2] = arr[:, 2]
    return out
