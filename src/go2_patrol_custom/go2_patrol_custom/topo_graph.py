#!/usr/bin/env python3
"""Pure-Python topological road network graph & auto-segmenting router.

Designed for large outdoor parks (e.g. 281m x 214m gardens with ponds/buildings)
and open airfield validation without requiring a giant static 2D OccupancyGrid.

Key features:
1. Directed/bidirectional road graph stored in `data/topo_graph.json`:
   - Nodes: `{id, name, x, y, yaw?, meta?}` in `map` frame.
   - Edges: `{from, to, bidirectional, enabled, terrain, cost_factor, max_speed, width_m}`.
2. Keepout-aware Dijkstra shortest-path routing (automatically skips disabled
   edges or edges whose sampled points enter hard keepout zones).
3. Rolling-window leg densification: splits long road edges into intermediate
   transit subgoals spaced <= `max_leg_length_m` (default 14.0 m) so every Nav2
   target lies well inside a 30-36 m rolling global costmap.
4. Heading-aligned transit poses + dynamic per-leg timeout estimation.
"""

from __future__ import annotations

import heapq
import math
from typing import Any, Dict, List, Optional, Sequence, Tuple

from go2_patrol_custom.geometry_utils import point_near_any_zone


def _is_finite_number(value: Any) -> bool:
    if isinstance(value, bool):
        return False
    try:
        return math.isfinite(float(value))
    except (TypeError, ValueError):
        return False


def validate_topo_node(raw: Any) -> Dict[str, Any]:
    if not isinstance(raw, dict):
        raise ValueError('topo node must be a JSON object.')
    node_id = str(raw.get('id', raw.get('name', ''))).strip()
    if not node_id:
        raise ValueError('topo node requires non-empty id or name.')
    name = str(raw.get('name', node_id)).strip() or node_id
    if 'x' not in raw or 'y' not in raw:
        raise ValueError('topo node requires x and y fields.')
    if not (_is_finite_number(raw['x']) and _is_finite_number(raw['y'])):
        raise ValueError('topo node x and y must be finite numbers.')
    node: Dict[str, Any] = {
        'id': node_id,
        'name': name,
        'x': float(raw['x']),
        'y': float(raw['y']),
    }
    if 'yaw' in raw and raw['yaw'] is not None:
        if not _is_finite_number(raw['yaw']):
            raise ValueError('topo node yaw must be a finite number.')
        node['yaw'] = float(raw['yaw'])
    if 'meta' in raw and raw['meta'] is not None:
        if not isinstance(raw['meta'], dict):
            raise ValueError('topo node meta must be a JSON object.')
        node['meta'] = raw['meta']
    return node


def validate_topo_edge(raw: Any) -> Dict[str, Any]:
    if not isinstance(raw, dict):
        raise ValueError('topo edge must be a JSON object.')
    src = str(raw.get('from', '')).strip()
    dst = str(raw.get('to', '')).strip()
    if not src or not dst:
        raise ValueError('topo edge requires non-empty from and to node ids.')
    if src == dst:
        raise ValueError('topo edge cannot connect a node to itself (%s).' % src)

    cost_factor = float(raw.get('cost_factor', 1.0))
    if not math.isfinite(cost_factor) or cost_factor <= 0.0:
        raise ValueError('topo edge cost_factor must be > 0.')

    max_speed = float(raw.get('max_speed', 0.70))
    if not math.isfinite(max_speed) or max_speed <= 0.05:
        max_speed = 0.70

    width_m = float(raw.get('width_m', 2.0))
    if not math.isfinite(width_m) or width_m <= 0.2:
        width_m = 2.0

    terrain = str(raw.get('terrain', 'flat')).strip().lower() or 'flat'
    return {
        'from': src,
        'to': dst,
        'bidirectional': bool(raw.get('bidirectional', True)),
        'enabled': bool(raw.get('enabled', True)),
        'terrain': terrain,
        'cost_factor': round(cost_factor, 4),
        'max_speed': round(max_speed, 3),
        'width_m': round(width_m, 2),
    }


def segment_violates_keepout(
    x1: float,
    y1: float,
    x2: float,
    y2: float,
    keepout_zones: Sequence[Dict[str, Any]],
    margin_m: float = 0.30,
    sample_step_m: float = 0.50,
) -> bool:
    """Return True if any sampled point along segment (x1,y1)->(x2,y2) violates keepout."""
    if not keepout_zones:
        return False
    dist = math.hypot(x2 - x1, y2 - y1)
    steps = max(1, int(math.ceil(dist / max(0.10, float(sample_step_m)))))
    for i in range(steps + 1):
        t = i / float(steps)
        px = x1 + t * (x2 - x1)
        py = y1 + t * (y2 - y1)
        if point_near_any_zone(px, py, keepout_zones, margin_m) is not None:
            return True
    return False


class TopoGraph:
    """In-memory topological road network with shortest-path and leg densification."""

    def __init__(
        self,
        nodes: Optional[Sequence[Dict[str, Any]]] = None,
        edges: Optional[Sequence[Dict[str, Any]]] = None,
    ) -> None:
        self.nodes: Dict[str, Dict[str, Any]] = {}
        self.edges: List[Dict[str, Any]] = []
        if nodes:
            for item in nodes:
                self.upsert_node(item)
        if edges:
            for item in edges:
                self.upsert_edge(item)

    def upsert_node(self, raw: Dict[str, Any]) -> Dict[str, Any]:
        node = validate_topo_node(raw)
        self.nodes[node['id']] = node
        return node

    def delete_node(self, node_id: str) -> bool:
        nid = str(node_id).strip()
        if nid not in self.nodes:
            return False
        del self.nodes[nid]
        self.edges = [e for e in self.edges if e['from'] != nid and e['to'] != nid]
        return True

    def upsert_edge(self, raw: Dict[str, Any]) -> Dict[str, Any]:
        edge = validate_topo_edge(raw)
        if edge['from'] not in self.nodes or edge['to'] not in self.nodes:
            raise ValueError(
                'Edge references unknown node(s): %s -> %s' % (edge['from'], edge['to'])
            )
        for idx, existing in enumerate(self.edges):
            same_dir = existing['from'] == edge['from'] and existing['to'] == edge['to']
            rev_dir = existing['from'] == edge['to'] and existing['to'] == edge['from']
            if same_dir or (rev_dir and (existing['bidirectional'] or edge['bidirectional'])):
                self.edges[idx] = edge
                return edge
        self.edges.append(edge)
        return edge

    def delete_edge(self, src: str, dst: str) -> bool:
        s = str(src).strip()
        d = str(dst).strip()
        before = len(self.edges)
        self.edges = [
            e
            for e in self.edges
            if not (
                (e['from'] == s and e['to'] == d)
                or (e['bidirectional'] and e['from'] == d and e['to'] == s)
            )
        ]
        return len(self.edges) != before

    def resolve_node_id(self, query: str) -> Optional[str]:
        """Resolve a node by exact id first, then by exact name."""
        key = str(query).strip()
        if not key:
            return None
        if key in self.nodes:
            return key
        for nid, node in self.nodes.items():
            if node.get('name') == key:
                return nid
        return None

    def find_nearest_node(
        self,
        x: float,
        y: float,
        max_dist_m: Optional[float] = None,
        keepout_zones: Sequence[Dict[str, Any]] = (),
        keepout_margin_m: float = 0.30,
    ) -> Optional[Tuple[str, float]]:
        """Find nearest graph node to (x, y) whose direct approach does not cross keepout."""
        best_id: Optional[str] = None
        best_dist = float('inf')
        for nid, node in self.nodes.items():
            d = math.hypot(node['x'] - x, node['y'] - y)
            if max_dist_m is not None and d > max_dist_m:
                continue
            if d < best_dist:
                if keepout_zones and segment_violates_keepout(
                    x, y, node['x'], node['y'], keepout_zones, margin_m=keepout_margin_m
                ):
                    continue
                best_dist = d
                best_id = nid
        if best_id is None:
            return None
        return (best_id, best_dist)

    def _build_adjacency(
        self,
        keepout_zones: Sequence[Dict[str, Any]] = (),
        keepout_margin_m: float = 0.30,
    ) -> Dict[str, List[Tuple[str, float, Dict[str, Any]]]]:
        adj: Dict[str, List[Tuple[str, float, Dict[str, Any]]]] = {
            nid: [] for nid in self.nodes
        }
        for edge in self.edges:
            if not edge.get('enabled', True):
                continue
            u = edge['from']
            v = edge['to']
            if u not in self.nodes or v not in self.nodes:
                continue
            nu = self.nodes[u]
            nv = self.nodes[v]
            if keepout_zones and segment_violates_keepout(
                nu['x'], nu['y'], nv['x'], nv['y'], keepout_zones, margin_m=keepout_margin_m
            ):
                continue
            dist = math.hypot(nv['x'] - nu['x'], nv['y'] - nu['y'])
            weight = dist * float(edge.get('cost_factor', 1.0))
            adj[u].append((v, weight, edge))
            if edge.get('bidirectional', True):
                adj[v].append((u, weight, edge))
        return adj

    def shortest_path(
        self,
        start_id: str,
        goal_id: str,
        keepout_zones: Sequence[Dict[str, Any]] = (),
        keepout_margin_m: float = 0.30,
    ) -> Optional[Tuple[List[str], float]]:
        """Run Dijkstra from start_id to goal_id; returns `(node_ids, total_distance_m)`."""
        if start_id not in self.nodes or goal_id not in self.nodes:
            return None
        if start_id == goal_id:
            return ([start_id], 0.0)

        adj = self._build_adjacency(keepout_zones, keepout_margin_m)
        dist_cost: Dict[str, float] = {start_id: 0.0}
        geom_dist: Dict[str, float] = {start_id: 0.0}
        prev: Dict[str, str] = {}
        pq: List[Tuple[float, str]] = [(0.0, start_id)]

        while pq:
            cur_cost, u = heapq.heappop(pq)
            if cur_cost > dist_cost.get(u, float('inf')) + 1e-9:
                continue
            if u == goal_id:
                break
            nu = self.nodes[u]
            for v, weight, _edge in adj.get(u, ()):
                nc = cur_cost + weight
                if nc < dist_cost.get(v, float('inf')) - 1e-9:
                    dist_cost[v] = nc
                    nv = self.nodes[v]
                    geom_dist[v] = geom_dist[u] + math.hypot(nv['x'] - nu['x'], nv['y'] - nu['y'])
                    prev[v] = u
                    heapq.heappush(pq, (nc, v))

        if goal_id not in prev:
            return None

        path: List[str] = []
        cur = goal_id
        while cur != start_id:
            path.append(cur)
            cur = prev[cur]
        path.append(start_id)
        path.reverse()
        return (path, geom_dist[goal_id])

    def build_segmented_legs(
        self,
        start_xy: Tuple[float, float],
        target_node_query: str,
        max_leg_length_m: float = 14.0,
        max_snap_dist_m: float = 25.0,
        keepout_zones: Sequence[Dict[str, Any]] = (),
        keepout_margin_m: float = 0.30,
        min_leg_timeout_sec: float = 30.0,
        nominal_speed_mps: float = 0.30,
    ) -> Tuple[Optional[List[Dict[str, Any]]], str]:
        """Plan a segmented rolling-window leg list from `start_xy` to `target_node_query`.

        Returns `(legs, error_reason)`. Each leg dict has:
          `{label, node_id, x, y, yaw, is_transit, dist_m, timeout_sec, terrain}`.
        """
        goal_id = self.resolve_node_id(target_node_query)
        if goal_id is None:
            return (None, 'TOPO_NODE_NOT_FOUND')

        sx, sy = float(start_xy[0]), float(start_xy[1])
        snap = self.find_nearest_node(
            sx,
            sy,
            max_dist_m=max_snap_dist_m,
            keepout_zones=keepout_zones,
            keepout_margin_m=keepout_margin_m,
        )
        if snap is None:
            return (None, 'TOPO_START_TOO_FAR')

        start_id, snap_dist = snap
        sp = self.shortest_path(
            start_id,
            goal_id,
            keepout_zones=keepout_zones,
            keepout_margin_m=keepout_margin_m,
        )
        if sp is None:
            return (None, 'TOPO_NO_PATH')

        node_ids, _total_d = sp

        # Build edge metadata lookup
        edge_meta: Dict[Tuple[str, str], Dict[str, Any]] = {}
        for e in self.edges:
            if not e.get('enabled', True):
                continue
            edge_meta[(e['from'], e['to'])] = e
            if e.get('bidirectional', True):
                edge_meta[(e['to'], e['from'])] = e

        # If robot is already very close to start_id and there is a next node, skip redundant start hop
        waypoints_raw: List[Tuple[str, float, float, Optional[float], str]] = []
        if snap_dist > 1.2 or len(node_ids) == 1:
            n0 = self.nodes[node_ids[0]]
            waypoints_raw.append(
                (n0['id'], n0['x'], n0['y'], n0.get('yaw'), 'approach')
            )
        for i in range(1, len(node_ids)):
            u = node_ids[i - 1]
            v = node_ids[i]
            nv = self.nodes[v]
            terrain = str(edge_meta.get((u, v), {}).get('terrain', 'flat'))
            waypoints_raw.append((nv['id'], nv['x'], nv['y'], nv.get('yaw'), terrain))

        # Densify any leg exceeding max_leg_length_m so every goal stays inside rolling window
        max_seg = max(2.0, float(max_leg_length_m))
        eff_speed = max(0.10, float(nominal_speed_mps))
        legs: List[Dict[str, Any]] = []

        prev_x, prev_y = sx, sy
        total_raw = len(waypoints_raw)
        for idx, (nid, nx, ny, node_yaw, terrain) in enumerate(waypoints_raw):
            is_final_node = idx == (total_raw - 1)
            seg_dist = math.hypot(nx - prev_x, ny - prev_y)
            n_sub = max(1, int(math.ceil(seg_dist / max_seg)))
            heading = math.atan2(ny - prev_y, nx - prev_x) if seg_dist > 1e-3 else 0.0

            for sub_i in range(1, n_sub + 1):
                t = sub_i / float(n_sub)
                lx = prev_x + t * (nx - prev_x)
                ly = prev_y + t * (ny - prev_y)
                is_final_leg = is_final_node and (sub_i == n_sub)
                if is_final_leg and node_yaw is not None:
                    lyaw = float(node_yaw)
                else:
                    lyaw = heading
                sub_dist = seg_dist / float(n_sub)
                timeout = max(float(min_leg_timeout_sec), sub_dist / eff_speed + 25.0)
                node_name = self.nodes[nid].get('name', nid)
                label = (
                    node_name
                    if (sub_i == n_sub)
                    else ('%s#%d/%d' % (node_name, sub_i, n_sub))
                )
                legs.append(
                    {
                        'label': label,
                        'node_id': nid,
                        'x': round(lx, 4),
                        'y': round(ly, 4),
                        'yaw': round(lyaw, 4),
                        'is_transit': not is_final_leg,
                        'dist_m': round(sub_dist, 2),
                        'timeout_sec': round(timeout, 1),
                        'terrain': terrain,
                    }
                )
            prev_x, prev_y = nx, ny

        return (legs, 'OK')

    def to_dict(self) -> Dict[str, Any]:
        return {
            'nodes': list(self.nodes.values()),
            'edges': list(self.edges),
        }

    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> 'TopoGraph':
        nodes = data.get('nodes', []) if isinstance(data, dict) else []
        edges = data.get('edges', []) if isinstance(data, dict) else []
        return cls(nodes=nodes, edges=edges)


def _collect_inflated_keepout_vertices(
    keepout_zones: Sequence[Dict[str, Any]],
    keepout_margin_m: float,
    extra_clearance_m: float = 0.55,
) -> List[Tuple[float, float]]:
    """Generate outward-inflated corner waypoints around keepout polygons for local bypass."""
    offset_m = max(0.30, float(keepout_margin_m) + float(extra_clearance_m))
    candidates: List[Tuple[float, float]] = []

    for zone in keepout_zones:
        if not isinstance(zone, dict):
            continue
        raw_pts = zone.get('points', [])
        if not isinstance(raw_pts, (list, tuple)) or len(raw_pts) < 3:
            continue
        pts: List[Tuple[float, float]] = []
        for p in raw_pts:
            if isinstance(p, (list, tuple)) and len(p) >= 2:
                px, py = float(p[0]), float(p[1])
                if math.isfinite(px) and math.isfinite(py):
                    pts.append((px, py))
        n = len(pts)
        if n < 3:
            continue

        # Normalize winding to CCW so outward normal of edge (u -> v) is (dy, -dx)
        area2 = 0.0
        for i in range(n):
            x0, y0 = pts[i]
            x1, y1 = pts[(i + 1) % n]
            area2 += x0 * y1 - x1 * y0
        if abs(area2) < 1e-6:
            continue
        if area2 < 0.0:
            pts.reverse()

        for i in range(n):
            px0, py0 = pts[(i - 1) % n]
            vx, vy = pts[i]
            px1, py1 = pts[(i + 1) % n]

            e1x, e1y = vx - px0, vy - py0
            e2x, e2y = px1 - vx, py1 - vy
            l1 = math.hypot(e1x, e1y)
            l2 = math.hypot(e2x, e2y)
            if l1 < 1e-6 or l2 < 1e-6:
                continue
            e1x, e1y = e1x / l1, e1y / l1
            e2x, e2y = e2x / l2, e2y / l2

            # Outward normals for CCW polygon
            n1x, n1y = e1y, -e1x
            n2x, n2y = e2y, -e2x
            bx, by = n1x + n2x, n1y + n2y
            blen = math.hypot(bx, by)
            if blen < 1e-6:
                bx, by = n1x, n1y
            else:
                bx, by = bx / blen, by / blen

            cos_half = max(0.35, bx * n1x + by * n1y)
            d = min(offset_m / cos_half, offset_m * 2.4)
            cx = vx + bx * d
            cy = vy + by * d
            if point_near_any_zone(cx, cy, keepout_zones, margin_m=keepout_margin_m + 0.05) is None:
                candidates.append((cx, cy))

    return candidates


def _find_keepout_bypass_polyline(
    start_xy: Tuple[float, float],
    target_xy: Tuple[float, float],
    keepout_zones: Sequence[Dict[str, Any]],
    keepout_margin_m: float,
    max_bypass_extra_m: float = 12.0,
    max_detour_ratio: float = 1.65,
) -> Optional[List[Tuple[float, float]]]:
    """Find a short keepout-free visibility-graph detour around small keepout islands.

    Returns a polyline `[start, ..., target]` if a safe compact bypass exists within
    the detour budget, otherwise None (e.g. giant pond requiring a recorded topo_graph).
    """
    sx, sy = start_xy
    tx, ty = target_xy
    direct_dist = math.hypot(tx - sx, ty - sy)
    if direct_dist < 1e-3:
        return [start_xy, target_xy]

    # Never bypass if target itself is inside/too close to a keepout zone
    if point_near_any_zone(tx, ty, keepout_zones, margin_m=keepout_margin_m) is not None:
        return None

    candidates = _collect_inflated_keepout_vertices(keepout_zones, keepout_margin_m)
    if not candidates:
        return None

    # Keep candidates within a reasonable bounding corridor around start->target
    max_total_len = min(direct_dist + max(1.0, float(max_bypass_extra_m)), direct_dist * float(max_detour_ratio))
    filtered: List[Tuple[float, float]] = []
    for cx, cy in candidates:
        if math.hypot(cx - sx, cy - sy) + math.hypot(tx - cx, ty - cy) <= max_total_len + 2.0:
            filtered.append((cx, cy))
    if not filtered:
        return None

    # Cap node count for predictable <1ms latency even with many polygons
    if len(filtered) > 48:
        filtered.sort(key=lambda p: math.hypot(p[0] - sx, p[1] - sy) + math.hypot(tx - p[0], ty - p[1]))
        filtered = filtered[:48]

    pts = [start_xy] + filtered + [target_xy]
    n_pts = len(pts)
    goal_idx = n_pts - 1

    dist_map: Dict[int, float] = {0: 0.0}
    prev_map: Dict[int, int] = {}
    pq: List[Tuple[float, int]] = [(0.0, 0)]

    while pq:
        cur_d, u = heapq.heappop(pq)
        if cur_d > dist_map.get(u, float('inf')) + 1e-9:
            continue
        if cur_d > max_total_len + 1e-6:
            break
        if u == goal_idx:
            break
        ux, uy = pts[u]
        for v in range(1, n_pts):
            if v == u:
                continue
            vx, vy = pts[v]
            seg_d = math.hypot(vx - ux, vy - uy)
            nd = cur_d + seg_d
            if nd >= dist_map.get(v, float('inf')) - 1e-9 or nd > max_total_len + 1e-6:
                continue
            if segment_violates_keepout(ux, uy, vx, vy, keepout_zones, margin_m=keepout_margin_m):
                continue
            dist_map[v] = nd
            prev_map[v] = u
            heapq.heappush(pq, (nd, v))

    if goal_idx not in prev_map:
        return None

    path_indices: List[int] = []
    cur = goal_idx
    while cur != 0:
        path_indices.append(cur)
        cur = prev_map[cur]
    path_indices.append(0)
    path_indices.reverse()
    return [pts[idx] for idx in path_indices]


def build_direct_segmented_legs(
    start_xy: Tuple[float, float],
    target_xy: Tuple[float, float],
    target_yaw: float,
    label: str,
    max_leg_length_m: float = 14.0,
    keepout_zones: Sequence[Dict[str, Any]] = (),
    keepout_margin_m: float = 0.50,
    min_leg_timeout_sec: float = 30.0,
    nominal_speed_mps: float = 0.30,
    allow_keepout_bypass: bool = True,
    max_bypass_extra_m: float = 12.0,
    max_detour_ratio: float = 1.65,
) -> Tuple[Optional[List[Dict[str, Any]]], str]:
    """Densify a long goal into <= max_leg_length_m rolling-window legs.

    If the straight line crosses a small keepout island and `allow_keepout_bypass`
    is True, automatically computes a compact keepout-free visibility-graph bypass
    around the polygon corners; rejects large impassable detours (e.g. across a
    40m pond) with `PATH_CROSSES_KEEPOUT`.
    """
    sx, sy = float(start_xy[0]), float(start_xy[1])
    tx, ty = float(target_xy[0]), float(target_xy[1])

    polyline: List[Tuple[float, float]] = [(sx, sy), (tx, ty)]
    terrain_tag = 'direct'

    if keepout_zones and segment_violates_keepout(
        sx, sy, tx, ty, keepout_zones, margin_m=keepout_margin_m
    ):
        bypass = (
            _find_keepout_bypass_polyline(
                start_xy=(sx, sy),
                target_xy=(tx, ty),
                keepout_zones=keepout_zones,
                keepout_margin_m=keepout_margin_m,
                max_bypass_extra_m=max_bypass_extra_m,
                max_detour_ratio=max_detour_ratio,
            )
            if allow_keepout_bypass
            else None
        )
        if bypass is None:
            return (None, 'PATH_CROSSES_KEEPOUT')
        polyline = bypass
        terrain_tag = 'direct_bypass'

    max_seg = max(2.0, float(max_leg_length_m))
    eff_speed = max(0.10, float(nominal_speed_mps))

    raw_points: List[Tuple[float, float, float, float]] = []
    for seg_idx in range(len(polyline) - 1):
        ax, ay = polyline[seg_idx]
        bx, by = polyline[seg_idx + 1]
        seg_dist = math.hypot(bx - ax, by - ay)
        if seg_dist < 1e-3 and seg_idx < len(polyline) - 2:
            continue
        n_sub = max(1, int(math.ceil(seg_dist / max_seg)))
        heading = math.atan2(by - ay, bx - ax) if seg_dist > 1e-3 else float(target_yaw)
        sub_dist = seg_dist / float(n_sub)
        for sub_i in range(1, n_sub + 1):
            t = sub_i / float(n_sub)
            lx = ax + t * (bx - ax)
            ly = ay + t * (by - ay)
            raw_points.append((lx, ly, heading, sub_dist))

    if not raw_points:
        raw_points.append((tx, ty, float(target_yaw), 0.0))

    total_legs = len(raw_points)
    legs: List[Dict[str, Any]] = []
    for idx, (lx, ly, heading, sub_dist) in enumerate(raw_points, start=1):
        is_final = idx == total_legs
        lyaw = float(target_yaw) if is_final else heading
        timeout = max(float(min_leg_timeout_sec), sub_dist / eff_speed + 25.0)
        leg_label = label if is_final else ('%s#%d/%d' % (label, idx, total_legs))
        legs.append(
            {
                'label': leg_label,
                'node_id': label,
                'x': round(lx, 4),
                'y': round(ly, 4),
                'yaw': round(lyaw, 4),
                'is_transit': not is_final,
                'dist_m': round(sub_dist, 2),
                'timeout_sec': round(timeout, 1),
                'terrain': terrain_tag,
            }
        )
    return (legs, 'OK')
