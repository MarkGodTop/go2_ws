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
) -> Tuple[Optional[List[Dict[str, Any]]], str]:
    """Densify a long straight-line goal into <= max_leg_length_m rolling-window legs.

    Rejects the direct line if any sampled point crosses a keepout polygon (+ margin).
    """
    sx, sy = float(start_xy[0]), float(start_xy[1])
    tx, ty = float(target_xy[0]), float(target_xy[1])
    if keepout_zones and segment_violates_keepout(
        sx, sy, tx, ty, keepout_zones, margin_m=keepout_margin_m
    ):
        return (None, 'PATH_CROSSES_KEEPOUT')

    total_dist = math.hypot(tx - sx, ty - sy)
    max_seg = max(2.0, float(max_leg_length_m))
    eff_speed = max(0.10, float(nominal_speed_mps))
    n_sub = max(1, int(math.ceil(total_dist / max_seg)))
    heading = math.atan2(ty - sy, tx - sx) if total_dist > 1e-3 else float(target_yaw)

    legs: List[Dict[str, Any]] = []
    for sub_i in range(1, n_sub + 1):
        t = sub_i / float(n_sub)
        lx = sx + t * (tx - sx)
        ly = sy + t * (ty - sy)
        is_final = sub_i == n_sub
        lyaw = float(target_yaw) if is_final else heading
        sub_dist = total_dist / float(n_sub)
        timeout = max(float(min_leg_timeout_sec), sub_dist / eff_speed + 25.0)
        leg_label = label if is_final else ('%s#%d/%d' % (label, sub_i, n_sub))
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
                'terrain': 'direct',
            }
        )
    return (legs, 'OK')
