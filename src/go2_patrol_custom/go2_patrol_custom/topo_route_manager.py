#!/usr/bin/env python3
"""Topological road network manager & live teach-and-repeat recorder (ROS 2 Foxy).

Manages `data/topo_graph.json` over standard JSON topics:
- `/topo/cmd`   (SUB, std_msgs/String):
    upsert_node, delete_node, upsert_edge, delete_edge,
    replace_all, clear, query,
    record_start, record_stop, plan_route
- `/topo/graph` (PUB, std_msgs/String, latched): full graph snapshot + recorder state
- `/topo/ack`   (PUB, std_msgs/String): operation response / dry-run route preview

Live teach-and-repeat recording (`record_start` -> drive Go2 along park/airfield
paths with handheld remote -> `record_stop`):
Automatically drops connected topological nodes whenever the robot travels
>= `record_spacing_m` (default 10.0 m) or turns >= `record_turn_deg` (default 28 deg).
"""

from __future__ import annotations

import json
import math
import os
import time
from typing import Any, Dict, List, Optional, Tuple

from go2_patrol_custom.topo_graph import TopoGraph

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String

    _ROS_AVAILABLE = True
except ImportError:  # pragma: no cover - allow pure-Python unit tests off-robot
    _ROS_AVAILABLE = False


def _angle_diff(a: float, b: float) -> float:
    return abs(math.atan2(math.sin(a - b), math.cos(a - b)))


class TeachRecorderHelper:
    """Pure-Python teach-and-repeat trail recorder that drops nodes & edges cleanly."""

    def __init__(
        self,
        spacing_m: float = 10.0,
        min_turn_dist_m: float = 2.5,
        turn_deg: float = 28.0,
        snap_radius_m: float = 3.0,
        prefix: str = 'R',
        terrain: str = 'flat',
        bidirectional: bool = True,
    ) -> None:
        self.active: bool = False
        self.spacing_m = max(1.0, float(spacing_m))
        self.min_turn_dist_m = max(0.5, float(min_turn_dist_m))
        self.turn_rad = math.radians(max(5.0, float(turn_deg)))
        self.snap_radius_m = max(0.0, float(snap_radius_m))
        self.prefix = str(prefix).strip() or 'R'
        self.terrain = str(terrain).strip().lower() or 'flat'
        self.bidirectional = bool(bidirectional)
        self.last_node_id: Optional[str] = None
        self.last_pose: Optional[Tuple[float, float, float]] = None
        self.seq: int = 0
        self._recent_nodes: List[str] = []
        self.last_event: str = ''

    def start(
        self,
        graph: TopoGraph,
        prefix: Optional[str] = None,
        spacing_m: Optional[float] = None,
        snap_radius_m: Optional[float] = None,
        terrain: Optional[str] = None,
        bidirectional: Optional[bool] = None,
        connect_from: Optional[str] = None,
    ) -> None:
        if prefix is not None and str(prefix).strip():
            self.prefix = str(prefix).strip()
        if spacing_m is not None and float(spacing_m) >= 1.0:
            self.spacing_m = float(spacing_m)
        if snap_radius_m is not None and float(snap_radius_m) >= 0.0:
            self.snap_radius_m = float(snap_radius_m)
        if terrain is not None and str(terrain).strip():
            self.terrain = str(terrain).strip().lower()
        if bidirectional is not None:
            self.bidirectional = bool(bidirectional)

        # Advance sequence number past any existing nodes with same prefix
        max_idx = 0
        for nid in graph.nodes:
            if nid.startswith(self.prefix):
                tail = nid[len(self.prefix):]
                if tail.isdigit():
                    max_idx = max(max_idx, int(tail))
        self.seq = max_idx
        self.active = True
        self._recent_nodes = []
        self.last_event = ''
        if connect_from and connect_from in graph.nodes:
            n = graph.nodes[connect_from]
            self.last_node_id = connect_from
            self.last_pose = (n['x'], n['y'], float(n.get('yaw', 0.0)))
            self._recent_nodes.append(connect_from)
        else:
            self.last_node_id = None
            self.last_pose = None

    def stop(self) -> None:
        self.active = False

    def _find_snap_node(
        self,
        graph: TopoGraph,
        x: float,
        y: float,
        exclude_ids: set,
    ) -> Optional[Tuple[str, float]]:
        if self.snap_radius_m <= 0.0 or not graph.nodes:
            return None
        best_id: Optional[str] = None
        best_dist = float('inf')
        for nid, n in graph.nodes.items():
            if nid in exclude_ids:
                continue
            d = math.hypot(float(n['x']) - x, float(n['y']) - y)
            if d <= self.snap_radius_m and d < best_dist:
                best_dist = d
                best_id = nid
        if best_id is None:
            return None
        return (best_id, best_dist)

    def feed_pose(
        self, graph: TopoGraph, x: float, y: float, yaw: float, force: bool = False
    ) -> Optional[str]:
        """Drop or auto-snap a node & edge if threshold is met. Returns node id or None."""
        if not self.active:
            return None
        if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(yaw)):
            return None

        # 1. Start of a recording/append session: auto-snap to nearby existing junction
        if self.last_node_id is None:
            snap = self._find_snap_node(graph, x, y, exclude_ids=set())
            if snap is not None:
                snap_id, _ = snap
                sn = graph.nodes[snap_id]
                self.last_node_id = snap_id
                self.last_pose = (float(sn['x']), float(sn['y']), float(yaw))
                self._recent_nodes.append(snap_id)
                self.last_event = 'snapped_start'
                return snap_id

        # Avoid dropping a redundant final node right on top of the previous node on stop
        if force and self.last_pose is not None:
            dist_from_last = math.hypot(x - self.last_pose[0], y - self.last_pose[1])
            if dist_from_last < 0.5:
                return None

        should_drop = force or (self.last_pose is None)
        if not should_drop and self.last_pose is not None:
            lx, ly, lyaw = self.last_pose
            dist = math.hypot(x - lx, y - ly)
            if dist >= self.spacing_m:
                should_drop = True
            elif dist >= self.min_turn_dist_m and _angle_diff(yaw, lyaw) >= self.turn_rad:
                should_drop = True

        # Also check loop-closure / intersection auto-snap when moving past min_turn_dist_m
        snap_merge_id: Optional[str] = None
        if self.last_node_id is not None and self.snap_radius_m > 0.0 and self.last_pose is not None:
            dist_from_last = math.hypot(x - self.last_pose[0], y - self.last_pose[1])
            if force or dist_from_last >= self.min_turn_dist_m:
                exclude = set(self._recent_nodes[-2:])
                exclude.add(self.last_node_id)
                snap = self._find_snap_node(graph, x, y, exclude_ids=exclude)
                if snap is not None:
                    snap_merge_id = snap[0]
                    should_drop = True

        if not should_drop:
            return None

        # 2. Auto-merge / auto-close loop into existing junction within snap_radius_m
        if snap_merge_id is not None and snap_merge_id in graph.nodes:
            if self.last_node_id is not None and self.last_node_id in graph.nodes:
                graph.upsert_edge(
                    {
                        'from': self.last_node_id,
                        'to': snap_merge_id,
                        'bidirectional': self.bidirectional,
                        'enabled': True,
                        'terrain': self.terrain,
                    }
                )
            sn = graph.nodes[snap_merge_id]
            self.last_node_id = snap_merge_id
            self.last_pose = (float(sn['x']), float(sn['y']), float(yaw))
            self._recent_nodes.append(snap_merge_id)
            self.last_event = 'snapped_merge'
            return snap_merge_id

        # 3. Normal new node drop
        self.seq += 1
        new_id = '%s%03d' % (self.prefix, self.seq)
        while new_id in graph.nodes:
            self.seq += 1
            new_id = '%s%03d' % (self.prefix, self.seq)

        graph.upsert_node(
            {
                'id': new_id,
                'name': new_id,
                'x': round(float(x), 3),
                'y': round(float(y), 3),
                'yaw': round(float(yaw), 4),
                'meta': {'recorded': True},
            }
        )
        if self.last_node_id is not None and self.last_node_id in graph.nodes:
            graph.upsert_edge(
                {
                    'from': self.last_node_id,
                    'to': new_id,
                    'bidirectional': self.bidirectional,
                    'enabled': True,
                    'terrain': self.terrain,
                }
            )
        self.last_node_id = new_id
        self.last_pose = (float(x), float(y), float(yaw))
        self._recent_nodes.append(new_id)
        self.last_event = 'dropped'
        return new_id


if _ROS_AVAILABLE:

    class TopoRouteManagerNode(Node):
        def __init__(self) -> None:
            super().__init__('topo_route_manager')

            self.declare_parameter('data_dir', '')
            self.declare_parameter('frame_id', 'map')
            self.declare_parameter('record_spacing_m', 10.0)
            self.declare_parameter('record_turn_deg', 28.0)
            self.declare_parameter('record_snap_radius_m', 3.0)
            self.declare_parameter('max_leg_length_m', 14.0)
            self.declare_parameter('max_snap_dist_m', 25.0)

            raw_dir = str(self.get_parameter('data_dir').value).strip()
            self.data_dir = raw_dir if raw_dir else os.path.join(os.getcwd(), 'data')
            self.frame_id = str(self.get_parameter('frame_id').value).strip() or 'map'
            self.max_leg_length_m = float(self.get_parameter('max_leg_length_m').value)
            self.max_snap_dist_m = float(self.get_parameter('max_snap_dist_m').value)

            os.makedirs(self.data_dir, exist_ok=True)
            self.graph_path = os.path.join(self.data_dir, 'topo_graph.json')

            self.version: int = 0
            self.updated_at: float = time.time()
            self.graph = TopoGraph()
            self.keepout_zones: List[Dict[str, Any]] = []
            self.latest_pose: Optional[Tuple[float, float, float]] = None

            self.recorder = TeachRecorderHelper(
                spacing_m=float(self.get_parameter('record_spacing_m').value),
                turn_deg=float(self.get_parameter('record_turn_deg').value),
                snap_radius_m=float(self.get_parameter('record_snap_radius_m').value),
            )

            self._load_store()

            latched_qos = QoSProfile(
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
            )
            cmd_qos = QoSProfile(
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.VOLATILE,
                history=HistoryPolicy.KEEP_LAST,
                depth=10,
            )

            self.graph_pub = self.create_publisher(String, '/topo/graph', latched_qos)
            self.ack_pub = self.create_publisher(String, '/topo/ack', cmd_qos)

            self.cmd_sub = self.create_subscription(String, '/topo/cmd', self._on_cmd, cmd_qos)
            self.pose_sub = self.create_subscription(String, '/robot/pose', self._on_pose, cmd_qos)
            self.keepout_sub = self.create_subscription(
                String, '/keepout/zones', self._on_keepout, latched_qos
            )

            self._publish_graph()
            self.get_logger().info(
                'topo_route_manager ready: path=%s, nodes=%d, edges=%d'
                % (self.graph_path, len(self.graph.nodes), len(self.graph.edges))
            )

        def _atomic_write_json(self, path: str, payload: Dict[str, Any]) -> None:
            os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
            tmp = path + '.tmp'
            with open(tmp, 'w', encoding='utf-8', newline='\n') as f:
                json.dump(payload, f, ensure_ascii=False, indent=2)
                f.write('\n')
                f.flush()
                try:
                    os.fsync(f.fileno())
                except OSError:
                    pass
            os.replace(tmp, path)

        def _graph_payload(self) -> Dict[str, Any]:
            body = self.graph.to_dict()
            return {
                'frame_id': self.frame_id,
                'version': self.version,
                'updated_at': round(self.updated_at, 3),
                'recording': bool(self.recorder.active),
                'last_recorded_node': self.recorder.last_node_id or '',
                'nodes': body['nodes'],
                'edges': body['edges'],
            }

        def _load_store(self) -> None:
            if not os.path.isfile(self.graph_path):
                self.version = 0
                self.updated_at = time.time()
                self.graph = TopoGraph()
                try:
                    self._atomic_write_json(self.graph_path, self._graph_payload())
                except OSError as exc:
                    self.get_logger().error('Failed to initialize %s: %s' % (self.graph_path, exc))
                return
            try:
                with open(self.graph_path, 'r', encoding='utf-8') as f:
                    data = json.load(f)
                self.graph = TopoGraph.from_dict(data)
                self.version = int(data.get('version', 0))
                self.updated_at = float(data.get('updated_at', time.time()))
            except Exception as exc:
                self.get_logger().error(
                    'Corrupted topo graph %s (%s); starting empty.' % (self.graph_path, exc)
                )
                self.graph = TopoGraph()
                self.version = 0
                self.updated_at = time.time()

        def _save_and_publish(self) -> None:
            self.version += 1
            self.updated_at = time.time()
            self._atomic_write_json(self.graph_path, self._graph_payload())
            self._publish_graph()

        def _publish_graph(self) -> None:
            msg = String()
            msg.data = json.dumps(self._graph_payload(), ensure_ascii=False)
            self.graph_pub.publish(msg)

        def _publish_ack(
            self, req_id: str, op: str, ok: bool, message: str, extra: Optional[Dict[str, Any]] = None
        ) -> None:
            payload: Dict[str, Any] = {
                'req_id': req_id,
                'op': op,
                'ok': bool(ok),
                'version': self.version,
                'message': message,
            }
            if extra:
                payload.update(extra)
            msg = String()
            msg.data = json.dumps(payload, ensure_ascii=False)
            self.ack_pub.publish(msg)

        def _on_keepout(self, msg: String) -> None:
            try:
                data = json.loads(msg.data)
                if isinstance(data, dict) and isinstance(data.get('zones'), list):
                    self.keepout_zones = [z for z in data['zones'] if isinstance(z, dict)]
            except Exception:
                pass

        def _on_pose(self, msg: String) -> None:
            try:
                data = json.loads(msg.data)
                if not isinstance(data, dict) or not data.get('pose_valid'):
                    return
                x = float(data['x'])
                y = float(data['y'])
                yaw = float(data.get('yaw', 0.0))
                self.latest_pose = (x, y, yaw)
            except Exception:
                return

            if self.recorder.active:
                new_id = self.recorder.feed_pose(self.graph, x, y, yaw, force=False)
                if new_id is not None:
                    self._save_and_publish()
                    if self.recorder.last_event == 'snapped_merge':
                        self.get_logger().info(
                            'Topo auto-snapped/closed junction -> %s at (%.2f, %.2f)'
                            % (new_id, x, y)
                        )
                    elif self.recorder.last_event == 'snapped_start':
                        self.get_logger().info(
                            'Topo auto-snapped start to existing node %s at (%.2f, %.2f)'
                            % (new_id, x, y)
                        )
                    else:
                        self.get_logger().info(
                            'Topo recorded node %s at (%.2f, %.2f)' % (new_id, x, y)
                        )

        def _on_cmd(self, msg: String) -> None:
            req_id = ''
            op = ''
            try:
                payload = json.loads(msg.data)
                if not isinstance(payload, dict):
                    raise ValueError('Command payload must be a JSON object.')
                req_id = str(payload.get('req_id', ''))
                op = str(payload.get('op', '')).strip().lower()

                if op == 'query':
                    self._publish_graph()
                    self._publish_ack(req_id, op, True, 'queried')
                    return

                if op == 'upsert_node':
                    node = self.graph.upsert_node(payload.get('node'))
                    self._save_and_publish()
                    self._publish_ack(req_id, op, True, 'node saved: %s' % node['id'])
                    return

                if op == 'delete_node':
                    nid = str(payload.get('id', '')).strip()
                    if not self.graph.delete_node(nid):
                        self._publish_ack(req_id, op, False, 'node not found: %s' % nid)
                        return
                    self._save_and_publish()
                    self._publish_ack(req_id, op, True, 'node deleted: %s' % nid)
                    return

                if op == 'upsert_edge':
                    edge = self.graph.upsert_edge(payload.get('edge'))
                    self._save_and_publish()
                    self._publish_ack(
                        req_id, op, True, 'edge saved: %s->%s' % (edge['from'], edge['to'])
                    )
                    return

                if op == 'delete_edge':
                    src = str(payload.get('from', '')).strip()
                    dst = str(payload.get('to', '')).strip()
                    if not self.graph.delete_edge(src, dst):
                        self._publish_ack(req_id, op, False, 'edge not found: %s->%s' % (src, dst))
                        return
                    self._save_and_publish()
                    self._publish_ack(req_id, op, True, 'edge deleted: %s->%s' % (src, dst))
                    return

                if op == 'replace_all':
                    self.graph = TopoGraph.from_dict(payload)
                    self._save_and_publish()
                    self._publish_ack(
                        req_id,
                        op,
                        True,
                        'replaced (%d nodes, %d edges)'
                        % (len(self.graph.nodes), len(self.graph.edges)),
                    )
                    return

                if op == 'clear':
                    self.recorder.stop()
                    self.graph = TopoGraph()
                    self._save_and_publish()
                    self._publish_ack(req_id, op, True, 'cleared')
                    return

                if op == 'record_start':
                    self.recorder.start(
                        self.graph,
                        prefix=payload.get('prefix'),
                        spacing_m=payload.get('spacing_m'),
                        snap_radius_m=payload.get('snap_radius_m'),
                        terrain=payload.get('terrain'),
                        bidirectional=payload.get('bidirectional'),
                        connect_from=payload.get('connect_from'),
                    )
                    dropped = None
                    if self.latest_pose is not None:
                        dropped = self.recorder.feed_pose(
                            self.graph, *self.latest_pose, force=True
                        )
                    if dropped is not None:
                        self._save_and_publish()
                    else:
                        self._publish_graph()
                    self._publish_ack(
                        req_id,
                        op,
                        True,
                        'recording started (first=%s, event=%s)'
                        % (dropped or 'waiting_pose', self.recorder.last_event or 'init'),
                    )
                    return

                if op == 'record_stop':
                    dropped = None
                    if self.recorder.active and self.latest_pose is not None:
                        dropped = self.recorder.feed_pose(
                            self.graph, *self.latest_pose, force=True
                        )
                    self.recorder.stop()
                    if dropped is not None:
                        self._save_and_publish()
                    else:
                        self._publish_graph()
                    self._publish_ack(
                        req_id,
                        op,
                        True,
                        'recording stopped (final=%s)' % (dropped or 'none'),
                    )
                    return

                if op == 'plan_route':
                    target = str(payload.get('target', payload.get('node_id', ''))).strip()
                    if 'start_x' in payload and 'start_y' in payload:
                        start_xy = (float(payload['start_x']), float(payload['start_y']))
                    elif self.latest_pose is not None:
                        start_xy = (self.latest_pose[0], self.latest_pose[1])
                    else:
                        self._publish_ack(req_id, op, False, 'NO_ROBOT_POSE')
                        return
                    legs, reason = self.graph.build_segmented_legs(
                        start_xy=start_xy,
                        target_node_query=target,
                        max_leg_length_m=float(
                            payload.get('max_leg_length_m', self.max_leg_length_m)
                        ),
                        max_snap_dist_m=float(
                            payload.get('max_snap_dist_m', self.max_snap_dist_m)
                        ),
                        keepout_zones=self.keepout_zones,
                    )
                    if legs is None:
                        self._publish_ack(req_id, op, False, reason)
                        return
                    self._publish_ack(
                        req_id,
                        op,
                        True,
                        'planned %d legs' % len(legs),
                        extra={'legs': legs},
                    )
                    return

                self._publish_ack(req_id, op, False, 'unsupported op: %s' % op)
            except Exception as exc:
                self.get_logger().warn('Invalid /topo/cmd (%s): %s' % (op, exc))
                self._publish_ack(req_id, op, False, str(exc))


def main(args=None) -> None:
    if not _ROS_AVAILABLE:
        raise RuntimeError('ROS 2 rclpy is required to run topo_route_manager.')
    rclpy.init(args=args)
    node = TopoRouteManagerNode()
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
