#!/usr/bin/env python3
"""Map assets manager for Unitree Go2 EDU on ROS 2 Foxy.

Responsibilities:
1. Manage persistent waypoints (data/waypoints.json) and hard keepout polygon zones
   (data/keepout_zones.json) via standard ROS 2 JSON string topics.
2. Rasterize keepout polygons onto /map_nav (for global_costmap) and /keepout/mask
   (for local_costmap) while keeping original /map untouched for AMCL and UI display.
3. Trigger non-blocking Nav2 costmap clears on keepout hot-updates.
4. Relay JSON initial pose commands (/localization/set_initial_pose -> /initialpose).
5. Publish robot pose in map frame (/robot/pose) at a fixed rate via TF2.
"""

import json
import math
import os
import time
from typing import Any, Dict, List, Optional

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from go2_patrol_custom.geometry_utils import (
    quaternion_to_yaw,
    rasterize_zones_onto_grid,
    sample_keepout_zones_as_points,
    validate_polygon,
    world_points_to_body,
)
from go2_patrol_custom.ground_segmentation_filter import pack_xyz_to_pointcloud2


def _is_finite_number(value: Any) -> bool:
    if isinstance(value, bool):
        return False
    try:
        return math.isfinite(float(value))
    except (TypeError, ValueError):
        return False


def _validate_waypoint(raw: Any) -> Dict[str, Any]:
    if not isinstance(raw, dict):
        raise ValueError('waypoint must be a JSON object.')
    name = str(raw.get('name', '')).strip()
    if not name:
        raise ValueError('waypoint.name must be a non-empty string.')
    if 'x' not in raw or 'y' not in raw:
        raise ValueError('waypoint requires x and y fields.')
    if not (_is_finite_number(raw['x']) and _is_finite_number(raw['y'])):
        raise ValueError('waypoint x and y must be finite numbers.')
    raw_yaw = raw.get('yaw', 0.0)
    if not _is_finite_number(raw_yaw):
        raise ValueError('waypoint yaw must be a finite number.')

    wp: Dict[str, Any] = {
        'name': name,
        'x': float(raw['x']),
        'y': float(raw['y']),
        'yaw': float(raw_yaw),
    }
    if 'meta' in raw and raw['meta'] is not None:
        if not isinstance(raw['meta'], dict):
            raise ValueError('waypoint.meta must be a JSON object if provided.')
        wp['meta'] = raw['meta']
    return wp


def _validate_zone(raw: Any) -> Dict[str, Any]:
    if not isinstance(raw, dict):
        raise ValueError('zone must be a JSON object.')
    zone_id = str(raw.get('id', '')).strip()
    if not zone_id:
        raise ValueError('zone.id must be a non-empty string.')
    zone_name = str(raw.get('name', zone_id)).strip() or zone_id
    points = validate_polygon(raw.get('points'))
    return {
        'id': zone_id,
        'name': zone_name,
        'points': points,
    }


class MapAssetsManager(Node):
    def __init__(self) -> None:
        super().__init__('map_assets_manager')

        self.declare_parameter('data_dir', '')
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('localization_mode', 'amcl')
        self.declare_parameter('pose_publish_rate_hz', 5.0)
        self.declare_parameter('publish_keepout_cloud', True)
        self.declare_parameter('keepout_cloud_radius_m', 27.0)
        self.declare_parameter('keepout_cloud_rate_hz', 2.0)

        raw_data_dir = str(self.get_parameter('data_dir').value).strip()
        self.data_dir = raw_data_dir if raw_data_dir else os.path.join(os.getcwd(), 'data')
        self.frame_id = str(self.get_parameter('frame_id').value).strip() or 'map'
        self.base_frame = str(self.get_parameter('base_frame').value).strip() or 'base_link'
        self.localization_mode = (
            str(self.get_parameter('localization_mode').value).strip() or 'amcl'
        )
        pose_rate_hz = float(self.get_parameter('pose_publish_rate_hz').value)
        self.publish_keepout_cloud = bool(self.get_parameter('publish_keepout_cloud').value)
        self.keepout_cloud_radius_m = max(
            4.0, float(self.get_parameter('keepout_cloud_radius_m').value)
        )
        keepout_cloud_rate_hz = max(
            0.5, float(self.get_parameter('keepout_cloud_rate_hz').value)
        )

        os.makedirs(self.data_dir, exist_ok=True)
        self.waypoints_path = os.path.join(self.data_dir, 'waypoints.json')
        self.keepout_path = os.path.join(self.data_dir, 'keepout_zones.json')

        self.waypoints_version: int = 0
        self.waypoints_updated_at: float = time.time()
        self.waypoints: List[Dict[str, Any]] = []

        self.keepout_version: int = 0
        self.keepout_updated_at: float = time.time()
        self.keepout_zones: List[Dict[str, Any]] = []

        self._load_waypoints_store()
        self._load_keepout_store()

        self.raw_map_msg: Optional[OccupancyGrid] = None
        self.raw_map_array: Optional[np.ndarray] = None
        self.rtk_status: str = 'NO_FIX' if self.localization_mode == 'rtk_ekf' else 'DISABLED'
        self._tf_warned: bool = False
        self.latest_robot_pose: Optional[tuple] = None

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

        # Publishers
        self.waypoints_list_pub = self.create_publisher(String, '/waypoints/list', latched_qos)
        self.waypoints_ack_pub = self.create_publisher(String, '/waypoints/ack', cmd_qos)
        self.keepout_zones_pub = self.create_publisher(String, '/keepout/zones', latched_qos)
        self.keepout_ack_pub = self.create_publisher(String, '/keepout/ack', cmd_qos)
        self.map_nav_pub = self.create_publisher(OccupancyGrid, '/map_nav', latched_qos)
        self.keepout_mask_pub = self.create_publisher(OccupancyGrid, '/keepout/mask', latched_qos)
        self.keepout_cloud_pub = self.create_publisher(PointCloud2, '/keepout/cloud', cmd_qos)
        self.robot_pose_pub = self.create_publisher(String, '/robot/pose', cmd_qos)
        self.initial_pose_pub = self.create_publisher(
            PoseWithCovarianceStamped, '/initialpose', cmd_qos
        )

        # Subscribers
        self.map_sub = self.create_subscription(OccupancyGrid, '/map', self._on_map, latched_qos)
        self.waypoints_cmd_sub = self.create_subscription(
            String, '/waypoints/cmd', self._on_waypoints_cmd, cmd_qos
        )
        self.keepout_cmd_sub = self.create_subscription(
            String, '/keepout/cmd', self._on_keepout_cmd, cmd_qos
        )
        self.init_pose_sub = self.create_subscription(
            String, '/localization/set_initial_pose', self._on_set_initial_pose, cmd_qos
        )
        self.rtk_status_sub = self.create_subscription(
            String, '/rtk/status', self._on_rtk_status, latched_qos
        )

        # Non-blocking costmap clear service clients
        self.clear_global_client = self.create_client(
            ClearEntireCostmap, '/global_costmap/clear_entirely_global_costmap'
        )
        self.clear_local_client = self.create_client(
            ClearEntireCostmap, '/local_costmap/clear_entirely_local_costmap'
        )

        # TF2 listener for /robot/pose
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Publish initial latched snapshots immediately
        self._publish_waypoints_list()
        self._publish_keepout_zones()

        period = 1.0 / max(0.5, pose_rate_hz)
        self.pose_timer = self.create_timer(period, self._on_pose_timer)
        self.keepout_cloud_timer = (
            self.create_timer(1.0 / keepout_cloud_rate_hz, self._on_keepout_cloud_timer)
            if self.publish_keepout_cloud
            else None
        )

        self.get_logger().info(
            'map_assets_manager ready: data_dir=%s, waypoints=%d, keepout_zones=%d, loc_mode=%s'
            % (
                self.data_dir,
                len(self.waypoints),
                len(self.keepout_zones),
                self.localization_mode,
            )
        )

    # ------------------------------------------------------------------
    # Persistence helpers
    # ------------------------------------------------------------------
    def _atomic_write_json(self, path: str, payload: Dict[str, Any]) -> None:
        os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
        tmp_path = path + '.tmp'
        with open(tmp_path, 'w', encoding='utf-8', newline='\n') as f:
            json.dump(payload, f, ensure_ascii=False, indent=2)
            f.write('\n')
            f.flush()
            try:
                os.fsync(f.fileno())
            except OSError:
                pass
        os.replace(tmp_path, path)

    def _waypoints_payload(self) -> Dict[str, Any]:
        return {
            'frame_id': self.frame_id,
            'version': self.waypoints_version,
            'updated_at': round(self.waypoints_updated_at, 3),
            'waypoints': self.waypoints,
        }

    def _keepout_payload(self) -> Dict[str, Any]:
        return {
            'frame_id': self.frame_id,
            'version': self.keepout_version,
            'updated_at': round(self.keepout_updated_at, 3),
            'zones': self.keepout_zones,
        }

    def _load_waypoints_store(self) -> None:
        if not os.path.isfile(self.waypoints_path):
            self.waypoints_version = 0
            self.waypoints_updated_at = time.time()
            self.waypoints = []
            try:
                self._atomic_write_json(self.waypoints_path, self._waypoints_payload())
            except OSError as exc:
                self.get_logger().error('Failed to initialize %s: %s' % (self.waypoints_path, exc))
            return

        try:
            with open(self.waypoints_path, 'r', encoding='utf-8') as f:
                data = json.load(f)
            if not isinstance(data, dict) or not isinstance(data.get('waypoints'), list):
                raise ValueError('Invalid waypoints.json root schema.')
            loaded: List[Dict[str, Any]] = []
            seen = set()
            for item in data['waypoints']:
                wp = _validate_waypoint(item)
                if wp['name'] in seen:
                    loaded = [w for w in loaded if w['name'] != wp['name']]
                seen.add(wp['name'])
                loaded.append(wp)
            self.waypoints = loaded
            self.waypoints_version = int(data.get('version', 0))
            self.waypoints_updated_at = float(data.get('updated_at', time.time()))
        except Exception as exc:
            self.get_logger().error(
                'Corrupted waypoints store %s (%s); falling back to empty list.'
                % (self.waypoints_path, exc)
            )
            self.waypoints = []
            self.waypoints_version = 0
            self.waypoints_updated_at = time.time()

    def _load_keepout_store(self) -> None:
        if not os.path.isfile(self.keepout_path):
            self.keepout_version = 0
            self.keepout_updated_at = time.time()
            self.keepout_zones = []
            try:
                self._atomic_write_json(self.keepout_path, self._keepout_payload())
            except OSError as exc:
                self.get_logger().error('Failed to initialize %s: %s' % (self.keepout_path, exc))
            return

        try:
            with open(self.keepout_path, 'r', encoding='utf-8') as f:
                data = json.load(f)
            if not isinstance(data, dict) or not isinstance(data.get('zones'), list):
                raise ValueError('Invalid keepout_zones.json root schema.')
            loaded: List[Dict[str, Any]] = []
            seen = set()
            for item in data['zones']:
                zone = _validate_zone(item)
                if zone['id'] in seen:
                    loaded = [z for z in loaded if z['id'] != zone['id']]
                seen.add(zone['id'])
                loaded.append(zone)
            self.keepout_zones = loaded
            self.keepout_version = int(data.get('version', 0))
            self.keepout_updated_at = float(data.get('updated_at', time.time()))
        except Exception as exc:
            self.get_logger().error(
                'Corrupted keepout store %s (%s); falling back to empty list.'
                % (self.keepout_path, exc)
            )
            self.keepout_zones = []
            self.keepout_version = 0
            self.keepout_updated_at = time.time()

    # ------------------------------------------------------------------
    # Publishers helpers
    # ------------------------------------------------------------------
    def _publish_json(self, publisher: Any, payload: Dict[str, Any]) -> None:
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        publisher.publish(msg)

    def _publish_waypoints_list(self) -> None:
        self._publish_json(self.waypoints_list_pub, self._waypoints_payload())

    def _publish_waypoints_ack(
        self, req_id: str, op: str, ok: bool, message: str
    ) -> None:
        self._publish_json(
            self.waypoints_ack_pub,
            {
                'req_id': req_id,
                'op': op,
                'ok': bool(ok),
                'version': self.waypoints_version,
                'message': message,
            },
        )

    def _publish_keepout_zones(self) -> None:
        self._publish_json(self.keepout_zones_pub, self._keepout_payload())

    def _publish_keepout_ack(
        self, req_id: str, op: str, ok: bool, message: str
    ) -> None:
        self._publish_json(
            self.keepout_ack_pub,
            {
                'req_id': req_id,
                'op': op,
                'ok': bool(ok),
                'version': self.keepout_version,
                'message': message,
            },
        )

    # ------------------------------------------------------------------
    # Waypoints command handler
    # ------------------------------------------------------------------
    def _on_waypoints_cmd(self, msg: String) -> None:
        req_id = ''
        op = ''
        try:
            payload = json.loads(msg.data)
            if not isinstance(payload, dict):
                raise ValueError('Command payload must be a JSON object.')
            req_id = str(payload.get('req_id', ''))
            op = str(payload.get('op', '')).strip().lower()

            if op == 'query':
                self._publish_waypoints_list()
                self._publish_waypoints_ack(req_id, op, True, 'queried')
                return

            if op == 'upsert':
                wp = _validate_waypoint(payload.get('waypoint'))
                updated = False
                for idx, existing in enumerate(self.waypoints):
                    if existing['name'] == wp['name']:
                        self.waypoints[idx] = wp
                        updated = True
                        break
                if not updated:
                    self.waypoints.append(wp)
                self.waypoints_version += 1
                self.waypoints_updated_at = time.time()
                self._atomic_write_json(self.waypoints_path, self._waypoints_payload())
                self._publish_waypoints_list()
                self._publish_waypoints_ack(req_id, op, True, 'saved')
                self.get_logger().info(
                    'Waypoint upserted: %s (%.2f, %.2f, yaw=%.2f) v%d'
                    % (wp['name'], wp['x'], wp['y'], wp['yaw'], self.waypoints_version)
                )
                return

            if op == 'delete':
                name = str(payload.get('name', '')).strip()
                if not name:
                    raise ValueError('delete requires non-empty name.')
                before = len(self.waypoints)
                self.waypoints = [w for w in self.waypoints if w['name'] != name]
                if len(self.waypoints) == before:
                    self._publish_waypoints_ack(req_id, op, False, 'waypoint not found: %s' % name)
                    return
                self.waypoints_version += 1
                self.waypoints_updated_at = time.time()
                self._atomic_write_json(self.waypoints_path, self._waypoints_payload())
                self._publish_waypoints_list()
                self._publish_waypoints_ack(req_id, op, True, 'deleted')
                self.get_logger().info(
                    'Waypoint deleted: %s (v%d)' % (name, self.waypoints_version)
                )
                return

            if op == 'replace_all':
                raw_list = payload.get('waypoints')
                if not isinstance(raw_list, list):
                    raise ValueError('replace_all requires waypoints array.')
                new_list: List[Dict[str, Any]] = []
                seen = set()
                for item in raw_list:
                    wp = _validate_waypoint(item)
                    if wp['name'] in seen:
                        new_list = [w for w in new_list if w['name'] != wp['name']]
                    seen.add(wp['name'])
                    new_list.append(wp)
                self.waypoints = new_list
                self.waypoints_version += 1
                self.waypoints_updated_at = time.time()
                self._atomic_write_json(self.waypoints_path, self._waypoints_payload())
                self._publish_waypoints_list()
                self._publish_waypoints_ack(req_id, op, True, 'replaced')
                self.get_logger().info(
                    'Waypoints replaced: count=%d (v%d)'
                    % (len(self.waypoints), self.waypoints_version)
                )
                return

            if op == 'clear':
                self.waypoints = []
                self.waypoints_version += 1
                self.waypoints_updated_at = time.time()
                self._atomic_write_json(self.waypoints_path, self._waypoints_payload())
                self._publish_waypoints_list()
                self._publish_waypoints_ack(req_id, op, True, 'cleared')
                self.get_logger().info('Waypoints cleared (v%d)' % self.waypoints_version)
                return

            self._publish_waypoints_ack(req_id, op, False, 'unsupported op: %s' % op)
        except Exception as exc:
            self.get_logger().warn('Invalid /waypoints/cmd (%s): %s' % (op, exc))
            self._publish_waypoints_ack(req_id, op, False, str(exc))

    # ------------------------------------------------------------------
    # Keepout command handler & rasterization
    # ------------------------------------------------------------------
    def _on_keepout_cmd(self, msg: String) -> None:
        req_id = ''
        op = ''
        try:
            payload = json.loads(msg.data)
            if not isinstance(payload, dict):
                raise ValueError('Command payload must be a JSON object.')
            req_id = str(payload.get('req_id', ''))
            op = str(payload.get('op', '')).strip().lower()

            if op == 'query':
                self._publish_keepout_zones()
                self._publish_keepout_ack(req_id, op, True, 'queried')
                return

            if op == 'upsert':
                zone = _validate_zone(payload.get('zone'))
                updated = False
                for idx, existing in enumerate(self.keepout_zones):
                    if existing['id'] == zone['id']:
                        self.keepout_zones[idx] = zone
                        updated = True
                        break
                if not updated:
                    self.keepout_zones.append(zone)
                self.keepout_version += 1
                self.keepout_updated_at = time.time()
                self._atomic_write_json(self.keepout_path, self._keepout_payload())
                self._publish_keepout_zones()
                self._publish_nav_maps(clear_costmaps=True)
                self._publish_keepout_ack(req_id, op, True, 'applied')
                self.get_logger().info(
                    'Keepout zone upserted: id=%s (%d vertices) v%d'
                    % (zone['id'], len(zone['points']), self.keepout_version)
                )
                return

            if op == 'delete':
                zone_id = str(payload.get('id', '')).strip()
                if not zone_id:
                    raise ValueError('delete requires non-empty id.')
                before = len(self.keepout_zones)
                self.keepout_zones = [z for z in self.keepout_zones if z['id'] != zone_id]
                if len(self.keepout_zones) == before:
                    self._publish_keepout_ack(
                        req_id, op, False, 'keepout zone not found: %s' % zone_id
                    )
                    return
                self.keepout_version += 1
                self.keepout_updated_at = time.time()
                self._atomic_write_json(self.keepout_path, self._keepout_payload())
                self._publish_keepout_zones()
                self._publish_nav_maps(clear_costmaps=True)
                self._publish_keepout_ack(req_id, op, True, 'deleted')
                self.get_logger().info(
                    'Keepout zone deleted: id=%s (v%d)' % (zone_id, self.keepout_version)
                )
                return

            if op == 'replace_all':
                raw_zones = payload.get('zones')
                if not isinstance(raw_zones, list):
                    raise ValueError('replace_all requires zones array.')
                new_zones: List[Dict[str, Any]] = []
                seen = set()
                for item in raw_zones:
                    zone = _validate_zone(item)
                    if zone['id'] in seen:
                        new_zones = [z for z in new_zones if z['id'] != zone['id']]
                    seen.add(zone['id'])
                    new_zones.append(zone)
                self.keepout_zones = new_zones
                self.keepout_version += 1
                self.keepout_updated_at = time.time()
                self._atomic_write_json(self.keepout_path, self._keepout_payload())
                self._publish_keepout_zones()
                self._publish_nav_maps(clear_costmaps=True)
                self._publish_keepout_ack(req_id, op, True, 'applied')
                self.get_logger().info(
                    'Keepout zones replaced: count=%d (v%d)'
                    % (len(self.keepout_zones), self.keepout_version)
                )
                return

            if op == 'clear':
                self.keepout_zones = []
                self.keepout_version += 1
                self.keepout_updated_at = time.time()
                self._atomic_write_json(self.keepout_path, self._keepout_payload())
                self._publish_keepout_zones()
                self._publish_nav_maps(clear_costmaps=True)
                self._publish_keepout_ack(req_id, op, True, 'cleared')
                self.get_logger().info('Keepout zones cleared (v%d)' % self.keepout_version)
                return

            self._publish_keepout_ack(req_id, op, False, 'unsupported op: %s' % op)
        except Exception as exc:
            self.get_logger().warn('Invalid /keepout/cmd (%s): %s' % (op, exc))
            self._publish_keepout_ack(req_id, op, False, str(exc))

    def _on_map(self, msg: OccupancyGrid) -> None:
        width = int(msg.info.width)
        height = int(msg.info.height)
        if width <= 0 or height <= 0 or len(msg.data) != width * height:
            self.get_logger().error(
                'Received malformed /map (%dx%d, len=%d); ignoring.'
                % (width, height, len(msg.data))
            )
            return

        self.raw_map_msg = msg
        self.raw_map_array = np.asarray(msg.data, dtype=np.int8).reshape((height, width))
        self._publish_nav_maps(clear_costmaps=False)

    def _publish_nav_maps(self, clear_costmaps: bool) -> None:
        if self.publish_keepout_cloud:
            self._publish_keepout_cloud_once()

        if self.raw_map_msg is None or self.raw_map_array is None:
            if clear_costmaps:
                self._clear_costmaps_async()
            return

        info = self.raw_map_msg.info
        q = info.origin.orientation
        origin_yaw = quaternion_to_yaw(q.x, q.y, q.z, q.w)

        t0 = time.monotonic()
        mask = rasterize_zones_onto_grid(
            width=int(info.width),
            height=int(info.height),
            resolution=float(info.resolution),
            origin_x=float(info.origin.position.x),
            origin_y=float(info.origin.position.y),
            origin_yaw=origin_yaw,
            zones=self.keepout_zones,
        )

        nav_arr = self.raw_map_array.copy()
        if self.keepout_zones:
            nav_arr[mask == 100] = 100

        now_msg = self.get_clock().now().to_msg()
        map_frame = self.raw_map_msg.header.frame_id or self.frame_id

        mask_msg = OccupancyGrid()
        mask_msg.header.stamp = now_msg
        mask_msg.header.frame_id = map_frame
        mask_msg.info = info
        mask_msg.info.map_load_time = now_msg
        mask_msg.data = mask.ravel().tolist()

        nav_msg = OccupancyGrid()
        nav_msg.header.stamp = now_msg
        nav_msg.header.frame_id = map_frame
        nav_msg.info = info
        nav_msg.info.map_load_time = now_msg
        nav_msg.data = nav_arr.ravel().tolist()

        self.keepout_mask_pub.publish(mask_msg)
        self.map_nav_pub.publish(nav_msg)

        elapsed_ms = (time.monotonic() - t0) * 1000.0
        self.get_logger().info(
            'Published /map_nav & /keepout/mask (%dx%d, zones=%d, %.1f ms)'
            % (info.width, info.height, len(self.keepout_zones), elapsed_ms)
        )

        if clear_costmaps:
            self._clear_costmaps_async()

    def _clear_costmaps_async(self) -> None:
        for label, client in (
            ('global_costmap', self.clear_global_client),
            ('local_costmap', self.clear_local_client),
        ):
            if client.service_is_ready():
                try:
                    client.call_async(ClearEntireCostmap.Request())
                except Exception as exc:
                    self.get_logger().warn('Clear %s call failed: %s' % (label, exc))
            else:
                self.get_logger().debug('Clear %s service not ready; skipping.' % label)

    # ------------------------------------------------------------------
    # Initial pose calibration & robot pose telemetry
    # ------------------------------------------------------------------
    def _on_set_initial_pose(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
            if not isinstance(payload, dict):
                raise ValueError('Initial pose payload must be a JSON object.')
            if 'x' not in payload or 'y' not in payload:
                raise ValueError('Initial pose requires x and y.')
            raw_yaw = payload.get('yaw', 0.0)
            if not (
                _is_finite_number(payload['x'])
                and _is_finite_number(payload['y'])
                and _is_finite_number(raw_yaw)
            ):
                raise ValueError('Initial pose x, y, yaw must be finite numbers.')

            x = float(payload['x'])
            y = float(payload['y'])
            yaw = float(raw_yaw)
            frame_id = str(payload.get('frame_id', self.frame_id)).strip() or self.frame_id

            pose_msg = PoseWithCovarianceStamped()
            pose_msg.header.stamp = self.get_clock().now().to_msg()
            pose_msg.header.frame_id = frame_id
            pose_msg.pose.pose.position.x = x
            pose_msg.pose.pose.position.y = y
            pose_msg.pose.pose.position.z = 0.0
            pose_msg.pose.pose.orientation.x = 0.0
            pose_msg.pose.pose.orientation.y = 0.0
            pose_msg.pose.pose.orientation.z = math.sin(yaw * 0.5)
            pose_msg.pose.pose.orientation.w = math.cos(yaw * 0.5)

            cov = [0.0] * 36
            cov[0] = 0.25
            cov[7] = 0.25
            cov[35] = 0.0685
            pose_msg.pose.covariance = cov

            self.initial_pose_pub.publish(pose_msg)
            self.get_logger().info(
                'Published /initialpose: frame=%s x=%.3f y=%.3f yaw=%.3f'
                % (frame_id, x, y, yaw)
            )
        except Exception as exc:
            self.get_logger().warn('Invalid /localization/set_initial_pose: %s' % exc)

    def _on_rtk_status(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
            if isinstance(payload, dict) and 'mode' in payload:
                self.rtk_status = str(payload['mode'])
        except Exception:
            pass

    def _publish_keepout_cloud_once(self) -> None:
        if self.latest_robot_pose is None:
            # Wait for valid map->base_link pose so points can be transformed into base_link
            return
        rx, ry, ryaw = self.latest_robot_pose
        pts_map = sample_keepout_zones_as_points(
            zones=self.keepout_zones,
            center_xy=(rx, ry),
            radius_m=self.keepout_cloud_radius_m,
            edge_spacing_m=0.15,
            interior_spacing_m=0.80,
            z_height=0.40,
        )
        pts_body = world_points_to_body(pts_map, rx, ry, ryaw)
        now_msg = self.get_clock().now().to_msg()
        cloud_msg = pack_xyz_to_pointcloud2(pts_body, self.base_frame, now_msg)
        self.keepout_cloud_pub.publish(cloud_msg)

    def _on_keepout_cloud_timer(self) -> None:
        if not self.publish_keepout_cloud:
            return
        if not self.keepout_zones:
            return
        self._publish_keepout_cloud_once()

    def _on_pose_timer(self) -> None:
        now_wall = time.time()
        try:
            tf_msg = self.tf_buffer.lookup_transform(self.frame_id, self.base_frame, Time())
            t = tf_msg.transform.translation
            r = tf_msg.transform.rotation
            yaw = quaternion_to_yaw(r.x, r.y, r.z, r.w)
            self.latest_robot_pose = (float(t.x), float(t.y), float(yaw))
            payload = {
                'frame_id': self.frame_id,
                'pose_valid': True,
                'x': round(float(t.x), 4),
                'y': round(float(t.y), 4),
                'yaw': round(float(yaw), 4),
                'loc_mode': self.localization_mode,
                'rtk_status': self.rtk_status,
                'stamp': round(now_wall, 3),
            }
            if self._tf_warned:
                self._tf_warned = False
                self.get_logger().info(
                    'TF %s -> %s recovered.' % (self.frame_id, self.base_frame)
                )
        except TransformException:
            if not self._tf_warned:
                self._tf_warned = True
                self.get_logger().debug(
                    'Waiting for TF %s -> %s to publish valid /robot/pose.'
                    % (self.frame_id, self.base_frame)
                )
            payload = {
                'frame_id': self.frame_id,
                'pose_valid': False,
                'x': 0.0,
                'y': 0.0,
                'yaw': 0.0,
                'loc_mode': self.localization_mode,
                'rtk_status': self.rtk_status,
                'stamp': round(now_wall, 3),
            }

        self._publish_json(self.robot_pose_pub, payload)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MapAssetsManager()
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
