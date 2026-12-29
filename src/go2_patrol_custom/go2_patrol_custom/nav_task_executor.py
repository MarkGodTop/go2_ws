#!/usr/bin/env python3
"""Waypoint & multi-point patrol task executor for Unitree Go2 EDU on ROS 2 Foxy.

Receives JSON commands on /nav/task_cmd:
- goto: single saved waypoint navigation
- goto_pose: arbitrary map pose navigation
- patrol_start: ordered multi-waypoint sequential or continuous loop patrol
  with configurable per-waypoint dwell pause
- cancel: cancel active goal / stop active patrol sequence
- stop: emergency stop (zero /cmd_vel_nav + cancel active goal/patrol)

Safety guards:
1. Validates targets against both keepout polygon interiors (GOAL_IN_KEEPOUT)
   and lethal footprint inflation margins (GOAL_TOO_CLOSE_KEEPOUT).
2. Subscribes to /localization/status and automatically aborts & zeroes
   velocity (LOCALIZATION_LOST) if the localizer reports kidnap/lost health.
"""

import functools
import json
import math
import time
from typing import Any, Dict, List, Optional, Tuple

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from go2_patrol_custom.geometry_utils import point_near_any_zone


class NavTaskExecutor(Node):
    def __init__(self) -> None:
        super().__init__('nav_task_executor')

        self.declare_parameter('action_name', 'navigate_to_pose')
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('default_timeout_sec', 90.0)
        self.declare_parameter('accept_timeout_sec', 10.0)
        self.declare_parameter('status_rate_hz', 2.0)
        self.declare_parameter('keepout_safety_margin_m', 0.32)
        self.declare_parameter('pause_on_localization_lost', True)
        self.declare_parameter('loc_status_topic', '/localization/status')
        self.declare_parameter('patrol_max_consecutive_failures', 2)

        self.action_name = str(self.get_parameter('action_name').value)
        self.frame_id = str(self.get_parameter('frame_id').value).strip() or 'map'
        self.default_timeout_sec = float(self.get_parameter('default_timeout_sec').value)
        self.accept_timeout_sec = float(self.get_parameter('accept_timeout_sec').value)
        self.status_rate_hz = max(0.5, float(self.get_parameter('status_rate_hz').value))
        self.status_period_sec = 1.0 / self.status_rate_hz
        self.keepout_safety_margin_m = max(
            0.0, float(self.get_parameter('keepout_safety_margin_m').value)
        )
        self.pause_on_loc_lost = bool(
            self.get_parameter('pause_on_localization_lost').value
        )
        loc_status_topic = (
            str(self.get_parameter('loc_status_topic').value).strip()
            or '/localization/status'
        )
        self.patrol_max_consecutive_failures = max(
            1, int(self.get_parameter('patrol_max_consecutive_failures').value)
        )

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

        self.action_client = ActionClient(self, NavigateToPose, self.action_name)

        self.waypoints_sub = self.create_subscription(
            String, '/waypoints/list', self._on_waypoints_list, latched_qos
        )
        self.keepout_sub = self.create_subscription(
            String, '/keepout/zones', self._on_keepout_zones, latched_qos
        )
        self.loc_status_sub = self.create_subscription(
            String, loc_status_topic, self._on_loc_status, latched_qos
        )
        self.task_cmd_sub = self.create_subscription(
            String, '/nav/task_cmd', self._on_task_cmd, cmd_qos
        )

        self.task_status_pub = self.create_publisher(String, '/nav/task_status', latched_qos)
        self.cmd_vel_nav_pub = self.create_publisher(Twist, '/cmd_vel_nav', cmd_qos)

        self.waypoints_by_name: Dict[str, Dict[str, Any]] = {}
        self.waypoints_ordered: List[str] = []
        self.keepout_zones: List[Dict[str, Any]] = []
        self.loc_health: str = 'UNKNOWN'

        # Internal state machine: IDLE | WAITING_ACCEPT | RUNNING | DWELLING
        self.phase: str = 'IDLE'
        self.goal_seq: int = 0
        self.active_task_id: str = ''
        self.active_waypoint_name: str = ''
        self.active_target_xy: Optional[Tuple[float, float]] = None
        self.active_frame_id: str = self.frame_id
        self.active_timeout_sec: float = self.default_timeout_sec
        self.task_start_mono: float = 0.0
        self.last_status_pub_mono: float = 0.0
        self.distance_remaining: float = 0.0
        self.goal_handle: Any = None

        # Multi-point sequential / loop patrol queue state
        self.patrol_active: bool = False
        self.patrol_id: str = ''
        self.patrol_waypoints: List[str] = []
        self.patrol_loop: bool = False
        self.patrol_dwell_sec: float = 2.0
        self.patrol_timeout_sec: float = self.default_timeout_sec
        self.patrol_index: int = 0
        self.patrol_lap: int = 1
        self.patrol_consecutive_failures: int = 0
        self.dwell_until_mono: float = 0.0

        self._publish_status(
            task_id='',
            waypoint_name='',
            state='IDLE',
            reason='OK',
            distance_remaining=0.0,
            elapsed_sec=0.0,
        )

        self.monitor_timer = self.create_timer(0.1, self._on_monitor_timer)
        self.get_logger().info(
            'nav_task_executor ready: action=%s, default_timeout=%.1fs, keepout_margin=%.2fm'
            % (self.action_name, self.default_timeout_sec, self.keepout_safety_margin_m)
        )

    # ------------------------------------------------------------------
    # Status publishing & helpers
    # ------------------------------------------------------------------
    def _publish_status(
        self,
        task_id: str,
        waypoint_name: str,
        state: str,
        reason: str,
        distance_remaining: float,
        elapsed_sec: float,
    ) -> None:
        dist_val = float(distance_remaining) if math.isfinite(distance_remaining) else 0.0
        elapsed_val = max(0.0, float(elapsed_sec)) if math.isfinite(elapsed_sec) else 0.0
        dwell_rem = (
            max(0.0, self.dwell_until_mono - time.monotonic())
            if self.phase == 'DWELLING'
            else 0.0
        )
        payload = {
            'task_id': str(task_id),
            'waypoint_name': str(waypoint_name),
            'state': str(state),
            'reason': str(reason),
            'distance_remaining': round(dist_val, 3),
            'elapsed_sec': round(elapsed_val, 2),
            'patrol_active': bool(self.patrol_active),
            'patrol_loop': bool(self.patrol_loop) if self.patrol_active else False,
            'patrol_index': int(self.patrol_index + 1) if self.patrol_active else 0,
            'patrol_total': len(self.patrol_waypoints) if self.patrol_active else 0,
            'patrol_lap': int(self.patrol_lap) if self.patrol_active else 0,
            'dwell_remaining_sec': round(dwell_rem, 1),
            'stamp': round(time.time(), 3),
        }
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        self.task_status_pub.publish(msg)
        self.last_status_pub_mono = time.monotonic()

    def _clear_active_task(self) -> None:
        self.phase = 'IDLE'
        self.active_task_id = ''
        self.active_waypoint_name = ''
        self.active_target_xy = None
        self.active_frame_id = self.frame_id
        self.goal_handle = None
        self.distance_remaining = 0.0
        self.dwell_until_mono = 0.0

    def _clear_patrol(self) -> None:
        self.patrol_active = False
        self.patrol_id = ''
        self.patrol_waypoints = []
        self.patrol_loop = False
        self.patrol_index = 0
        self.patrol_lap = 1
        self.patrol_consecutive_failures = 0
        self.dwell_until_mono = 0.0

    def _cancel_active_goal_handle(self) -> None:
        handle = self.goal_handle
        self.goal_handle = None
        if handle is not None:
            try:
                handle.cancel_goal_async()
            except Exception as exc:
                self.get_logger().warn('Cancel Nav2 goal warning: %s' % exc)

    def _check_keepout_violation(
        self, tx: float, ty: float, frame_id: str
    ) -> Optional[Tuple[str, str, float]]:
        """Return (reason_code, zone_id, dist_m) if target violates keepout + margin."""
        if frame_id != self.frame_id or not self.keepout_zones:
            return None
        hit = point_near_any_zone(tx, ty, self.keepout_zones, self.keepout_safety_margin_m)
        if hit is None:
            return None
        zone_id, dist_m = hit
        reason = 'GOAL_IN_KEEPOUT' if dist_m <= 1e-6 else 'GOAL_TOO_CLOSE_KEEPOUT'
        return (reason, zone_id, dist_m)

    def _build_goal(self, tx: float, ty: float, yaw: float, frame_id: str) -> NavigateToPose.Goal:
        goal = NavigateToPose.Goal()
        pose = PoseStamped()
        pose.header.frame_id = frame_id
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = float(tx)
        pose.pose.position.y = float(ty)
        pose.pose.position.z = 0.0
        pose.pose.orientation.x = 0.0
        pose.pose.orientation.y = 0.0
        pose.pose.orientation.z = math.sin(float(yaw) * 0.5)
        pose.pose.orientation.w = math.cos(float(yaw) * 0.5)
        goal.pose = pose
        return goal

    @staticmethod
    def _parse_finite_float(raw: Any) -> Optional[float]:
        if isinstance(raw, bool):
            return None
        try:
            val = float(raw)
        except (TypeError, ValueError):
            return None
        return val if math.isfinite(val) else None

    def _parse_timeout_sec(self, payload: Dict[str, Any]) -> float:
        raw_timeout = payload.get('timeout_sec', self.default_timeout_sec)
        val = self._parse_finite_float(raw_timeout)
        if val is None or val <= 0.0:
            return self.default_timeout_sec
        return val

    # ------------------------------------------------------------------
    # Asset & localization subscriptions
    # ------------------------------------------------------------------
    def _on_waypoints_list(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
            if not isinstance(payload, dict) or not isinstance(payload.get('waypoints'), list):
                return
            mapping: Dict[str, Dict[str, Any]] = {}
            ordered: List[str] = []
            for wp in payload['waypoints']:
                if isinstance(wp, dict) and wp.get('name'):
                    name = str(wp['name'])
                    mapping[name] = wp
                    ordered.append(name)
            self.waypoints_by_name = mapping
            self.waypoints_ordered = ordered
        except Exception as exc:
            self.get_logger().warn('Failed to parse /waypoints/list: %s' % exc)

    def _on_keepout_zones(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
            if not isinstance(payload, dict) or not isinstance(payload.get('zones'), list):
                return
            self.keepout_zones = [z for z in payload['zones'] if isinstance(z, dict)]
        except Exception as exc:
            self.get_logger().warn('Failed to parse /keepout/zones: %s' % exc)
            return

        if (
            self.phase in ('WAITING_ACCEPT', 'RUNNING')
            and self.active_target_xy is not None
            and self.active_frame_id == self.frame_id
        ):
            tx, ty = self.active_target_xy
            violation = self._check_keepout_violation(tx, ty, self.active_frame_id)
            if violation is not None:
                reason, hit_zone_id, dist_m = violation
                task_id = self.active_task_id
                wp_name = self.active_waypoint_name
                elapsed = time.monotonic() - self.task_start_mono
                dist = self.distance_remaining
                self.goal_seq += 1
                self._cancel_active_goal_handle()
                self._clear_patrol()
                self._clear_active_task()
                self.get_logger().warn(
                    'Active goal %s (%s) invalidated by keepout zone %s (dist=%.2fm); canceling.'
                    % (task_id, wp_name, hit_zone_id, dist_m)
                )
                self._publish_status(
                    task_id=task_id,
                    waypoint_name=wp_name,
                    state='FAILED',
                    reason=reason,
                    distance_remaining=dist,
                    elapsed_sec=elapsed,
                )

    def _on_loc_status(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
            if not isinstance(payload, dict):
                return
            health = str(payload.get('health', 'UNKNOWN')).upper()
            self.loc_health = health
        except Exception:
            return

        if (
            self.pause_on_loc_lost
            and self.loc_health == 'LOST'
            and self.phase in ('WAITING_ACCEPT', 'RUNNING', 'DWELLING')
        ):
            task_id = self.active_task_id or self.patrol_id
            wp_name = self.active_waypoint_name
            elapsed = (
                time.monotonic() - self.task_start_mono
                if self.task_start_mono > 0.0
                else 0.0
            )
            dist = self.distance_remaining
            self.goal_seq += 1
            self.cmd_vel_nav_pub.publish(Twist())
            self._cancel_active_goal_handle()
            self._clear_patrol()
            self._clear_active_task()
            self.get_logger().error(
                'Localization LOST during task %s (%s)! Paused navigation and zeroed /cmd_vel_nav.'
                % (task_id, wp_name)
            )
            self._publish_status(
                task_id=task_id,
                waypoint_name=wp_name,
                state='FAILED',
                reason='LOCALIZATION_LOST',
                distance_remaining=dist,
                elapsed_sec=elapsed,
            )

    # ------------------------------------------------------------------
    # Task command handler
    # ------------------------------------------------------------------
    def _on_task_cmd(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
            if not isinstance(payload, dict):
                raise ValueError('Task command must be a JSON object.')
        except Exception as exc:
            self.get_logger().warn('Invalid JSON on /nav/task_cmd: %s' % exc)
            return

        cmd = str(payload.get('cmd', '')).strip().lower()
        if cmd == 'goto':
            self._clear_patrol()
            self._handle_goto(payload)
        elif cmd == 'goto_pose':
            self._clear_patrol()
            self._handle_goto_pose(payload)
        elif cmd == 'patrol_start':
            self._handle_patrol_start(payload)
        elif cmd == 'cancel':
            self._handle_cancel(payload)
        elif cmd == 'stop':
            self._handle_stop()
        else:
            self.get_logger().warn('Unsupported /nav/task_cmd cmd=%s' % cmd)

    def _dispatch_goal(
        self,
        task_id: str,
        label: str,
        tx: float,
        ty: float,
        yaw: float,
        timeout_sec: float,
        frame_id: str,
    ) -> bool:
        if self.pause_on_loc_lost and self.loc_health == 'LOST':
            self._clear_patrol()
            self.get_logger().warn(
                'Task %s rejected: localization health is LOST; recalibrate first.' % task_id
            )
            self._publish_status(
                task_id=task_id,
                waypoint_name=label,
                state='FAILED',
                reason='LOCALIZATION_LOST',
                distance_remaining=0.0,
                elapsed_sec=0.0,
            )
            return False

        # 1. Validate target against keepout zones + footprint inflation safety margin
        violation = self._check_keepout_violation(tx, ty, frame_id)
        if violation is not None:
            reason, hit_zone_id, dist_m = violation
            self._clear_patrol()
            self.get_logger().warn(
                'Task %s failed: target %s (%.2f, %.2f) violates keepout zone %s (dist=%.2fm, reason=%s).'
                % (task_id, label, tx, ty, hit_zone_id, dist_m, reason)
            )
            self._publish_status(
                task_id=task_id,
                waypoint_name=label,
                state='FAILED',
                reason=reason,
                distance_remaining=0.0,
                elapsed_sec=0.0,
            )
            return False

        # 2. Preempt any currently running task
        if self.phase in ('WAITING_ACCEPT', 'RUNNING', 'DWELLING'):
            old_task_id = self.active_task_id
            old_wp_name = self.active_waypoint_name
            old_elapsed = (
                time.monotonic() - self.task_start_mono
                if self.task_start_mono > 0.0
                else 0.0
            )
            old_dist = self.distance_remaining
            self.get_logger().info(
                'Preempting active task %s (%s) with new task %s (%s).'
                % (old_task_id, old_wp_name, task_id, label)
            )
            self.goal_seq += 1
            self._cancel_active_goal_handle()
            self._clear_active_task()
            if not self.patrol_active:
                self._publish_status(
                    task_id=old_task_id,
                    waypoint_name=old_wp_name,
                    state='CANCELED',
                    reason='PREEMPTED',
                    distance_remaining=old_dist,
                    elapsed_sec=old_elapsed,
                )

        # 3. Check Nav2 action server availability
        if not self.action_client.wait_for_server(timeout_sec=0.5):
            self._clear_patrol()
            self.get_logger().error('Task %s failed: Nav2 action server unavailable.' % task_id)
            self._publish_status(
                task_id=task_id,
                waypoint_name=label,
                state='FAILED',
                reason='NAV2_UNAVAILABLE',
                distance_remaining=0.0,
                elapsed_sec=0.0,
            )
            return False

        # 4. Send Nav2 goal asynchronously
        self.goal_seq += 1
        seq = self.goal_seq
        self.phase = 'WAITING_ACCEPT'
        self.active_task_id = task_id
        self.active_waypoint_name = label
        self.active_target_xy = (tx, ty)
        self.active_frame_id = frame_id
        self.active_timeout_sec = timeout_sec
        self.task_start_mono = time.monotonic()
        self.distance_remaining = 0.0
        self.goal_handle = None

        goal_msg = self._build_goal(tx, ty, yaw, frame_id)
        send_future = self.action_client.send_goal_async(
            goal_msg,
            feedback_callback=functools.partial(self._on_feedback, seq),
        )
        send_future.add_done_callback(functools.partial(self._on_goal_response, seq))

        self.get_logger().info(
            'Dispatched task %s -> %s (%.2f, %.2f, yaw=%.2f, frame=%s, timeout=%.1fs)'
            % (task_id, label, tx, ty, yaw, frame_id, timeout_sec)
        )
        return True

    def _dispatch_current_patrol_leg(self) -> None:
        if not self.patrol_active or not self.patrol_waypoints:
            return
        wp_name = self.patrol_waypoints[self.patrol_index]
        wp = self.waypoints_by_name.get(wp_name)
        leg_task_id = '%s_L%d_%d' % (self.patrol_id, self.patrol_lap, self.patrol_index + 1)
        if wp is None:
            self._clear_patrol()
            self._clear_active_task()
            self.get_logger().warn(
                'Patrol leg failed: waypoint %s no longer exists.' % wp_name
            )
            self._publish_status(
                task_id=leg_task_id,
                waypoint_name=wp_name,
                state='FAILED',
                reason='WAYPOINT_NOT_FOUND',
                distance_remaining=0.0,
                elapsed_sec=0.0,
            )
            return

        self._dispatch_goal(
            task_id=leg_task_id,
            label=wp_name,
            tx=float(wp['x']),
            ty=float(wp['y']),
            yaw=float(wp.get('yaw', 0.0)),
            timeout_sec=self.patrol_timeout_sec,
            frame_id=self.frame_id,
        )

    def _handle_patrol_start(self, payload: Dict[str, Any]) -> None:
        patrol_id = str(payload.get('task_id', '')).strip() or (
            'patrol_%d' % int(time.time() * 1000)
        )
        raw_wps = payload.get('waypoints')
        if isinstance(raw_wps, list) and len(raw_wps) > 0:
            route = [str(n).strip() for n in raw_wps if str(n).strip()]
        else:
            route = list(self.waypoints_ordered)

        if not route:
            self.get_logger().warn('Patrol %s rejected: no waypoints available.' % patrol_id)
            self._publish_status(
                task_id=patrol_id,
                waypoint_name='',
                state='FAILED',
                reason='EMPTY_ROUTE',
                distance_remaining=0.0,
                elapsed_sec=0.0,
            )
            return

        # Pre-validate every waypoint in route before starting
        for wp_name in route:
            wp = self.waypoints_by_name.get(wp_name)
            if wp is None:
                self.get_logger().warn(
                    'Patrol %s rejected: waypoint %s not found.' % (patrol_id, wp_name)
                )
                self._publish_status(
                    task_id=patrol_id,
                    waypoint_name=wp_name,
                    state='FAILED',
                    reason='WAYPOINT_NOT_FOUND',
                    distance_remaining=0.0,
                    elapsed_sec=0.0,
                )
                return
            violation = self._check_keepout_violation(
                float(wp['x']), float(wp['y']), self.frame_id
            )
            if violation is not None:
                reason, zid, dist_m = violation
                self.get_logger().warn(
                    'Patrol %s rejected: waypoint %s too close/inside keepout %s (dist=%.2fm).'
                    % (patrol_id, wp_name, zid, dist_m)
                )
                self._publish_status(
                    task_id=patrol_id,
                    waypoint_name=wp_name,
                    state='FAILED',
                    reason=reason,
                    distance_remaining=0.0,
                    elapsed_sec=0.0,
                )
                return

        loop = bool(payload.get('loop', False))
        raw_dwell = self._parse_finite_float(payload.get('dwell_sec', 2.0))
        dwell_sec = max(0.0, min(300.0, 2.0 if raw_dwell is None else raw_dwell))
        timeout_sec = self._parse_timeout_sec(payload)

        # Cancel any prior task cleanly before starting new patrol
        if self.phase in ('WAITING_ACCEPT', 'RUNNING', 'DWELLING'):
            self.goal_seq += 1
            self._cancel_active_goal_handle()
            self._clear_active_task()

        self.patrol_active = True
        self.patrol_id = patrol_id
        self.patrol_waypoints = route
        self.patrol_loop = loop
        self.patrol_dwell_sec = dwell_sec
        self.patrol_timeout_sec = timeout_sec
        self.patrol_index = 0
        self.patrol_lap = 1
        self.patrol_consecutive_failures = 0

        self.get_logger().info(
            'Starting patrol %s: route=%s, loop=%s, dwell=%.1fs, leg_timeout=%.1fs'
            % (patrol_id, '->'.join(route), loop, dwell_sec, timeout_sec)
        )
        self._dispatch_current_patrol_leg()

    def _handle_goto(self, payload: Dict[str, Any]) -> None:
        task_id = str(payload.get('task_id', '')).strip() or ('goto_%d' % int(time.time() * 1000))
        wp_name = str(payload.get('waypoint_name', '')).strip()
        timeout_sec = self._parse_timeout_sec(payload)

        wp = self.waypoints_by_name.get(wp_name)
        if wp is None:
            self.get_logger().warn('Task %s failed: waypoint %s not found.' % (task_id, wp_name))
            self._publish_status(
                task_id=task_id,
                waypoint_name=wp_name,
                state='FAILED',
                reason='WAYPOINT_NOT_FOUND',
                distance_remaining=0.0,
                elapsed_sec=0.0,
            )
            return

        self._dispatch_goal(
            task_id=task_id,
            label=wp_name,
            tx=float(wp['x']),
            ty=float(wp['y']),
            yaw=float(wp.get('yaw', 0.0)),
            timeout_sec=timeout_sec,
            frame_id=self.frame_id,
        )

    def _handle_goto_pose(self, payload: Dict[str, Any]) -> None:
        task_id = str(payload.get('task_id', '')).strip() or ('pose_%d' % int(time.time() * 1000))
        raw_label = str(payload.get('label', '')).strip()

        if 'x' not in payload or 'y' not in payload:
            self.get_logger().warn('Task %s failed: goto_pose missing x or y.' % task_id)
            self._publish_status(
                task_id=task_id,
                waypoint_name=raw_label,
                state='FAILED',
                reason='INVALID_POSE',
                distance_remaining=0.0,
                elapsed_sec=0.0,
            )
            return

        tx = self._parse_finite_float(payload.get('x'))
        ty = self._parse_finite_float(payload.get('y'))
        yaw = self._parse_finite_float(payload.get('yaw', 0.0))
        if tx is None or ty is None or yaw is None:
            self.get_logger().warn('Task %s failed: goto_pose has invalid x/y/yaw.' % task_id)
            self._publish_status(
                task_id=task_id,
                waypoint_name=raw_label,
                state='FAILED',
                reason='INVALID_POSE',
                distance_remaining=0.0,
                elapsed_sec=0.0,
            )
            return

        frame_id = str(payload.get('frame_id', self.frame_id)).strip() or self.frame_id
        label = raw_label or ('(%.2f, %.2f)' % (tx, ty))
        timeout_sec = self._parse_timeout_sec(payload)

        self._dispatch_goal(
            task_id=task_id,
            label=label,
            tx=tx,
            ty=ty,
            yaw=yaw,
            timeout_sec=timeout_sec,
            frame_id=frame_id,
        )

    def _handle_cancel(self, payload: Dict[str, Any]) -> None:
        req_task_id = str(payload.get('task_id', '')).strip()
        if self.phase not in ('WAITING_ACCEPT', 'RUNNING', 'DWELLING') and not self.patrol_active:
            self.get_logger().info('Cancel ignored: no active task.')
            return
        if (
            req_task_id
            and not self.patrol_active
            and req_task_id != self.active_task_id
        ):
            self.get_logger().info(
                'Cancel ignored: requested task_id=%s != active task_id=%s.'
                % (req_task_id, self.active_task_id)
            )
            return

        task_id = self.active_task_id or self.patrol_id
        wp_name = self.active_waypoint_name
        elapsed = (
            time.monotonic() - self.task_start_mono if self.task_start_mono > 0.0 else 0.0
        )
        dist = self.distance_remaining
        self.goal_seq += 1
        self._cancel_active_goal_handle()
        self._clear_patrol()
        self._clear_active_task()
        self.get_logger().info('Canceled task/patrol %s (%s) by command.' % (task_id, wp_name))
        self._publish_status(
            task_id=task_id,
            waypoint_name=wp_name,
            state='CANCELED',
            reason='CANCELED_BY_CMD',
            distance_remaining=dist,
            elapsed_sec=elapsed,
        )

    def _handle_stop(self) -> None:
        self.cmd_vel_nav_pub.publish(Twist())
        if self.phase in ('WAITING_ACCEPT', 'RUNNING', 'DWELLING') or self.patrol_active:
            task_id = self.active_task_id or self.patrol_id
            wp_name = self.active_waypoint_name
            elapsed = (
                time.monotonic() - self.task_start_mono
                if self.task_start_mono > 0.0
                else 0.0
            )
            dist = self.distance_remaining
            self.goal_seq += 1
            self._cancel_active_goal_handle()
            self._clear_patrol()
            self._clear_active_task()
            self.get_logger().warn(
                'Emergency stop received: canceled %s (%s) and zeroed /cmd_vel_nav.'
                % (task_id, wp_name)
            )
            self._publish_status(
                task_id=task_id,
                waypoint_name=wp_name,
                state='CANCELED',
                reason='CANCELED_BY_CMD',
                distance_remaining=dist,
                elapsed_sec=elapsed,
            )
        else:
            self.get_logger().warn('Emergency stop received (idle): zeroed /cmd_vel_nav.')

    # ------------------------------------------------------------------
    # Nav2 action callbacks & monitor timer
    # ------------------------------------------------------------------
    def _on_goal_response(self, seq: int, future: Any) -> None:
        try:
            goal_handle = future.result()
        except Exception as exc:
            if seq != self.goal_seq:
                return
            task_id = self.active_task_id
            wp_name = self.active_waypoint_name
            elapsed = time.monotonic() - self.task_start_mono
            self._clear_patrol()
            self._clear_active_task()
            self.get_logger().error('Task %s goal response error: %s' % (task_id, exc))
            self._publish_status(
                task_id=task_id,
                waypoint_name=wp_name,
                state='FAILED',
                reason='GOAL_REJECTED',
                distance_remaining=0.0,
                elapsed_sec=elapsed,
            )
            return

        if seq != self.goal_seq:
            if goal_handle is not None and goal_handle.accepted:
                try:
                    goal_handle.cancel_goal_async()
                except Exception:
                    pass
            return

        if goal_handle is None or not goal_handle.accepted:
            task_id = self.active_task_id
            wp_name = self.active_waypoint_name
            elapsed = time.monotonic() - self.task_start_mono
            self._clear_patrol()
            self._clear_active_task()
            self.get_logger().warn('Task %s rejected by Nav2.' % task_id)
            self._publish_status(
                task_id=task_id,
                waypoint_name=wp_name,
                state='FAILED',
                reason='GOAL_REJECTED',
                distance_remaining=0.0,
                elapsed_sec=elapsed,
            )
            return

        self.goal_handle = goal_handle
        self.phase = 'RUNNING'
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(functools.partial(self._on_result, seq))

        elapsed = time.monotonic() - self.task_start_mono
        self._publish_status(
            task_id=self.active_task_id,
            waypoint_name=self.active_waypoint_name,
            state='RUNNING',
            reason='OK',
            distance_remaining=self.distance_remaining,
            elapsed_sec=elapsed,
        )

    def _on_feedback(self, seq: int, feedback_msg: Any) -> None:
        if seq != self.goal_seq:
            return
        try:
            fb = feedback_msg.feedback
            if hasattr(fb, 'distance_remaining') and math.isfinite(float(fb.distance_remaining)):
                self.distance_remaining = float(fb.distance_remaining)
        except Exception:
            pass

    def _on_result(self, seq: int, future: Any) -> None:
        if seq != self.goal_seq:
            return

        task_id = self.active_task_id
        wp_name = self.active_waypoint_name
        elapsed = time.monotonic() - self.task_start_mono
        dist = self.distance_remaining

        try:
            res = future.result()
            status = int(res.status) if res is not None else GoalStatus.STATUS_UNKNOWN
        except Exception as exc:
            self.get_logger().error('Task %s result exception: %s' % (task_id, exc))
            status = GoalStatus.STATUS_ABORTED

        self._clear_active_task()

        if status == GoalStatus.STATUS_SUCCEEDED:
            self.patrol_consecutive_failures = 0
            self.get_logger().info(
                'Task %s (%s) SUCCEEDED in %.1fs.' % (task_id, wp_name, elapsed)
            )
            if self.patrol_active and self.patrol_waypoints:
                next_idx = self.patrol_index + 1
                has_more = False
                if next_idx < len(self.patrol_waypoints):
                    self.patrol_index = next_idx
                    has_more = True
                elif self.patrol_loop:
                    self.patrol_index = 0
                    self.patrol_lap += 1
                    has_more = True

                if has_more:
                    if self.patrol_dwell_sec > 0.05:
                        self.phase = 'DWELLING'
                        self.active_task_id = task_id
                        self.active_waypoint_name = wp_name
                        self.task_start_mono = time.monotonic()
                        self.dwell_until_mono = self.task_start_mono + self.patrol_dwell_sec
                        self._publish_status(
                            task_id=task_id,
                            waypoint_name=wp_name,
                            state='RUNNING',
                            reason='PATROL_DWELL',
                            distance_remaining=0.0,
                            elapsed_sec=elapsed,
                        )
                    else:
                        self._dispatch_current_patrol_leg()
                    return

                # Non-loop patrol completed final waypoint
                self.get_logger().info(
                    'Patrol %s completed all %d waypoints.'
                    % (self.patrol_id, len(self.patrol_waypoints))
                )
                self._clear_patrol()
                self._publish_status(
                    task_id=task_id,
                    waypoint_name=wp_name,
                    state='SUCCEEDED',
                    reason='PATROL_COMPLETED',
                    distance_remaining=0.0,
                    elapsed_sec=elapsed,
                )
                return

            self._publish_status(
                task_id=task_id,
                waypoint_name=wp_name,
                state='SUCCEEDED',
                reason='OK',
                distance_remaining=0.0,
                elapsed_sec=elapsed,
            )
        elif status == GoalStatus.STATUS_CANCELED:
            self._clear_patrol()
            self.get_logger().info('Task %s (%s) CANCELED.' % (task_id, wp_name))
            self._publish_status(
                task_id=task_id,
                waypoint_name=wp_name,
                state='CANCELED',
                reason='CANCELED_BY_CMD',
                distance_remaining=dist,
                elapsed_sec=elapsed,
            )
        else:
            self._handle_patrol_leg_failure(
                task_id=task_id,
                wp_name=wp_name,
                reason='NAV2_ABORTED',
                dist=dist,
                elapsed=elapsed,
                detail='Nav2 status=%d' % status,
            )

    def _handle_patrol_leg_failure(
        self,
        task_id: str,
        wp_name: str,
        reason: str,
        dist: float,
        elapsed: float,
        detail: str = '',
    ) -> None:
        """Skip a single failed patrol leg to continue the route; abort if consecutive failures reach limit."""
        if self.patrol_active and self.patrol_waypoints:
            self.patrol_consecutive_failures += 1
            next_idx = self.patrol_index + 1
            has_next = False
            if next_idx < len(self.patrol_waypoints):
                has_next = True
            elif self.patrol_loop and len(self.patrol_waypoints) > 1:
                has_next = True

            if (
                has_next
                and self.patrol_consecutive_failures < self.patrol_max_consecutive_failures
            ):
                if next_idx < len(self.patrol_waypoints):
                    self.patrol_index = next_idx
                else:
                    self.patrol_index = 0
                    self.patrol_lap += 1
                next_wp = self.patrol_waypoints[self.patrol_index]
                self.get_logger().warn(
                    'Patrol leg %s (%s) failed (%s%s); skipping to next waypoint %s after 0.6s settle (%d/%d consecutive failures).'
                    % (
                        task_id,
                        wp_name,
                        reason,
                        (', ' + detail) if detail else '',
                        next_wp,
                        self.patrol_consecutive_failures,
                        self.patrol_max_consecutive_failures,
                    )
                )
                # Let bt_navigator finish canceling the old goal before dispatching the next leg
                self.phase = 'DWELLING'
                self.active_task_id = task_id
                self.active_waypoint_name = wp_name
                self.task_start_mono = time.monotonic()
                self.dwell_until_mono = self.task_start_mono + 0.6
                self._publish_status(
                    task_id=task_id,
                    waypoint_name=wp_name,
                    state='RUNNING',
                    reason='PATROL_SKIP_SETTLE',
                    distance_remaining=0.0,
                    elapsed_sec=elapsed,
                )
                return

        self._clear_patrol()
        self.get_logger().warn(
            'Task %s (%s) FAILED (%s%s).'
            % (task_id, wp_name, reason, (', ' + detail) if detail else '')
        )
        self._publish_status(
            task_id=task_id,
            waypoint_name=wp_name,
            state='FAILED',
            reason=reason,
            distance_remaining=dist,
            elapsed_sec=elapsed,
        )

    def _on_monitor_timer(self) -> None:
        now = time.monotonic()

        if self.phase == 'DWELLING':
            if now >= self.dwell_until_mono:
                self._clear_active_task()
                self._dispatch_current_patrol_leg()
            elif (now - self.last_status_pub_mono) >= self.status_period_sec:
                self._publish_status(
                    task_id=self.active_task_id,
                    waypoint_name=self.active_waypoint_name,
                    state='RUNNING',
                    reason='PATROL_DWELL',
                    distance_remaining=0.0,
                    elapsed_sec=now - self.task_start_mono,
                )
            return

        if self.phase == 'WAITING_ACCEPT':
            elapsed = now - self.task_start_mono
            if elapsed > self.accept_timeout_sec:
                task_id = self.active_task_id
                wp_name = self.active_waypoint_name
                self.goal_seq += 1
                self._cancel_active_goal_handle()
                self._clear_patrol()
                self._clear_active_task()
                self.get_logger().error(
                    'Task %s (%s) failed: Nav2 accept timeout (%.1fs).'
                    % (task_id, wp_name, elapsed)
                )
                self._publish_status(
                    task_id=task_id,
                    waypoint_name=wp_name,
                    state='FAILED',
                    reason='ACCEPT_TIMEOUT',
                    distance_remaining=0.0,
                    elapsed_sec=elapsed,
                )
            return

        if self.phase == 'RUNNING':
            elapsed = now - self.task_start_mono
            if elapsed > self.active_timeout_sec:
                task_id = self.active_task_id
                wp_name = self.active_waypoint_name
                dist = self.distance_remaining
                self.goal_seq += 1
                self._cancel_active_goal_handle()
                self._clear_active_task()
                self.get_logger().warn(
                    'Task %s (%s) timed out after %.1fs (BLOCKED_TIMEOUT); canceling Nav2 goal.'
                    % (task_id, wp_name, elapsed)
                )
                self._handle_patrol_leg_failure(
                    task_id=task_id,
                    wp_name=wp_name,
                    reason='BLOCKED_TIMEOUT',
                    dist=dist,
                    elapsed=elapsed,
                    detail='timeout=%.1fs' % elapsed,
                )
                return

            if (now - self.last_status_pub_mono) >= self.status_period_sec:
                self._publish_status(
                    task_id=self.active_task_id,
                    waypoint_name=self.active_waypoint_name,
                    state='RUNNING',
                    reason='OK',
                    distance_remaining=self.distance_remaining,
                    elapsed_sec=elapsed,
                )

    def shutdown_cleanup(self) -> None:
        self.goal_seq += 1
        self._cancel_active_goal_handle()
        self._clear_patrol()
        self._clear_active_task()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = NavTaskExecutor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown_cleanup()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
