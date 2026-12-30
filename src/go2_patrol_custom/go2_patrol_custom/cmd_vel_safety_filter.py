#!/usr/bin/env python3
"""Velocity safety filter for Unitree Go2 EDU on ROS 2 Foxy.

Features:
1. Clamps linear/angular velocities; controls low-speed reverse via min_vx
   (defaults to 0.0 for standalone safety; explicitly enabled in launch files).
2. Enforces a watchdog timeout that zeroes /cmd_vel if Nav2 stalls.
3. Monitors front LaserScan sector for hard obstacle stop (pedestrian safety),
   while allowing slow reverse to escape close front obstacles when min_vx < 0.
4. Polygon Geofence Hard-Stop Guard (for pond/water/restricted borders):
   monitors /robot/pose against /keepout/zones with lookahead projection,
   blocking motion toward/into any keepout zone while allowing safe retreat.
5. Optional localization-lost hard stop (/localization/status health == LOST).
"""

from __future__ import annotations

import json
import math
from typing import Any, Dict, List, Optional, Sequence, Tuple

from go2_patrol_custom.geometry_utils import point_near_any_zone

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from geometry_msgs.msg import Twist
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String

    _ROS_AVAILABLE = True
except ImportError:  # pragma: no cover - allow pure-Python unit tests off-robot
    _ROS_AVAILABLE = False


def clamp(val: float, low: float, high: float) -> float:
    return max(low, min(high, val))


def normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _quantize_dist(dist_m: float, step_m: float = 0.2) -> float:
    """Quantize distance in meters (default 0.2m buckets) to reduce status/log chatter."""
    if not math.isfinite(dist_m) or dist_m <= 0.0:
        return 0.0
    step = max(0.05, float(step_m))
    return round(round(float(dist_m) / step) * step, 1)


def evaluate_geofence_cmd(
    robot_pose: Tuple[float, float, float],
    vx: float,
    vy: float,
    wz: float,
    keepout_zones: Sequence[Dict[str, Any]],
    stop_margin_m: float = 0.45,
    warn_margin_m: float = 0.90,
    lookahead_sec: float = 0.50,
    slowdown_max_speed: float = 0.25,
    loc_health: str = 'GOOD',
    coast_margin_m: float = 2.50,
) -> Tuple[float, float, float, Optional[str]]:
    """Evaluate & clamp (vx, vy, wz) against polygon keepout geofences.

    Returns `(safe_vx, safe_vy, safe_wz, status_tag)` where `status_tag` is None
    when clear of all geofences.
    """
    if not keepout_zones:
        return (vx, vy, wz, None)

    rx, ry, ryaw = float(robot_pose[0]), float(robot_pose[1]), float(robot_pose[2])
    if not (math.isfinite(rx) and math.isfinite(ry) and math.isfinite(ryaw)):
        return (vx, vy, wz, None)

    stop_m = max(0.0, float(stop_margin_m))
    warn_m = max(stop_m, float(warn_margin_m))
    dt = max(0.05, float(lookahead_sec))
    is_degraded_loc = str(loc_health or '').upper() in ('COASTING', 'WEAK')
    eff_warn_m = max(warn_m, float(coast_margin_m)) if is_degraded_loc else warn_m
    check_radius = eff_warn_m + max(0.5, math.hypot(vx, vy) * dt + 0.5)

    hit_now = point_near_any_zone(rx, ry, keepout_zones, margin_m=check_radius)
    if hit_now is None:
        return (vx, vy, wz, None)

    zone_now, dist_now = hit_now

    # Project body velocity into map frame over short lookahead
    cos_y = math.cos(ryaw)
    sin_y = math.sin(ryaw)
    world_vx = vx * cos_y - vy * sin_y
    world_vy = vx * sin_y + vy * cos_y
    nx = rx + world_vx * dt
    ny = ry + world_vy * dt

    hit_next = point_near_any_zone(nx, ny, keepout_zones, margin_m=check_radius)
    dist_next = hit_next[1] if hit_next is not None else (check_radius + 1.0)
    zone_next = hit_next[0] if hit_next is not None else zone_now

    moving_trans = math.hypot(vx, vy) > 1e-3
    moving_away = dist_next > (dist_now + 0.015)

    # Case 1: Robot is already inside a keepout zone -> hard stop unless clearly escaping out
    if dist_now <= 1e-6:
        if moving_trans and dist_next > 0.02:
            scale = min(1.0, slowdown_max_speed / max(1e-6, math.hypot(vx, vy)))
            return (
                vx * scale,
                vy * scale,
                wz,
                'GEOFENCE_ESCAPE (zone=%s)' % zone_now,
            )
        return (0.0, 0.0, 0.0, 'GEOFENCE_HARD_STOP_INSIDE (zone=%s)' % zone_now)

    # Case 2: Within hard stop margin or projected to breach stop margin
    if dist_now <= stop_m or dist_next <= stop_m:
        if not moving_trans:
            # Allow in-place rotation outside the zone so robot can face away
            return (
                0.0,
                0.0,
                wz,
                'GEOFENCE_BOUNDARY_TURN (zone=%s, dist=%.1fm)' % (zone_now, _quantize_dist(dist_now)),
            )
        if moving_away:
            scale = min(1.0, slowdown_max_speed / max(1e-6, math.hypot(vx, vy)))
            return (
                vx * scale,
                vy * scale,
                wz,
                'GEOFENCE_RETREAT (zone=%s, dist=%.1fm)' % (zone_now, _quantize_dist(dist_now)),
            )
        # Moving closer to or along the lethal water/keepout edge: block translation
        return (
            0.0,
            0.0,
            wz,
            'GEOFENCE_HARD_STOP (zone=%s, dist=%.1fm)'
            % (zone_next, _quantize_dist(min(dist_now, dist_next))),
        )

    # Case 3: Within warning margin (or wider coast margin when RTK/loc is degraded) -> slow down
    if (dist_now <= eff_warn_m or dist_next <= eff_warn_m) and moving_trans and not moving_away:
        speed = math.hypot(vx, vy)
        if speed > slowdown_max_speed:
            scale = slowdown_max_speed / speed
            tag_prefix = 'GEOFENCE_COAST_SLOWDOWN' if (is_degraded_loc and dist_now > warn_m) else 'GEOFENCE_SLOWDOWN'
            return (
                vx * scale,
                vy * scale,
                wz,
                '%s (zone=%s, dist=%.1fm)' % (tag_prefix, zone_now, _quantize_dist(dist_now)),
            )

    return (vx, vy, wz, None)


if _ROS_AVAILABLE:

    class CmdVelSafetyFilter(Node):
        def __init__(self) -> None:
            super().__init__('cmd_vel_safety_filter')

            self.declare_parameter('cmd_vel_in', '/cmd_vel_nav')
            self.declare_parameter('cmd_vel_out', '/cmd_vel')
            self.declare_parameter('scan_topic', '/scan')
            self.declare_parameter('max_vx', 0.40)
            self.declare_parameter('min_vx', 0.0)
            self.declare_parameter('max_vy', 0.15)
            self.declare_parameter('max_wz', 0.50)
            self.declare_parameter('watchdog_timeout', 0.50)
            self.declare_parameter('scan_timeout', 1.0)
            self.declare_parameter('require_fresh_scan', True)
            self.declare_parameter('front_stop_distance', 0.45)
            self.declare_parameter('full_stop_distance', 0.30)
            self.declare_parameter('front_half_angle_deg', 40.0)
            self.declare_parameter('min_obstacle_points', 3)
            self.declare_parameter('min_valid_range', 0.18)
            self.declare_parameter('publish_rate_hz', 20.0)
            self.declare_parameter('smooth_alpha', 0.40)
            self.declare_parameter('idle_zero_burst_count', 10)
            self.declare_parameter('deadzone_linear', 0.02)
            self.declare_parameter('deadzone_angular', 0.04)

            # Geofence & localization hard-stop parameters
            self.declare_parameter('enable_geofence_guard', True)
            self.declare_parameter('geofence_stop_margin_m', 0.45)
            self.declare_parameter('geofence_warn_margin_m', 0.90)
            self.declare_parameter('geofence_coast_margin_m', 2.50)
            self.declare_parameter('geofence_lookahead_sec', 0.50)
            self.declare_parameter('geofence_pose_timeout_sec', 1.5)
            self.declare_parameter('geofence_fail_closed', False)
            self.declare_parameter('stop_on_localization_lost', False)

            cmd_in = self.get_parameter('cmd_vel_in').get_parameter_value().string_value
            cmd_out = self.get_parameter('cmd_vel_out').get_parameter_value().string_value
            scan_topic = self.get_parameter('scan_topic').get_parameter_value().string_value
            rate_hz = float(self.get_parameter('publish_rate_hz').value)

            sensor_qos = QoSProfile(
                reliability=ReliabilityPolicy.BEST_EFFORT,
                history=HistoryPolicy.KEEP_LAST,
                depth=5,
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

            self.cmd_sub = self.create_subscription(Twist, cmd_in, self._on_cmd_vel, 10)
            self.scan_sub = self.create_subscription(
                LaserScan, scan_topic, self._on_scan, sensor_qos
            )
            self.keepout_sub = self.create_subscription(
                String, '/keepout/zones', self._on_keepout_zones, latched_qos
            )
            self.pose_sub = self.create_subscription(
                String, '/robot/pose', self._on_robot_pose, cmd_qos
            )
            self.loc_status_sub = self.create_subscription(
                String, '/localization/status', self._on_loc_status, latched_qos
            )
            self.task_cmd_sub = self.create_subscription(
                String, '/nav/task_cmd', self._on_task_cmd, cmd_qos
            )
            self.cmd_pub = self.create_publisher(Twist, cmd_out, 10)
            self.status_pub = self.create_publisher(String, '/safety_filter/status', latched_qos)

            self.last_cmd: Twist = Twist()
            self.last_cmd_time: Optional[float] = None
            self.last_scan_time: Optional[float] = None
            self.front_blocked: bool = False
            self.full_blocked: bool = False
            self.nearest_front_dist: float = float('inf')
            self.last_status: str = ''
            self._last_log_category: str = ''
            self._last_log_time: float = 0.0
            self._smooth_vx: float = 0.0
            self._smooth_vy: float = 0.0
            self._smooth_wz: float = 0.0
            self._idle_zero_sent_count: int = 0
            self.estop_latched: bool = False
            self._estop_zero_sent_count: int = 0

            self.keepout_zones: List[Dict[str, Any]] = []
            self.robot_pose: Optional[Tuple[float, float, float]] = None
            self.last_pose_time: Optional[float] = None
            self.loc_health: str = 'UNKNOWN'

            period = 1.0 / max(1.0, rate_hz)
            self.timer = self.create_timer(period, self._on_timer)
            self.get_logger().info(
                'cmd_vel_safety_filter ready: %s -> %s (scan=%s, geofence=%s)'
                % (
                    cmd_in,
                    cmd_out,
                    scan_topic,
                    bool(self.get_parameter('enable_geofence_guard').value),
                )
            )

        def _now_sec(self) -> float:
            return self.get_clock().now().nanoseconds * 1e-9

        def _on_cmd_vel(self, msg: Twist) -> None:
            self.last_cmd = msg
            self.last_cmd_time = self._now_sec()
            self._idle_zero_sent_count = 0

        def _on_keepout_zones(self, msg: String) -> None:
            try:
                payload = json.loads(msg.data)
                if isinstance(payload, dict) and isinstance(payload.get('zones'), list):
                    self.keepout_zones = [z for z in payload['zones'] if isinstance(z, dict)]
            except Exception:
                pass

        def _on_robot_pose(self, msg: String) -> None:
            try:
                payload = json.loads(msg.data)
                if isinstance(payload, dict) and payload.get('pose_valid'):
                    x = float(payload['x'])
                    y = float(payload['y'])
                    yaw = float(payload.get('yaw', 0.0))
                    if math.isfinite(x) and math.isfinite(y) and math.isfinite(yaw):
                        self.robot_pose = (x, y, yaw)
                        self.last_pose_time = self._now_sec()
                else:
                    self.robot_pose = None
            except Exception:
                pass

        def _on_loc_status(self, msg: String) -> None:
            try:
                payload = json.loads(msg.data)
                if isinstance(payload, dict) and 'health' in payload:
                    self.loc_health = str(payload['health']).upper()
            except Exception:
                pass

        def _on_task_cmd(self, msg: String) -> None:
            try:
                payload = json.loads(msg.data)
                if not isinstance(payload, dict):
                    return
                cmd = str(payload.get('cmd', '')).strip().lower()
            except Exception:
                return

            if cmd == 'stop':
                self.estop_latched = True
                self._estop_zero_sent_count = 0
                self._smooth_vx = 0.0
                self._smooth_vy = 0.0
                self._smooth_wz = 0.0
                self.cmd_pub.publish(Twist())
                self._publish_status('ESTOP_LATCHED')
            elif cmd in ('goto', 'goto_pose', 'goto_node', 'patrol_start', 'estop_reset'):
                if self.estop_latched:
                    self.estop_latched = False
                    self._estop_zero_sent_count = 0
                    self.get_logger().info('Emergency stop latch released by new command: %s' % cmd)

        def _on_scan(self, msg: LaserScan) -> None:
            self.last_scan_time = self._now_sec()
            half_rad = math.radians(float(self.get_parameter('front_half_angle_deg').value))
            min_valid = max(float(self.get_parameter('min_valid_range').value), msg.range_min)
            max_valid = msg.range_max
            front_stop = float(self.get_parameter('front_stop_distance').value)
            full_stop = float(self.get_parameter('full_stop_distance').value)
            min_pts = int(self.get_parameter('min_obstacle_points').value)

            front_hits = 0
            full_hits = 0
            nearest = float('inf')

            angle = msg.angle_min
            inc = msg.angle_increment
            for r in msg.ranges:
                norm_a = normalize_angle(angle)
                if abs(norm_a) <= half_rad and math.isfinite(r) and min_valid <= r <= max_valid:
                    if r < nearest:
                        nearest = r
                    if r <= front_stop:
                        front_hits += 1
                    if r <= full_stop:
                        full_hits += 1
                angle += inc

            self.nearest_front_dist = nearest
            self.front_blocked = front_hits >= min_pts
            self.full_blocked = full_hits >= min_pts

        def _publish_status(self, text: str) -> None:
            if text != self.last_status:
                self.last_status = text
                out = String()
                out.data = text
                self.status_pub.publish(out)
                cat = text.split(' (', 1)[0]
                now = self._now_sec()
                if cat != self._last_log_category or (now - self._last_log_time) >= 1.5:
                    self._last_log_category = cat
                    self._last_log_time = now
                    if text != 'OK':
                        self.get_logger().warn('Safety filter state: %s' % text)
                    else:
                        self.get_logger().info('Safety filter state: OK')

        def _on_timer(self) -> None:
            now = self._now_sec()
            wd_timeout = float(self.get_parameter('watchdog_timeout').value)
            scan_timeout = float(self.get_parameter('scan_timeout').value)
            req_scan = bool(self.get_parameter('require_fresh_scan').value)

            max_vx = float(self.get_parameter('max_vx').value)
            min_vx = float(self.get_parameter('min_vx').value)
            max_vy = float(self.get_parameter('max_vy').value)
            max_wz = float(self.get_parameter('max_wz').value)

            out = Twist()

            # 0. Hardware-grade emergency stop latch: overrides ANY runaway Nav2 /cmd_vel_nav
            # until the operator explicitly dispatches a new navigation command.
            idle_burst = max(1, int(self.get_parameter('idle_zero_burst_count').value))
            if self.estop_latched:
                self._smooth_vx = 0.0
                self._smooth_vy = 0.0
                self._smooth_wz = 0.0
                nav_streaming = (
                    self.last_cmd_time is not None and (now - self.last_cmd_time) <= wd_timeout
                )
                if nav_streaming or self._estop_zero_sent_count < idle_burst:
                    self.cmd_pub.publish(out)
                    self._estop_zero_sent_count += 1
                self._publish_status('ESTOP_LATCHED')
                return

            # 1. Watchdog check: send a bounded zero-velocity stop burst, then go silent
            # so the operator's handheld Unitree remote is not fought by 20 Hz StopMove().
            if self.last_cmd_time is None or (now - self.last_cmd_time) > wd_timeout:
                self._smooth_vx = 0.0
                self._smooth_vy = 0.0
                self._smooth_wz = 0.0
                if self._idle_zero_sent_count < idle_burst:
                    self.cmd_pub.publish(out)
                    self._idle_zero_sent_count += 1
                self._publish_status('IDLE_WATCHDOG_ZERO')
                return

            # 2. Velocity clamp
            raw_vx = float(self.last_cmd.linear.x)
            vx = clamp(raw_vx, min_vx, max_vx)
            vy = clamp(float(self.last_cmd.linear.y), -max_vy, max_vy)
            wz = clamp(float(self.last_cmd.angular.z), -max_wz, max_wz)

            # 3. Localization LOST hard stop (optional, enabled in outdoor mode)
            bypass_smooth = False
            status_text = 'OK'
            if (
                bool(self.get_parameter('stop_on_localization_lost').value)
                and self.loc_health == 'LOST'
            ):
                vx = 0.0
                vy = 0.0
                wz = 0.0
                bypass_smooth = True
                status_text = 'LOC_LOST_HARD_STOP'
            else:
                # 4. Polygon geofence guard (water/keepout hard boundary protection)
                if bool(self.get_parameter('enable_geofence_guard').value) and self.keepout_zones:
                    pose_timeout = float(self.get_parameter('geofence_pose_timeout_sec').value)
                    pose_fresh = (
                        self.robot_pose is not None
                        and self.last_pose_time is not None
                        and (now - self.last_pose_time) <= pose_timeout
                    )
                    if pose_fresh and self.robot_pose is not None:
                        vx, vy, wz, gf_status = evaluate_geofence_cmd(
                            robot_pose=self.robot_pose,
                            vx=vx,
                            vy=vy,
                            wz=wz,
                            keepout_zones=self.keepout_zones,
                            stop_margin_m=float(
                                self.get_parameter('geofence_stop_margin_m').value
                            ),
                            warn_margin_m=float(
                                self.get_parameter('geofence_warn_margin_m').value
                            ),
                            lookahead_sec=float(
                                self.get_parameter('geofence_lookahead_sec').value
                            ),
                            loc_health=self.loc_health,
                            coast_margin_m=float(
                                self.get_parameter('geofence_coast_margin_m').value
                            ),
                        )
                        if gf_status is not None:
                            bypass_smooth = True
                            status_text = gf_status
                    elif bool(self.get_parameter('geofence_fail_closed').value):
                        # Fail-closed when keepout zones exist (e.g. ponds) and pose is stale/invalid
                        vx = 0.0
                        vy = 0.0
                        bypass_smooth = True
                        status_text = 'GEOFENCE_POSE_STALE_STOP'

                # 5. Fresh scan guard & front LiDAR safety stops (instant braking)
                scan_stale = (self.last_scan_time is None) or (
                    (now - self.last_scan_time) > scan_timeout
                )
                if req_scan and scan_stale:
                    vx = 0.0
                    bypass_smooth = True
                    status_text = 'SCAN_STALE_BLOCK_LINEAR_X'
                elif self.full_blocked:
                    if vx > 0.0:
                        vx = 0.0
                    vy = 0.0
                    wz = 0.0
                    bypass_smooth = True
                    if vx < 0.0:
                        status_text = (
                            'HARD_FULL_STOP_ALLOW_REVERSE (dist=%.1fm)'
                            % _quantize_dist(self.nearest_front_dist)
                        )
                    else:
                        status_text = (
                            'HARD_FULL_STOP (dist=%.1fm)'
                            % _quantize_dist(self.nearest_front_dist)
                        )
                elif self.front_blocked and vx > 0.0:
                    vx = 0.0
                    bypass_smooth = True
                    status_text = (
                        'FRONT_STOP_ALLOW_TURN (dist=%.1fm)'
                        % _quantize_dist(self.nearest_front_dist)
                    )
                elif (
                    status_text == 'OK'
                    and raw_vx < 0.0
                    and vx == 0.0
                    and vy == 0.0
                    and wz == 0.0
                ):
                    bypass_smooth = True
                    status_text = 'REVERSE_CLAMPED_ZERO (min_vx=%.2f)' % min_vx

            self._publish_status(status_text)

            # 6. Gentle EMA smoothing + deadzone snap to prevent DWB discrete velocity jitter
            is_zero_cmd = abs(vx) < 1e-4 and abs(vy) < 1e-4 and abs(wz) < 1e-4
            alpha = clamp(float(self.get_parameter('smooth_alpha').value), 0.05, 1.0)
            if bypass_smooth or is_zero_cmd or alpha >= 0.999:
                self._smooth_vx = vx
                self._smooth_vy = vy
                self._smooth_wz = wz
            else:
                self._smooth_vx += alpha * (vx - self._smooth_vx)
                self._smooth_vy += alpha * (vy - self._smooth_vy)
                self._smooth_wz += alpha * (wz - self._smooth_wz)
                dz_lin = max(0.0, float(self.get_parameter('deadzone_linear').value))
                dz_ang = max(0.0, float(self.get_parameter('deadzone_angular').value))
                if abs(vx) < dz_lin and abs(self._smooth_vx) < dz_lin:
                    self._smooth_vx = 0.0
                if abs(vy) < dz_lin and abs(self._smooth_vy) < dz_lin:
                    self._smooth_vy = 0.0
                if abs(wz) < dz_ang and abs(self._smooth_wz) < dz_ang:
                    self._smooth_wz = 0.0

            out.linear.x = self._smooth_vx
            out.linear.y = self._smooth_vy
            out.angular.z = self._smooth_wz
            self.cmd_pub.publish(out)

        def publish_zero(self) -> None:
            self.cmd_pub.publish(Twist())


def main(args=None) -> None:
    if not _ROS_AVAILABLE:
        raise RuntimeError('ROS 2 rclpy is required to run cmd_vel_safety_filter.')
    rclpy.init(args=args)
    node = CmdVelSafetyFilter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish_zero()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
