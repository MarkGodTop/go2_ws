#!/usr/bin/env python3
"""Velocity safety filter for Unitree Go2 EDU (Unitree 4D LiDAR L2) on ROS 2 Foxy.

Features:
1. Clamps linear/angular velocities; controls low-speed reverse via min_vx
   (defaults to 0.0 for standalone safety; explicitly enabled in launch files).
2. Enforces a watchdog timeout that zeroes /cmd_vel if Nav2 stalls.
3. Monitors front LaserScan sector for hard obstacle stop (pedestrian safety),
   while allowing slow reverse to escape close front obstacles when min_vx < 0.
"""

import math
from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


def clamp(val: float, low: float, high: float) -> float:
    return max(low, min(high, val))


def normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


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

        cmd_in = self.get_parameter('cmd_vel_in').get_parameter_value().string_value
        cmd_out = self.get_parameter('cmd_vel_out').get_parameter_value().string_value
        scan_topic = self.get_parameter('scan_topic').get_parameter_value().string_value
        rate_hz = float(self.get_parameter('publish_rate_hz').value)

        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )

        self.cmd_sub = self.create_subscription(Twist, cmd_in, self._on_cmd_vel, 10)
        self.scan_sub = self.create_subscription(LaserScan, scan_topic, self._on_scan, sensor_qos)
        self.cmd_pub = self.create_publisher(Twist, cmd_out, 10)
        self.status_pub = self.create_publisher(String, '/safety_filter/status', 10)

        self.last_cmd: Twist = Twist()
        self.last_cmd_time: Optional[float] = None
        self.last_scan_time: Optional[float] = None
        self.front_blocked: bool = False
        self.full_blocked: bool = False
        self.nearest_front_dist: float = float('inf')
        self.last_status: str = ''
        self._smooth_vx: float = 0.0
        self._smooth_vy: float = 0.0
        self._smooth_wz: float = 0.0
        self._idle_zero_sent_count: int = 0

        period = 1.0 / max(1.0, rate_hz)
        self.timer = self.create_timer(period, self._on_timer)
        self.get_logger().info(
            'cmd_vel_safety_filter ready: %s -> %s (scan=%s)' % (cmd_in, cmd_out, scan_topic)
        )

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_cmd_vel(self, msg: Twist) -> None:
        self.last_cmd = msg
        self.last_cmd_time = self._now_sec()
        self._idle_zero_sent_count = 0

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

        # 1. Watchdog check: send a bounded zero-velocity stop burst, then go silent
        # so the operator's handheld Unitree remote is not fought by 20 Hz StopMove().
        idle_burst = max(1, int(self.get_parameter('idle_zero_burst_count').value))
        if self.last_cmd_time is None or (now - self.last_cmd_time) > wd_timeout:
            self._smooth_vx = 0.0
            self._smooth_vy = 0.0
            self._smooth_wz = 0.0
            if self._idle_zero_sent_count < idle_burst:
                self.cmd_pub.publish(out)
                self._idle_zero_sent_count += 1
            self._publish_status('IDLE_WATCHDOG_ZERO')
            return

        # 2. Velocity clamp (min_vx controls low-speed reverse; defaults to 0.0 for standalone safety)
        raw_vx = float(self.last_cmd.linear.x)
        vx = clamp(raw_vx, min_vx, max_vx)
        vy = clamp(float(self.last_cmd.linear.y), -max_vy, max_vy)
        wz = clamp(float(self.last_cmd.angular.z), -max_wz, max_wz)

        # 3. Fresh scan guard & safety stops (bypass smoothing for instant braking)
        bypass_smooth = False
        scan_stale = (self.last_scan_time is None) or ((now - self.last_scan_time) > scan_timeout)
        if req_scan and scan_stale:
            vx = 0.0
            bypass_smooth = True
            self._publish_status('SCAN_STALE_BLOCK_LINEAR_X')
        elif self.full_blocked:
            if vx > 0.0:
                vx = 0.0
            vy = 0.0
            wz = 0.0
            bypass_smooth = True
            if vx < 0.0:
                self._publish_status('HARD_FULL_STOP_ALLOW_REVERSE (dist=%.2fm)' % self.nearest_front_dist)
            else:
                self._publish_status('HARD_FULL_STOP (dist=%.2fm)' % self.nearest_front_dist)
        elif self.front_blocked and vx > 0.0:
            vx = 0.0
            bypass_smooth = True
            self._publish_status('FRONT_STOP_ALLOW_TURN (dist=%.2fm)' % self.nearest_front_dist)
        elif raw_vx < 0.0 and vx == 0.0 and vy == 0.0 and wz == 0.0:
            bypass_smooth = True
            self._publish_status('REVERSE_CLAMPED_ZERO (min_vx=%.2f)' % min_vx)
        else:
            self._publish_status('OK')

        # 4. Gentle EMA smoothing + deadzone snap to prevent DWB discrete velocity jitter
        is_zero_cmd = (abs(vx) < 1e-4 and abs(vy) < 1e-4 and abs(wz) < 1e-4)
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
