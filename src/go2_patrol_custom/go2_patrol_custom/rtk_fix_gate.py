#!/usr/bin/env python3
"""RTK NavSatFix quality gate & unified localization health publisher (ROS 2 Foxy).

Forwards /rtk/fix to /rtk/fix_filtered only when enabled and the incoming
NavSatFix meets the configured RTK fixed status and XY covariance threshold.
Publishes:
- `/rtk/status` (latched JSON @ 1 Hz): DISABLED / NO_FIX / RTK_FLOAT / RTK_FIXED
- `/localization/status` (latched JSON @ 1 Hz, when `publish_loc_status` is true
  and gate is enabled): unified health (`GOOD` / `COASTING` / `WEAK` / `LOST`)
  for `nav_task_executor` and `cmd_vel_safety_filter`.
"""

from __future__ import annotations

import json
import math
import time
from typing import Optional

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import NavSatFix, NavSatStatus
    from std_msgs.msg import String

    _ROS_AVAILABLE = True
except ImportError:  # pragma: no cover - allow pure-Python unit tests off-robot
    _ROS_AVAILABLE = False


def compute_rtk_loc_health(
    mode: str,
    fixed_age_sec: Optional[float],
    coast_timeout_sec: float = 15.0,
    lost_timeout_sec: float = 45.0,
) -> str:
    """Map RTK mode & time since last RTK_FIXED into unified localization health."""
    if mode == 'RTK_FIXED':
        return 'GOOD'
    if fixed_age_sec is None:
        return 'LOST'
    if fixed_age_sec <= max(0.0, float(coast_timeout_sec)):
        return 'COASTING'
    if fixed_age_sec <= max(float(coast_timeout_sec), float(lost_timeout_sec)):
        return 'WEAK'
    return 'LOST'


if _ROS_AVAILABLE:

    class RtkFixGate(Node):
        def __init__(self) -> None:
            super().__init__('rtk_fix_gate')

            self.declare_parameter('enabled', False)
            self.declare_parameter('input_topic', '/rtk/fix')
            self.declare_parameter('output_topic', '/rtk/fix_filtered')
            self.declare_parameter('min_fix_status', int(NavSatStatus.STATUS_GBAS_FIX))
            self.declare_parameter('max_xy_variance', 0.04)
            self.declare_parameter('allow_unknown_covariance', False)
            self.declare_parameter('stale_timeout_sec', 2.0)
            self.declare_parameter('publish_loc_status', False)
            self.declare_parameter('loc_status_topic', '/localization/status')
            self.declare_parameter('coast_timeout_sec', 15.0)
            self.declare_parameter('lost_timeout_sec', 45.0)

            self.enabled: bool = bool(self.get_parameter('enabled').value)
            input_topic = str(self.get_parameter('input_topic').value)
            output_topic = str(self.get_parameter('output_topic').value)
            self.min_fix_status: int = int(self.get_parameter('min_fix_status').value)
            self.max_xy_variance: float = float(self.get_parameter('max_xy_variance').value)
            self.allow_unknown_covariance: bool = bool(
                self.get_parameter('allow_unknown_covariance').value
            )
            self.stale_timeout_sec: float = float(self.get_parameter('stale_timeout_sec').value)
            self.publish_loc_status: bool = bool(self.get_parameter('publish_loc_status').value)
            loc_status_topic = (
                str(self.get_parameter('loc_status_topic').value).strip()
                or '/localization/status'
            )
            self.coast_timeout_sec: float = float(self.get_parameter('coast_timeout_sec').value)
            self.lost_timeout_sec: float = float(self.get_parameter('lost_timeout_sec').value)

            sensor_qos = QoSProfile(
                reliability=ReliabilityPolicy.BEST_EFFORT,
                history=HistoryPolicy.KEEP_LAST,
                depth=10,
            )
            reliable_qos = QoSProfile(
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.VOLATILE,
                history=HistoryPolicy.KEEP_LAST,
                depth=10,
            )
            latched_qos = QoSProfile(
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
            )

            self.fix_sub = self.create_subscription(
                NavSatFix, input_topic, self._on_fix, sensor_qos
            )
            self.fix_pub = self.create_publisher(NavSatFix, output_topic, reliable_qos)
            self.status_pub = self.create_publisher(String, '/rtk/status', latched_qos)
            self.loc_status_pub = (
                self.create_publisher(String, loc_status_topic, latched_qos)
                if (self.enabled and self.publish_loc_status)
                else None
            )

            self.last_fix_mono: Optional[float] = None
            self.last_fixed_mono: Optional[float] = None
            self.last_mode: str = 'DISABLED' if not self.enabled else 'NO_FIX'
            self.last_sat_status: int = int(NavSatStatus.STATUS_NO_FIX)
            self.last_cov_x: Optional[float] = None
            self.last_cov_y: Optional[float] = None

            self._publish_status()
            self.status_timer = self.create_timer(1.0, self._publish_status)

            self.get_logger().info(
                'rtk_fix_gate ready: enabled=%s, %s -> %s (min_status=%d, max_xy_var=%.4f, loc_health=%s)'
                % (
                    self.enabled,
                    input_topic,
                    output_topic,
                    self.min_fix_status,
                    self.max_xy_variance,
                    self.loc_status_pub is not None,
                )
            )

        def _on_fix(self, msg: NavSatFix) -> None:
            now_mono = time.monotonic()
            self.last_fix_mono = now_mono
            sat_status = int(msg.status.status)
            self.last_sat_status = sat_status

            cov_x = float(msg.position_covariance[0])
            cov_y = float(msg.position_covariance[4])
            self.last_cov_x = cov_x if math.isfinite(cov_x) else None
            self.last_cov_y = cov_y if math.isfinite(cov_y) else None

            if not self.enabled:
                self.last_mode = 'DISABLED'
                return

            coords_valid = math.isfinite(float(msg.latitude)) and math.isfinite(
                float(msg.longitude)
            )
            if not coords_valid or sat_status < int(NavSatStatus.STATUS_FIX):
                self.last_mode = 'NO_FIX'
                return

            cov_type = int(msg.position_covariance_type)
            if cov_type == int(NavSatFix.COVARIANCE_TYPE_UNKNOWN):
                cov_ok = self.allow_unknown_covariance
            else:
                cov_ok = (
                    self.last_cov_x is not None
                    and self.last_cov_y is not None
                    and 0.0 <= self.last_cov_x <= self.max_xy_variance
                    and 0.0 <= self.last_cov_y <= self.max_xy_variance
                )

            if sat_status >= self.min_fix_status and cov_ok:
                self.last_mode = 'RTK_FIXED'
                self.last_fixed_mono = now_mono
                self.fix_pub.publish(msg)
            else:
                self.last_mode = 'RTK_FLOAT'

        def _publish_status(self) -> None:
            now_mono = time.monotonic()
            if self.last_fix_mono is None:
                age_sec: Optional[float] = None
            else:
                age_sec = round(max(0.0, now_mono - self.last_fix_mono), 3)

            if self.last_fixed_mono is None:
                fixed_age_sec: Optional[float] = None
            else:
                fixed_age_sec = round(max(0.0, now_mono - self.last_fixed_mono), 3)

            if not self.enabled:
                mode = 'DISABLED'
            elif age_sec is None or age_sec > self.stale_timeout_sec:
                mode = 'NO_FIX'
            else:
                mode = self.last_mode

            now_wall = round(time.time(), 3)
            payload = {
                'enabled': self.enabled,
                'mode': mode,
                'sat_status': self.last_sat_status,
                'cov_x': round(self.last_cov_x, 6) if self.last_cov_x is not None else None,
                'cov_y': round(self.last_cov_y, 6) if self.last_cov_y is not None else None,
                'age_sec': age_sec,
                'fixed_age_sec': fixed_age_sec,
                'stamp': now_wall,
            }
            out = String()
            out.data = json.dumps(payload, ensure_ascii=False)
            self.status_pub.publish(out)

            if self.loc_status_pub is not None:
                health = compute_rtk_loc_health(
                    mode=mode,
                    fixed_age_sec=fixed_age_sec,
                    coast_timeout_sec=self.coast_timeout_sec,
                    lost_timeout_sec=self.lost_timeout_sec,
                )
                loc_payload = {
                    'source': 'rtk_ekf',
                    'health': health,
                    'rtk_mode': mode,
                    'fixed_age_sec': fixed_age_sec,
                    'score': 100.0 if health == 'GOOD' else (60.0 if health == 'COASTING' else 0.0),
                    'stamp': now_wall,
                }
                loc_msg = String()
                loc_msg.data = json.dumps(loc_payload, ensure_ascii=False)
                self.loc_status_pub.publish(loc_msg)


def main(args=None) -> None:
    if not _ROS_AVAILABLE:
        raise RuntimeError('ROS 2 rclpy is required to run rtk_fix_gate.')
    rclpy.init(args=args)
    node = RtkFixGate()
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
