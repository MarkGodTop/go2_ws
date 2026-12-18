#!/usr/bin/env python3
"""RTK NavSatFix quality gate for Unitree Go2 EDU on ROS 2 Foxy.

Forwards /rtk/fix to /rtk/fix_filtered only when enabled and the incoming
NavSatFix meets the configured RTK fixed status and XY covariance threshold.
Publishes latched /rtk/status JSON at 1 Hz for host/UI monitoring.
"""

import json
import math
import time
from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import NavSatFix, NavSatStatus
from std_msgs.msg import String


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

        self.enabled: bool = bool(self.get_parameter('enabled').value)
        input_topic = str(self.get_parameter('input_topic').value)
        output_topic = str(self.get_parameter('output_topic').value)
        self.min_fix_status: int = int(self.get_parameter('min_fix_status').value)
        self.max_xy_variance: float = float(self.get_parameter('max_xy_variance').value)
        self.allow_unknown_covariance: bool = bool(
            self.get_parameter('allow_unknown_covariance').value
        )
        self.stale_timeout_sec: float = float(self.get_parameter('stale_timeout_sec').value)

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

        self.fix_sub = self.create_subscription(NavSatFix, input_topic, self._on_fix, sensor_qos)
        self.fix_pub = self.create_publisher(NavSatFix, output_topic, reliable_qos)
        self.status_pub = self.create_publisher(String, '/rtk/status', latched_qos)

        self.last_fix_mono: Optional[float] = None
        self.last_mode: str = 'DISABLED' if not self.enabled else 'NO_FIX'
        self.last_sat_status: int = int(NavSatStatus.STATUS_NO_FIX)
        self.last_cov_x: Optional[float] = None
        self.last_cov_y: Optional[float] = None

        self._publish_status()
        self.status_timer = self.create_timer(1.0, self._publish_status)

        self.get_logger().info(
            'rtk_fix_gate ready: enabled=%s, %s -> %s (min_status=%d, max_xy_var=%.4f)'
            % (
                self.enabled,
                input_topic,
                output_topic,
                self.min_fix_status,
                self.max_xy_variance,
            )
        )

    def _on_fix(self, msg: NavSatFix) -> None:
        self.last_fix_mono = time.monotonic()
        sat_status = int(msg.status.status)
        self.last_sat_status = sat_status

        cov_x = float(msg.position_covariance[0])
        cov_y = float(msg.position_covariance[4])
        self.last_cov_x = cov_x if math.isfinite(cov_x) else None
        self.last_cov_y = cov_y if math.isfinite(cov_y) else None

        if not self.enabled:
            self.last_mode = 'DISABLED'
            return

        coords_valid = math.isfinite(float(msg.latitude)) and math.isfinite(float(msg.longitude))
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
            self.fix_pub.publish(msg)
        else:
            self.last_mode = 'RTK_FLOAT'

    def _publish_status(self) -> None:
        now_mono = time.monotonic()
        if self.last_fix_mono is None:
            age_sec: Optional[float] = None
        else:
            age_sec = round(max(0.0, now_mono - self.last_fix_mono), 3)

        if not self.enabled:
            mode = 'DISABLED'
        elif age_sec is None or age_sec > self.stale_timeout_sec:
            mode = 'NO_FIX'
        else:
            mode = self.last_mode

        payload = {
            'enabled': self.enabled,
            'mode': mode,
            'sat_status': self.last_sat_status,
            'cov_x': round(self.last_cov_x, 6) if self.last_cov_x is not None else None,
            'cov_y': round(self.last_cov_y, 6) if self.last_cov_y is not None else None,
            'age_sec': age_sec,
            'stamp': round(time.time(), 3),
        }
        out = String()
        out.data = json.dumps(payload, ensure_ascii=False)
        self.status_pub.publish(out)


def main(args=None) -> None:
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
