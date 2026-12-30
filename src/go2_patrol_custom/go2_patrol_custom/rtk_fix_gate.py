#!/usr/bin/env python3
"""RTK NavSatFix quality gate, datum sanity guard & unified localization health (ROS 2 Foxy).

Forwards /rtk/fix to /rtk/fix_filtered only when enabled AND:
1. GGA fix quality == 4 (RTK Fixed) when `/rtk/quality` is present (prevents GGA=5
   RTK Float from ever spoofing fixed solution), AND NavSatStatus >= min_fix_status;
2. XY covariance <= max_xy_variance;
3. Fix is within `max_datum_distance_m` of configured `(datum_lat, datum_lon)`
   (catches forgotten placeholder Shanghai datum before EKF injects km-scale jumps!).

Publishes:
- `/rtk/status` (latched JSON @ 1 Hz): DISABLED / NO_FIX / RTK_FLOAT / RTK_FIXED / DATUM_MISMATCH
- `/localization/status` (latched JSON @ 1 Hz when `publish_loc_status=True`):
  unified health (`GOOD` / `COASTING` / `WEAK` / `LOST`) for `nav_task_executor`
  and `cmd_vel_safety_filter`.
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
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import NavSatFix, NavSatStatus
    from std_msgs.msg import String

    _ROS_AVAILABLE = True
except ImportError:  # pragma: no cover - allow pure-Python unit tests off-robot
    _ROS_AVAILABLE = False


def haversine_distance_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    """Great-circle distance in meters between two WGS84 (lat, lon) degree coordinates."""
    r_earth = 6371000.0
    p1 = math.radians(lat1)
    p2 = math.radians(lat2)
    dp = math.radians(lat2 - lat1)
    dl = math.radians(lon2 - lon1)
    a = math.sin(dp * 0.5) ** 2 + math.cos(p1) * math.cos(p2) * (math.sin(dl * 0.5) ** 2)
    return 2.0 * r_earth * math.atan2(math.sqrt(a), math.sqrt(max(0.0, 1.0 - a)))


def compute_rtk_loc_health(
    mode: str,
    fixed_age_sec: Optional[float],
    coast_timeout_sec: float = 15.0,
    lost_timeout_sec: float = 45.0,
) -> str:
    """Map RTK mode & time since last RTK_FIXED into unified localization health."""
    if mode == 'DATUM_MISMATCH':
        return 'LOST'
    if mode == 'RTK_FIXED':
        return 'GOOD'
    if fixed_age_sec is None:
        return 'LOST'
    if fixed_age_sec <= max(0.0, float(coast_timeout_sec)):
        return 'COASTING'
    if fixed_age_sec <= max(float(coast_timeout_sec), float(lost_timeout_sec)):
        return 'WEAK'
    return 'LOST'


def check_datum_distance_ok(
    lat: float,
    lon: float,
    datum_lat: Optional[float],
    datum_lon: Optional[float],
    max_datum_distance_m: float = 5000.0,
) -> tuple:
    """Validate incoming fix against configured datum. Returns `(ok, dist_m)`."""
    if datum_lat is None or datum_lon is None:
        return (True, None)
    if not (
        math.isfinite(lat)
        and math.isfinite(lon)
        and math.isfinite(datum_lat)
        and math.isfinite(datum_lon)
    ):
        return (False, None)
    dist = haversine_distance_m(lat, lon, datum_lat, datum_lon)
    if max_datum_distance_m <= 0.0:
        return (True, dist)
    return (dist <= max_datum_distance_m, dist)


if _ROS_AVAILABLE:

    class RtkFixGate(Node):
        def __init__(self) -> None:
            super().__init__('rtk_fix_gate')

            self.declare_parameter('enabled', False)
            self.declare_parameter('input_topic', '/rtk/fix')
            self.declare_parameter('output_topic', '/rtk/fix_filtered')
            self.declare_parameter('quality_topic', '/rtk/quality')
            self.declare_parameter('min_fix_status', int(NavSatStatus.STATUS_GBAS_FIX))
            self.declare_parameter('require_gga_quality_4', True)
            self.declare_parameter('max_xy_variance', 0.04)
            self.declare_parameter('allow_unknown_covariance', False)
            self.declare_parameter('stale_timeout_sec', 2.0)
            self.declare_parameter('publish_loc_status', False)
            self.declare_parameter('loc_status_topic', '/localization/status')
            self.declare_parameter('coast_timeout_sec', 15.0)
            self.declare_parameter('lost_timeout_sec', 45.0)
            self.declare_parameter('check_datum_distance', True)
            self.declare_parameter('datum_lat', float('nan'))
            self.declare_parameter('datum_lon', float('nan'))
            self.declare_parameter('max_datum_distance_m', 5000.0)
            self.declare_parameter('sanitize_odom_cov', True)
            self.declare_parameter('odom_in_topic', '/odom')
            self.declare_parameter('odom_out_topic', '/odom_with_cov')

            self.enabled: bool = bool(self.get_parameter('enabled').value)
            input_topic = str(self.get_parameter('input_topic').value)
            output_topic = str(self.get_parameter('output_topic').value)
            quality_topic = str(self.get_parameter('quality_topic').value).strip() or '/rtk/quality'
            self.min_fix_status: int = int(self.get_parameter('min_fix_status').value)
            self.require_gga_quality_4: bool = bool(
                self.get_parameter('require_gga_quality_4').value
            )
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

            self.check_datum_distance: bool = bool(
                self.get_parameter('check_datum_distance').value
            )
            raw_dlat = float(self.get_parameter('datum_lat').value)
            raw_dlon = float(self.get_parameter('datum_lon').value)
            self.datum_lat: Optional[float] = raw_dlat if math.isfinite(raw_dlat) else None
            self.datum_lon: Optional[float] = raw_dlon if math.isfinite(raw_dlon) else None
            self.max_datum_distance_m: float = float(
                self.get_parameter('max_datum_distance_m').value
            )
            self.sanitize_odom_cov: bool = bool(self.get_parameter('sanitize_odom_cov').value)
            odom_in_topic = str(self.get_parameter('odom_in_topic').value).strip() or '/odom'
            odom_out_topic = (
                str(self.get_parameter('odom_out_topic').value).strip() or '/odom_with_cov'
            )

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
            self.quality_sub = self.create_subscription(
                String, quality_topic, self._on_quality, latched_qos
            )
            self.fix_pub = self.create_publisher(NavSatFix, output_topic, reliable_qos)
            self.status_pub = self.create_publisher(String, '/rtk/status', latched_qos)
            self.loc_status_pub = (
                self.create_publisher(String, loc_status_topic, latched_qos)
                if (self.enabled and self.publish_loc_status)
                else None
            )
            self.odom_pub = (
                self.create_publisher(Odometry, odom_out_topic, reliable_qos)
                if (self.enabled and self.sanitize_odom_cov)
                else None
            )
            self.odom_sub = (
                self.create_subscription(Odometry, odom_in_topic, self._on_odom, reliable_qos)
                if (self.enabled and self.sanitize_odom_cov)
                else None
            )

            self.last_fix_mono: Optional[float] = None
            self.last_fixed_mono: Optional[float] = None
            self.last_mode: str = 'DISABLED' if not self.enabled else 'NO_FIX'
            self.last_sat_status: int = int(NavSatStatus.STATUS_NO_FIX)
            self.last_cov_x: Optional[float] = None
            self.last_cov_y: Optional[float] = None
            self.last_datum_dist_m: Optional[float] = None
            self._datum_warn_mono: float = 0.0

            # Optional UM982 /rtk/quality metadata
            self.last_quality_mono: Optional[float] = None
            self.last_gga_quality: Optional[int] = None
            self.last_num_sats: Optional[int] = None
            self.last_hdop: Optional[float] = None
            self.last_heading_valid: bool = False
            self.last_heading_tn_deg: Optional[float] = None

            self._publish_status()
            self.status_timer = self.create_timer(1.0, self._publish_status)

            self.get_logger().info(
                'rtk_fix_gate ready: enabled=%s, %s -> %s (min_status=%d, gga4=%s, '
                'max_xy_var=%.4f, datum_check=%s, loc_health=%s)'
                % (
                    self.enabled,
                    input_topic,
                    output_topic,
                    self.min_fix_status,
                    self.require_gga_quality_4,
                    self.max_xy_variance,
                    self.check_datum_distance and (self.datum_lat is not None),
                    self.loc_status_pub is not None,
                )
            )

        def _on_odom(self, msg: Odometry) -> None:
            if self.odom_pub is None:
                return
            cov = list(msg.pose.covariance)
            if len(cov) == 36 and cov[0] <= 0.0 and cov[7] <= 0.0:
                # go2_base.cpp leaves pose.covariance all-zero; populate realistic values
                # so robot_localization does not clamp them to 1e-9 and starve RTK updates.
                cov[0] = 0.01    # x variance (m^2)
                cov[7] = 0.01    # y variance (m^2)
                cov[14] = 0.02   # z variance
                cov[21] = 0.01   # roll
                cov[28] = 0.01   # pitch
                cov[35] = 0.005  # yaw variance (rad^2)
                msg.pose.covariance = cov
            self.odom_pub.publish(msg)

        def _on_quality(self, msg: String) -> None:
            try:
                data = json.loads(msg.data)
                if not isinstance(data, dict):
                    return
                self.last_quality_mono = time.monotonic()
                if 'gga_quality' in data and data['gga_quality'] is not None:
                    self.last_gga_quality = int(data['gga_quality'])
                if 'num_sats' in data and data['num_sats'] is not None:
                    self.last_num_sats = int(data['num_sats'])
                if 'hdop' in data and data['hdop'] is not None:
                    self.last_hdop = float(data['hdop'])
                self.last_heading_valid = bool(data.get('heading_valid', False))
                raw_hdg = data.get('heading_tn_deg')
                self.last_heading_tn_deg = float(raw_hdg) if raw_hdg is not None else None
            except Exception:
                pass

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

            lat = float(msg.latitude)
            lon = float(msg.longitude)
            coords_valid = math.isfinite(lat) and math.isfinite(lon)
            if not coords_valid or sat_status < int(NavSatStatus.STATUS_FIX):
                self.last_mode = 'NO_FIX'
                return

            # Datum sanity guard: catch forgotten placeholder datum before EKF diverges
            if self.check_datum_distance and self.datum_lat is not None and self.datum_lon is not None:
                datum_ok, dist_m = check_datum_distance_ok(
                    lat, lon, self.datum_lat, self.datum_lon, self.max_datum_distance_m
                )
                self.last_datum_dist_m = dist_m
                if not datum_ok:
                    self.last_mode = 'DATUM_MISMATCH'
                    if (now_mono - self._datum_warn_mono) >= 5.0:
                        self._datum_warn_mono = now_mono
                        self.get_logger().error(
                            'RTK fix (%.6f, %.6f) is %.1fm away from configured datum (%.6f, %.6f) '
                            '(limit=%.0fm)! Blocking /rtk/fix_filtered — update rtk_datum_lat/lon!'
                            % (
                                lat,
                                lon,
                                dist_m or -1.0,
                                self.datum_lat,
                                self.datum_lon,
                                self.max_datum_distance_m,
                            )
                        )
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

            # Enforce strict GGA quality == 4 when UM982 /rtk/quality telemetry is fresh
            quality_fresh = (
                self.last_quality_mono is not None
                and (now_mono - self.last_quality_mono) <= self.stale_timeout_sec
            )
            if self.require_gga_quality_4 and quality_fresh and self.last_gga_quality is not None:
                gga_ok = self.last_gga_quality == 4
            else:
                gga_ok = True

            if sat_status >= self.min_fix_status and cov_ok and gga_ok:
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
                'gga_quality': self.last_gga_quality,
                'num_sats': self.last_num_sats,
                'hdop': round(self.last_hdop, 2) if self.last_hdop is not None else None,
                'heading_valid': self.last_heading_valid,
                'heading_tn_deg': (
                    round(self.last_heading_tn_deg, 2)
                    if self.last_heading_tn_deg is not None
                    else None
                ),
                'cov_x': round(self.last_cov_x, 6) if self.last_cov_x is not None else None,
                'cov_y': round(self.last_cov_y, 6) if self.last_cov_y is not None else None,
                'datum_dist_m': (
                    round(self.last_datum_dist_m, 2)
                    if self.last_datum_dist_m is not None
                    else None
                ),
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
                    'gga_quality': self.last_gga_quality,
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
