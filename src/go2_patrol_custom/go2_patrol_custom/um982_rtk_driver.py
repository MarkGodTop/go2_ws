#!/usr/bin/env python3
"""Native ROS 2 Foxy serial driver for T-RTK UM982 (Unicore NebulasIV).

Designed for Unitree Go2 EDU (Ubuntu 20.04 + ROS 2 Foxy) connected to T-RTK UM982
via USB Type-C (CP2102 -> /dev/ttyUSB0). Works with the stacked 4G+CORS module on
UM982 `com3` (internal RTCM injection), as well as self-built base + radio.

Key features:
1. Single-antenna ready today, dual-antenna plug-and-play tomorrow:
   - Parses `$GPGGA`/`$GNGGA` (position + exact GGA fix quality 0..8, sats, HDOP, diff age).
   - Parses `$GPGST`/`$GNGST` (real horizontal/vertical std dev for `position_covariance`).
   - Parses `$GPRMC`/`$GNRMC` (speed m/s + single-antenna COG deg).
   - Parses `$GPTHS`/`$GNTHS` and `#UNIHEADINGA` (dual-antenna true-north heading ->
     ROS ENU yaw `sensor_msgs/Imu` on `/rtk/heading_imu` when `use_dual_antenna_heading=True`).
2. Strict Fix Quality Mapping (prevents GGA=5 RTK Float from spoofing RTK Fixed):
   - GGA 4 (RTK Fixed)  -> `NavSatStatus.STATUS_GBAS_FIX` (2)
   - GGA 5 (RTK Float)  -> `NavSatStatus.STATUS_SBAS_FIX` (1)
   - GGA 1/2/6 (SPS/DGPS) -> `NavSatStatus.STATUS_FIX` (0)
   - GGA 0/other        -> `NavSatStatus.STATUS_NO_FIX` (-1)
3. Publishes `/rtk/quality` JSON alongside `/rtk/fix` so `rtk_fix_gate` enforces
   exact `gga_quality == 4` and exposes rich diagnostics to the Web UI.
"""

from __future__ import annotations

import json
import math
import queue
import threading
import time
import traceback
from typing import Any, Dict, Optional, Tuple

try:
    import serial
except ImportError:  # pragma: no cover - allow offline unit tests without pyserial
    serial = None  # type: ignore[assignment]

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus
    from std_msgs.msg import String

    _ROS_AVAILABLE = True
except ImportError:  # pragma: no cover - allow pure-Python unit tests off-robot
    _ROS_AVAILABLE = False


_KNOTS_TO_MPS = 0.514444444


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def true_north_deg_to_enu_yaw(heading_tn_deg: float, offset_deg: float = 0.0) -> float:
    """Convert True-North clockwise heading (degrees) to ROS ENU CCW yaw (radians).

    True-North 0 deg (North) -> ENU +pi/2 (+Y)
    True-North 90 deg (East) -> ENU 0.0 (+X)
    `offset_deg` is added to the raw true-north heading before conversion so antenna
    mounting alignment can be calibrated cleanly.
    """
    adj_deg = float(heading_tn_deg) + float(offset_deg)
    return wrap_angle((math.pi * 0.5) - math.radians(adj_deg))


def verify_nmea_checksum(sentence: str) -> bool:
    """Verify standard NMEA `$...*XX` XOR checksum. Returns True if valid or no checksum."""
    s = sentence.strip()
    if not s.startswith('$'):
        return False
    star = s.rfind('*')
    if star == -1:
        return True
    if star + 3 > len(s):
        return False
    body = s[1:star]
    expected_hex = s[star + 1:star + 3]
    try:
        expected = int(expected_hex, 16)
    except ValueError:
        return False
    calc = 0
    for ch in body:
        calc ^= ord(ch)
    return calc == expected


def _parse_nmea_latlon(raw_val: str, hemi: str) -> Optional[float]:
    if not raw_val or not hemi:
        return None
    try:
        val = float(raw_val)
    except ValueError:
        return None
    if not math.isfinite(val):
        return None
    deg = math.floor(val / 100.0)
    minutes = val - deg * 100.0
    res = deg + minutes / 60.0
    h = hemi.strip().upper()
    if h in ('S', 'W'):
        res = -res
    elif h not in ('N', 'E'):
        return None
    return res


def _safe_float(raw: str) -> Optional[float]:
    s = raw.strip()
    if not s:
        return None
    try:
        v = float(s)
        return v if math.isfinite(v) else None
    except ValueError:
        return None


def _safe_int(raw: str) -> Optional[int]:
    s = raw.strip()
    if not s:
        return None
    try:
        return int(s)
    except ValueError:
        return None


def gga_quality_to_navsat_status(gga_quality: int) -> int:
    """Strictly separate RTK Fixed (GGA=4) from RTK Float (GGA=5).

    NavSatStatus constants:
      STATUS_NO_FIX   = -1
      STATUS_FIX      =  0
      STATUS_SBAS_FIX =  1
      STATUS_GBAS_FIX =  2
    """
    if gga_quality == 4:
        return 2  # STATUS_GBAS_FIX -> RTK Fixed ONLY
    if gga_quality == 5:
        return 1  # STATUS_SBAS_FIX -> RTK Float (never mistaken for Fixed)
    if gga_quality in (1, 2, 6):
        return 0  # STATUS_FIX -> SPP / DGPS / DR
    return -1  # STATUS_NO_FIX


def fallback_std_from_gga_quality(gga_quality: int, hdop: Optional[float]) -> Tuple[float, float]:
    """Conservative (horizontal_std_m, vertical_std_m) fallback when GPGST is absent."""
    hd = hdop if (hdop is not None and hdop > 0.1) else 1.0
    if gga_quality == 4:
        # RTK Fixed: ~1-2 cm RMS
        return (max(0.015, 0.015 * hd), max(0.03, 0.025 * hd))
    if gga_quality == 5:
        # RTK Float: intentionally >= 0.35m (var >= 0.1225 > 0.04 gate threshold)
        return (max(0.35, 0.35 * hd), max(0.60, 0.50 * hd))
    if gga_quality == 2:
        return (max(0.50, 0.50 * hd), max(0.90, 0.80 * hd))
    if gga_quality in (1, 6):
        return (max(1.50, 1.50 * hd), max(2.50, 2.50 * hd))
    return (99.0, 99.0)


class Um982ParserState:
    """Pure-Python stateful parser for T-RTK UM982 NMEA + Unicore ASCII sentences."""

    def __init__(self, heading_offset_deg: float = 0.0) -> None:
        self.heading_offset_deg: float = float(heading_offset_deg)

        # Latest GST standard deviations (meters)
        self.gst_lat_std_m: Optional[float] = None
        self.gst_lon_std_m: Optional[float] = None
        self.gst_alt_std_m: Optional[float] = None
        self.gst_mono: float = 0.0

        # Latest RMC motion data
        self.speed_mps: Optional[float] = None
        self.cog_deg: Optional[float] = None
        self.rmc_valid: bool = False
        self.rmc_mono: float = 0.0

        # Latest dual-antenna heading (from GPTHS/GNTHS or UNIHEADINGA)
        self.heading_tn_deg: Optional[float] = None
        self.heading_enu_rad: Optional[float] = None
        self.heading_std_deg: Optional[float] = None
        self.heading_valid: bool = False
        self.heading_source: str = ''
        self.heading_mono: float = 0.0

    def parse_line(self, raw_line: str, now_mono: Optional[float] = None) -> Optional[Dict[str, Any]]:
        """Parse one ASCII line from UM982.

        Returns:
          - `{'type': 'fix', ...}` on every valid `$xxGGA`
          - `{'type': 'heading', ...}` on every valid dual-antenna `$xxTHS` or `#UNIHEADINGA`
          - `None` on GST/RMC state updates or ignored/corrupted lines.
        """
        t_now = time.monotonic() if now_mono is None else float(now_mono)
        line = raw_line.strip()
        if not line:
            return None

        if line.startswith('#UNIHEADINGA'):
            return self._parse_uniheadinga(line, t_now)

        if not line.startswith('$'):
            return None
        if not verify_nmea_checksum(line):
            return None

        star = line.rfind('*')
        body = line[1:star] if star != -1 else line[1:]
        fields = body.split(',')
        if not fields or len(fields[0]) < 3:
            return None

        msg_type = fields[0][-3:].upper()
        if msg_type == 'GST':
            self._parse_gst(fields, t_now)
            return None
        if msg_type == 'RMC':
            self._parse_rmc(fields, t_now)
            return None
        if msg_type == 'THS':
            return self._parse_ths(fields, t_now)
        if msg_type == 'GGA':
            return self._parse_gga(fields, t_now)
        return None

    def _parse_gst(self, fields: list, now_mono: float) -> None:
        # $GPGST,time,rms,smjr,smnr,orient,lat_std,lon_std,alt_std
        if len(fields) < 9:
            return
        lat_std = _safe_float(fields[6])
        lon_std = _safe_float(fields[7])
        alt_std = _safe_float(fields[8])
        if lat_std is not None and lon_std is not None and lat_std >= 0.0 and lon_std >= 0.0:
            self.gst_lat_std_m = lat_std
            self.gst_lon_std_m = lon_std
            self.gst_alt_std_m = alt_std if (alt_std is not None and alt_std >= 0.0) else (
                max(lat_std, lon_std) * 1.5
            )
            self.gst_mono = now_mono

    def _parse_rmc(self, fields: list, now_mono: float) -> None:
        # $GPRMC,time,status,lat,N,lon,E,spd_knots,cog_deg,date,...
        if len(fields) < 9:
            return
        status = fields[2].strip().upper()
        self.rmc_valid = status == 'A'
        spd_kn = _safe_float(fields[7])
        cog = _safe_float(fields[8])
        if spd_kn is not None and spd_kn >= 0.0:
            self.speed_mps = spd_kn * _KNOTS_TO_MPS
        if cog is not None:
            self.cog_deg = cog % 360.0
        self.rmc_mono = now_mono

    def _parse_ths(self, fields: list, now_mono: float) -> Optional[Dict[str, Any]]:
        # $GPTHS,heading_deg,mode_indicator (A=Autonomous/Valid, E=Estimated, M=Manual, V=Invalid)
        if len(fields) < 3:
            return None
        hdg = _safe_float(fields[1])
        mode = fields[2].strip().upper()
        valid = (hdg is not None) and (mode == 'A')
        self.heading_valid = valid
        self.heading_source = 'THS'
        self.heading_mono = now_mono
        if not valid or hdg is None:
            self.heading_tn_deg = None
            self.heading_enu_rad = None
            return None

        self.heading_tn_deg = hdg % 360.0
        self.heading_enu_rad = true_north_deg_to_enu_yaw(
            self.heading_tn_deg, self.heading_offset_deg
        )
        self.heading_std_deg = 0.35
        return {
            'type': 'heading',
            'source': 'THS',
            'heading_tn_deg': self.heading_tn_deg,
            'heading_enu_rad': self.heading_enu_rad,
            'heading_std_rad': math.radians(self.heading_std_deg),
        }

    def _parse_uniheadinga(self, line: str, now_mono: float) -> Optional[Dict[str, Any]]:
        # #UNIHEADINGA,<header>;sol_stat,pos_type,length,heading,pitch,res,hdg_std,...*crc
        semi = line.find(';')
        if semi == -1:
            return None
        body = line[semi + 1:]
        star = body.rfind('*')
        if star != -1:
            body = body[:star]
        fields = body.split(',')
        if len(fields) < 7:
            return None
        sol_stat = fields[0].strip().upper()
        pos_type = fields[1].strip().upper()
        hdg = _safe_float(fields[3])
        hdg_std = _safe_float(fields[6]) if len(fields) > 6 else None

        # Only accept fixed integer dual-antenna solutions (NARROW_INT / WIDE_INT / L1_INT)
        valid = (
            sol_stat == 'SOL_COMPUTED'
            and pos_type in ('NARROW_INT', 'WIDE_INT', 'L1_INT')
            and hdg is not None
        )
        self.heading_valid = valid
        self.heading_source = 'UNIHEADINGA'
        self.heading_mono = now_mono
        if not valid or hdg is None:
            self.heading_tn_deg = None
            self.heading_enu_rad = None
            return None

        self.heading_tn_deg = hdg % 360.0
        self.heading_enu_rad = true_north_deg_to_enu_yaw(
            self.heading_tn_deg, self.heading_offset_deg
        )
        self.heading_std_deg = max(0.15, hdg_std) if (hdg_std is not None and hdg_std > 0.0) else 0.35
        return {
            'type': 'heading',
            'source': 'UNIHEADINGA',
            'heading_tn_deg': self.heading_tn_deg,
            'heading_enu_rad': self.heading_enu_rad,
            'heading_std_rad': math.radians(self.heading_std_deg),
        }

    def _parse_gga(self, fields: list, now_mono: float) -> Optional[Dict[str, Any]]:
        # $GPGGA,time,lat,N,lon,E,qual,numSV,HDOP,alt,M,sep,M,diffAge,diffStation
        if len(fields) < 10:
            return None
        qual = _safe_int(fields[6])
        if qual is None:
            qual = 0
        lat = _parse_nmea_latlon(fields[2], fields[3])
        lon = _parse_nmea_latlon(fields[4], fields[5])
        alt = _safe_float(fields[9])
        geoid = _safe_float(fields[11]) if len(fields) > 11 else 0.0
        num_sats = _safe_int(fields[7]) or 0
        hdop = _safe_float(fields[8])
        diff_age = _safe_float(fields[13]) if len(fields) > 13 else None

        gst_fresh = (
            self.gst_lat_std_m is not None
            and self.gst_lon_std_m is not None
            and (now_mono - self.gst_mono) <= 2.0
        )
        if gst_fresh and self.gst_lat_std_m is not None and self.gst_lon_std_m is not None:
            # Guard: if GGA=5 (float), never let a tiny GST fool downstream into thinking it's fixed
            min_std = 0.30 if qual == 5 else 0.01
            lat_std = max(min_std, self.gst_lat_std_m)
            lon_std = max(min_std, self.gst_lon_std_m)
            alt_std = max(min_std, self.gst_alt_std_m or max(lat_std, lon_std) * 1.5)
            cov_type = 2  # COVARIANCE_TYPE_DIAGONAL_KNOWN
        else:
            h_std, v_std = fallback_std_from_gga_quality(qual, hdop)
            lat_std = h_std
            lon_std = h_std
            alt_std = v_std
            cov_type = 1  # COVARIANCE_TYPE_APPROXIMATED

        hdg_fresh = self.heading_valid and ((now_mono - self.heading_mono) <= 1.5)
        rmc_fresh = self.rmc_valid and ((now_mono - self.rmc_mono) <= 2.0)

        return {
            'type': 'fix',
            'gga_quality': qual,
            'navsat_status': gga_quality_to_navsat_status(qual),
            'latitude': lat if lat is not None else float('nan'),
            'longitude': lon if lon is not None else float('nan'),
            'altitude': (alt + (geoid or 0.0)) if alt is not None else 0.0,
            'num_sats': num_sats,
            'hdop': hdop,
            'diff_age_sec': diff_age,
            'cov_x': lon_std * lon_std,
            'cov_y': lat_std * lat_std,
            'cov_z': alt_std * alt_std,
            'cov_type': cov_type,
            'speed_mps': self.speed_mps if rmc_fresh else None,
            'cog_deg': self.cog_deg if rmc_fresh else None,
            'heading_valid': hdg_fresh,
            'heading_tn_deg': self.heading_tn_deg if hdg_fresh else None,
            'heading_enu_rad': self.heading_enu_rad if hdg_fresh else None,
        }


if _ROS_AVAILABLE:

    class Um982RtkDriverNode(Node):
        """ROS 2 Foxy serial driver node for T-RTK UM982 (single or dual antenna)."""

        def __init__(self) -> None:
            super().__init__('um982_rtk_driver')

            self.declare_parameter('port', '/dev/ttyUSB0')
            self.declare_parameter('baudrate', 115200)
            self.declare_parameter('frame_id', 'base_link')
            self.declare_parameter('fix_topic', '/rtk/fix')
            self.declare_parameter('quality_topic', '/rtk/quality')
            self.declare_parameter('heading_imu_topic', '/rtk/heading_imu')
            self.declare_parameter('use_dual_antenna_heading', False)
            self.declare_parameter('heading_offset_deg', 0.0)
            self.declare_parameter('auto_configure_um982', False)
            self.declare_parameter('output_rate_hz', 10.0)

            self.port = str(self.get_parameter('port').value).strip() or '/dev/ttyUSB0'
            self.baudrate = int(self.get_parameter('baudrate').value)
            self.frame_id = str(self.get_parameter('frame_id').value).strip() or 'base_link'
            self.fix_topic = str(self.get_parameter('fix_topic').value).strip() or '/rtk/fix'
            self.quality_topic = (
                str(self.get_parameter('quality_topic').value).strip() or '/rtk/quality'
            )
            self.heading_imu_topic = (
                str(self.get_parameter('heading_imu_topic').value).strip() or '/rtk/heading_imu'
            )
            self.use_dual_antenna_heading = bool(
                self.get_parameter('use_dual_antenna_heading').value
            )
            self.heading_offset_deg = float(self.get_parameter('heading_offset_deg').value)
            self.auto_configure = bool(self.get_parameter('auto_configure_um982').value)
            self.output_rate_hz = max(1.0, min(20.0, float(self.get_parameter('output_rate_hz').value)))

            self.parser = Um982ParserState(heading_offset_deg=self.heading_offset_deg)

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

            # Use RELIABLE for /rtk/fix so both BEST_EFFORT (rtk_fix_gate) and
            # RELIABLE (default ros2 topic echo / navsat_transform_node) subscribers match.
            self.fix_pub = self.create_publisher(NavSatFix, self.fix_topic, reliable_qos)
            self.quality_pub = self.create_publisher(String, self.quality_topic, latched_qos)
            self.heading_imu_pub = self.create_publisher(Imu, self.heading_imu_topic, reliable_qos)

            self._event_queue: queue.Queue = queue.Queue(maxsize=64)
            self._first_fix_logged: bool = False
            self._pub_err_logged: bool = False
            self._stop_event = threading.Event()
            self._reader_thread = threading.Thread(
                target=self._serial_loop, name='um982_serial_reader', daemon=True
            )
            self._reader_thread.start()
            self._pub_timer = self.create_timer(0.02, self._drain_event_queue)

            self.get_logger().info(
                'um982_rtk_driver ready: port=%s baud=%d dual_heading=%s offset=%.1fdeg -> %s'
                % (
                    self.port,
                    self.baudrate,
                    self.use_dual_antenna_heading,
                    self.heading_offset_deg,
                    self.fix_topic,
                )
            )

        def _send_um982_init_commands(self, ser: Any) -> None:
            period = round(1.0 / self.output_rate_hz, 3)
            cmds = [
                'mode rover',
                'gpgga com1 %.3f' % period,
                'gpgst com1 %.3f' % period,
                'gprmc com1 %.3f' % period,
            ]
            if self.use_dual_antenna_heading:
                cmds.append('gpths com1 %.3f' % period)
            for cmd in cmds:
                ser.write((cmd + '\r\n').encode('ascii'))
                time.sleep(0.05)
            self.get_logger().info('Sent UM982 runtime NMEA commands (%s)' % ', '.join(cmds))

        def _publish_fix(self, parsed: Dict[str, Any]) -> None:
            now_msg = self.get_clock().now().to_msg()
            fix = NavSatFix()
            fix.header.stamp = now_msg
            fix.header.frame_id = self.frame_id
            fix.status.status = int(parsed['navsat_status'])
            fix.status.service = (
                NavSatStatus.SERVICE_GPS
                | NavSatStatus.SERVICE_GLONASS
                | NavSatStatus.SERVICE_COMPASS
                | NavSatStatus.SERVICE_GALILEO
            )
            fix.latitude = float(parsed['latitude'])
            fix.longitude = float(parsed['longitude'])
            fix.altitude = float(parsed['altitude'])
            fix.position_covariance = [
                float(parsed['cov_x']), 0.0, 0.0,
                0.0, float(parsed['cov_y']), 0.0,
                0.0, 0.0, float(parsed['cov_z']),
            ]
            fix.position_covariance_type = int(parsed['cov_type'])
            self.fix_pub.publish(fix)

            q_msg = String()
            q_payload = {
                'gga_quality': parsed['gga_quality'],
                'num_sats': parsed['num_sats'],
                'hdop': parsed['hdop'],
                'diff_age_sec': parsed['diff_age_sec'],
                'h_std_m': round(math.sqrt(max(0.0, float(parsed['cov_x']))), 4),
                'speed_mps': (
                    round(float(parsed['speed_mps']), 3)
                    if parsed['speed_mps'] is not None
                    else None
                ),
                'cog_deg': (
                    round(float(parsed['cog_deg']), 2)
                    if parsed['cog_deg'] is not None
                    else None
                ),
                'heading_valid': bool(parsed['heading_valid']),
                'heading_tn_deg': (
                    round(float(parsed['heading_tn_deg']), 2)
                    if parsed['heading_tn_deg'] is not None
                    else None
                ),
                'dual_heading_enabled': self.use_dual_antenna_heading,
                'stamp': round(time.time(), 3),
            }
            q_msg.data = json.dumps(q_payload, ensure_ascii=False)
            self.quality_pub.publish(q_msg)

        def _publish_heading_imu(self, parsed: Dict[str, Any]) -> None:
            if not self.use_dual_antenna_heading:
                return
            yaw = float(parsed['heading_enu_rad'])
            std_rad = float(parsed.get('heading_std_rad', math.radians(0.5)))
            imu = Imu()
            imu.header.stamp = self.get_clock().now().to_msg()
            imu.header.frame_id = self.frame_id
            imu.orientation.x = 0.0
            imu.orientation.y = 0.0
            imu.orientation.z = math.sin(yaw * 0.5)
            imu.orientation.w = math.cos(yaw * 0.5)
            imu.orientation_covariance = [
                1e6, 0.0, 0.0,
                0.0, 1e6, 0.0,
                0.0, 0.0, std_rad * std_rad,
            ]
            # Mark angular velocity & linear acceleration as unavailable (-1)
            imu.angular_velocity_covariance[0] = -1.0
            imu.linear_acceleration_covariance[0] = -1.0
            self.heading_imu_pub.publish(imu)

        def _enqueue_event(self, event: Dict[str, Any]) -> None:
            try:
                self._event_queue.put_nowait(event)
            except queue.Full:
                try:
                    self._event_queue.get_nowait()
                except queue.Empty:
                    pass
                try:
                    self._event_queue.put_nowait(event)
                except queue.Full:
                    pass

        def _drain_event_queue(self) -> None:
            """Publish queued serial events on the main rclpy spin thread (Foxy thread-safe)."""
            while True:
                try:
                    parsed = self._event_queue.get_nowait()
                except queue.Empty:
                    break
                try:
                    if parsed['type'] == 'fix':
                        self._publish_fix(parsed)
                        if not self._first_fix_logged:
                            self._first_fix_logged = True
                            self.get_logger().info(
                                'UM982 first fix published: gga=%d sats=%d lat=%.6f lon=%.6f'
                                % (
                                    parsed['gga_quality'],
                                    parsed['num_sats'],
                                    parsed['latitude'],
                                    parsed['longitude'],
                                )
                            )
                    elif parsed['type'] == 'heading':
                        self._publish_heading_imu(parsed)
                except Exception as exc:
                    if not self._pub_err_logged:
                        self._pub_err_logged = True
                        self.get_logger().error(
                            'UM982 publish error: %s\n%s' % (exc, traceback.format_exc())
                        )

        def _serial_loop(self) -> None:
            if serial is None:
                self.get_logger().error(
                    'pyserial is not installed (run: pip3 install pyserial or apt install python3-serial).'
                )
                return

            warned = False
            while not self._stop_event.is_set():
                ser = None
                try:
                    ser = serial.Serial(
                        port=self.port,
                        baudrate=self.baudrate,
                        timeout=1.0,
                        rtscts=False,
                        dsrdtr=False,
                        xonxoff=False,
                    )
                    if warned:
                        self.get_logger().info('UM982 serial port reconnected: %s' % self.port)
                        warned = False
                    if self.auto_configure:
                        self._send_um982_init_commands(ser)

                    last_rx_mono = time.monotonic()
                    last_fix_mono = time.monotonic()
                    last_diag_mono = time.monotonic()
                    rx_lines = 0

                    while not self._stop_event.is_set():
                        raw = ser.readline()
                        now_m = time.monotonic()
                        if not raw:
                            if (now_m - last_rx_mono) >= 5.0 and (now_m - last_diag_mono) >= 5.0:
                                last_diag_mono = now_m
                                self.get_logger().warn(
                                    'UM982 serial open (%s @ %d) but 0 bytes received in %.1fs.'
                                    % (self.port, self.baudrate, now_m - last_rx_mono)
                                )
                            continue
                        last_rx_mono = now_m
                        rx_lines += 1
                        line = raw.decode('ascii', errors='ignore')
                        parsed = self.parser.parse_line(line)
                        if parsed is None:
                            if (now_m - last_fix_mono) >= 5.0 and (now_m - last_diag_mono) >= 5.0:
                                last_diag_mono = now_m
                                self.get_logger().warn(
                                    'UM982 receiving data (%d lines) but 0 valid GGA fixes parsed; sample=%r'
                                    % (rx_lines, line.strip()[:80])
                                )
                            continue
                        if parsed['type'] == 'fix':
                            last_fix_mono = now_m
                        self._enqueue_event(parsed)
                except Exception as exc:
                    if not warned:
                        self.get_logger().warn(
                            'UM982 serial error on %s (%s); retrying every 2s...'
                            % (self.port, exc)
                        )
                        warned = True
                    time.sleep(2.0)
                finally:
                    if ser is not None:
                        try:
                            ser.close()
                        except Exception:
                            pass

        def shutdown(self) -> None:
            self._stop_event.set()
            if self._reader_thread.is_alive():
                self._reader_thread.join(timeout=1.5)


def main(args=None) -> None:
    if not _ROS_AVAILABLE:
        raise RuntimeError('ROS 2 rclpy is required to run um982_rtk_driver.')
    rclpy.init(args=args)
    node = Um982RtkDriverNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
