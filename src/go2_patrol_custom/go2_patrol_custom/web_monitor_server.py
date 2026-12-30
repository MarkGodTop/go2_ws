#!/usr/bin/env python3
"""Lightweight offline Web monitor & interactive control server for Go2 EDU (ROS 2 Foxy).

Zero third-party web or image dependencies: uses Python 3.8 standard library
(http.server, struct, zlib, json, threading) + numpy + standard ROS 2 Foxy messages.
"""

from __future__ import annotations

from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import os
import re
import signal
import struct
import subprocess
import threading
import time
from typing import Any, Deque, Dict, List, Optional, Sequence, Tuple
from urllib.parse import parse_qs, urlsplit
import zlib

try:
    import numpy as np
except ImportError:  # pragma: no cover - allow pure-Python helper tests off-robot
    np = None  # type: ignore[assignment]

from go2_patrol_custom.geometry_utils import quaternion_to_yaw, validate_polygon

try:
    from ament_index_python.packages import get_package_share_directory
except ImportError:
    get_package_share_directory = None

try:
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
    from nav_msgs.msg import OccupancyGrid, Path
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String
    from tf2_ros import Buffer, TransformException, TransformListener
except ImportError:
    rclpy = None
    Node = object  # type: ignore

try:
    from unitree_go.msg import LowState, SportModeState
except ImportError:
    LowState = None  # type: ignore
    SportModeState = None  # type: ignore


_PNG_SIGNATURE = b'\x89PNG\r\n\x1a\n'
_MAX_POST_BYTES = 1024 * 1024  # 1 MB
_MAP_NAME_RE = re.compile(r'^[A-Za-z0-9_-]{1,64}$')
_LOG_TARGETS = ('mapping', 'patrol', 'outdoor_nav', 'web_monitor')
_LOG_DEFAULT_LINES = 200
_LOG_MIN_LINES = 10
_LOG_MAX_LINES = 1000
_LOG_MAX_BYTES = 256 * 1024
_ANSI_ESCAPE_RE = re.compile(r'\x1b\[[0-?]*[ -/]*[@-~]')

_DEFAULT_LOWSTATE_TOPIC = '/lf/lowstate'
_DEFAULT_SPORTSTATE_TOPIC = '/lf/sportmodestate'
_DEFAULT_ROBOT_STATE_MAX_HZ = 2.0
_DEFAULT_ROBOT_STATE_STALE_SEC = 2.5
_SOC_ERR_MAX = 15
_SOC_WARN_MAX = 25
_MOTOR_TEMP_WARN_MIN = 60
_MOTOR_TEMP_ERR_MIN = 75
_MOTOR_TEMP_DELTA_WARN_MIN = 25
_BMS_STATUS_LABELS: Dict[int, str] = {
    8: '正常放电 (DCHG)',
    11: '告警 (ALARM)',
}
_SPORT_STATE_ID_LABELS: Dict[int, str] = {
    100: '灵动 (Agile)',
    1001: '阻尼 (Damp)',
    1002: '站立锁定 (StandLock)',
}


def _safe_finite_float(val: Any, ndigits: int) -> Optional[float]:
    if val is None or isinstance(val, bool):
        return None
    try:
        fval = float(val)
    except (TypeError, ValueError):
        return None
    if not math.isfinite(fval):
        return None
    return round(fval, ndigits)


def _safe_int(val: Any) -> Optional[int]:
    if val is None or isinstance(val, bool):
        return None
    if isinstance(val, int):
        return val
    try:
        fval = float(val)
    except (TypeError, ValueError):
        return None
    if not math.isfinite(fval):
        return None
    return int(round(fval))


def summarize_robot_status(
    unitree_available: bool,
    lowstate_raw: Optional[Dict[str, Any]],
    lowstate_stamp: Optional[float],
    sportstate_raw: Optional[Dict[str, Any]],
    sportstate_stamp: Optional[float],
    now_mono: float,
    lowstate_topic: str = _DEFAULT_LOWSTATE_TOPIC,
    sportstate_topic: str = _DEFAULT_SPORTSTATE_TOPIC,
    stale_sec: float = _DEFAULT_ROBOT_STATE_STALE_SEC,
) -> Dict[str, Any]:
    """Summarize Go2 lowstate & sportmodestate telemetry using monotonic timestamps."""
    available = bool(unitree_available)
    try:
        stale_val = float(stale_sec)
        if not math.isfinite(stale_val) or stale_val < 0.0:
            stale_val = _DEFAULT_ROBOT_STATE_STALE_SEC
    except (TypeError, ValueError):
        stale_val = _DEFAULT_ROBOT_STATE_STALE_SEC

    try:
        now_val = float(now_mono)
        if not math.isfinite(now_val):
            now_val = 0.0
    except (TypeError, ValueError):
        now_val = 0.0

    def _calc_age(stamp: Optional[float]) -> Tuple[Optional[float], Optional[float]]:
        if stamp is None or isinstance(stamp, bool):
            return None, None
        try:
            sval = float(stamp)
        except (TypeError, ValueError):
            return None, None
        if not math.isfinite(sval):
            return None, None
        raw_age = max(0.0, now_val - sval)
        return raw_age, round(raw_age, 1)

    low_dict = lowstate_raw if isinstance(lowstate_raw, dict) else None
    sport_dict = sportstate_raw if isinstance(sportstate_raw, dict) else None

    low_received = low_dict is not None
    sport_received = sport_dict is not None

    low_age_raw, low_age = _calc_age(lowstate_stamp) if low_received else (None, None)
    sport_age_raw, sport_age = _calc_age(sportstate_stamp) if sport_received else (None, None)

    low_online = bool(
        available and low_received and (low_age_raw is not None) and (low_age_raw <= stale_val)
    )
    sport_online = bool(
        available and sport_received and (sport_age_raw is not None) and (sport_age_raw <= stale_val)
    )

    soc: Optional[int] = _safe_int(low_dict.get('soc')) if low_dict is not None else None
    power_v: Optional[float] = (
        _safe_finite_float(low_dict.get('power_v'), 2) if low_dict is not None else None
    )
    bms_status: Optional[int] = (
        _safe_int(low_dict.get('bms_status')) if low_dict is not None else None
    )
    bms_status_label: Optional[str] = (
        _BMS_STATUS_LABELS.get(bms_status, '状态码 %d' % bms_status)
        if bms_status is not None
        else None
    )
    imu_temp_c: Optional[int] = (
        _safe_int(low_dict.get('imu_temp_c')) if low_dict is not None else None
    )

    motor_temps_c: List[int] = []
    if low_dict is not None:
        raw_temps = low_dict.get('motor_temps_c')
        if isinstance(raw_temps, (list, tuple)):
            for item in raw_temps[:12]:
                t_val = _safe_int(item)
                if t_val is not None:
                    motor_temps_c.append(t_val)

    if motor_temps_c:
        motor_max: Optional[int] = max(motor_temps_c)
        motor_min: Optional[int] = min(motor_temps_c)
        motor_delta: Optional[int] = motor_max - motor_min
    else:
        motor_max = None
        motor_min = None
        motor_delta = None

    mode: Optional[int] = _safe_int(sport_dict.get('mode')) if sport_dict is not None else None
    gait_type: Optional[int] = (
        _safe_int(sport_dict.get('gait_type')) if sport_dict is not None else None
    )
    body_height_m: Optional[float] = (
        _safe_finite_float(sport_dict.get('body_height_m'), 3) if sport_dict is not None else None
    )
    state_id: Optional[int] = (
        _safe_int(sport_dict.get('state_id')) if sport_dict is not None else None
    )
    state_id_label: Optional[str] = (
        _SPORT_STATE_ID_LABELS.get(state_id, 'ID %d' % state_id)
        if state_id is not None
        else None
    )

    battery_level = 'unknown'
    motor_level = 'unknown'
    motor_delta_warn = False
    err_warnings: List[str] = []
    warn_warnings: List[str] = []
    soft_notes: List[str] = []

    if not available:
        level = 'unavailable'
        summary = '未检测到 unitree_go 消息包'
    elif not low_online and not sport_online:
        level = 'offline'
        summary = '数据超时' if (low_received or sport_received) else '未连接'
    else:
        level_rank = 0  # 0: ok, 1: warn, 2: err

        if low_online:
            if bms_status == 11 or (soc is not None and soc <= _SOC_ERR_MAX):
                battery_level = 'err'
                level_rank = max(level_rank, 2)
            elif soc is not None and soc <= _SOC_WARN_MAX:
                battery_level = 'warn'
                level_rank = max(level_rank, 1)
            elif soc is not None or bms_status is not None:
                battery_level = 'ok'

            if bms_status == 11:
                err_warnings.append('BMS 告警 (11)')
            if soc is not None and soc <= _SOC_ERR_MAX:
                err_warnings.append('电量严重不足: %d%%' % soc)
            elif soc is not None and soc <= _SOC_WARN_MAX:
                warn_warnings.append('电量偏低: %d%%' % soc)

            if motor_max is not None:
                if motor_max >= _MOTOR_TEMP_ERR_MIN:
                    motor_level = 'err'
                    level_rank = max(level_rank, 2)
                    err_warnings.append('电机过热: %d°C' % motor_max)
                elif motor_max >= _MOTOR_TEMP_WARN_MIN:
                    motor_level = 'warn'
                    level_rank = max(level_rank, 1)
                    warn_warnings.append('电机偏热: %d°C' % motor_max)
                else:
                    motor_level = 'ok'

                if motor_delta is not None and motor_delta >= _MOTOR_TEMP_DELTA_WARN_MIN:
                    motor_delta_warn = True
                    soft_notes.append('电机温差较大: %d°C（留意单腿承重偏置）' % motor_delta)
        else:
            warn_warnings.append('底层数据超时' if low_received else '未收到底层数据')
            level_rank = max(level_rank, 1)

        if not sport_online:
            warn_warnings.append('运控数据超时' if sport_received else '未收到运控数据')
            level_rank = max(level_rank, 1)

        warnings = err_warnings + warn_warnings
        level = 'err' if level_rank >= 2 else ('warn' if level_rank == 1 else 'ok')
        summary = warnings[0] if warnings else '状态正常'

    if available and (low_online or sport_online):
        final_warnings = warnings
    else:
        final_warnings = []

    return {
        'available': available,
        'level': level,
        'summary': summary,
        'warnings': final_warnings,
        'soft_notes': soft_notes,
        'stale_sec': round(stale_val, 2),
        'lowstate': {
            'topic': str(lowstate_topic),
            'received': low_received,
            'online': low_online,
            'age_sec': low_age,
            'soc': soc,
            'power_v': power_v,
            'bms_status': bms_status,
            'bms_status_label': bms_status_label,
            'battery_level': battery_level,
            'imu_temp_c': imu_temp_c,
            'motor_temps_c': motor_temps_c,
            'motor_max_temp_c': motor_max,
            'motor_min_temp_c': motor_min,
            'motor_temp_delta_c': motor_delta,
            'motor_temp_level': motor_level,
            'motor_temp_delta_warn': motor_delta_warn,
        },
        'sportstate': {
            'topic': str(sportstate_topic),
            'received': sport_received,
            'online': sport_online,
            'age_sec': sport_age,
            'mode': mode,
            'gait_type': gait_type,
            'body_height_m': body_height_m,
            'state_id': state_id,
            'state_id_label': state_id_label,
        },
    }


def validate_map_name(raw_name: Any) -> str:
    """Validate map name for scripts/2_save_map.sh (safe filename, never 'stop')."""
    if raw_name is None:
        return 'patrol_map'
    if not isinstance(raw_name, str):
        raise ValueError('Map name must be a string.')
    name = raw_name.strip()
    if not name:
        return 'patrol_map'
    if not _MAP_NAME_RE.match(name):
        raise ValueError(
            'Invalid map name: only 1-64 letters, digits, underscores, and hyphens are allowed.'
        )
    if name.lower() == 'stop':
        raise ValueError('Map name cannot be "stop".')
    return name


def validate_log_target(raw_target: Any) -> str:
    """Validate log target against strict whitelist."""
    if raw_target is None:
        return 'mapping'
    if not isinstance(raw_target, str):
        raise ValueError('Log target must be a string.')
    if not raw_target.strip():
        return 'mapping'
    if raw_target not in _LOG_TARGETS:
        raise ValueError(
            'Invalid log target: %r (allowed: %s).' % (raw_target, ', '.join(_LOG_TARGETS))
        )
    return raw_target


def parse_log_lines(raw_lines: Any) -> int:
    """Parse and clamp requested log tail line count to [10, 1000]."""
    if raw_lines is None:
        return _LOG_DEFAULT_LINES
    if isinstance(raw_lines, bool):
        raise ValueError('lines must be an integer, not bool.')
    if isinstance(raw_lines, str):
        text = raw_lines.strip()
        if not text:
            return _LOG_DEFAULT_LINES
        try:
            val = int(text)
        except ValueError as exc:
            raise ValueError('Invalid lines value: %r.' % (raw_lines,)) from exc
    elif isinstance(raw_lines, int):
        val = raw_lines
    else:
        raise ValueError('Invalid lines value: %r.' % (raw_lines,))
    return max(_LOG_MIN_LINES, min(_LOG_MAX_LINES, val))


def read_latest_log_tail(
    ws_root: Optional[str],
    target: str,
    max_lines: int = _LOG_DEFAULT_LINES,
    client_sig: str = '',
    max_bytes: int = _LOG_MAX_BYTES,
) -> Dict[str, Any]:
    """Read tail lines of the newest log file for a whitelisted target under <ws_root>/logs/."""
    norm_target = validate_log_target(target)
    norm_lines = parse_log_lines(max_lines)
    norm_sig = client_sig.strip() if isinstance(client_sig, str) else ''

    empty_resp: Dict[str, Any] = {
        'ok': True,
        'target': norm_target,
        'exists': False,
        'unchanged': False,
        'file': '',
        'size_bytes': 0,
        'mtime': 0.0,
        'sig': '',
        'lines': [],
        'truncated': False,
    }

    if not ws_root:
        return empty_resp
    logs_dir = os.path.join(ws_root, 'logs')
    if not os.path.isdir(logs_dir):
        return empty_resp

    pattern = re.compile(r'^%s_\d{8}_\d{6}\.log$' % re.escape(norm_target))
    best_key: Optional[Tuple[int, str]] = None
    best_entry_path = ''
    best_name = ''
    best_stat: Optional[os.stat_result] = None

    try:
        with os.scandir(logs_dir) as it:
            for entry in it:
                if not pattern.match(entry.name):
                    continue
                try:
                    if not entry.is_file(follow_symlinks=False):
                        continue
                    st = entry.stat(follow_symlinks=False)
                except OSError:
                    continue
                key = (st.st_mtime_ns, entry.name)
                if best_key is None or key > best_key:
                    best_key = key
                    best_entry_path = entry.path
                    best_name = entry.name
                    best_stat = st
    except FileNotFoundError:
        return empty_resp

    if best_stat is None:
        return empty_resp

    sig = '%s:%d:%d' % (best_name, best_stat.st_size, best_stat.st_mtime_ns)
    if norm_sig and norm_sig == sig:
        return {
            'ok': True,
            'target': norm_target,
            'exists': True,
            'unchanged': True,
            'file': best_name,
            'size_bytes': best_stat.st_size,
            'mtime': best_stat.st_mtime,
            'sig': sig,
        }

    read_limit = max(1, int(max_bytes))
    try:
        with open(best_entry_path, 'rb') as f:
            fst = os.fstat(f.fileno())
            size = fst.st_size
            sig = '%s:%d:%d' % (best_name, size, fst.st_mtime_ns)
            if norm_sig and norm_sig == sig:
                return {
                    'ok': True,
                    'target': norm_target,
                    'exists': True,
                    'unchanged': True,
                    'file': best_name,
                    'size_bytes': size,
                    'mtime': fst.st_mtime,
                    'sig': sig,
                }
            read_size = min(size, read_limit)
            truncated = read_size < size
            if read_size > 0:
                f.seek(size - read_size, os.SEEK_SET)
                raw = f.read(read_size)
            else:
                raw = b''
    except FileNotFoundError:
        return empty_resp

    if truncated:
        nl_idx = raw.find(b'\n')
        if nl_idx != -1:
            raw = raw[nl_idx + 1:]

    text = raw.decode('utf-8', errors='replace')
    text = _ANSI_ESCAPE_RE.sub('', text)
    lines = text.splitlines()
    if len(lines) > norm_lines:
        truncated = True
        lines = lines[-norm_lines:]

    return {
        'ok': True,
        'target': norm_target,
        'exists': True,
        'unchanged': False,
        'file': best_name,
        'size_bytes': size,
        'mtime': fst.st_mtime,
        'sig': sig,
        'lines': lines,
        'truncated': truncated,
    }


def detect_active_log_target(
    ws_root: Optional[str],
    slam_online: bool = False,
    ground_seg_online: bool = False,
    nav_online: bool = False,
) -> str:
    """Auto-detect the most relevant runtime log target for the Web log drawer."""
    if slam_online:
        return 'mapping'
    if ground_seg_online:
        return 'outdoor_nav'

    logs_dir = os.path.join(ws_root, 'logs') if ws_root else ''
    mode_file = os.path.join(logs_dir, 'patrol.mode') if logs_dir else ''
    if mode_file and os.path.isfile(mode_file):
        try:
            with open(mode_file, 'r', encoding='utf-8') as f:
                raw_mode = f.read().strip()
            if raw_mode in ('outdoor_nav', 'patrol'):
                return raw_mode
        except OSError:
            pass

    if nav_online:
        return 'patrol'

    # Fallback: pick whichever of outdoor_nav / patrol / mapping has the most recent log file
    if logs_dir and os.path.isdir(logs_dir):
        best_target = ''
        best_mtime = -1
        for cand in ('outdoor_nav', 'patrol', 'mapping'):
            pat = re.compile(r'^%s_\d{8}_\d{6}\.log$' % re.escape(cand))
            try:
                with os.scandir(logs_dir) as it:
                    for entry in it:
                        if not pat.match(entry.name):
                            continue
                        try:
                            st = entry.stat(follow_symlinks=False)
                        except OSError:
                            continue
                        if st.st_mtime_ns > best_mtime:
                            best_mtime = st.st_mtime_ns
                            best_target = cand
            except OSError:
                continue
        if best_target:
            return best_target

    return 'mapping'


def _resolve_ws_root(param_val: str) -> Optional[str]:
    """Resolve workspace root containing scripts/2_save_map.sh."""
    candidate = str(param_val or '').strip()
    if candidate:
        return os.path.abspath(candidate)

    env_root = os.environ.get('GO2_WS_ROOT', '').strip()
    if env_root:
        return os.path.abspath(env_root)

    cur = os.path.dirname(os.path.realpath(__file__))
    for _ in range(7):
        if os.path.isfile(os.path.join(cur, 'scripts', '2_save_map.sh')):
            return cur
        parent = os.path.dirname(cur)
        if parent == cur:
            break
        cur = parent

    cwd = os.getcwd()
    if os.path.isfile(os.path.join(cwd, 'scripts', '2_save_map.sh')):
        return cwd
    return None


def _png_chunk(chunk_type: bytes, chunk_data: bytes) -> bytes:
    crc = zlib.crc32(chunk_type)
    crc = zlib.crc32(chunk_data, crc) & 0xFFFFFFFF
    return struct.pack('>I', len(chunk_data)) + chunk_type + chunk_data + struct.pack('>I', crc)


def encode_occupancy_grid_png(data: Sequence[int], width: int, height: int) -> bytes:
    """Encode an OccupancyGrid row-major data array into a vertically flipped 8-bit grayscale PNG.

    Color mapping (8-bit grayscale, color_type=0):
      - unknown (< 0)  -> 52
      - free (== 0)    -> 235
      - occupied 1..100 -> clip(235 - (val * 235) // 100, 0, 235)

    OccupancyGrid row 0 is at the map origin (bottom in world Y-up coordinates),
    while PNG row 0 is at the top of the image; rows are flipped vertically before encoding.
    """
    w = int(width)
    h = int(height)
    if w <= 0 or h <= 0:
        raise ValueError('Map width and height must be positive integers.')

    arr = np.asarray(data, dtype=np.int16)
    if arr.size != w * h:
        raise ValueError(
            'OccupancyGrid data size (%d) does not match %dx%d.' % (arr.size, w, h)
        )
    arr = arr.reshape((h, w))

    gray = np.full((h, w), 52, dtype=np.uint8)
    gray[arr == 0] = 235
    occ_mask = arr > 0
    if np.any(occ_mask):
        occ_vals = np.clip(arr[occ_mask], 1, 100)
        gray[occ_mask] = np.clip(235 - (occ_vals * 235) // 100, 0, 235).astype(np.uint8)

    # Flip vertically so row 0 of OccupancyGrid is placed at the bottom of the PNG.
    img = gray[::-1, :]

    # Prepend PNG filter byte 0x00 to each scanline.
    scanlines = np.empty((h, w + 1), dtype=np.uint8)
    scanlines[:, 0] = 0
    scanlines[:, 1:] = img

    compressed = zlib.compress(scanlines.tobytes(), level=1)
    ihdr = struct.pack('>IIBBBBB', w, h, 8, 0, 0, 0, 0)
    return (
        _PNG_SIGNATURE
        + _png_chunk(b'IHDR', ihdr)
        + _png_chunk(b'IDAT', compressed)
        + _png_chunk(b'IEND', b'')
    )


def _parse_finite_float(value: Any, field_name: str) -> float:
    if isinstance(value, bool):
        raise ValueError('%s must be a finite number, not bool.' % field_name)
    try:
        num = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError('%s must be a finite number.' % field_name) from exc
    if not math.isfinite(num):
        raise ValueError('%s must be finite.' % field_name)
    return num


def _resolve_index_html_path() -> Optional[str]:
    candidates: List[str] = []
    if get_package_share_directory is not None:
        try:
            share_dir = get_package_share_directory('go2_patrol_custom')
            candidates.append(os.path.join(share_dir, 'web', 'index.html'))
        except Exception:
            pass
    local_fallback = os.path.normpath(
        os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'web', 'index.html')
    )
    candidates.append(local_fallback)
    for path in candidates:
        if os.path.isfile(path):
            return path
    return None


class WebMonitorNode(Node):
    def __init__(self) -> None:
        super().__init__('web_monitor_server')

        self.declare_parameter('host', '0.0.0.0')
        self.declare_parameter('port', 8765)
        self.declare_parameter('map_topic', '/map')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('plan_topic', '/plan')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('max_scan_points', 360)
        self.declare_parameter('max_trail_points', 600)
        self.declare_parameter('trail_min_dist', 0.08)
        self.declare_parameter('ws_root', '')
        self.declare_parameter('lowstate_topic', _DEFAULT_LOWSTATE_TOPIC)
        self.declare_parameter('sportstate_topic', _DEFAULT_SPORTSTATE_TOPIC)
        self.declare_parameter('robot_state_max_hz', _DEFAULT_ROBOT_STATE_MAX_HZ)
        self.declare_parameter('robot_state_stale_sec', _DEFAULT_ROBOT_STATE_STALE_SEC)

        self.host: str = str(self.get_parameter('host').value).strip() or '0.0.0.0'
        self.port: int = int(self.get_parameter('port').value)
        map_topic = str(self.get_parameter('map_topic').value).strip() or '/map'
        scan_topic = str(self.get_parameter('scan_topic').value).strip() or '/scan'
        plan_topic = str(self.get_parameter('plan_topic').value).strip() or '/plan'
        self.map_frame: str = str(self.get_parameter('map_frame').value).strip() or 'map'
        self.odom_frame: str = str(self.get_parameter('odom_frame').value).strip() or 'odom'
        self.base_frame: str = str(self.get_parameter('base_frame').value).strip() or 'base_link'
        self.max_scan_points: int = max(30, int(self.get_parameter('max_scan_points').value))
        self.max_trail_points: int = max(10, int(self.get_parameter('max_trail_points').value))
        self.trail_min_dist: float = max(0.01, float(self.get_parameter('trail_min_dist').value))
        self.ws_root: Optional[str] = _resolve_ws_root(str(self.get_parameter('ws_root').value))
        self._lowstate_topic: str = (
            str(self.get_parameter('lowstate_topic').value).strip() or _DEFAULT_LOWSTATE_TOPIC
        )
        self._sportstate_topic: str = (
            str(self.get_parameter('sportstate_topic').value).strip() or _DEFAULT_SPORTSTATE_TOPIC
        )
        robot_state_max_hz = max(0.2, float(self.get_parameter('robot_state_max_hz').value))
        self._robot_state_min_interval: float = 1.0 / robot_state_max_hz
        self._robot_state_stale_sec: float = max(
            0.5, float(self.get_parameter('robot_state_stale_sec').value)
        )

        self._lock = threading.Lock()
        self._map_save_lock = threading.Lock()
        self._map_version: int = 0
        self._map_png_bytes: Optional[bytes] = None
        self._map_meta: Optional[Dict[str, Any]] = None

        self._pose: Dict[str, Any] = {
            'valid': False,
            'frame': '',
            'x': 0.0,
            'y': 0.0,
            'yaw': 0.0,
            'loc_mode': 'unknown',
        }
        self._robot_pose_loc_mode: Optional[str] = None
        self._trail_frame: str = ''
        self._trail: Deque[List[float]] = deque(maxlen=self.max_trail_points)

        self._scan_times: Deque[float] = deque()
        self._scan_points: List[List[float]] = []

        self._plan_points: List[List[float]] = []
        self._plan_stamp: float = 0.0

        self._waypoints: List[Dict[str, Any]] = []
        self._waypoints_version: int = 0
        self._keepout_zones: List[Dict[str, Any]] = []
        self._keepout_version: int = 0
        self._task_status: Dict[str, Any] = {
            'task_id': '',
            'waypoint_name': '',
            'state': 'IDLE',
            'reason': 'OK',
            'distance_remaining': 0.0,
            'elapsed_sec': 0.0,
        }
        self._safety_status: str = 'UNKNOWN'
        self._rtk_status: Dict[str, Any] = {'mode': 'DISABLED'}
        self._loc_status: Dict[str, Any] = {}
        self._loc_status_mono: float = 0.0
        self._topo_summary: Dict[str, Any] = {
            'node_count': 0,
            'edge_count': 0,
            'recording': False,
            'last_recorded_node': '',
        }
        self._topo_graph_data: Dict[str, Any] = {'nodes': [], 'edges': []}
        self._lowstate_throttle_mono: float = 0.0
        self._sportstate_throttle_mono: float = 0.0
        self._lowstate_raw: Optional[Dict[str, Any]] = None
        self._lowstate_stamp: Optional[float] = None
        self._sportstate_raw: Optional[Dict[str, Any]] = None
        self._sportstate_stamp: Optional[float] = None

        latched_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        cmd_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        robot_state_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        # Subscriptions
        self.map_sub = self.create_subscription(OccupancyGrid, map_topic, self._on_map, latched_qos)
        self.scan_sub = self.create_subscription(LaserScan, scan_topic, self._on_scan, sensor_qos)
        self.plan_sub = self.create_subscription(Path, plan_topic, self._on_plan, cmd_qos)
        self.waypoints_sub = self.create_subscription(
            String, '/waypoints/list', self._on_waypoints_list, latched_qos
        )
        self.keepout_sub = self.create_subscription(
            String, '/keepout/zones', self._on_keepout_zones, latched_qos
        )
        self.task_status_sub = self.create_subscription(
            String, '/nav/task_status', self._on_task_status, latched_qos
        )
        self.safety_status_sub = self.create_subscription(
            String, '/safety_filter/status', self._on_safety_status, cmd_qos
        )
        self.rtk_status_sub = self.create_subscription(
            String, '/rtk/status', self._on_rtk_status, latched_qos
        )
        self.loc_status_sub = self.create_subscription(
            String, '/localization/status', self._on_loc_status, latched_qos
        )
        self.topo_graph_sub = self.create_subscription(
            String, '/topo/graph', self._on_topo_graph, latched_qos
        )
        self.robot_pose_sub = self.create_subscription(
            String, '/robot/pose', self._on_robot_pose, cmd_qos
        )
        self.lowstate_sub = (
            self.create_subscription(
                LowState, self._lowstate_topic, self._on_lowstate, robot_state_qos
            )
            if LowState is not None
            else None
        )
        self.sportstate_sub = (
            self.create_subscription(
                SportModeState, self._sportstate_topic, self._on_sportstate, robot_state_qos
            )
            if SportModeState is not None
            else None
        )
        if LowState is None or SportModeState is None:
            self.get_logger().warn(
                'unitree_go messages unavailable; robot hardware status disabled.'
            )

        # Publishers
        self.init_pose_json_pub = self.create_publisher(
            String, '/localization/set_initial_pose', cmd_qos
        )
        self.initial_pose_pub = self.create_publisher(
            PoseWithCovarianceStamped, '/initialpose', cmd_qos
        )
        self.waypoints_cmd_pub = self.create_publisher(String, '/waypoints/cmd', cmd_qos)
        self.keepout_cmd_pub = self.create_publisher(String, '/keepout/cmd', cmd_qos)
        self.topo_cmd_pub = self.create_publisher(String, '/topo/cmd', cmd_qos)
        self.task_cmd_pub = self.create_publisher(String, '/nav/task_cmd', cmd_qos)
        self.cmd_vel_nav_pub = self.create_publisher(Twist, '/cmd_vel_nav', cmd_qos)

        # TF2 listener & 10 Hz pose polling timer
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tf_timer = self.create_timer(0.1, self._on_tf_timer)

        self.index_html_path = _resolve_index_html_path()
        self.get_logger().info(
            'web_monitor_server ready: http://%s:%d (map=%s, scan=%s, html=%s)'
            % (self.host, self.port, map_topic, scan_topic, self.index_html_path)
        )

    # ------------------------------------------------------------------
    # ROS 2 callbacks
    # ------------------------------------------------------------------
    def _on_map(self, msg: OccupancyGrid) -> None:
        width = int(msg.info.width)
        height = int(msg.info.height)
        resolution = float(msg.info.resolution)
        if width <= 0 or height <= 0 or len(msg.data) != width * height:
            return

        try:
            arr = np.asarray(msg.data, dtype=np.int16).reshape((height, width))
            png_bytes = encode_occupancy_grid_png(arr, width, height)
            free_cells = int(np.count_nonzero(arr == 0))
            explored_area = round(free_cells * (resolution ** 2), 2)
        except Exception as exc:
            self.get_logger().error('Failed to encode /map PNG: %s' % exc)
            return

        q = msg.info.origin.orientation
        origin_yaw = quaternion_to_yaw(q.x, q.y, q.z, q.w)
        frame_id = msg.header.frame_id or self.map_frame

        with self._lock:
            self._map_version += 1
            self._map_png_bytes = png_bytes
            self._map_meta = {
                'version': self._map_version,
                'width': width,
                'height': height,
                'resolution': round(resolution, 6),
                'origin_x': round(float(msg.info.origin.position.x), 4),
                'origin_y': round(float(msg.info.origin.position.y), 4),
                'origin_yaw': round(float(origin_yaw), 6),
                'frame_id': frame_id,
                'explored_area_m2': explored_area,
            }

    def _on_scan(self, msg: LaserScan) -> None:
        now = time.monotonic()
        ranges = np.asarray(msg.ranges, dtype=np.float64)
        n = ranges.size
        pts: List[List[float]] = []

        if n > 0:
            min_r = max(0.02, float(msg.range_min))
            max_r = float(msg.range_max)
            valid = np.isfinite(ranges) & (ranges >= min_r) & (ranges <= max_r)
            idxs = np.nonzero(valid)[0]
            count = idxs.size
            if count > 0:
                if count > self.max_scan_points:
                    pick = np.linspace(0, count - 1, self.max_scan_points, dtype=np.int64)
                    idxs = idxs[pick]
                r_sel = ranges[idxs]
                angles = float(msg.angle_min) + idxs.astype(np.float64) * float(msg.angle_increment)
                xs = np.round(r_sel * np.cos(angles), 3)
                ys = np.round(r_sel * np.sin(angles), 3)
                pts = [[float(x), float(y)] for x, y in zip(xs.tolist(), ys.tolist())]

        with self._lock:
            self._scan_times.append(now)
            cutoff = now - 2.0
            while self._scan_times and self._scan_times[0] < cutoff:
                self._scan_times.popleft()
            self._scan_points = pts

    def _on_plan(self, msg: Path) -> None:
        raw_pts: List[List[float]] = []
        for ps in msg.poses:
            px = float(ps.pose.position.x)
            py = float(ps.pose.position.y)
            if math.isfinite(px) and math.isfinite(py):
                raw_pts.append([round(px, 3), round(py, 3)])

        if len(raw_pts) > 200:
            pick = np.linspace(0, len(raw_pts) - 1, 200, dtype=np.int64)
            down = [raw_pts[int(i)] for i in pick]
            if down[-1] != raw_pts[-1]:
                down[-1] = raw_pts[-1]
            raw_pts = down

        with self._lock:
            self._plan_points = raw_pts
            self._plan_stamp = time.monotonic()

    def _on_waypoints_list(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
            if not isinstance(payload, dict) or not isinstance(payload.get('waypoints'), list):
                return
            wps = [w for w in payload['waypoints'] if isinstance(w, dict)]
            version = int(payload.get('version', 0))
            with self._lock:
                self._waypoints = wps
                self._waypoints_version = version
        except Exception:
            pass

    def _on_keepout_zones(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
            if not isinstance(payload, dict) or not isinstance(payload.get('zones'), list):
                return
            zones = [z for z in payload['zones'] if isinstance(z, dict)]
            version = int(payload.get('version', 0))
            with self._lock:
                self._keepout_zones = zones
                self._keepout_version = version
        except Exception:
            pass

    def _on_task_status(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
            if not isinstance(payload, dict):
                return
            state = str(payload.get('state', 'IDLE')).upper()
            with self._lock:
                self._task_status = payload
                if state in ('SUCCEEDED', 'FAILED', 'CANCELED', 'IDLE'):
                    self._plan_points = []
        except Exception:
            pass

    def _on_safety_status(self, msg: String) -> None:
        with self._lock:
            self._safety_status = str(msg.data)

    def _on_rtk_status(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
            if isinstance(payload, dict):
                with self._lock:
                    self._rtk_status = payload
        except Exception:
            pass

    def _on_loc_status(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
            if isinstance(payload, dict):
                with self._lock:
                    self._loc_status = payload
                    self._loc_status_mono = time.monotonic()
        except Exception:
            pass

    def _on_topo_graph(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
            if not isinstance(payload, dict):
                return
            nodes = payload.get('nodes')
            edges = payload.get('edges')
            node_list = nodes if isinstance(nodes, list) else []
            edge_list = edges if isinstance(edges, list) else []
            summary = {
                'node_count': len(node_list),
                'edge_count': len(edge_list),
                'recording': bool(payload.get('recording', False)),
                'last_recorded_node': str(payload.get('last_recorded_node', '')),
            }
            graph_compact = {
                'nodes': [
                    {
                        'id': str(n.get('id', '')),
                        'name': str(n.get('name', n.get('id', ''))),
                        'x': float(n.get('x', 0.0)),
                        'y': float(n.get('y', 0.0)),
                    }
                    for n in node_list
                    if isinstance(n, dict) and 'x' in n and 'y' in n
                ],
                'edges': [
                    {
                        'from': str(e.get('from', '')),
                        'to': str(e.get('to', '')),
                        'enabled': bool(e.get('enabled', True)),
                    }
                    for e in edge_list
                    if isinstance(e, dict)
                ],
            }
            with self._lock:
                self._topo_summary = summary
                self._topo_graph_data = graph_compact
        except Exception:
            pass

    def _on_robot_pose(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
            if isinstance(payload, dict) and 'loc_mode' in payload:
                with self._lock:
                    self._robot_pose_loc_mode = str(payload['loc_mode'])
        except Exception:
            pass

    def _on_lowstate(self, msg: Any) -> None:
        now = time.monotonic()
        if (
            self._lowstate_stamp is not None
            and (now - self._lowstate_throttle_mono) < self._robot_state_min_interval
        ):
            return
        try:
            soc = int(msg.bms_state.soc)
            bms_status = int(msg.bms_state.status)
            power_v = _safe_finite_float(msg.power_v, 2)
            imu_temp_c = _safe_int(msg.imu_state.temperature)
            motor_temps_c: List[int] = []
            motor_list = getattr(msg, 'motor_state', None)
            if motor_list is not None:
                for motor in list(motor_list)[:12]:
                    t_val = _safe_int(getattr(motor, 'temperature', None))
                    if t_val is not None:
                        motor_temps_c.append(t_val)
            raw_payload: Dict[str, Any] = {
                'soc': soc,
                'bms_status': bms_status,
                'power_v': power_v,
                'imu_temp_c': imu_temp_c,
                'motor_temps_c': motor_temps_c,
            }
            self._lowstate_throttle_mono = now
            with self._lock:
                self._lowstate_raw = raw_payload
                self._lowstate_stamp = now
        except Exception:
            pass

    def _on_sportstate(self, msg: Any) -> None:
        now = time.monotonic()
        if (
            self._sportstate_stamp is not None
            and (now - self._sportstate_throttle_mono) < self._robot_state_min_interval
        ):
            return
        try:
            raw_payload: Dict[str, Any] = {
                'mode': int(msg.mode),
                'gait_type': int(msg.gait_type),
                'body_height_m': _safe_finite_float(msg.body_height, 3),
                'state_id': int(msg.error_code),
            }
            self._sportstate_throttle_mono = now
            with self._lock:
                self._sportstate_raw = raw_payload
                self._sportstate_stamp = now
        except Exception:
            pass

    def _on_tf_timer(self) -> None:
        tf_msg = None
        used_frame = ''
        try:
            tf_msg = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time())
            used_frame = self.map_frame
        except TransformException:
            try:
                tf_msg = self.tf_buffer.lookup_transform(self.odom_frame, self.base_frame, Time())
                used_frame = self.odom_frame
            except TransformException:
                with self._lock:
                    self._pose['valid'] = False
                return

        t = tf_msg.transform.translation
        r = tf_msg.transform.rotation
        x = float(t.x)
        y = float(t.y)
        yaw = quaternion_to_yaw(r.x, r.y, r.z, r.w)

        with self._lock:
            loc_mode = self._robot_pose_loc_mode or ('slam' if used_frame == self.map_frame else 'odom')
            loc_score = self._loc_status.get('score')
            loc_health = self._loc_status.get('health', '')
            self._pose = {
                'valid': True,
                'frame': used_frame,
                'x': round(x, 4),
                'y': round(y, 4),
                'yaw': round(yaw, 4),
                'loc_mode': loc_mode,
                'loc_score': loc_score if isinstance(loc_score, (int, float)) else None,
                'loc_health': str(loc_health) if loc_health else '',
            }
            if used_frame != self._trail_frame:
                self._trail.clear()
                self._trail_frame = used_frame
            if not self._trail:
                self._trail.append([round(x, 3), round(y, 3)])
            else:
                lx, ly = self._trail[-1]
                if math.hypot(x - lx, y - ly) >= self.trail_min_dist:
                    self._trail.append([round(x, 3), round(y, 3)])

    # ------------------------------------------------------------------
    # HTTP read/action helpers
    # ------------------------------------------------------------------
    def get_map_png(self) -> Optional[bytes]:
        with self._lock:
            return self._map_png_bytes

    def get_telemetry(self) -> Dict[str, Any]:
        now_mono = time.monotonic()
        assets_online = self.count_subscribers('/waypoints/cmd') > 0
        executor_online = self.count_subscribers('/nav/task_cmd') > 0
        slam_online = False
        ground_seg_online = False
        topo_manager_online = False
        try:
            node_names = {n.lstrip('/') for n in self.get_node_names()}
            slam_online = bool(node_names & {'slam_toolbox', 'voxel_grid_mapper'})
            ground_seg_online = 'ground_segmentation_filter' in node_names
            topo_manager_online = 'topo_route_manager' in node_names
        except Exception:
            slam_online = False
            ground_seg_online = False
            topo_manager_online = False
        ws_root = self.ws_root or _resolve_ws_root('')
        recommended_log_target = detect_active_log_target(
            ws_root=ws_root,
            slam_online=slam_online,
            ground_seg_online=ground_seg_online,
            nav_online=(assets_online or executor_online),
        )
        map_saving = bool(self._map_save_lock.locked())

        with self._lock:
            cutoff = now_mono - 2.0
            while self._scan_times and self._scan_times[0] < cutoff:
                self._scan_times.popleft()
            if len(self._scan_times) >= 2:
                span = self._scan_times[-1] - self._scan_times[0]
                scan_hz = round((len(self._scan_times) - 1) / max(span, 0.05), 1)
            elif len(self._scan_times) == 1:
                scan_hz = 0.5
            else:
                scan_hz = 0.0
            scan_pts = list(self._scan_points) if self._scan_times else []

            task_state = str(self._task_status.get('state', 'IDLE')).upper()
            if (
                self._plan_points
                and task_state != 'RUNNING'
                and (now_mono - self._plan_stamp) > 5.0
            ):
                plan_pts: List[List[float]] = []
            else:
                plan_pts = list(self._plan_points)

            map_meta = dict(self._map_meta) if self._map_meta is not None else {
                'version': 0,
                'width': 0,
                'height': 0,
                'resolution': 0.05,
                'origin_x': 0.0,
                'origin_y': 0.0,
                'origin_yaw': 0.0,
                'frame_id': self.map_frame,
                'explored_area_m2': 0.0,
            }

            lowstate_raw = dict(self._lowstate_raw) if self._lowstate_raw is not None else None
            lowstate_stamp = self._lowstate_stamp
            sportstate_raw = (
                dict(self._sportstate_raw) if self._sportstate_raw is not None else None
            )
            sportstate_stamp = self._sportstate_stamp

            pose_copy = dict(self._pose)
            loc_fresh = (
                not slam_online
                and self._loc_status_mono > 0.0
                and (now_mono - self._loc_status_mono) <= 3.0
            )
            if not loc_fresh:
                pose_copy['loc_score'] = None
                pose_copy['loc_health'] = ''

            telemetry_payload: Dict[str, Any] = {
                'server_time': round(time.time(), 3),
                'map_meta': map_meta,
                'pose': pose_copy,
                'scan_hz': scan_hz,
                'scan': scan_pts,
                'trail': list(self._trail),
                'plan': plan_pts,
                'waypoints': list(self._waypoints),
                'keepout_zones': list(self._keepout_zones),
                'task_status': dict(self._task_status),
                'safety_status': self._safety_status,
                'rtk_status': dict(self._rtk_status),
                'topo_summary': dict(self._topo_summary),
                'topo_graph': dict(self._topo_graph_data),
                'capabilities': {
                    'assets_manager_online': assets_online,
                    'task_executor_online': executor_online,
                    'slam_online': slam_online,
                    'ground_seg_online': ground_seg_online,
                    'topo_manager_online': topo_manager_online,
                    'outdoor_rolling_active': bool(
                        ground_seg_online or recommended_log_target == 'outdoor_nav'
                    ),
                    'recommended_log_target': recommended_log_target,
                    'map_saving': map_saving,
                },
            }

        telemetry_payload['robot_status'] = summarize_robot_status(
            unitree_available=(LowState is not None and SportModeState is not None),
            lowstate_raw=lowstate_raw,
            lowstate_stamp=lowstate_stamp,
            sportstate_raw=sportstate_raw,
            sportstate_stamp=sportstate_stamp,
            now_mono=now_mono,
            lowstate_topic=self._lowstate_topic,
            sportstate_topic=self._sportstate_topic,
            stale_sec=self._robot_state_stale_sec,
        )
        return telemetry_payload

    def clear_trail(self) -> Dict[str, Any]:
        with self._lock:
            self._trail.clear()
        return {'ok': True, 'message': 'trail cleared'}

    def _publish_json_str(self, publisher: Any, payload: Dict[str, Any]) -> None:
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        publisher.publish(msg)

    def publish_initial_pose(self, data: Dict[str, Any]) -> Dict[str, Any]:
        x = _parse_finite_float(data.get('x'), 'x')
        y = _parse_finite_float(data.get('y'), 'y')
        yaw = _parse_finite_float(data.get('yaw', 0.0), 'yaw')
        frame_id = str(data.get('frame_id', self.map_frame)).strip() or self.map_frame

        if self.count_subscribers('/localization/set_initial_pose') > 0:
            self._publish_json_str(
                self.init_pose_json_pub,
                {'x': x, 'y': y, 'yaw': yaw, 'frame_id': frame_id},
            )
            via = '/localization/set_initial_pose'
        else:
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
            via = '/initialpose'

        self.get_logger().info(
            'Web set initial pose via %s: x=%.3f y=%.3f yaw=%.3f' % (via, x, y, yaw)
        )
        return {'ok': True, 'via': via, 'message': 'initial pose sent'}

    def publish_waypoint_upsert(self, data: Dict[str, Any]) -> Dict[str, Any]:
        name = str(data.get('name', '')).strip()
        if not name:
            raise ValueError('name must be a non-empty string.')
        x = _parse_finite_float(data.get('x'), 'x')
        y = _parse_finite_float(data.get('y'), 'y')
        yaw = _parse_finite_float(data.get('yaw', 0.0), 'yaw')
        req_id = 'web_wp_%d' % int(time.time() * 1000)

        self._publish_json_str(
            self.waypoints_cmd_pub,
            {
                'req_id': req_id,
                'op': 'upsert',
                'waypoint': {'name': name, 'x': x, 'y': y, 'yaw': yaw},
            },
        )
        return {'ok': True, 'req_id': req_id, 'message': 'waypoint upsert sent'}

    def publish_waypoint_delete(self, data: Dict[str, Any]) -> Dict[str, Any]:
        name = str(data.get('name', '')).strip()
        if not name:
            raise ValueError('name must be a non-empty string.')
        req_id = 'web_wp_%d' % int(time.time() * 1000)
        self._publish_json_str(
            self.waypoints_cmd_pub,
            {'req_id': req_id, 'op': 'delete', 'name': name},
        )
        return {'ok': True, 'req_id': req_id, 'message': 'waypoint delete sent'}

    def publish_keepout_upsert(self, data: Dict[str, Any]) -> Dict[str, Any]:
        zone_id = str(data.get('id', '')).strip()
        if not zone_id:
            zone_id = 'z_%d' % int(time.time() * 1000)
        name = str(data.get('name', zone_id)).strip() or zone_id
        points = validate_polygon(data.get('points'))
        req_id = 'web_ko_%d' % int(time.time() * 1000)

        self._publish_json_str(
            self.keepout_cmd_pub,
            {
                'req_id': req_id,
                'op': 'upsert',
                'zone': {'id': zone_id, 'name': name, 'points': points},
            },
        )
        return {'ok': True, 'req_id': req_id, 'id': zone_id, 'message': 'keepout upsert sent'}

    def publish_keepout_delete(self, data: Dict[str, Any]) -> Dict[str, Any]:
        zone_id = str(data.get('id', '')).strip()
        if not zone_id:
            raise ValueError('id must be a non-empty string.')
        req_id = 'web_ko_%d' % int(time.time() * 1000)
        self._publish_json_str(
            self.keepout_cmd_pub,
            {'req_id': req_id, 'op': 'delete', 'id': zone_id},
        )
        return {'ok': True, 'req_id': req_id, 'message': 'keepout delete sent'}

    def publish_keepout_clear(self) -> Dict[str, Any]:
        req_id = 'web_ko_%d' % int(time.time() * 1000)
        self._publish_json_str(self.keepout_cmd_pub, {'req_id': req_id, 'op': 'clear'})
        return {'ok': True, 'req_id': req_id, 'message': 'keepout clear sent'}

    def publish_nav_goto(self, data: Dict[str, Any]) -> Dict[str, Any]:
        waypoint_name = str(data.get('waypoint_name', '')).strip()
        if not waypoint_name:
            raise ValueError('waypoint_name must be a non-empty string.')
        task_id = str(data.get('task_id', '')).strip() or ('web_%d' % int(time.time() * 1000))
        timeout_sec = _parse_finite_float(data.get('timeout_sec', 60.0), 'timeout_sec')
        if timeout_sec <= 0.0:
            raise ValueError('timeout_sec must be > 0.')

        self._publish_json_str(
            self.task_cmd_pub,
            {
                'cmd': 'goto',
                'task_id': task_id,
                'waypoint_name': waypoint_name,
                'timeout_sec': timeout_sec,
            },
        )
        return {'ok': True, 'task_id': task_id, 'message': 'goto dispatched'}

    def publish_nav_patrol_start(self, data: Dict[str, Any]) -> Dict[str, Any]:
        raw_wps = data.get('waypoints')
        waypoints: List[str] = []
        if isinstance(raw_wps, list):
            waypoints = [str(w).strip() for w in raw_wps if str(w).strip()]
        loop = bool(data.get('loop', False))
        dwell_sec = _parse_finite_float(data.get('dwell_sec', 2.0), 'dwell_sec')
        if dwell_sec < 0.0 or dwell_sec > 300.0:
            raise ValueError('dwell_sec must be within [0, 300].')
        timeout_sec = _parse_finite_float(data.get('timeout_sec', 60.0), 'timeout_sec')
        if timeout_sec <= 0.0:
            raise ValueError('timeout_sec must be > 0.')
        task_id = str(data.get('task_id', '')).strip() or (
            'web_patrol_%d' % int(time.time() * 1000)
        )
        self._publish_json_str(
            self.task_cmd_pub,
            {
                'cmd': 'patrol_start',
                'task_id': task_id,
                'waypoints': waypoints,
                'loop': loop,
                'dwell_sec': dwell_sec,
                'timeout_sec': timeout_sec,
            },
        )
        return {'ok': True, 'task_id': task_id, 'message': 'patrol started'}

    def publish_nav_goto_pose(self, data: Dict[str, Any]) -> Dict[str, Any]:
        x = _parse_finite_float(data.get('x'), 'x')
        y = _parse_finite_float(data.get('y'), 'y')
        yaw = _parse_finite_float(data.get('yaw', 0.0), 'yaw')
        frame_id = str(data.get('frame_id', self.map_frame)).strip() or self.map_frame
        label = str(data.get('label', '')).strip() or ('(%.2f, %.2f)' % (x, y))
        task_id = str(data.get('task_id', '')).strip() or (
            'web_pose_%d' % int(time.time() * 1000)
        )
        timeout_sec = _parse_finite_float(data.get('timeout_sec', 60.0), 'timeout_sec')
        if timeout_sec <= 0.0:
            raise ValueError('timeout_sec must be > 0.')

        self._publish_json_str(
            self.task_cmd_pub,
            {
                'cmd': 'goto_pose',
                'task_id': task_id,
                'x': x,
                'y': y,
                'yaw': yaw,
                'frame_id': frame_id,
                'label': label,
                'timeout_sec': timeout_sec,
            },
        )
        return {'ok': True, 'task_id': task_id, 'message': 'goto_pose dispatched'}

    def save_map(self, data: Dict[str, Any]) -> Tuple[int, Dict[str, Any]]:
        try:
            map_name = validate_map_name(data.get('name'))
        except ValueError as exc:
            return 400, {'ok': False, 'message': str(exc)}

        if not self._map_save_lock.acquire(blocking=False):
            return 409, {'ok': False, 'message': '地图正在保存中，请稍候'}

        try:
            ws_root = self.ws_root or _resolve_ws_root('')
            script_path = os.path.join(ws_root, 'scripts', '2_save_map.sh') if ws_root else ''
            if not ws_root or not os.path.isfile(script_path):
                return 500, {'ok': False, 'message': 'scripts/2_save_map.sh not found'}

            try:
                proc = subprocess.run(
                    ['bash', script_path, map_name],
                    cwd=ws_root,
                    capture_output=True,
                    text=True,
                    timeout=30.0,
                )
            except subprocess.TimeoutExpired:
                return 504, {
                    'ok': False,
                    'message': '保存地图超时 (>30s)，请检查 slam_toolbox 是否正常运行',
                }

            if proc.returncode != 0:
                detail = ((proc.stderr or '') + '\n' + (proc.stdout or '')).strip()
                if len(detail) > 300:
                    detail = detail[-300:]
                return 500, {
                    'ok': False,
                    'message': '保存地图失败 (exit=%d): %s' % (proc.returncode, detail or 'unknown error'),
                }

            maps_dir = os.path.join(ws_root, 'maps')
            prefix = map_name + '.'
            files = (
                sorted(fn for fn in os.listdir(maps_dir) if fn.startswith(prefix))
                if os.path.isdir(maps_dir)
                else []
            )
            if (map_name + '.yaml') not in files or (map_name + '.pgm') not in files:
                return 500, {
                    'ok': False,
                    'message': '保存脚本返回成功但缺少 %s.yaml 或 %s.pgm' % (map_name, map_name),
                }

            self.get_logger().info('Web map saved: %s (%s)' % (map_name, ', '.join(files)))
            return 200, {
                'ok': True,
                'map_name': map_name,
                'files': files,
                'message': 'map saved',
            }
        finally:
            self._map_save_lock.release()

    def publish_nav_cancel(self, data: Dict[str, Any]) -> Dict[str, Any]:
        task_id = str(data.get('task_id', '')).strip()
        payload: Dict[str, Any] = {'cmd': 'cancel'}
        if task_id:
            payload['task_id'] = task_id
        self._publish_json_str(self.task_cmd_pub, payload)
        return {'ok': True, 'message': 'cancel sent'}

    def publish_nav_stop(self) -> Dict[str, Any]:
        self._publish_json_str(self.task_cmd_pub, {'cmd': 'stop'})
        self.cmd_vel_nav_pub.publish(Twist())
        self.get_logger().warn('Web emergency STOP triggered: sent stop + zero /cmd_vel_nav.')
        return {'ok': True, 'message': 'emergency stop sent'}

    def publish_topo_record_start(self, data: Dict[str, Any]) -> Dict[str, Any]:
        req_id = 'web_topo_start_%d' % int(time.time() * 1000)
        prefix = str(data.get('prefix', 'R')).strip() or 'R'
        spacing_m = _parse_finite_float(data.get('spacing_m', 10.0), 'spacing_m')
        snap_radius_m = _parse_finite_float(data.get('snap_radius_m', 3.0), 'snap_radius_m')
        spacing_m = max(1.0, min(50.0, spacing_m))
        snap_radius_m = max(0.0, min(15.0, snap_radius_m))
        payload: Dict[str, Any] = {
            'req_id': req_id,
            'op': 'record_start',
            'prefix': prefix,
            'spacing_m': spacing_m,
            'snap_radius_m': snap_radius_m,
        }
        connect_from = str(data.get('connect_from', '')).strip()
        if connect_from:
            payload['connect_from'] = connect_from
        self._publish_json_str(self.topo_cmd_pub, payload)
        self.get_logger().info(
            'Web topo record_start: prefix=%s spacing=%.1fm snap=%.1fm'
            % (prefix, spacing_m, snap_radius_m)
        )
        return {'ok': True, 'req_id': req_id, 'message': 'topo recording started'}

    def publish_topo_record_stop(self) -> Dict[str, Any]:
        req_id = 'web_topo_stop_%d' % int(time.time() * 1000)
        self._publish_json_str(self.topo_cmd_pub, {'req_id': req_id, 'op': 'record_stop'})
        self.get_logger().info('Web topo record_stop sent.')
        return {'ok': True, 'req_id': req_id, 'message': 'topo recording stopped'}

    def publish_topo_clear(self) -> Dict[str, Any]:
        req_id = 'web_topo_clear_%d' % int(time.time() * 1000)
        self._publish_json_str(self.topo_cmd_pub, {'req_id': req_id, 'op': 'clear'})
        self.get_logger().warn('Web topo clear sent.')
        return {'ok': True, 'req_id': req_id, 'message': 'topo graph cleared'}

    def get_log_tail(self, target: str, max_lines: int, client_sig: str = '') -> Dict[str, Any]:
        ws_root = self.ws_root or _resolve_ws_root('')
        return read_latest_log_tail(ws_root, target, max_lines, client_sig)


class _ReusableThreadingHTTPServer(ThreadingHTTPServer):
    allow_reuse_address = True
    daemon_threads = True


def _make_handler(node: WebMonitorNode):
    class WebMonitorHandler(BaseHTTPRequestHandler):
        def log_message(self, fmt: str, *args: Any) -> None:
            # Suppress noisy 5 Hz polling access logs.
            return

        def _send_bytes(self, code: int, content_type: str, body: bytes) -> None:
            self.send_response(code)
            self.send_header('Content-Type', content_type)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)

        def _send_json(self, code: int, payload: Dict[str, Any]) -> None:
            body = json.dumps(payload, ensure_ascii=False).encode('utf-8')
            self._send_bytes(code, 'application/json; charset=utf-8', body)

        def _read_json_body(self, allow_empty: bool = False) -> Tuple[Optional[Dict[str, Any]], Optional[str]]:
            raw_len = self.headers.get('Content-Length')
            if raw_len is None:
                return ({}, None) if allow_empty else (None, 'Missing Content-Length header.')
            try:
                length = int(raw_len)
            except ValueError:
                return None, 'Invalid Content-Length header.'
            if length < 0 or length > _MAX_POST_BYTES:
                return None, 'Request body exceeds 1 MB limit.'
            if length == 0:
                return ({}, None) if allow_empty else (None, 'Empty JSON body.')

            raw = self.rfile.read(length)
            try:
                parsed = json.loads(raw.decode('utf-8'))
            except Exception as exc:
                return None, 'Invalid JSON body: %s' % exc
            if not isinstance(parsed, dict):
                return None, 'JSON body must be an object.'
            return parsed, None

        def do_GET(self) -> None:
            parsed_url = urlsplit(self.path)
            path = parsed_url.path

            if path == '/' or path == '/index.html':
                html_path = node.index_html_path or _resolve_index_html_path()
                if not html_path or not os.path.isfile(html_path):
                    self._send_json(404, {'ok': False, 'message': 'web/index.html not found'})
                    return
                try:
                    with open(html_path, 'rb') as f:
                        content = f.read()
                    self._send_bytes(200, 'text/html; charset=utf-8', content)
                except OSError as exc:
                    self._send_json(500, {'ok': False, 'message': str(exc)})
                return

            if path == '/api/map.png':
                png = node.get_map_png()
                if not png:
                    self.send_response(204)
                    self.send_header('Cache-Control', 'no-store')
                    self.end_headers()
                    return
                self._send_bytes(200, 'image/png', png)
                return

            if path == '/api/telemetry':
                self._send_json(200, node.get_telemetry())
                return

            if path == '/api/logs/tail':
                qs = parse_qs(parsed_url.query, keep_blank_values=False)
                raw_target = qs.get('target', ['mapping'])[0]
                raw_lines = qs.get('lines', ['200'])[0]
                client_sig = qs.get('sig', [''])[0]
                try:
                    target = validate_log_target(raw_target)
                    lines = parse_log_lines(raw_lines)
                    payload = node.get_log_tail(target, lines, client_sig)
                    self._send_json(200, payload)
                except ValueError as exc:
                    self._send_json(400, {'ok': False, 'message': str(exc)})
                except Exception as exc:
                    node.get_logger().error('GET /api/logs/tail error: %s' % exc)
                    self._send_json(500, {'ok': False, 'message': str(exc)})
                return

            self._send_json(404, {'ok': False, 'message': 'Not found: %s' % path})

        def do_POST(self) -> None:
            path = urlsplit(self.path).path
            allow_empty = path in (
                '/api/trail/clear',
                '/api/keepout/clear',
                '/api/nav/cancel',
                '/api/nav/stop',
                '/api/map/save',
                '/api/topo/record_start',
                '/api/topo/record_stop',
                '/api/topo/clear',
            )
            data, err = self._read_json_body(allow_empty=allow_empty)
            if err is not None or data is None:
                self._send_json(400, {'ok': False, 'message': err or 'Bad request'})
                return

            try:
                if path == '/api/trail/clear':
                    res = node.clear_trail()
                elif path == '/api/initial_pose':
                    res = node.publish_initial_pose(data)
                elif path == '/api/waypoints/upsert':
                    res = node.publish_waypoint_upsert(data)
                elif path == '/api/waypoints/delete':
                    res = node.publish_waypoint_delete(data)
                elif path == '/api/keepout/upsert':
                    res = node.publish_keepout_upsert(data)
                elif path == '/api/keepout/delete':
                    res = node.publish_keepout_delete(data)
                elif path == '/api/keepout/clear':
                    res = node.publish_keepout_clear()
                elif path == '/api/nav/goto':
                    res = node.publish_nav_goto(data)
                elif path == '/api/nav/patrol_start':
                    res = node.publish_nav_patrol_start(data)
                elif path == '/api/nav/goto_pose':
                    res = node.publish_nav_goto_pose(data)
                elif path == '/api/nav/cancel':
                    res = node.publish_nav_cancel(data)
                elif path == '/api/nav/stop':
                    res = node.publish_nav_stop()
                elif path == '/api/topo/record_start':
                    res = node.publish_topo_record_start(data)
                elif path == '/api/topo/record_stop':
                    res = node.publish_topo_record_stop()
                elif path == '/api/topo/clear':
                    res = node.publish_topo_clear()
                elif path == '/api/map/save':
                    code, res = node.save_map(data)
                    self._send_json(code, res)
                    return
                else:
                    self._send_json(404, {'ok': False, 'message': 'Not found: %s' % path})
                    return
                self._send_json(200, res)
            except ValueError as exc:
                self._send_json(400, {'ok': False, 'message': str(exc)})
            except Exception as exc:
                node.get_logger().error('POST %s error: %s' % (path, exc))
                self._send_json(500, {'ok': False, 'message': str(exc)})

    return WebMonitorHandler


def main(args=None) -> None:
    if rclpy is None:
        raise RuntimeError('rclpy is required to run web_monitor_server.')

    rclpy.init(args=args)
    node = WebMonitorNode()
    httpd = _ReusableThreadingHTTPServer((node.host, node.port), _make_handler(node))

    http_thread = threading.Thread(target=httpd.serve_forever, daemon=True)
    http_thread.start()
    node.get_logger().info('HTTP server listening on http://%s:%d' % (node.host, node.port))

    def _on_sigterm(_signum: int, _frame: Any) -> None:
        raise KeyboardInterrupt()

    signal.signal(signal.SIGTERM, _on_sigterm)

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            httpd.shutdown()
            httpd.server_close()
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
