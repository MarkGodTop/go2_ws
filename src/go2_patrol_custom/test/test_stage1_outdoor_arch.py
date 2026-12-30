#!/usr/bin/env python3
"""Offline pure-Python unit tests for Stage 1 outdoor rolling-window architecture."""

import math
import os
import sys
import tempfile
import unittest

try:
    import numpy as np
except ImportError:
    np = None  # type: ignore[assignment]

try:
    import yaml
except ImportError:
    yaml = None  # type: ignore[assignment]

PKG_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
if PKG_ROOT not in sys.path:
    sys.path.insert(0, PKG_ROOT)

from go2_patrol_custom.cmd_vel_safety_filter import evaluate_geofence_cmd
from go2_patrol_custom.geometry_utils import sample_keepout_zones_as_points, world_points_to_body
from go2_patrol_custom.rtk_fix_gate import check_datum_distance_ok, compute_rtk_loc_health
from go2_patrol_custom.topo_graph import TopoGraph, build_direct_segmented_legs
from go2_patrol_custom.topo_route_manager import TeachRecorderHelper
from go2_patrol_custom.um982_rtk_driver import (
    Um982ParserState,
    gga_quality_to_navsat_status,
    true_north_deg_to_enu_yaw,
    verify_nmea_checksum,
)
from go2_patrol_custom.web_monitor_server import (
    detect_active_log_target,
    read_latest_log_tail,
    validate_log_target,
)

if np is not None:
    from go2_patrol_custom.ground_segmentation_filter import (
        RadialGroundSegmenter,
        transform_xyz,
    )
else:
    RadialGroundSegmenter = None  # type: ignore[assignment]
    transform_xyz = None  # type: ignore[assignment]


@unittest.skipIf(np is None, 'numpy not installed in host Python (runs on Go2 EDU)')
class TestGroundSegmentation(unittest.TestCase):
    def test_flat_ground_and_obstacle(self) -> None:
        seg = RadialGroundSegmenter(robot_ground_z=-0.32, obstacle_min_height=0.16)
        # Generate flat ground grid around robot (z = -0.32)
        gx, gy = np.meshgrid(np.linspace(-6.0, 6.0, 49), np.linspace(-6.0, 6.0, 49))
        ground_pts = np.column_stack((gx.ravel(), gy.ravel(), np.full(gx.size, -0.32)))

        # Add a pedestrian/cone pillar at x=3.0, y=0.0 (height from ground: 0.25..1.10 m)
        oz = np.linspace(-0.05, 0.80, 12)
        obs_pts = np.column_stack((np.full_like(oz, 3.0), np.zeros_like(oz), oz))

        # Add self-body points inside robot footprint (should be ignored)
        body_pts = np.array([[0.1, 0.0, 0.1], [-0.2, 0.1, 0.2]], dtype=np.float32)

        all_pts = np.vstack((ground_pts, obs_pts, body_pts)).astype(np.float32)
        obstacles, _ = seg.segment(all_pts)

        self.assertGreater(obstacles.shape[0], 0)
        # All detected obstacles should be clustered near x=3.0, y=0.0 (no ground false positives)
        dists_to_pillar = np.hypot(obstacles[:, 0] - 3.0, obstacles[:, 1])
        self.assertTrue(np.all(dists_to_pillar < 0.3), f'Unexpected ground false positives: {obstacles}')

        # Verify virtual LaserScan projects obstacle straight ahead at ~3.0m
        ranges = seg.build_virtual_laserscan_ranges(obstacles)
        center_idx = len(ranges) // 2
        front_min = float(np.min(ranges[center_idx - 5:center_idx + 6]))
        self.assertAlmostEqual(front_min, 3.0, delta=0.15)

    def test_uphill_slope_not_flagged_as_obstacle(self) -> None:
        seg = RadialGroundSegmenter(
            robot_ground_z=-0.32,
            max_slope_deg=22.0,
            obstacle_min_height=0.18,
            ring_step_m=1.0,
        )
        # 12-degree uphill slope ahead (+X direction)
        slope_tan = math.tan(math.radians(12.0))
        gx, gy = np.meshgrid(np.linspace(0.5, 8.0, 60), np.linspace(-4.0, 4.0, 40))
        gz = -0.32 + gx * slope_tan
        slope_ground = np.column_stack((gx.ravel(), gy.ravel(), gz.ravel()))

        # Place a true 0.7m-tall obstacle standing on the slope at x=5.0, y=0.0
        local_gz = -0.32 + 5.0 * slope_tan
        oz = np.linspace(local_gz + 0.30, local_gz + 0.90, 10)
        true_obs = np.column_stack((np.full_like(oz, 5.0), np.zeros_like(oz), oz))

        all_pts = np.vstack((slope_ground, true_obs)).astype(np.float32)
        obstacles, _ = seg.segment(all_pts)

        self.assertGreater(obstacles.shape[0], 0)
        # Every obstacle point should belong to the pillar at x=5.0, not the 12-deg sloped ground
        dists = np.hypot(obstacles[:, 0] - 5.0, obstacles[:, 1])
        self.assertTrue(np.all(dists < 0.35), f'Slope ground leaked as obstacle: {obstacles}')

    def test_transform_xyz_yaw_90(self) -> None:
        pts = np.array([[1.0, 0.0, 0.0]], dtype=np.float32)
        q_z90 = (0.0, 0.0, math.sin(math.pi / 4.0), math.cos(math.pi / 4.0))
        out = transform_xyz(pts, (2.0, 3.0, 0.5), q_z90)
        np.testing.assert_allclose(out[0], [2.0, 4.0, 0.5], atol=1e-5)


class TestTopoGraphAndRecorder(unittest.TestCase):
    def test_keepout_aware_dijkstra_and_densification(self) -> None:
        g = TopoGraph(
            nodes=[
                {'id': 'A', 'name': '大成殿', 'x': 0.0, 'y': 0.0},
                {'id': 'B', 'name': '池畔直路', 'x': 45.0, 'y': 0.0},
                {'id': 'C', 'name': '东岸拐点', 'x': 22.0, 'y': 20.0},
            ],
            edges=[
                {'from': 'A', 'to': 'B', 'bidirectional': True},
                {'from': 'A', 'to': 'C', 'bidirectional': True},
                {'from': 'C', 'to': 'B', 'bidirectional': True},
            ],
        )
        # Pond polygon cutting directly across edge A -> B
        pond = {
            'id': 'pond_1',
            'name': '罨画池',
            'points': [[15.0, -5.0], [30.0, -5.0], [30.0, 5.0], [15.0, 5.0]],
        }

        # Without pond, A->B is direct (45m) and must be densified into legs <= 14m
        legs_direct, reason = g.build_segmented_legs(
            start_xy=(0.2, 0.0), target_node_query='池畔直路', max_leg_length_m=14.0
        )
        self.assertEqual(reason, 'OK')
        assert legs_direct is not None
        self.assertEqual(len(legs_direct), 4)  # ceil(44.8 / 14.0) == 4
        self.assertTrue(all(leg['dist_m'] <= 14.0 for leg in legs_direct))
        self.assertTrue(all(leg['is_transit'] for leg in legs_direct[:-1]))
        self.assertFalse(legs_direct[-1]['is_transit'])

        # With pond keepout, router must detour via C (东岸拐点)
        legs_detour, reason2 = g.build_segmented_legs(
            start_xy=(0.2, 0.0),
            target_node_query='B',
            max_leg_length_m=14.0,
            keepout_zones=[pond],
        )
        self.assertEqual(reason2, 'OK')
        assert legs_detour is not None
        node_ids = [leg['node_id'] for leg in legs_detour]
        self.assertIn('C', node_ids)
        self.assertEqual(node_ids[-1], 'B')

    def test_teach_recorder_drops_on_distance_and_turn(self) -> None:
        g = TopoGraph()
        rec = TeachRecorderHelper(spacing_m=10.0, min_turn_dist_m=2.5, turn_deg=28.0, prefix='P')
        rec.start(g)

        n1 = rec.feed_pose(g, 0.0, 0.0, 0.0)
        self.assertEqual(n1, 'P001')
        self.assertIsNone(rec.feed_pose(g, 5.0, 0.0, 0.0))  # < 10m, no turn
        n2 = rec.feed_pose(g, 10.5, 0.0, 0.0)  # >= 10m
        self.assertEqual(n2, 'P002')
        # Sharp 45 deg turn after 3m -> drops corner node
        n3 = rec.feed_pose(g, 13.5, 0.5, math.radians(45.0))
        self.assertEqual(n3, 'P003')
        self.assertEqual(len(g.edges), 2)

        # Continue loop and return within 3m of P001 -> auto-closes loop to P001 without duplicate!
        n4 = rec.feed_pose(g, 6.0, 7.0, math.radians(150.0))
        self.assertEqual(n4, 'P004')
        closed = rec.feed_pose(g, 1.2, 0.8, math.radians(-140.0), force=True)
        self.assertEqual(closed, 'P001')
        self.assertEqual(rec.last_event, 'snapped_merge')
        self.assertEqual(len(g.nodes), 4)
        self.assertTrue(
            any(
                (e['from'] == 'P004' and e['to'] == 'P001')
                or (e['from'] == 'P001' and e['to'] == 'P004')
                for e in g.edges
            )
        )
        rec.stop()

        # Incremental branch append: start near P002 (within 3m) -> auto-snaps start to P002!
        rec.start(g, prefix='P', spacing_m=10.0, snap_radius_m=3.0)
        snapped_start = rec.feed_pose(g, 10.8, 0.9, math.radians(-90.0), force=True)
        self.assertEqual(snapped_start, 'P002')
        self.assertEqual(rec.last_event, 'snapped_start')
        n5 = rec.feed_pose(g, 10.5, -10.5, math.radians(-90.0))
        self.assertEqual(n5, 'P005')
        self.assertTrue(any(e['from'] == 'P002' and e['to'] == 'P005' for e in g.edges))


class TestKeepoutCloudAndGeofence(unittest.TestCase):
    def setUp(self) -> None:
        # Simulated 80m x 50m pond + distant zone outside crop radius
        self.zones = [
            {
                'id': 'yanhua_pond',
                'name': '罨画池',
                'points': [[0.0, 0.0], [80.0, 0.0], [80.0, 50.0], [0.0, 50.0]],
            },
            {
                'id': 'far_zone',
                'name': '远端禁区',
                'points': [[200.0, 200.0], [210.0, 200.0], [210.0, 210.0], [200.0, 210.0]],
            },
        ]

    @unittest.skipIf(np is None, 'numpy not installed in host Python (runs on Go2 EDU)')
    def test_keepout_cloud_crops_to_rolling_radius(self) -> None:
        pts = sample_keepout_zones_as_points(
            self.zones, center_xy=(40.0, -2.0), radius_m=15.0, edge_spacing_m=0.20
        )
        self.assertGreater(pts.shape[0], 50)
        dists = np.hypot(pts[:, 0] - 40.0, pts[:, 1] - (-2.0))
        self.assertTrue(np.all(dists <= 15.01))

    def test_geofence_blocks_water_entry_and_allows_retreat(self) -> None:
        # Robot at y=-0.40 facing +Y (straight toward pond edge at y=0.0)
        vx, vy, wz, tag = evaluate_geofence_cmd(
            robot_pose=(40.0, -0.40, math.pi / 2.0),
            vx=0.50,
            vy=0.0,
            wz=0.20,
            keepout_zones=self.zones,
            stop_margin_m=0.45,
            warn_margin_m=0.90,
        )
        self.assertEqual(vx, 0.0)
        self.assertEqual(vy, 0.0)
        self.assertIsNotNone(tag)
        self.assertIn('GEOFENCE_HARD_STOP', str(tag))

        # Same position, backing away (vx=-0.20) -> allowed as safe retreat
        vx2, vy2, _, tag2 = evaluate_geofence_cmd(
            robot_pose=(40.0, -0.40, math.pi / 2.0),
            vx=-0.20,
            vy=0.0,
            wz=0.0,
            keepout_zones=self.zones,
            stop_margin_m=0.45,
            warn_margin_m=0.90,
        )
        self.assertLess(vx2, 0.0)
        self.assertIn('GEOFENCE_RETREAT', str(tag2))

        # Approaching within warn margin (y=-0.75) -> slowdown
        vx3, _, _, tag3 = evaluate_geofence_cmd(
            robot_pose=(40.0, -0.75, math.pi / 2.0),
            vx=0.70,
            vy=0.0,
            wz=0.0,
            keepout_zones=self.zones,
            stop_margin_m=0.45,
            warn_margin_m=0.90,
            lookahead_sec=0.20,
        )
        self.assertAlmostEqual(vx3, 0.25, places=3)
        self.assertIn('GEOFENCE_SLOWDOWN', str(tag3))

        # Inside pond -> full hard stop when not escaping out
        vx4, vy4, wz4, tag4 = evaluate_geofence_cmd(
            robot_pose=(40.0, 5.0, math.pi / 2.0),
            vx=0.40,
            vy=0.0,
            wz=0.30,
            keepout_zones=self.zones,
        )
        self.assertEqual((vx4, vy4, wz4), (0.0, 0.0, 0.0))
        self.assertIn('GEOFENCE_HARD_STOP_INSIDE', str(tag4))


class TestRtkHealthAndConfigs(unittest.TestCase):
    def test_rtk_loc_health_transitions(self) -> None:
        self.assertEqual(compute_rtk_loc_health('RTK_FIXED', 0.0), 'GOOD')
        self.assertEqual(compute_rtk_loc_health('RTK_FLOAT', 5.0, 15.0, 45.0), 'COASTING')
        self.assertEqual(compute_rtk_loc_health('NO_FIX', 25.0, 15.0, 45.0), 'WEAK')
        self.assertEqual(compute_rtk_loc_health('NO_FIX', 60.0, 15.0, 45.0), 'LOST')
        self.assertEqual(compute_rtk_loc_health('NO_FIX', None), 'LOST')

    def test_outdoor_nav2_yaml_valid(self) -> None:
        yaml_path = os.path.join(PKG_ROOT, 'config', 'nav2_foxy_outdoor_rolling_params.yaml')
        with open(yaml_path, 'r', encoding='utf-8') as f:
            raw = f.read()
        self.assertIn('rolling_window: true', raw)
        self.assertIn('topic: /perception/obstacle_cloud', raw)
        self.assertIn('topic: /keepout/cloud', raw)
        if yaml is not None:
            data = yaml.safe_load(raw)
            g_params = data['global_costmap']['global_costmap']['ros__parameters']
            l_params = data['local_costmap']['local_costmap']['ros__parameters']
            self.assertTrue(g_params['rolling_window'])
            self.assertEqual(g_params['width'], 36)
            self.assertFalse(g_params['track_unknown_space'])
            self.assertTrue(l_params['rolling_window'])
            self.assertEqual(l_params['width'], 8)


class TestWebLogSourcesAndCleanup(unittest.TestCase):
    def test_outdoor_nav_log_target_and_tail(self) -> None:
        self.assertEqual(validate_log_target('outdoor_nav'), 'outdoor_nav')
        self.assertEqual(validate_log_target('patrol'), 'patrol')
        with self.assertRaises(ValueError):
            validate_log_target('../secret')

        with tempfile.TemporaryDirectory() as tmp:
            logs_dir = os.path.join(tmp, 'logs')
            os.makedirs(logs_dir, exist_ok=True)
            log_file = os.path.join(logs_dir, 'outdoor_nav_20261229_195500.log')
            with open(log_file, 'w', encoding='utf-8') as f:
                f.write('[INFO] ground_segmentation_filter ready\n')
                f.write('[WARN] Safety filter state: GEOFENCE_HARD_STOP (zone=pond)\n')

            res = read_latest_log_tail(tmp, 'outdoor_nav', max_lines=50)
            self.assertTrue(res['ok'])
            self.assertTrue(res['exists'])
            self.assertEqual(res['file'], 'outdoor_nav_20261229_195500.log')
            self.assertEqual(len(res['lines']), 2)
            self.assertIn('GEOFENCE_HARD_STOP', res['lines'][1])

            # Mode file auto-detection
            with open(os.path.join(logs_dir, 'patrol.mode'), 'w', encoding='utf-8') as f:
                f.write('outdoor_nav\n')
            self.assertEqual(detect_active_log_target(tmp, slam_online=True), 'mapping')
            self.assertEqual(detect_active_log_target(tmp, ground_seg_online=True), 'outdoor_nav')
            self.assertEqual(detect_active_log_target(tmp, nav_online=True), 'outdoor_nav')

            os.remove(os.path.join(logs_dir, 'patrol.mode'))
            self.assertEqual(detect_active_log_target(tmp, nav_online=True), 'patrol')
            self.assertEqual(detect_active_log_target(tmp), 'outdoor_nav')

    def test_unused_files_removed_and_frontend_updated(self) -> None:
        ws_root = os.path.abspath(os.path.join(PKG_ROOT, '..', '..'))
        self.assertFalse(os.path.exists(os.path.join(ws_root, 'scripts', '5_start_outdoor_nav.sh')))
        self.assertFalse(
            os.path.exists(os.path.join(PKG_ROOT, 'config', 'navigate_w_replanning_no_backup.xml'))
        )
        html_path = os.path.join(PKG_ROOT, 'web', 'index.html')
        with open(html_path, 'r', encoding='utf-8') as f:
            html = f.read()
        self.assertIn('value="outdoor_nav"', html)
        self.assertIn('data-module="ground_seg"', html)
        self.assertIn('data-module="topo"', html)
        self.assertIn('data-module="safety"', html)
        self.assertIn('recommended_log_target', html)
        self.assertIn('btnTopoStart', html)
        self.assertIn('/api/topo/record_start', html)
        self.assertIn('chkTopo', html)


def _nmea(body: str) -> str:
    cs = 0
    for ch in body:
        cs ^= ord(ch)
    return '$%s*%02X' % (body, cs)


class TestP0P1Um982AndSafetyFixes(unittest.TestCase):
    def test_um982_gga_fixed_vs_float_and_gst_rmc(self) -> None:
        parser = Um982ParserState(heading_offset_deg=0.0)
        self.assertEqual(gga_quality_to_navsat_status(4), 2)  # RTK Fixed -> GBAS
        self.assertEqual(gga_quality_to_navsat_status(5), 1)  # RTK Float -> SBAS (NOT GBAS!)
        self.assertEqual(gga_quality_to_navsat_status(1), 0)  # SPS -> FIX
        self.assertEqual(gga_quality_to_navsat_status(0), -1)

        # Feed GST + RMC + GGA=4 (RTK Fixed)
        gst_ok = _nmea('GPGST,060000.00,0.02,0.015,0.012,0.0,0.014,0.013,0.025')
        rmc_ok = _nmea('GNRMC,060000.00,A,3037.8000,N,10340.2000,E,1.9438,90.0,301226,,,R')
        gga_fixed = _nmea('GNGGA,060000.00,3037.8000,N,10340.2000,E,4,24,0.6,512.3,M,-30.0,M,0.8,0000')
        self.assertTrue(verify_nmea_checksum(gga_fixed))
        self.assertFalse(verify_nmea_checksum(gga_fixed[:-2] + '00'))

        self.assertIsNone(parser.parse_line(gst_ok, now_mono=10.0))
        self.assertIsNone(parser.parse_line(rmc_ok, now_mono=10.0))
        fix4 = parser.parse_line(gga_fixed, now_mono=10.1)
        assert fix4 is not None
        self.assertEqual(fix4['gga_quality'], 4)
        self.assertEqual(fix4['navsat_status'], 2)
        self.assertAlmostEqual(fix4['latitude'], 30.63, places=4)
        self.assertAlmostEqual(fix4['longitude'], 103.67, places=4)
        self.assertLess(fix4['cov_x'], 0.001)
        self.assertAlmostEqual(fix4['speed_mps'], 1.0, places=2)
        self.assertAlmostEqual(fix4['cog_deg'], 90.0, places=1)

        # Feed GGA=5 (RTK Float) even while GST is small -> status=1 and variance clamped >= 0.09
        gga_float = _nmea('GNGGA,060001.00,3037.8000,N,10340.2000,E,5,18,0.9,512.3,M,-30.0,M,1.2,0000')
        fix5 = parser.parse_line(gga_float, now_mono=10.5)
        assert fix5 is not None
        self.assertEqual(fix5['gga_quality'], 5)
        self.assertEqual(fix5['navsat_status'], 1)
        self.assertGreaterEqual(fix5['cov_x'], 0.09)

    def test_um982_dual_antenna_heading_and_enu_conversion(self) -> None:
        # True North 0 deg -> ENU +pi/2; True North 90 deg (East) -> ENU 0.0
        self.assertAlmostEqual(true_north_deg_to_enu_yaw(0.0), math.pi / 2.0, places=5)
        self.assertAlmostEqual(true_north_deg_to_enu_yaw(90.0), 0.0, places=5)
        self.assertAlmostEqual(true_north_deg_to_enu_yaw(180.0), -math.pi / 2.0, places=5)

        parser = Um982ParserState(heading_offset_deg=0.0)
        ths_valid = _nmea('GPTHS,90.0,A')
        res = parser.parse_line(ths_valid, now_mono=20.0)
        assert res is not None
        self.assertEqual(res['type'], 'heading')
        self.assertAlmostEqual(res['heading_enu_rad'], 0.0, places=5)

        # Invalid THS (mode V) must be rejected
        ths_invalid = _nmea('GPTHS,90.0,V')
        self.assertIsNone(parser.parse_line(ths_invalid, now_mono=21.0))

        # UNIHEADINGA: NARROW_INT accepted, NARROW_FLOAT rejected
        uni_ok = '#UNIHEADINGA,COM1,0,60.0,FINE,2300,100.0,0,0,18;SOL_COMPUTED,NARROW_INT,0.45,0.0,0.0,0.0,0.22,0.3,0*00'
        res_u = parser.parse_line(uni_ok, now_mono=22.0)
        assert res_u is not None
        self.assertAlmostEqual(res_u['heading_enu_rad'], math.pi / 2.0, places=5)

        uni_float = '#UNIHEADINGA,COM1,0,60.0,FINE,2300,100.0,0,0,18;SOL_COMPUTED,NARROW_FLOAT,0.45,0.0,0.0,0.0,1.5,0.3,0*00'
        self.assertIsNone(parser.parse_line(uni_float, now_mono=23.0))

    def test_datum_sanity_guard_and_ekf_yaml_fixes(self) -> None:
        # Placeholder Shanghai datum vs Chengdu site must fail datum guard
        ok_bad, dist_bad = check_datum_distance_ok(30.6300, 103.6700, 31.2304, 121.4737, 5000.0)
        self.assertFalse(ok_bad)
        self.assertGreater(dist_bad, 1_500_000.0)
        self.assertEqual(compute_rtk_loc_health('DATUM_MISMATCH', 0.0), 'LOST')

        # Nearby fix (~111m north) passes
        ok_good, dist_good = check_datum_distance_ok(30.6310, 103.6700, 30.6300, 103.6700, 5000.0)
        self.assertTrue(ok_good)
        self.assertLess(dist_good, 200.0)

        # Verify rtk_ekf_foxy.yaml does NOT fuse zero vx/vy/vyaw and uses /odom_with_cov + /rtk/heading_imu
        ekf_path = os.path.join(PKG_ROOT, 'config', 'rtk_ekf_foxy.yaml')
        with open(ekf_path, 'r', encoding='utf-8') as f:
            raw_ekf = f.read()
        self.assertIn('odom0: /odom_with_cov', raw_ekf)
        self.assertIn('imu0: /rtk/heading_imu', raw_ekf)
        # Verify outdoor rolling Nav2 YAML includes scan_clearing (inf_is_valid) & obstacle_range >= 28
        nav_path = os.path.join(PKG_ROOT, 'config', 'nav2_foxy_outdoor_rolling_params.yaml')
        with open(nav_path, 'r', encoding='utf-8') as f:
            raw_nav = f.read()
        self.assertIn('scan_clearing:', raw_nav)
        self.assertIn('inf_is_valid: True', raw_nav)
        self.assertIn('obstacle_range: 28.0', raw_nav)

    def test_geofence_coast_slowdown_and_direct_auto_segmenting(self) -> None:
        pond = [
            {'id': 'pond', 'name': '罨画池', 'points': [[0.0, 0.0], [40.0, 0.0], [40.0, 30.0], [0.0, 30.0]]}
        ]
        # At 1.8m from pond: clear under GOOD loc, slowed down under COASTING loc
        vx_g, _, _, tag_g = evaluate_geofence_cmd(
            robot_pose=(20.0, -1.8, math.pi / 2.0),
            vx=0.70, vy=0.0, wz=0.0, keepout_zones=pond, loc_health='GOOD', coast_margin_m=2.5,
        )
        self.assertAlmostEqual(vx_g, 0.70, places=3)
        self.assertIsNone(tag_g)

        vx_c, _, _, tag_c = evaluate_geofence_cmd(
            robot_pose=(20.0, -1.8, math.pi / 2.0),
            vx=0.70, vy=0.0, wz=0.0, keepout_zones=pond, loc_health='COASTING', coast_margin_m=2.5,
        )
        self.assertAlmostEqual(vx_c, 0.25, places=3)
        self.assertIn('GEOFENCE_COAST_SLOWDOWN', str(tag_c))

        # Direct long goal in open space -> auto-segmented into <= 14m legs
        legs, reason = build_direct_segmented_legs(
            start_xy=(0.0, -10.0), target_xy=(45.0, -10.0), target_yaw=0.0,
            label='far_pt', max_leg_length_m=14.0, keepout_zones=pond, keepout_margin_m=0.50,
        )
        self.assertEqual(reason, 'OK')
        assert legs is not None
        self.assertEqual(len(legs), 4)
        self.assertTrue(all(leg['dist_m'] <= 14.0 for leg in legs))

        # Direct long goal cutting across giant 40m pond -> still rejected (too large detour)
        legs_bad, reason_bad = build_direct_segmented_legs(
            start_xy=(20.0, -5.0), target_xy=(20.0, 35.0), target_yaw=0.0,
            label='across_pond', max_leg_length_m=14.0, keepout_zones=pond, keepout_margin_m=0.50,
        )
        self.assertIsNone(legs_bad)
        self.assertEqual(reason_bad, 'PATH_CROSSES_KEEPOUT')

        # Direct long goal (P4 -> P1, 18m) blocked only by a small keepout triangle -> auto-bypasses cleanly!
        small_triangle = [
            {'id': 'z1', 'name': '禁行区1', 'points': [[-15.5, 5.2], [-13.5, 5.2], [-14.5, 3.6]]}
        ]
        bypass_legs, bypass_reason = build_direct_segmented_legs(
            start_xy=(-23.20, 3.44), target_xy=(-5.38, 5.64), target_yaw=-1.53,
            label='P1', max_leg_length_m=14.0, keepout_zones=small_triangle, keepout_margin_m=0.50,
        )
        self.assertEqual(bypass_reason, 'OK')
        assert bypass_legs is not None
        self.assertGreaterEqual(len(bypass_legs), 2)
        self.assertTrue(all(leg['dist_m'] <= 14.0 for leg in bypass_legs))
        self.assertEqual(bypass_legs[0]['terrain'], 'direct_bypass')
        # Verify every bypass segment stays outside the keepout triangle + margin
        from go2_patrol_custom.topo_graph import segment_violates_keepout
        prev_xy = (-23.20, 3.44)
        for leg in bypass_legs:
            self.assertFalse(
                segment_violates_keepout(
                    prev_xy[0], prev_xy[1], leg['x'], leg['y'], small_triangle, margin_m=0.50
                )
            )
            prev_xy = (leg['x'], leg['y'])

        # Direct split point near a recorded topo node (<= 4.0m) -> automatically snaps onto that topo node!
        partial_topo = TopoGraph(
            nodes=[{'id': 'R006', 'name': 'R006', 'x': -4.2, 'y': -6.2}],
            edges=[],
        )
        snapped_legs, snap_reason = build_direct_segmented_legs(
            start_xy=(-5.38, 5.64), target_xy=(-5.15, -18.52), target_yaw=3.14,
            label='P2', max_leg_length_m=14.0, keepout_zones=[], keepout_margin_m=0.50,
            topo_graph=partial_topo, topo_snap_radius_m=4.0,
        )
        self.assertEqual(snap_reason, 'OK')
        assert snapped_legs is not None
        self.assertEqual(len(snapped_legs), 2)
        self.assertEqual(snapped_legs[0]['node_id'], 'R006')
        self.assertAlmostEqual(snapped_legs[0]['x'], -4.2, places=3)
        self.assertAlmostEqual(snapped_legs[0]['y'], -6.2, places=3)
        self.assertEqual(snapped_legs[0]['terrain'], 'direct_topo_snap')

        # Goal-level topo routing: north_gate across pond when a recorded road loops cleanly around the pond
        road_topo = TopoGraph(
            nodes=[
                {'id': 'R001', 'name': 'R001', 'x': 20.0, 'y': -4.0},
                {'id': 'R002', 'name': 'R002', 'x': -3.0, 'y': -4.0},
                {'id': 'R003', 'name': 'R003', 'x': -3.0, 'y': 34.0},
                {'id': 'R004', 'name': 'R004', 'x': 20.0, 'y': 34.0},
            ],
            edges=[
                {'from': 'R001', 'to': 'R002', 'bidirectional': True},
                {'from': 'R002', 'to': 'R003', 'bidirectional': True},
                {'from': 'R003', 'to': 'R004', 'bidirectional': True},
            ],
        )
        topo_legs, topo_reason = build_direct_segmented_legs(
            start_xy=(20.0, -5.0), target_xy=(20.0, 35.0), target_yaw=0.0,
            label='north_gate', max_leg_length_m=14.0, keepout_zones=pond, keepout_margin_m=0.50,
            topo_graph=road_topo, topo_goal_snap_dist_m=6.0,
        )
        self.assertEqual(topo_reason, 'OK')
        assert topo_legs is not None
        self.assertEqual(topo_legs[0]['terrain'], 'topo_snapped')
        self.assertTrue(any(leg['node_id'] == 'R002' for leg in topo_legs))
        self.assertTrue(any(leg['node_id'] == 'R003' for leg in topo_legs))

        # Verify quantized distance formatting (0.2m buckets) in geofence status
        _, _, _, tag_q = evaluate_geofence_cmd(
            robot_pose=(20.0, -0.73, math.pi / 2.0),
            vx=0.70, vy=0.0, wz=0.0, keepout_zones=pond, lookahead_sec=0.20,
        )
        self.assertIn('dist=0.8m', str(tag_q))

        # Verify 3_start_patrol.sh supports scene:=<name> isolated data directory
        patrol_sh = os.path.join(os.path.dirname(os.path.dirname(PKG_ROOT)), 'scripts', '3_start_patrol.sh')
        with open(patrol_sh, 'r', encoding='utf-8') as f:
            sh_src = f.read()
        self.assertIn('scene:=*)', sh_src)
        self.assertIn('${GO2_WS_ROOT}/data/${SCENE_NAME}', sh_src)

        # Patrol P1 -> P2 (24.16m) exceeds 18m rolling-window half-width -> splits into 2 <=14m sub-legs
        p1_to_p2, p1_p2_reason = build_direct_segmented_legs(
            start_xy=(-5.38, 5.64), target_xy=(-5.15, -18.52), target_yaw=3.14,
            label='P2', max_leg_length_m=14.0, keepout_zones=[], keepout_margin_m=0.50,
        )
        self.assertEqual(p1_p2_reason, 'OK')
        assert p1_to_p2 is not None
        self.assertEqual(len(p1_to_p2), 2)
        self.assertTrue(all(leg['dist_m'] <= 14.0 for leg in p1_to_p2))
        self.assertTrue(p1_to_p2[0]['is_transit'])
        self.assertFalse(p1_to_p2[-1]['is_transit'])

        # Verify nav_task_executor wires outdoor auto-segmentation, smooth preemption,
        # cancel-all E-STOP, and no blind diagonal skipping into _handle_patrol_leg_failure
        exec_path = os.path.join(PKG_ROOT, 'go2_patrol_custom', 'nav_task_executor.py')
        with open(exec_path, 'r', encoding='utf-8') as f:
            exec_src = f.read()
        self.assertIn('Auto-segmented outdoor patrol leg', exec_src)
        self.assertIn('routed via topo graph', exec_src)
        self.assertIn('smooth_preempt=True', exec_src)
        self.assertIn('_cancel_all_nav2_goals', exec_src)
        self.assertIn('disallow_blind_skip', exec_src)

        # Verify cmd_vel_safety_filter latches ESTOP_LATCHED directly on /nav/task_cmd stop
        sf_path = os.path.join(PKG_ROOT, 'go2_patrol_custom', 'cmd_vel_safety_filter.py')
        with open(sf_path, 'r', encoding='utf-8') as f:
            sf_src = f.read()
        self.assertIn('ESTOP_LATCHED', sf_src)
        self.assertIn('estop_latched', sf_src)

    @unittest.skipIf(np is None, 'numpy not installed in host Python (runs on Go2 EDU)')
    def test_world_points_to_body_transform(self) -> None:
        pts_map = np.array([[105.0, 200.0, 0.4]], dtype=np.float32)
        # Robot at (100, 200) facing +Y (yaw = +pi/2) -> point 5m East is at (0, -5) in base_link
        pts_body = world_points_to_body(pts_map, 100.0, 200.0, math.pi / 2.0)
        np.testing.assert_allclose(pts_body[0], [0.0, -5.0, 0.4], atol=1e-4)


if __name__ == '__main__':
    unittest.main()
