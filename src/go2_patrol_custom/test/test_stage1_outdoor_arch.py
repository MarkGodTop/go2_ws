#!/usr/bin/env python3
"""Offline pure-Python unit tests for Stage 1 outdoor rolling-window architecture."""

import math
import os
import sys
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
from go2_patrol_custom.geometry_utils import sample_keepout_zones_as_points
from go2_patrol_custom.rtk_fix_gate import compute_rtk_loc_health
from go2_patrol_custom.topo_graph import TopoGraph
from go2_patrol_custom.topo_route_manager import TeachRecorderHelper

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


if __name__ == '__main__':
    unittest.main()
