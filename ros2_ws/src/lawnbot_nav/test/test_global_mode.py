"""Modo global GPS / PRUEBA (global_mode.py): rectangulo local, cambio de modo con stop, tope de velocidad y algoritmos
dentro del rectangulo."""
import math
import os
import unittest

import yaml

from lawnbot_nav.coverage_logic import CoverageParams, generate_coverage
from lawnbot_nav.geofence_logic import signed_distance
from lawnbot_nav.global_mode import (FENCE_FRAME, GPS, POSE_TOPIC, TEST, GlobalModeArbiter, fence_frame,
                                     mode_of_frame, parse_global_mode, make_test_area)
from lawnbot_nav.random_walk_logic import RandomWalkParams
from lawnbot_nav.safety_logic import speed_cap_for_test_mode
from lawnbot_nav.sim_world import SimWorld

CFG = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config')


def cfg(name, node):
    return yaml.safe_load(open(os.path.join(CFG, name)))[node]['ros__parameters']


class ParseTests(unittest.TestCase):
    def test_modos(self):
        self.assertEqual(parse_global_mode('gps'), GPS)
        self.assertEqual(parse_global_mode(' TEST '), TEST)
        self.assertEqual(parse_global_mode('prueba'), TEST)
        for bad in ('', 'auto', None, 3):
            self.assertIsNone(parse_global_mode(bad))

    def test_frames(self):
        self.assertEqual((FENCE_FRAME[GPS], FENCE_FRAME[TEST]), ('map', 'odom'))
        self.assertEqual((POSE_TOPIC['map'], POSE_TOPIC['odom']), ('odometry/global', 'odometry/local'))
        self.assertEqual(mode_of_frame('odom'), TEST)
        self.assertEqual(mode_of_frame('/odom'), TEST)
        self.assertEqual(mode_of_frame('map'), GPS)
        self.assertEqual(fence_frame('odom'), 'odom')
        self.assertEqual(fence_frame('', 'map'), 'map')
        self.assertEqual(fence_frame('base_link', 'map'), 'map')       # un frame que no es de cerco no cambia nada


class RectangleTests(unittest.TestCase):
    def test_delante_del_robot_con_el_borde_de_atras_a_0_5(self):
        r = make_test_area(0.0, 0.0, 0.0, 4.0, 4.0, 0.5)
        self.assertEqual(r, [(-0.5, -2.0), (3.5, -2.0), (3.5, 2.0), (-0.5, 2.0)])
        self.assertAlmostEqual(signed_distance((0.0, 0.0), r), 0.5)      # arranca adentro, a 0,5 m del borde de atras
        self.assertAlmostEqual(signed_distance((3.4, 0.0), r), 0.1)
        self.assertLess(signed_distance((3.6, 0.0), r), 0.0)

    def test_sigue_la_pose_y_el_rumbo(self):
        x, y, yaw = 2.0, -1.0, math.radians(90)
        r = make_test_area(x, y, yaw, 3.0, 5.0, 0.5)
        self.assertAlmostEqual(signed_distance((x, y), r), 0.5)
        ahead = (x + 4.4 * math.cos(yaw), y + 4.4 * math.sin(yaw))     # 4,4 m adelante: todavia adentro (5 - 0,5)
        self.assertGreater(signed_distance(ahead, r), 0.0)
        side = (x + 1.6 * math.cos(yaw + math.pi / 2), y + 1.6 * math.sin(yaw + math.pi / 2))
        self.assertLess(signed_distance(side, r), 0.0)                   # ancho 3: 1,5 a cada lado
        xs = [p[0] for p in r]
        ys = [p[1] for p in r]
        self.assertAlmostEqual(max(xs) - min(xs), 3.0)
        self.assertAlmostEqual(max(ys) - min(ys), 5.0)

    def test_antihorario_y_tamanos_invalidos(self):
        from lawnbot_nav.coverage_logic import signed_area
        self.assertGreater(signed_area(make_test_area(1.0, 1.0, 2.5, 4.0, 4.0)), 0.0)
        with self.assertRaises(ValueError):
            make_test_area(0, 0, 0, 0.0, 4.0)
        self.assertEqual(make_test_area(0, 0, 0, 2.0, 1.0, back=5.0)[0], (-1.0, -1.0))   # back no pasa del largo

    def test_config(self):
        g = cfg('geofence.yaml', 'geofence_node')
        self.assertEqual((g['test_width'], g['test_length'], g['test_back']), (4.0, 4.0, 0.5))
        self.assertEqual(g['test_pose_topic'], 'odometry/local')
        self.assertEqual(cfg('safety_gate.yaml', 'safety_gate')['test_max_linear'], 0.3)
        self.assertEqual(cfg('coverage.yaml', 'coverage_parallel')['test_margin'], 0.5)
        self.assertEqual(cfg('random_walk.yaml', 'random_walk')['test_edge_distance'], 0.8)
        self.assertIs(cfg('waypoint_follower_map.yaml', 'waypoint_follower')['follow_global_mode'], True)


class ArbiterTests(unittest.TestCase):
    def test_arranca_en_gps(self):
        self.assertEqual(GlobalModeArbiter().mode, GPS)

    def test_cambio_pasa_a_stop_hasta_un_pedido_nuevo(self):
        a = GlobalModeArbiter()
        changed, _ = a.request('test', 'auto_random')
        self.assertTrue(changed)
        self.assertEqual(a.mode, TEST)
        self.assertEqual(a.submode('auto_random', 'auto_random'), 'stop')
        self.assertEqual(a.submode('auto_random', 'auto_random'), 'stop')   # el heartbeat viejo no lo reactiva
        self.assertEqual(a.submode('stop', 'stop'), 'stop')                 # el bridge manda stop: se libera
        self.assertEqual(a.submode('auto_random', 'auto_random'), 'auto_random')   # y el usuario elige de nuevo

    def test_pedido_distinto_libera(self):
        a = GlobalModeArbiter()
        a.request('test', 'manual')
        self.assertEqual(a.submode('manual', 'manual'), 'stop')
        self.assertEqual(a.submode('auto_parallel', 'auto_parallel'), 'auto_parallel')

    def test_sin_heartbeat_sigue_idle(self):
        a = GlobalModeArbiter()
        a.request('test', 'auto_random')
        self.assertEqual(a.submode('auto_random', 'idle'), 'idle')

    def test_invalido_o_igual_no_cambia(self):
        a = GlobalModeArbiter()
        self.assertFalse(a.request('xx', 'manual')[0])
        self.assertFalse(a.request('gps', 'manual')[0])
        self.assertEqual(a.submode('manual', 'manual'), 'manual')
        a.request('test', 'idle')                                            # quieto: nada que frenar
        self.assertEqual(a.submode('manual', 'manual'), 'manual')

    def test_volver_a_gps_tambien_frena(self):
        a = GlobalModeArbiter()
        a.request('test', 'stop')
        a.submode('auto_random', 'auto_random')
        a.request('gps', 'auto_random')
        self.assertEqual(a.mode, GPS)
        self.assertEqual(a.submode('auto_random', 'auto_random'), 'stop')


class SpeedCapTests(unittest.TestCase):
    def test_solo_en_prueba_y_en_automaticos(self):
        for mode in ('auto_parallel', 'auto_random', 'auto_perimeter'):
            self.assertEqual(speed_cap_for_test_mode('test', mode, True, 0.2), 0.2)
            self.assertIsNone(speed_cap_for_test_mode('gps', mode, True, 0.2))
        self.assertIsNone(speed_cap_for_test_mode('test', 'manual', True, 0.2))     # manual: probar la traccion
        self.assertEqual(speed_cap_for_test_mode('test', 'manual', False, 0.2), 0.2)  # modo viejo: falla segura
        self.assertEqual(speed_cap_for_test_mode('test', None, False, 0.2), 0.2)
        self.assertIsNone(speed_cap_for_test_mode('test', 'auto_random', True, 0.0))  # 0 = sin tope


class AlgorithmsInRectangleTests(unittest.TestCase):
    RECT = make_test_area(0.0, 0.0, 0.0, 4.0, 4.0, 0.5)

    def test_paralelo_entra_en_el_rectangulo_con_test_margin(self):
        for arc, overshoot in ((False, 0.0), (True, 0.1775)):
            p = CoverageParams(margin=0.5, turn_extension=0.15, turn_overshoot=overshoot)
            r = generate_coverage(self.RECT, p, (0.0, 0.0))
            self.assertTrue(r.ok, r.error)
            self.assertGreaterEqual(r.n_lines, 10)
            self.assertTrue(all(signed_distance(pt, self.RECT) >= 0.35 - 1e-9 for pt in r.path))
        # con el margen GPS (1 m) el rectangulo quedaria en 2 x 2 m
        self.assertLess(generate_coverage(self.RECT, CoverageParams(margin=1.0), (0, 0)).n_lines,
                        generate_coverage(self.RECT, CoverageParams(margin=0.5), (0, 0)).n_lines)

    def test_paralelo_seguido_en_arco_no_sale(self):
        from test_arc_turn import follow
        p = CoverageParams(margin=0.5, turn_extension=0.15, turn_overshoot=0.1775)
        r = generate_coverage(self.RECT, p, (0.0, 0.0))
        a, b = r.path[0], r.path[1]
        core, _, log = follow(r.path, True, start=(a[0], a[1], math.atan2(b[1] - a[1], b[0] - a[0])), tmax=900.0)
        self.assertEqual(core.state, 'DONE')
        self.assertGreater(min(signed_distance((x, y), self.RECT) for x, y, *_ in log), 0.0)

    def test_aleatorio_rebota_en_el_rectangulo(self):
        from test_random_walk import cells_visited, simulate
        params = RandomWalkParams(edge_distance=0.8, linear=0.2)
        for seed in (1, 2, 3):
            core, robot, log = simulate(SimWorld.room(20.0, 20.0), params, seed, tmax=300.0, start=(10.0, 10.0, 0.0),
                                        fence=make_test_area(10.0, 10.0, 0.0, 4.0, 4.0, 0.5), use_centroid=True)
            self.assertGreater(log['edge_min'], 0.0, seed)                       # nunca sale (safety_gate no frena)
            self.assertIn('edge', log['reasons'])
            self.assertGreaterEqual(len(cells_visited(log['xy'], 0.5)), 20, seed)


if __name__ == '__main__':
    unittest.main()
