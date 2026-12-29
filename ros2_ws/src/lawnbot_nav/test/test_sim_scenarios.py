"""Escenarios de simulacion (lawnbot_nav/sim_scenarios.py): cercos validos, arranque adentro y conversion a lat/lon."""
import json
import os
import unittest

import yaml

from lawnbot_nav.geofence_logic import lat_lon_to_local_xy, signed_distance, validate_polygon
from lawnbot_nav.sim_scenarios import DATUM_LAT, DATUM_LNG, SCENARIOS, fence_json, parse_fence

CFG = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config')


class SimScenariosTests(unittest.TestCase):
    def test_cercos_validos_y_arranque_adentro(self):
        for name, sc in SCENARIOS.items():
            with self.subTest(name):
                self.assertIsNone(validate_polygon(sc['fence'])[1])
                self.assertGreater(signed_distance(sc['start'][:2], sc['fence']), 0.3)
                self.assertTrue(os.path.exists(os.path.join(CFG, sc['world'])))
                self.assertIn(sc['mode'], ('auto_parallel', 'auto_random', 'auto_perimeter'))

    def test_cerco_en_lat_lon_vuelve_a_los_mismos_metros(self):
        fence = SCENARIOS['parallel']['fence']
        pts = json.loads(fence_json(fence))['points']
        back = [lat_lon_to_local_xy(p['lat'], p['lng'], DATUM_LAT, DATUM_LNG) for p in pts]
        for (x, y), (bx, by) in zip(fence, back):
            self.assertAlmostEqual(x, bx, places=4)
            self.assertAlmostEqual(y, by, places=4)

    def test_parse_fence(self):
        self.assertEqual(parse_fence('0,0, 4,0, 4,3, 0,3'), [(0, 0), (4, 0), (4, 3), (0, 3)])
        with self.assertRaises(ValueError):
            parse_fence('0,0,1,1,2')

    def test_mundos_con_el_robot_lejos_de_las_paredes(self):
        from lawnbot_nav.sim_world import SimWorld
        for name, sc in SCENARIOS.items():
            with self.subTest(name):
                p = yaml.safe_load(open(os.path.join(CFG, sc['world'])))['fake_robot']['ros__parameters']
                w, o = p['walls'], p['obstacles']
                world = SimWorld([((w[i], w[i + 1]), (w[i + 2], w[i + 3])) for i in range(0, len(w), 4)],
                                 [(o[i], o[i + 1], o[i + 2]) for i in range(0, len(o), 3)])
                self.assertGreater(world.distance(sc['start'][:2]), 0.5)


class SimDemoLaunchTests(unittest.TestCase):
    def test_lanza_los_nodos_que_usa_la_simulacion_sin_ros(self):
        # nav.launch.py no trae el seguidor: sin el, los escenarios parallel* generan la ruta y el robot no se mueve
        text = open(os.path.join(CFG, '..', 'launch', 'sim_demo.launch.py')).read()
        for exe in ('fake_robot', 'waypoint_follower', 'sim_app', 'static_transform_publisher'):
            self.assertIn(f"executable='{exe}'", text)
        self.assertIn('waypoint_follower_map.yaml', text)


if __name__ == '__main__':
    unittest.main()
