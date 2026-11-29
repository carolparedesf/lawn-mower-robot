"""Giro en el lugar comun (turn_limits.py) y su uso en las configs de los tres algoritmos."""
import os
import unittest

import yaml

from lawnbot_nav.turn_limits import MAX_ANGULAR, MIN_TURN, in_place_turn_speed

CFG = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config')


def params(name, node):
    return yaml.safe_load(open(os.path.join(CFG, name)))[node]['ros__parameters']


class InPlaceTurn(unittest.TestCase):
    def test_acota_entre_min_turn_y_max_angular(self):
        self.assertEqual((MIN_TURN, MAX_ANGULAR), (0.9, 1.0))
        self.assertEqual(in_place_turn_speed(0.6), 0.9)        # lo de antes: en el piso no giraba
        self.assertEqual(in_place_turn_speed(0.95), 0.95)
        self.assertEqual(in_place_turn_speed(1.5), 1.0)
        self.assertEqual(in_place_turn_speed(-0.3), 0.9)       # magnitud
        self.assertEqual(in_place_turn_speed(0.5, min_turn=1.2, max_angular=1.0), 1.0)

    def test_las_tres_configs_giran_igual_que_el_seguidor(self):
        rw = params('random_walk.yaml', 'random_walk')
        pe = params('perimeter.yaml', 'perimeter')
        fo = params('waypoint_follower_map.yaml', 'waypoint_follower')
        self.assertEqual((fo['max_angular'], fo['min_turn']), (1.0, 0.9))
        self.assertEqual((rw['max_angular'], rw['min_turn']), (1.0, 0.9))
        self.assertEqual(in_place_turn_speed(rw['turn_speed'], rw['min_turn'], rw['max_angular']), 1.0)
        self.assertEqual((pe['max_angular'], pe['min_turn']), (1.0, 0.9))
        for key in ('contact_turn_speed', 'corner_turn_speed', 'search_turn_speed'):
            w = in_place_turn_speed(pe[key], pe['min_turn'], pe['max_angular'])
            self.assertTrue(0.9 <= w <= 1.0, key)
        # Los arcos avanzando no son giros en el lugar, pero tampoco pasan de max_angular
        for key in ('seek_turn', 'unstick_turn', 'search_arc_turn'):
            self.assertLessEqual(pe[key], pe['max_angular'], key)

    def test_velocidad_lineal(self):
        self.assertEqual(params('random_walk.yaml', 'random_walk')['linear'], 0.2)
        self.assertEqual(params('waypoint_follower_map.yaml', 'waypoint_follower')['max_linear'], 0.2)
        self.assertEqual(params('perimeter.yaml', 'perimeter')['linear'], 0.15)   # bumper a 5 Hz: ver perimeter.yaml


if __name__ == '__main__':
    unittest.main()
