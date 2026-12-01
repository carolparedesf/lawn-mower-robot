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
        self.assertEqual((MIN_TURN, MAX_ANGULAR), (1.4, 1.5))  # en el pasto a 1,0 no giraba; 1,5 = joystick en manual
        self.assertEqual(in_place_turn_speed(0.6), 1.4)        # en el piso no giraba
        self.assertEqual(in_place_turn_speed(1.0), 1.4)        # en el pasto tampoco
        self.assertEqual(in_place_turn_speed(1.45), 1.45)
        self.assertEqual(in_place_turn_speed(2.0), 1.5)
        self.assertEqual(in_place_turn_speed(-0.3), 1.4)       # magnitud
        self.assertEqual(in_place_turn_speed(0.5, min_turn=1.2, max_angular=1.0), 1.0)

    def test_las_tres_configs_giran_igual_que_el_seguidor(self):
        rw = params('random_walk.yaml', 'random_walk')
        pe = params('perimeter.yaml', 'perimeter')
        fo = params('waypoint_follower_map.yaml', 'waypoint_follower')
        self.assertEqual((fo['max_angular'], fo['min_turn']), (1.5, 1.4))
        self.assertEqual((rw['max_angular'], rw['min_turn']), (1.5, 1.4))
        self.assertEqual(in_place_turn_speed(rw['turn_speed'], rw['min_turn'], rw['max_angular']), 1.5)
        self.assertEqual((pe['max_angular'], pe['min_turn']), (1.5, 1.4))
        for key in ('contact_turn_speed', 'corner_turn_speed', 'search_turn_speed'):
            w = in_place_turn_speed(pe[key], pe['min_turn'], pe['max_angular'])
            self.assertTrue(1.4 <= w <= 1.5, key)
        gate = params('safety_gate.yaml', 'safety_gate')
        self.assertLessEqual(fo['max_angular'], gate['max_angular'])     # el gate no recorta el giro normal
        # Los arcos avanzando no son giros en el lugar, pero tampoco pasan de max_angular
        for key in ('seek_turn', 'unstick_turn', 'search_arc_turn'):
            self.assertLessEqual(pe[key], pe['max_angular'], key)

    def test_velocidad_lineal(self):
        self.assertEqual(params('random_walk.yaml', 'random_walk')['linear'], 0.2)
        self.assertEqual(params('waypoint_follower_map.yaml', 'waypoint_follower')['max_linear'], 0.2)
        self.assertEqual(params('perimeter.yaml', 'perimeter')['linear'], 0.15)   # bumper a 5 Hz: ver perimeter.yaml


if __name__ == '__main__':
    unittest.main()


class YamlTurnSimulation(unittest.TestCase):
    """Los algoritmos con los giros REALES del yaml (1,4-1,5 rad/s) siguen funcionando en la simulacion."""

    def test_perimetral_da_la_vuelta(self):
        import test_perimeter as tp
        from lawnbot_nav.perimeter_logic import FAILED, PerimeterParams
        from lawnbot_nav.sim_world import SimWorld
        pe = params('perimeter.yaml', 'perimeter')
        keys = ('max_angular', 'min_turn', 'contact_turn_speed', 'corner_turn_speed', 'search_turn_speed',
                'arc_contact_back_distance')
        for arc in (False, True):
            for side, start, north in (('right', (2.0, 0.7, 0.0), True), ('left', (2.0, 7.3, 0.0), False)):
                p = PerimeterParams(side=side, arc_turn=arc, **{k: pe[k] for k in keys})
                core, _, log = tp.simulate(SimWorld.room(10.0, 8.0), p, start=start, tmax=600.0)
                self.assertNotEqual(core.state, FAILED, (arc, side, core.fail_reason))
                self.assertTrue(tp.reached(log['xy'], e=9.0, w=1.0, **({'n': 7.0} if north else {'s': 1.0})), (arc, side))
                self.assertEqual(sum(log['unprotected'].values()), 0)
                self.assertLess(log['collisions'], 250, (arc, side))

    def test_aleatorio_explora_sin_chocar(self):
        import test_random_walk as tr
        from lawnbot_nav.random_walk_logic import RandomWalkParams
        rw = params('random_walk.yaml', 'random_walk')
        fence = [(0.5, 0.5), (9.5, 0.5), (9.5, 7.5), (0.5, 7.5)]
        for seed in range(1, 6):
            p = RandomWalkParams(edge_distance=1.0, turn_speed=rw['turn_speed'], max_angular=rw['max_angular'],
                                 min_turn=rw['min_turn'])
            _, _, log = tr.simulate(tr.room_with_obstacles(), p, seed, tmax=300.0, start=(3.0, 2.0, 0.0), fence=fence,
                                    use_centroid=True)
            self.assertEqual(log['collisions'], 0, seed)
            self.assertGreater(log['edge_min'], 0.0, seed)
            self.assertGreaterEqual(len(tr.cells_visited(log['xy'])), 20, seed)
            self.assertLessEqual(max(abs(w) for w in log['w']), 1.5 + 1e-9)
