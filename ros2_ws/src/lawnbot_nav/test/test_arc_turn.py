"""Giro en arco (arc_turn) para el pasto: seguidor, random_walk, perimeter y la reserva del margen en coverage_parallel.

En el pasto el robot no gira en el lugar: con arc_turn los giros avanzan a v = max(arc_linear, |w| * b / 2) con la misma w,
asi la rueda interior nunca va hacia atras (b = separacion de las ruedas, 0,355 m).
"""
import math
import os
import unittest

import yaml

from lawnbot_nav.coverage_logic import CoverageParams, generate_coverage
from lawnbot_nav.geofence_logic import signed_distance
from lawnbot_nav.perimeter_logic import CONTACT_TURN, FAILED, PerimeterCore, PerimeterInputs, PerimeterParams
from lawnbot_nav.pure_pursuit import DONE, RUNNING, FollowerParams, Pose, WaypointFollowerCore
from lawnbot_nav.random_walk_logic import TURN, RandomWalkCore, RandomWalkInputs, RandomWalkParams
from lawnbot_nav.sim_robot import SimRobot
from lawnbot_nav.sim_world import SimWorld
from lawnbot_nav.turn_limits import ARC_LINEAR, WHEEL_SEPARATION, arc_turn_linear, turn_command

CFG = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config')
DT = 0.05
HALF = WHEEL_SEPARATION / 2.0


def inner_wheel(v, w):
    return v - abs(w) * HALF


def lines_route(n=6, length=4.0, spacing=0.27, x0=0.0, y0=0.0):
    pts = []
    for i in range(n):
        a, b = (x0, y0 + i * spacing), (x0 + length, y0 + i * spacing)
        pts += [a, b] if i % 2 == 0 else [b, a]
    return pts


def follow(route, arc, start=None, tau=0.15, deadzone=0.0, tmax=400.0, **kw):
    p = FollowerParams(waypoints=route, relative_to_start=False, goal_tolerance=0.30, max_linear=0.2, max_angular=1.0,
                       min_linear=0.05, min_turn=0.9, arc_turn=arc, **kw)
    core = WaypointFollowerCore(p)
    x, y, yaw = start if start else (route[0][0], route[0][1], 0.0)
    robot = SimRobot(x, y, yaw, tau=tau, wheel_deadzone=deadzone)
    core.enable(Pose(robot.x, robot.y, robot.yaw), 0.0)
    t, reached, log = 0.0, {}, []
    while t < tmax and core.state == RUNNING:
        k = core.k
        v, w = core.update(Pose(robot.x, robot.y, robot.yaw), t)
        if core.k != k:
            reached[k] = (robot.x, robot.y)
        log.append((robot.x, robot.y, v, w, core.info.get('phase')))
        robot.step(v, w, DT)
        t += DT
    return core, reached, log


class TurnCommandTests(unittest.TestCase):
    def test_apagado_gira_en_el_lugar(self):
        self.assertEqual(turn_command(0.9, False), (0.0, 0.9))
        self.assertEqual(turn_command(-1.0, False), (0.0, -1.0))

    def test_en_arco_misma_w_y_ninguna_rueda_hacia_atras(self):
        for w in (0.9, -0.9, 1.0, -1.0, 1.4, 0.3):
            v, w2 = turn_command(w, True)
            self.assertEqual(w2, w)
            self.assertGreaterEqual(v, ARC_LINEAR)
            self.assertGreaterEqual(inner_wheel(v, w) + 1e-12, 0.0, w)

    def test_valores(self):
        self.assertEqual(ARC_LINEAR, 0.09)
        self.assertAlmostEqual(arc_turn_linear(0.9), 0.9 * 0.1775)               # 0,16 m/s: la rueda interior en 0
        self.assertAlmostEqual(arc_turn_linear(1.0), 0.1775)
        self.assertEqual(arc_turn_linear(0.3), 0.09)                              # giro suave: manda el piso
        self.assertEqual(arc_turn_linear(1.0, 0.25), 0.25)                        # piso mas alto que lo necesario
        self.assertEqual(turn_command(0.0, True), (0.0, 0.0))                     # sin giro no avanza

    def test_las_configs_lo_traen_apagado(self):
        for f, node in (('waypoint_follower_map.yaml', 'waypoint_follower'), ('waypoint_follower.yaml', 'waypoint_follower'),
                        ('random_walk.yaml', 'random_walk'), ('perimeter.yaml', 'perimeter')):
            cfg = yaml.safe_load(open(os.path.join(CFG, f)))[node]['ros__parameters']
            self.assertIs(cfg['arc_turn'], False, f)
            self.assertTrue(0.08 <= cfg['arc_linear'] <= 0.10, f)
        cov = yaml.safe_load(open(os.path.join(CFG, 'coverage.yaml')))['coverage_parallel']['ros__parameters']
        self.assertIs(cov['arc_turn'], False)


class FollowerArcTests(unittest.TestCase):
    def test_por_defecto_gira_en_el_lugar(self):
        _, _, log = follow([(0.0, 0.0), (0.0, 2.0)], arc=False)
        rot = [(v, w) for x, y, v, w, ph in log if ph == 'rotate']
        self.assertTrue(rot)
        self.assertTrue(all(v == 0.0 for v, w in rot))

    def test_con_arc_turn_los_giros_avanzan_y_ninguna_rueda_va_hacia_atras(self):
        core, _, log = follow([(0.0, 0.0), (0.0, 2.0), (-2.0, 2.0)], arc=True)
        self.assertEqual(core.state, DONE)
        rot = [(v, w) for x, y, v, w, ph in log if ph == 'rotate']
        self.assertTrue(rot)
        for v, w in rot:
            self.assertGreaterEqual(v, ARC_LINEAR)
            self.assertGreaterEqual(abs(w), 0.9)                                  # la misma w que en el lugar
        for x, y, v, w, ph in log:
            self.assertGreaterEqual(inner_wheel(v, w), -1e-9, ph)                # en ninguna fase

    def test_paralelo_no_se_saltea_ninguna_vuelta_entre_lineas(self):
        route = lines_route(n=6)
        for arc in (False, True):
            core, reached, log = follow(route, arc)
            self.assertEqual(core.state, DONE, arc)
            for k in range(2, len(route), 4):                                     # (4, y+0,27) y (0, y+0,27): las vueltas
                x, y = reached[k]
                line_y = route[k][1]
                prev_y = route[k - 1][1]
                self.assertGreater(y - prev_y, 0.27 * 0.5 - 0.02, (arc, k))       # recorrio la vuelta (pass_fraction)
                self.assertLess(abs(x - route[k][0]), 0.35, (arc, k))             # en el extremo, no a mitad de la linea
                self.assertLess(abs(y - line_y), 0.30, (arc, k))
            # y vuelve a quedar sobre cada linea en su tramo central
            err = max(abs(y - round(y / 0.27) * 0.27) for x, y, v, w, ph in log if 1.0 < x < 3.0)
            self.assertLess(err, 0.05, arc)

    def test_paralelo_con_zona_muerta_y_lazo_lento(self):
        core, _, _ = follow(lines_route(n=4), True, tau=0.3, deadzone=0.04)
        self.assertEqual(core.state, DONE)

    def test_el_arco_no_avanza_mas_alla_del_extremo_que_media_separacion(self):
        route = lines_route(n=6)
        _, _, log = follow(route, True)
        self.assertLess(max(x for x, *_ in log), 4.0 + HALF)
        self.assertGreater(min(x for x, *_ in log), 0.0 - HALF)

    def test_reintento_de_giro_tambien_en_arco(self):
        p = FollowerParams(waypoints=[(0.0, 0.0), (0.0, 2.0)], relative_to_start=False, arc_turn=True,
                           max_angular=1.0, min_turn=0.9, progress_timeout=1.0)
        core = WaypointFollowerCore(p)
        core.enable(Pose(0.0, 0.0, 0.0), 0.0)
        t, kinds = 0.0, []
        while t < 3.0:                                                            # el robot no se mueve (trabado)
            v, w = core.update(Pose(0.0, 0.0, 0.0), t)
            kinds.append((core.info.get('phase'), v, w))
            t += DT
        rec = [(v, w) for ph, v, w in kinds if ph == 'recover_turn']
        self.assertTrue(rec)
        self.assertTrue(all(v > 0.0 and inner_wheel(v, w) >= -1e-9 for v, w in rec))


class CoverageArcFenceTests(unittest.TestCase):
    FENCE = [(0.0, 0.0), (8.0, 0.0), (8.0, 5.0), (0.0, 5.0)]

    def test_el_margen_reserva_el_avance_del_giro(self):
        self.assertEqual(generate_coverage(self.FENCE, CoverageParams(margin=1.0, turn_extension=0.15,
                                                                   turn_overshoot=HALF)).error, '')
        r = generate_coverage(self.FENCE, CoverageParams(margin=0.3, turn_extension=0.15, turn_overshoot=HALF))
        self.assertFalse(r.ok)
        self.assertIn('arco', r.error)
        self.assertTrue(generate_coverage(self.FENCE, CoverageParams(margin=0.3, turn_extension=0.15)).ok)   # sin arco

    def test_con_arco_el_robot_nunca_sale_del_cerco_y_el_gate_no_frena(self):
        # Todo el recorrido con giro en arco: la distancia al borde nunca baja de 0 (safety_gate solo frena afuera)
        params = CoverageParams(margin=1.0, turn_extension=0.15, turn_overshoot=HALF)
        plan = generate_coverage(self.FENCE, params)
        self.assertTrue(plan.ok, plan.error)
        start = plan.path[0]
        core, _, log = follow(plan.path, True, start=(start[0], start[1], math.atan2(plan.path[1][1] - start[1],
                                                                                    plan.path[1][0] - start[0])),
                              tmax=2000.0)
        self.assertEqual(core.state, DONE)
        edge_min = min(signed_distance((x, y), self.FENCE) for x, y, *_ in log)
        self.assertGreater(edge_min, params.margin - params.turn_extension - HALF - 0.05)
        self.assertGreater(edge_min, 0.5)

    def test_cerco_chico_con_margen_justo(self):
        # margen minimo admitido con arco: turn_extension + b/2; aun asi no sale
        fence = [(0.0, 0.0), (4.0, 0.0), (4.0, 4.0), (0.0, 4.0)]
        params = CoverageParams(margin=0.15 + HALF, turn_extension=0.15, turn_overshoot=HALF)
        plan = generate_coverage(fence, params)
        self.assertTrue(plan.ok, plan.error)
        s = plan.path[0]
        core, _, log = follow(plan.path, True, start=(s[0], s[1], math.atan2(plan.path[1][1] - s[1], plan.path[1][0] - s[0])),
                              tmax=2000.0)
        self.assertEqual(core.state, DONE)
        self.assertGreater(min(signed_distance((x, y), fence) for x, y, *_ in log), 0.0)


class RandomWalkArcTests(unittest.TestCase):
    def inputs(self, **kw):
        base = dict(sonar_min=1.5, sensors_ok=True, edge_distance=3.0, geofence_ok=True)
        base.update(kw)
        return RandomWalkInputs(**base)

    def test_giro_tras_obstaculo_en_arco(self):
        for arc in (False, True):
            core = RandomWalkCore(RandomWalkParams(arc_turn=arc), seed=1)
            core.update(self.inputs(), 0.0)
            core.update(self.inputs(sonar_min=0.3), 0.1)                             # obstaculo: retrocede
            t, out = 0.1, []
            while t < 10.0:
                t += DT
                v, w = core.update(self.inputs(), t)
                if core.state == TURN:
                    out.append((v, w))
            self.assertTrue(out)
            for v, w in out:
                self.assertGreaterEqual(abs(w), 0.9)
                if arc:
                    self.assertGreater(v, 0.0)
                    self.assertGreaterEqual(inner_wheel(v, w), -1e-9)
                else:
                    self.assertEqual(v, 0.0)

    def test_el_angulo_girado_no_cambia(self):
        a = RandomWalkCore(RandomWalkParams(arc_turn=False), seed=4)
        b = RandomWalkCore(RandomWalkParams(arc_turn=True), seed=4)
        for core in (a, b):
            core.update(self.inputs(), 0.0)
            core.update(self.inputs(front_bumper=True), 0.1)
        self.assertEqual(a.until, b.until)

    def test_recorre_un_cerco_sin_salir(self):
        from test_random_walk import simulate
        fence = [(2.0, 2.0), (8.0, 2.0), (8.0, 6.0), (2.0, 6.0)]
        core, robot, log = simulate(SimWorld.room(10.0, 8.0), RandomWalkParams(edge_distance=0.6, obstacle_distance=0.3,
                                                                               arc_turn=True),
                                    seed=3, tmax=400.0, start=(5.0, 4.0, 0.0), fence=fence, use_centroid=True)
        self.assertIn('edge', log['reasons'])
        self.assertGreater(log['edge_min'], 0.0)
        for v, w in zip(log['v'], log['w']):
            if v >= 0.0:
                self.assertGreaterEqual(inner_wheel(v, w), -1e-9)


class PerimeterArcTests(unittest.TestCase):
    def test_giro_tras_contacto_en_arco(self):
        for arc in (False, True):
            core = PerimeterCore(PerimeterParams(arc_turn=arc), seed=1)
            inp = lambda **kw: PerimeterInputs(sensors_ok=True, center_range=1.5, **kw)   # noqa: E731
            core.update(inp(), 0.0)
            core.update(inp(side_bumper=True), 0.1)                                 # contacto: retrocede
            t, out = 0.1, []
            while t < 5.0:
                t += DT
                v, w = core.update(inp(), t)
                if core.state == CONTACT_TURN:
                    out.append((v, w))
            self.assertTrue(out)
            for v, w in out:
                self.assertGreaterEqual(abs(w), 0.9)
                self.assertEqual(v > 0.0, arc)
                self.assertGreaterEqual(inner_wheel(v, w), -1e-9 if arc else -1.0)

    def test_recorre_el_cuarto_en_arco_sin_rozar_mas_que_en_el_lugar(self):
        from test_perimeter import reached, simulate
        for side, start, north in (('right', (2.0, 0.7, 0.0), True), ('left', (2.0, 7.3, 0.0), False)):
            base = simulate(SimWorld.room(10.0, 8.0), PerimeterParams(side=side), start=start, tmax=600.0)[2]
            core, robot, log = simulate(SimWorld.room(10.0, 8.0), PerimeterParams(side=side, arc_turn=True),
                                        start=start, tmax=600.0)
            self.assertNotEqual(core.state, FAILED, core.fail_reason)
            self.assertTrue(reached(log['xy'], e=9.0, w=1.0, **({'n': 7.0} if north else {'s': 1.0})), side)
            self.assertLessEqual(log['collisions'], base['collisions'], side)       # 2-8 contra 85-152 en el lugar
            self.assertEqual(sum(log['unprotected'].values()), 0, side)
            for v, w in zip(log['v'], log['w']):
                if v >= 0.0 and abs(w) >= 0.9:                                      # los giros: en arco, nunca en el lugar
                    self.assertGreater(v, 0.0)

    def test_retroceso_minimo_tras_contacto_en_arco(self):
        for arc, expected in ((False, 0.10), (True, 0.20)):
            core = PerimeterCore(PerimeterParams(arc_turn=arc), seed=1)
            inp = lambda **kw: PerimeterInputs(sensors_ok=True, center_range=1.5, **kw)   # noqa: E731
            core.update(inp(), 0.0)
            core.update(inp(side_bumper=True), 0.0)
            t, back = 0.0, 0.0
            while t < 5.0:
                t += DT
                v, w = core.update(inp(), t)
                if v < 0.0:
                    back += -v * DT
            self.assertAlmostEqual(back, expected, delta=0.011, msg=arc)


if __name__ == '__main__':
    unittest.main()
