"""Lidar del costado (TF-Mini): perimetro a distancia fija, rodeo de obstaculos (bypass_logic) y el seguidor. Sin ROS."""
import math
import unittest

from lawnbot_nav.bypass_logic import FAILED, IDLE, BypassCore, BypassInputs, BypassParams, project
from lawnbot_nav.perimeter_logic import FAILED as P_FAILED, PerimeterCore, PerimeterInputs, PerimeterParams
from lawnbot_nav.pure_pursuit import DONE, ERROR, RUNNING, FollowerParams, Pose, WaypointFollowerCore
from lawnbot_nav.robot_geometry import LIDAR_INSET
from lawnbot_nav.sim_robot import SimRobot
from lawnbot_nav.sim_world import SimWorld

DT = 0.05
SENSOR_DT = 0.2          # sonares, bumpers y lidar a 5 Hz, como en el robot


class SimLidarTests(unittest.TestCase):
    def test_haz_a_la_derecha_y_sin_retorno_none(self):
        world = SimWorld.room(10.0, 8.0)
        r = world.lidar_range((5.0, 1.0, 0.0))                 # mirando al este: la pared sur esta a la derecha
        self.assertAlmostEqual(r, 1.0 - 0.19668, places=3)
        self.assertIsNone(SimWorld().lidar_range((0.0, 0.0, 0.0)))
        self.assertAlmostEqual(LIDAR_INSET, 0.016, places=3)


def run_perimeter(world, start, tmax=300.0, **kw):
    core = PerimeterCore(PerimeterParams(use_lidar=True, **kw), 1)
    robot = SimRobot(*start, tau=0.1)
    t, next_s, stamp = 0.0, 0.0, None
    ranges, bumpers, lidar = {}, {}, None
    log = {'xy': [], 'contacts': 0, 'gaps': [], 'collisions': 0}
    while t < tmax and core.state != P_FAILED:
        if t >= next_s:
            pose = (robot.x, robot.y, robot.yaw)
            ranges = world.sonars(pose, {'left': 30.0, 'center': 0.0, 'right': -30.0})
            bumpers = world.bumpers(pose)
            lidar, stamp = world.lidar_range(pose), t
            log['contacts'] += any(bumpers.values())
            next_s += SENSOR_DT
        inp = PerimeterInputs(sensors_ok=True, center_range=ranges['center'], side_bumper=bumpers['bumper/B4_right'],
                              front_bumper=bumpers['bumper/B1_front_left'] or bumpers['bumper/B2_front_right'],
                              back_bumper=bumpers['bumper/B5_back'], lidar_range=lidar,
                              lidar_stamp=stamp if lidar is not None else None, pose=(robot.x, robot.y))
        v, w = core.update(inp, t)
        log['collisions'] += world.step_robot(robot, v, w, DT)
        log['xy'].append((robot.x, robot.y))
        if core.lateral is not None and core.lateral_source == 'lidar':
            log['gaps'].append(core.lateral)
        t += DT
    return core, robot, log


class PerimeterLidarTests(unittest.TestCase):
    def test_da_la_vuelta_al_cuarto_sin_tocar_las_paredes(self):
        world = SimWorld.room(10.0, 8.0)
        core, robot, log = run_perimeter(world, (2.0, 1.0, 0.0), tmax=300.0)
        self.assertNotEqual(core.state, P_FAILED)
        self.assertEqual(log['contacts'], 0, 'con el lidar no necesita tocar la pared')
        self.assertEqual(log['collisions'], 0)
        path = sum(math.dist(a, b) for a, b in zip(log['xy'], log['xy'][1:]))
        self.assertGreater(path, 30.0, 'avanza: mas de una vuelta de 10 x 8 m menos las esquinas')
        xs, ys = [p[0] for p in log['xy']], [p[1] for p in log['xy']]
        self.assertTrue(max(xs) > 9.0 and min(xs) < 1.0 and max(ys) > 7.0 and min(ys) < 1.0, 'recorre las cuatro paredes')
        gaps = sorted(log['gaps'])
        median = gaps[len(gaps) // 2]
        self.assertAlmostEqual(median, 0.25, delta=0.06, msg='mantiene la separacion pedida con la pared')

    def test_lidar_ignorado_con_la_pared_a_la_izquierda(self):
        core = PerimeterCore(PerimeterParams(use_lidar=True, side='left'))
        self.assertFalse(core.lidar_enabled)


def run_bypass(world, route, start, tmax=200.0, **kw):
    """Seguidor pure pursuit + rodeo: manda el rodeo mientras esta activo (como twist_mux con prioridad 65)."""
    fol = WaypointFollowerCore(FollowerParams(waypoints=[(0.0, 0.0)], max_linear=0.4, lookahead_distance=0.8,
                                              progress_timeout=20.0))
    fol.set_route(route)
    by = BypassCore(BypassParams(**kw))
    by.set_route(route)
    robot = SimRobot(*start, tau=0.1)
    fol.enable(Pose(robot.x, robot.y, robot.yaw), 0.0)
    t, next_s = 0.0, 0.0
    ranges, bumpers, lidar, stamp = {}, {}, None, None
    log = {'xy': [], 'min_gap': math.inf, 'contacts': 0, 'collisions': 0, 'bypass_ticks': 0}
    while t < tmax and fol.state == RUNNING:
        if t >= next_s:
            pose = (robot.x, robot.y, robot.yaw)
            ranges = world.sonars(pose, {'left': 30.0, 'center': 0.0, 'right': -30.0})
            bumpers = world.bumpers(pose)
            lidar, stamp = world.lidar_range(pose), t
            log['contacts'] += any(bumpers.values())
            next_s += SENSOR_DT
        pose = Pose(robot.x, robot.y, robot.yaw)
        cmd = by.update(BypassInputs(following=True, center=ranges['center'], left=ranges['left'], right=ranges['right'],
                                     front_bumper=bumpers['bumper/B1_front_left'] or bumpers['bumper/B2_front_right'],
                                     lidar=lidar, lidar_stamp=stamp if lidar is not None else None,
                                     pose=(robot.x, robot.y, robot.yaw)), t)
        if by.rejoin_s is not None:
            fol.skip_to(by.rejoin_s, pose, t)
            by.rejoin_s = None
        if by.active:
            fol.hold_progress(t)
            log['bypass_ticks'] += 1
        v, w = fol.update(pose, t)
        if cmd is not None:
            v, w = cmd
        elif ranges and ranges['center'] < 0.15:                 # safety_gate: no avanza contra un obstaculo
            v = min(v, 0.0)
        log['collisions'] += world.step_robot(robot, v, w, DT)
        log['xy'].append((robot.x, robot.y))
        log['min_gap'] = min(log['min_gap'], world.distance((robot.x, robot.y)))
        t += DT
    return fol, by, log


class BypassTests(unittest.TestCase):
    def test_project(self):
        route = [(0.0, 0.0), (10.0, 0.0), (10.0, 5.0)]
        self.assertEqual(project(route, (3.0, 1.0)), (1.0, 3.0))
        d, s = project(route, (3.0, 1.0), s_min=5.0)
        self.assertAlmostEqual(s, 5.0)
        self.assertAlmostEqual(d, math.hypot(2.0, 1.0))
        d, s = project(route, (11.0, 2.0))
        self.assertAlmostEqual((d, s), (1.0, 12.0))

    def test_rodea_un_obstaculo_sobre_la_linea_y_termina_la_ruta(self):
        world = SimWorld(circles=[(5.0, 0.0, 0.3)])
        route = [(0.0, 0.0), (10.0, 0.0)]
        fol, by, log = run_bypass(world, route, (0.0, 0.0, 0.0))
        self.assertEqual(fol.state, DONE, fol.reason)
        self.assertEqual(by.bypasses, 1)
        self.assertEqual(log['contacts'], 0)
        self.assertEqual(log['collisions'], 0)
        self.assertGreater(log['min_gap'], 0.3, 'el centro no se acerca: el costado queda lejos del obstaculo')
        ys = [y for x, y in log['xy'] if 4.5 < x < 5.5]
        self.assertTrue(all(y > 0.4 for y in ys), 'lo rodea por la izquierda (obstaculo a la derecha, donde esta el lidar)')

    def test_sin_rodeo_el_seguidor_termina_en_error_no_progress(self):
        world = SimWorld(circles=[(5.0, 0.0, 0.3)])
        fol = WaypointFollowerCore(FollowerParams(waypoints=[(0.0, 0.0)], max_linear=0.4, progress_timeout=10.0))
        fol.set_route([(0.0, 0.0), (10.0, 0.0)])
        robot = SimRobot(0.0, 0.0, 0.0)
        fol.enable(Pose(0.0, 0.0, 0.0), 0.0)
        t = 0.0
        while fol.state == RUNNING and t < 120.0:
            v, w = fol.update(Pose(robot.x, robot.y, robot.yaw), t)
            world.step_robot(robot, v, w, DT)
            t += DT
        self.assertEqual((fol.state, fol.reason), (ERROR, 'no_progress'))

    def test_se_rinde_si_no_vuelve_a_la_ruta(self):
        by = BypassCore(BypassParams(max_time_s=5.0))
        by.set_route([(0.0, 0.0), (10.0, 0.0)])
        inp = BypassInputs(following=True, center=0.3, pose=(4.0, 0.0, 0.0))
        by.update(inp, 0.0)
        self.assertTrue(by.active)
        by.update(BypassInputs(following=True, center=1.5, lidar=0.3, lidar_stamp=6.0, pose=(4.0, 0.5, 1.0)), 6.0)
        self.assertEqual((by.state, by.alert), (FAILED, 'bypass_failed'))

    def test_fuera_del_seguimiento_no_hace_nada(self):
        by = BypassCore(BypassParams())
        by.set_route([(0.0, 0.0), (10.0, 0.0)])
        self.assertIsNone(by.update(BypassInputs(following=False, center=0.2, pose=(4.0, 0.0, 0.0)), 0.0))
        self.assertEqual(by.state, IDLE)


class FollowerSkipTests(unittest.TestCase):
    def test_skip_to_salta_waypoints_y_nunca_retrocede(self):
        fol = WaypointFollowerCore(FollowerParams(waypoints=[(0.0, 0.0)]))
        fol.set_route([(0.0, 0.0), (5.0, 0.0), (5.0, 1.0), (0.0, 1.0)])
        fol.enable(Pose(0.0, 0.0, 0.0), 0.0)
        self.assertTrue(fol.skip_to(5.5, Pose(5.2, 0.5, 1.5), 1.0))
        self.assertEqual(fol.k, 2)
        self.assertFalse(fol.skip_to(1.0, Pose(5.2, 0.5, 1.5), 2.0))
        self.assertEqual(fol.k, 2)
        self.assertTrue(fol.skip_to(11.0, Pose(0.0, 1.0, 0.0), 3.0))
        self.assertEqual(fol.state, DONE)


if __name__ == '__main__':
    unittest.main()
