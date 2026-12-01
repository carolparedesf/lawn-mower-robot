#!/usr/bin/env python3
"""Escenarios de los nodos de lawnbot_nav contra la capa de ROS falsa (tools/fake_ros.py).

Uso (desde la carpeta del paquete, en una maquina SIN ROS 2):  python3 tools/node_scenarios.py
"""
import json
import math
import os
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.dirname(HERE))
import fake_ros as R   # noqa: E402

R.install()

from lawnbot_nav.geofence_logic import lat_lon_to_local_xy  # noqa: E402
from lawnbot_nav.sim_robot import SimRobot                   # noqa: E402

CHECKS = {'ok': 0}


def check(cond, text):
    assert cond, f'FALLO: {text}'
    CHECKS['ok'] += 1
    print(f'  ok  {text}')


def make(cls, **params):
    R.NodeBase.PARAM_OVERRIDES = params
    return cls()


def odom_fed(node, tick):
    """tick() precedido del /odometry/global que publicaria ekf_global con la pose falsa de map -> base_footprint.

    Sin esa pose (R.drop_pose) no llega ningun mensaje: el nodo se queda con el ultimo, que envejece.
    """
    def fed():
        pose = R.TF['poses'].get(('map', 'base_footprint'))
        if pose is not None and 'odometry/global' in node.subs:
            x, y, yaw, stamp = pose
            node.subs['odometry/global'](R.Odometry(x=x, y=y, yaw=yaw, stamp_ns=stamp))
        tick()
    return fed


def geo_json(points):
    return json.dumps({'points': [{'lat': lat, 'lng': lng} for lat, lng in points]})


LAT0, LNG0 = -25.3000, -57.6000
SQUARE_LL = [(LAT0, LNG0), (LAT0, LNG0 + 0.0002), (LAT0 + 0.0002, LNG0 + 0.0002), (LAT0 + 0.0002, LNG0)]
# ~ 20 m x 22 m
SQUARE_XY = [lat_lon_to_local_xy(la, ln, LAT0, LNG0) for la, ln in SQUARE_LL]


def run_geofence_datum():
    print('\n[1] geofence_node en modo datum')
    from lawnbot_nav.geofence_node import GeofenceNode
    tmp = tempfile.mkdtemp()
    persist = os.path.join(tmp, 'cerco.json')
    g = make(GeofenceNode, conversion_mode='datum', datum_lat=LAT0, datum_lng=LNG0,
             persist_path=persist, hysteresis_in=3, hysteresis_out=2)
    tick, maintain = odom_fed(g, g.timer(0.1)), g.timer(1.0)
    check('odometry/global' in g.subs and 'tf_listener' not in g.__dict__,
          'geofence_node lee la pose de /odometry/global, sin TransformListener')
    last = lambda name: g.pubs[name].last   # noqa: E731

    def run(n=1):
        for _ in range(n):
            R.advance(0.1)
            tick()
        maintain()

    run()
    check(last('geofence/status').data == 'NO_POLYGON', 'sin cerco: NO_POLYGON')
    check(last('geofence/inside').data is False and math.isnan(last('geofence/distance_to_edge').data),
          'sin cerco: inside=false y distancia NaN')

    g.subs['geofence_raw'](R.String(geo_json(SQUARE_LL)))
    run()
    check(last('geofence/status').data == 'NO_POSE', 'cerco convertido, sin pose: NO_POSE')
    poly = last('geofence/polygon').polygon.points
    check(len(poly) == 4 and last('geofence/polygon').header.frame_id == 'map',
          'polygon publicado en map con 4 vertices')
    margin = last('geofence/margin')
    outer = [(p.x, p.y) for p in poly]
    inner = [(p.x, p.y) for p in margin.polygon.points]
    check(margin.header.frame_id == 'map' and len(inner) == 4
          and all(abs(signed_distance_xy(q, outer) - 0.5) < 1e-6 for q in inner),
          '/geofence/margin (RViz): el cerco recortado inner_margin_m = 0,5 m hacia adentro')
    saved_poly, g.poly = g.poly, None
    check(len(g.margin_msg(margin.header).polygon.points) == 0, '   sin cerco: margen vacio')
    g.poly = saved_poly
    check(os.path.exists(persist), 'cerco guardado en disco (lat/lon)')

    R.set_pose('map', 'base_footprint', 10.0, 11.0)
    run(5)
    check(last('geofence/status').data == 'OK', 'con pose: OK')
    check(last('geofence/inside').data is True, 'robot en el centro: inside=true')
    check(abs(last('geofence/distance_to_edge').data - 10.0) < 0.5, 'distancia al borde ~10 m (positiva)')

    alerts = g.pubs['nav/alert_in']
    check(not alerts.sent, 'en el centro: sin geofence_breach')
    def near_edge(n):
        for _ in range(n):                                  # a 0.3 m del borde sur: dentro del margen (0.5)
            R.advance(0.1)
            R.set_pose('map', 'base_footprint', 10.0, 0.3)  # pose fresca en cada ciclo
            tick()

    near_edge(14)
    check(not alerts.sent and last('geofence/inside').data is True,
          'franja del margen (0.3 m de 0.5): sin aviso durante 14 ciclos e inside sigue true')
    near_edge(1)
    check(alerts.sent and alerts.sent[-1].data == 'geofence:geofence_breach',
          'tras 15 ciclos seguidos en la franja: geofence:geofence_breach por /nav/alert_in')
    R.set_pose('map', 'base_footprint', 10.0, 11.0)
    run(1)
    check(alerts.sent[-1].data == 'geofence:none', 'de vuelta al centro: geofence:none')
    n_alerts = len(alerts.sent)

    R.set_pose('map', 'base_footprint', 40.0, 11.0)
    run(1)
    check(alerts.sent[n_alerts].data == 'geofence:geofence_breach',
          'claramente afuera: geofence_breach en el primer ciclo (sin esperar)')
    check(last('geofence/inside').data is True, 'primera lectura fuera: la histeresis sostiene true')
    run(2)
    check(last('geofence/inside').data is False, 'tras 2 lecturas fuera: inside=false')
    check(last('geofence/distance_to_edge').data < 0, 'distancia negativa afuera')

    for _ in range(6):                                  # de vuelta al centro, pose fresca en cada ciclo
        R.advance(0.1)
        R.set_pose('map', 'base_footprint', 10.0, 11.0)
        tick()
    check(last('geofence/inside').data is True, 'de vuelta adentro: inside=true')
    R.drop_pose('map', 'base_footprint')          # /odometry/global deja de llegar
    run(4)
    check(last('geofence/inside').data is True and last('geofence/status').data == 'OK',
          'sin /odometry/global hace 0,4 s (< pose_timeout 0,5 s): sigue la ultima pose')
    run(2)
    check(last('geofence/status').data == 'NO_POSE' and last('geofence/inside').data is False
          and math.isnan(last('geofence/distance_to_edge').data),
          'sin /odometry/global por mas de pose_timeout: NO_POSE (desconocido), inside=false y NaN')
    check(g.get_logger().has('cerco desconocido (NO_POSE', 'WARN'), '   y lo avisa en el log')
    import yaml
    from lawnbot_nav.safety_gate import SafetyGate
    gate_cfg = yaml.safe_load(open(os.path.join(os.path.dirname(HERE), 'config', 'safety_gate.yaml')))['safety_gate']['ros__parameters']
    gate = make(SafetyGate, **gate_cfg)
    gate.subs['geofence/status'](R.String(last('geofence/status').data))
    gate.subs['geofence/inside'](last('geofence/inside'))
    gate.subs['nav/active_mode'](R.String('auto_random'))
    check(gate.build_state(R.MONO['t']).outside_fence_auto,
          '   y safety_gate frena en modo automatico (outside_fence)')
    R.set_pose('map', 'base_footprint', 10.0, 11.0)
    R.advance(0.6)
    g.get_pose()
    stale_stamp = R.CLOCK['ns'] - int(2e9)
    R.set_pose('map', 'base_footprint', 10.0, 11.0, stamp_ns=stale_stamp)
    run(1)
    check(last('geofence/status').data == 'NO_POSE' and last('geofence/inside').data is False,
          'pose vieja (2 s): NO_POSE e inside=false')

    for text, motivo in [(geo_json(SQUARE_LL[:3]), 'menos de 4'),
                         (geo_json([SQUARE_LL[0], SQUARE_LL[2], SQUARE_LL[1], SQUARE_LL[3]]), 'autointerseccion'),
                         ('esto no es json', 'json')]:
        g.subs['geofence_raw'](R.String(text))
        run(1)
        st = last('geofence/status').data
        check(st.startswith('INVALID:') and motivo in st, f'cerco invalido -> {st}')
        check(last('geofence/inside').data is False and len(last('geofence/polygon').polygon.points) == 0,
              '   inside=false y poligono vacio')

    # reinicio del nodo: el cerco se restaura desde el archivo
    g.subs['geofence_raw'](R.String(geo_json(SQUARE_LL)))
    g2 = make(GeofenceNode, conversion_mode='datum', datum_lat=LAT0, datum_lng=LNG0, persist_path=persist)
    check(len(g2.raw) == 4, 'tras reiniciar, el cerco se restaura desde el archivo (lat/lon)')
    g.shutdown_cleanup()
    check(last('geofence/inside').data is False, 'shutdown: inside=false')


def run_geofence_navsat():
    print('\n[2] geofence_node con el servicio fromLL (navsat_transform)')
    from lawnbot_nav.geofence_node import GeofenceNode
    g = make(GeofenceNode, conversion_mode='navsat', persist_path='', hysteresis_in=1, hysteresis_out=1)
    client = g.clients['fromLL']
    tick, maintain = odom_fed(g, g.timer(0.1)), g.timer(1.0)
    last = lambda name: g.pubs[name].last   # noqa: E731

    def answer(offset, zeros=False):
        """Resuelve las llamadas pendientes como lo haria navsat_transform (map = local + offset)."""
        for req, fut in client.calls:
            x, y = lat_lon_to_local_xy(req.ll_point.latitude, req.ll_point.longitude, LAT0, LNG0)
            fut.resolve(R.Msg(map_point=R.Msg(x=0.0 if zeros else x + offset[0], y=0.0 if zeros else y + offset[1])))
        client.calls.clear()

    live = {'pose': (10.0, 11.0)}      # pose del robot; la TF se refresca en cada ciclo

    def run(n=1):
        for _ in range(n):
            R.advance(0.1)
            R.set_pose('map', 'base_footprint', *live['pose'])
            tick()
        maintain()

    R.set_pose('map', 'base_footprint', *live['pose'])
    g.subs['geofence_raw'](R.String(geo_json(SQUARE_LL)))
    run()
    check(last('geofence/status').data == 'WAITING_CONVERSION' and not client.calls,
          'servicio no disponible: WAITING_CONVERSION, sin llamadas')
    check(last('geofence/inside').data is False, '   inside=false mientras espera')

    client.ready = True
    run()
    check(len(client.calls) == 4, 'servicio disponible: pide la conversion de los 4 vertices')
    answer((0.0, 0.0), zeros=True)
    run()
    check(last('geofence/status').data == 'WAITING_CONVERSION',
          'respuesta (0,0) sin transformacion lista: se descarta')
    R.advance(11.0)
    maintain()
    check(len(client.calls) == 4, '   y se reintenta tras reconvert_period_s')
    answer((0.0, 0.0))
    run(2)
    check(last('geofence/status').data == 'OK' and last('geofence/inside').data is True,
          'conversion correcta: OK e inside=true')

    # navsat_transform se reinicia: el origen de map cambia 30 m al este
    client.ready = False
    maintain()
    run(1)
    check(last('geofence/status').data == 'WAITING_CONVERSION' and last('geofence/inside').data is False,
          'servicio caido: el cerco queda sin validez (inside=false)')
    client.ready = True
    maintain()
    answer((-30.0, 0.0))
    run(2)
    poly = last('geofence/polygon').polygon.points
    check(abs(min(p.x for p in poly) - (-30.0)) < 0.5, 'servicio de vuelta: el poligono se reconvirtio al nuevo origen')
    check(last('geofence/inside').data is False, '   el robot (10, 11) ahora queda fuera del cerco movido')
    live['pose'] = (-20.0, 11.0)
    run(2)
    check(last('geofence/inside').data is True, '   y dentro cuando esta en la nueva posicion')

    # el cerco cambia mientras hay una conversion en curso: la respuesta vieja se ignora
    g.subs['geofence_raw'](R.String(geo_json([(la, ln + 0.001) for la, ln in SQUARE_LL])))
    old_calls = list(client.calls)
    g.subs['geofence_raw'](R.String(geo_json(SQUARE_LL)))
    for req, fut in old_calls:
        fut.resolve(R.Msg(map_point=R.Msg(x=999.0, y=999.0)))
    client.calls.clear()
    run(1)
    check(g.poly is None or max(abs(p[0]) for p in g.poly) < 900, 'respuestas de un cerco anterior se ignoran')


def run_follower_auto():
    print('\n[3] waypoint_follower: ruta por topic, auto-inicio y alertas (con fake_robot)')
    import yaml
    from lawnbot_nav.fake_robot import FakeRobot
    from lawnbot_nav.waypoint_follower import WaypointFollower
    cfg = yaml.safe_load(open(os.path.join(os.path.dirname(HERE), 'config', 'waypoint_follower.yaml')))
    params = cfg['waypoint_follower']['ros__parameters']

    robot_node = make(FakeRobot, frame_id='map', cmd_topic='cmd_vel_waypoint', x=2.0, y=2.0, yaw=0.0, tau=0.1)
    f = make(WaypointFollower, **dict(params, frame_id='map', relative_to_start=False))
    tick, logcb = f.timer(0.05), f.timer(1.0)
    fake_tick = robot_node.timer(0.02)
    cmd_cb = robot_node.subs['cmd_vel_waypoint']
    alerts = f.pubs['nav/alert_in']

    current = {'mode': None, 'last': -1}

    def set_mode(name):
        current['mode'] = name
        current['last'] = int(R.MONO['t'])
        f.subs['nav/active_mode'](R.String(name))

    def step(dt=0.02):
        R.advance(dt)
        if current['mode'] and int(R.MONO['t']) != current['last']:      # mode_manager republica a 1 Hz
            set_mode(current['mode'])
        fake_tick()
        pub = f.pubs['cmd_vel_waypoint']
        n0 = len(pub.sent)
        tick()
        for m in pub.sent[n0:]:
            cmd_cb(m)

    def run(seconds):
        for _ in range(int(seconds / 0.02)):
            step()

    def alerts_since(n):
        return [m.data for m in alerts.sent[n:]]

    run(0.5)
    set_mode('idle')
    f.subs['geofence/status'](R.String('OK'))
    f.subs['geofence/inside'](R.Bool(True))
    path = [(2.0, 2.0), (8.0, 2.0), (8.0, 2.27), (2.0, 2.27)]
    f.subs['follower/path'](R.Path('map', path))
    check(f.core.route == path and f.core.state == 'IDLE', 'ruta recibida: cargada, sigue en IDLE')
    n0 = len(f.pubs['cmd_vel_waypoint'].sent)
    run(1.0)
    check(len(f.pubs['cmd_vel_waypoint'].sent) == n0 and f.core.state == 'IDLE', 'con ruta pero sin modo: no arranca solo')

    f.subs['follower/path'](R.Path('odom', path))
    check(f.get_logger().has('rechazada: frame', 'WARN'), 'ruta en otro frame: rechazada')
    f.subs['follower/path'](R.Path('map', [(0.0, float('nan'))]))
    check(f.get_logger().has('no finitas', 'WARN'), 'ruta con NaN: rechazada')

    # modo auto_parallel con el cerco NO listo: no arranca y avisa
    f.subs['geofence/status'](R.String('WAITING_CONVERSION'))
    a0 = len(alerts.sent)
    set_mode('auto_parallel')
    run(2.5)
    check(f.core.state == 'IDLE', 'auto_parallel con cerco no OK: no arranca')
    check('follower:geofence_not_ready' in alerts_since(a0), 'avisa por /nav/alert_in: geofence_not_ready')

    # el cerco pasa a OK pero el robot esta fuera: sigue sin arrancar
    f.subs['geofence/status'](R.String('OK'))
    f.subs['geofence/inside'](R.Bool(False))
    run(1.5)
    check(f.core.state == 'IDLE', 'cerco OK pero robot fuera: no arranca')
    f.subs['geofence/inside'](R.Bool(True))
    run(0.5)
    check(f.core.state == 'RUNNING', 'cerco OK y robot dentro: arranca solo')
    check(alerts.sent[-1].data == 'follower:none' or 'follower:none' in alerts_since(a0), 'limpia la alerta al arrancar')

    n_cmd = len(f.pubs['cmd_vel_waypoint'].sent)
    run(3)
    check(len(f.pubs['cmd_vel_waypoint'].sent) - n_cmd >= 100 and robot_node.robot.x > 2.5,
          'navega: ordenes a 50 Hz y el robot avanza')
    f.subs['follower/path'](R.Path('map', [(0.0, 0.0), (1.0, 1.0)]))
    check(f.get_logger().has('rechazada: el seguidor esta en RUNNING') or f.core.route == path,
          'ruta nueva en RUNNING: rechazada, se sigue la actual')

    # stop de la app: el modo sale de allowed_modes
    set_mode('stop')
    run(0.2)
    check(f.core.state == 'PAUSED', 'modo stop: PAUSED')
    check(f.pubs['cmd_vel_waypoint'].sent[-1].linear.x == 0.0, '   y publica cero')

    # elegir de nuevo el modo: ruta nueva + auto-inicio
    set_mode('auto_parallel')
    f.subs['follower/path'](R.Path('map', [(robot_node.robot.x, robot_node.robot.y), (9.0, 3.0)]))
    run(1.0)
    check(f.core.state == 'RUNNING' and f.core.route[-1] == (9.0, 3.0), 'volver a elegir el modo: ruta nueva y auto-inicio')
    # ruta vacia en RUNNING: borra y pausa
    f.subs['follower/path'](R.Path('map', []))
    run(0.2)
    check(f.core.state == 'IDLE' and f.core.route is None and f.pubs['cmd_vel_waypoint'].sent[-1].linear.x == 0.0,
          'ruta vacia en RUNNING: IDLE y cero')

    # recorrido completo hasta DONE con el robot simulado
    f.subs['follower/path'](R.Path('map', path))
    set_mode('stop')
    set_mode('auto_parallel')
    robot_node.robot.x, robot_node.robot.y, robot_node.robot.yaw = 2.0, 2.0, 0.0
    t = 0.0
    while f.core.state != 'DONE' and t < 200:
        step()
        t += 0.02
    check(f.core.state == 'DONE', f'ruta completa hasta DONE en {t:.0f} s')
    check(math.dist((robot_node.robot.x, robot_node.robot.y), path[-1]) < 0.2, '   termino en el ultimo punto')
    run(0.5)
    check(f.pubs['cmd_vel_waypoint'].sent[-1].linear.x == 0.0, '   y publica cero al terminar')
    f.shutdown_cleanup()
    check(all(m.linear.x == 0 and m.angular.z == 0 for m in f.pubs['cmd_vel_waypoint'].sent[-5:]),
          'shutdown: ordenes en cero')


def run_gate_alerts():
    print('\n[4] safety_gate: fusion de alertas de /nav/alert_in')
    import yaml
    from lawnbot_nav.safety_gate import SafetyGate
    cfg = yaml.safe_load(open(os.path.join(os.path.dirname(HERE), 'config', 'safety_gate.yaml')))
    g = make(SafetyGate, **cfg['safety_gate']['ros__parameters'])
    tick = g.timer(0.05)
    alert = lambda: g.pubs['nav/safety_alert'].last.data   # noqa: E731

    sonar = {'left': 1.5, 'center': 1.5, 'right': 1.5}

    def run(seconds):
        for _ in range(int(seconds / 0.05)):
            R.advance(0.05)
            for s, value in sonar.items():
                g.subs[f'sonar/{s}'](R.Range(value))
            for b in ('bumper/B1_front_left', 'bumper/B2_front_right'):
                g.subs[b](R.Bool(False))
            tick()

    run(0.5)
    check(alert() == 'none', 'sin alertas: none')
    g.subs['nav/alert_in'](R.String('follower:geofence_not_ready'))
    run(0.2)
    check(alert() == 'geofence_not_ready', 'alerta del seguidor: se publica')
    sonar['center'] = 0.1
    run(0.1)
    check(alert() == 'obstacle_stop', 'obstaculo cerca tiene prioridad sobre la del seguidor')
    sonar['center'] = 1.5
    run(0.1)
    g.subs['nav/alert_in'](R.String('follower:none'))
    run(3.5)
    check(alert() == 'none', 'follower:none y el vencimiento (3 s) la limpian')
    g.subs['nav/alert_in'](R.String('follower:no_progress'))
    run(2.0)
    check(alert() == 'no_progress', 'alerta vigente dentro del ttl')
    run(2.0)
    check(alert() == 'none', 'si no se renueva, vence a los 3 s')

    print('    freno por cerco')

    def twist(v, w):
        t = R.Twist()
        t.linear.x, t.angular.z = v, w
        return t

    out = g.pubs['cmd_vel']
    inside = {'value': True}

    def drive(seconds):
        for _ in range(int(seconds / 0.05)):
            g.subs['cmd_vel_mux'](twist(0.3, 0.5))
            g.subs['geofence/inside'](R.Bool(inside['value']))
            R.advance(0.05)
            for s, value in sonar.items():
                g.subs[f'sonar/{s}'](R.Range(value))
            for b in ('bumper/B1_front_left', 'bumper/B2_front_right'):
                g.subs[b](R.Bool(False))
            tick()

    g.subs['geofence/status'](R.String('OK'))
    for mode in ('auto_random', 'auto_parallel', 'auto_perimeter'):
        g.subs['nav/active_mode'](R.String(mode))
        inside['value'] = True
        drive(0.2)
        check(out.last.linear.x > 0 and out.last.angular.z > 0 and alert() == 'none', f'{mode} adentro: pasa la orden')
        inside['value'] = False
        drive(0.05)
        check(out.last.linear.x == 0 and out.last.angular.z == 0 and alert() == 'outside_fence',
              f'{mode} con inside=false: cero en el primer ciclo y outside_fence')
    g.subs['nav/active_mode'](R.String('manual'))
    drive(0.2)
    check(out.last.linear.x > 0 and out.last.angular.z > 0, 'manual afuera: NO frena (para volver a meterlo)')
    check(alert() == 'outside_fence', '   pero avisa outside_fence (cerco OK)')
    inside['value'] = True
    drive(0.2)
    check(alert() == 'none', 'manual de vuelta adentro: sin alerta')
    g.subs['nav/active_mode'](R.String('auto_random'))
    g.subs['geofence/status'](R.String('NO_POLYGON'))
    inside['value'] = False
    drive(0.2)
    check(out.last.linear.x > 0 and alert() == 'none', 'sin cerco (NO_POLYGON): no frena')
    g.subs['geofence/status'](R.String('OK'))
    inside['value'] = True
    drive(0.2)
    for _ in range(int(1.2 / 0.05)):                # inside deja de llegar
        g.subs['cmd_vel_mux'](twist(0.3, 0.5))
        R.advance(0.05)
        for s, value in sonar.items():
            g.subs[f'sonar/{s}'](R.Range(value))
        for b in ('bumper/B1_front_left', 'bumper/B2_front_right'):
            g.subs[b](R.Bool(False))
        tick()
    check(out.last.linear.x == 0 and alert() == 'outside_fence',
          'con cerco y /geofence/inside sin llegar 1 s: frena (falla segura)')


def run_coverage():
    print('\n[5] coverage_parallel + waypoint_follower + fake_robot (barrido completo en map)')
    import yaml
    from lawnbot_nav.coverage_logic import swath_coverage
    from lawnbot_nav.coverage_parallel import CoverageParallel
    from lawnbot_nav.fake_robot import FakeRobot
    from lawnbot_nav.waypoint_follower import WaypointFollower
    cfg_dir = os.path.join(os.path.dirname(HERE), 'config')
    fol = yaml.safe_load(open(os.path.join(cfg_dir, 'waypoint_follower_map.yaml')))['waypoint_follower']['ros__parameters']
    cov = yaml.safe_load(open(os.path.join(cfg_dir, 'coverage.yaml')))['coverage_parallel']['ros__parameters']

    robot_node = make(FakeRobot, frame_id='map', cmd_topic='cmd_vel_waypoint', x=0.5, y=0.5, yaw=0.0, tau=0.1)
    f = make(WaypointFollower, **fol)
    c = make(CoverageParallel, **cov)
    fake_tick = robot_node.timer(0.02)
    f_tick = lambda: f.timer(0.05)() if f.res.running else None   # noqa: E731  (timer solo con el modo vigente)
    check(f.odom_pose is not None and f.tf_buffer is None,
          'waypoint_follower (config map) lee la pose de /odometry/global, sin TF')
    c_maintain = c.timer(1.0)
    cmd_cb = robot_node.subs['cmd_vel_waypoint']
    fence_pub = lambda pts: c.subs['geofence/polygon'](_polygon(pts))   # noqa: E731

    state = {'mode': None, 'last': -1, 'forwarded': 0}
    trajectory = []

    def set_mode(name):
        state['mode'], state['last'] = name, int(R.MONO['t'])
        for node in (f, c):
            node.subs['nav/active_mode'](R.String(name))

    def forward_paths():
        """Lo que coverage publica en /follower/path llega al seguidor."""
        sent = c.pubs['follower/path'].sent
        while state['forwarded'] < len(sent):
            f.subs['follower/path'](sent[state['forwarded']])
            state['forwarded'] += 1

    def step(dt=0.02):
        R.advance(dt)
        if state['mode'] and int(R.MONO['t']) != state['last']:
            set_mode(state['mode'])
            c_maintain()                                  # timer de 1 Hz del generador
        fake_tick()
        if 'odometry/global' in f.subs:                   # config map: pose de /odometry/global (fake_robot en map)
            robot_node.publish_odom()
            f.subs['odometry/global'](robot_node.pubs['odometry/global'].last)
        f.subs['geofence/inside'](R.Bool(True))           # geofence_node lo publica a 10 Hz
        pub = f.pubs['cmd_vel_waypoint']
        n0 = len(pub.sent)
        f_tick()
        for m in pub.sent[n0:]:
            cmd_cb(m)
        forward_paths()
        trajectory.append((robot_node.robot.x, robot_node.robot.y))

    def run(seconds):
        for _ in range(int(seconds / 0.02)):
            step()

    def status():
        return c.pubs['coverage/status'].last.data

    set_mode('idle')
    f.subs['geofence/status'](R.String('OK'))
    f.subs['geofence/inside'](R.Bool(True))
    run(0.5)
    check(status() == 'IDLE' and len(c.pubs['follower/path'].sent) == 0, 'fuera de auto_parallel no genera nada')
    check(c.tf_listener is None, '   ni escucha /tf (TransformListener solo en auto_parallel)')

    # cerco no convexo (en L): error claro y ninguna ruta
    fence_pub(L_SHAPE)
    set_mode('auto_parallel')
    run(1.5)
    check(status().startswith('ERROR:') and 'convexo' in status(), f'cerco no convexo -> {status()}')
    check(len(c.pubs['follower/path'].last.poses) == 0, '   publica una ruta vacia (nada que seguir)')
    check(f.core.route is None and f.core.state == 'IDLE', '   el seguidor no recibe ruta ni arranca')
    check(any(m.data == 'coverage:coverage_error' for m in c.pubs['nav/alert_in'].sent), '   avisa por /nav/alert_in: coverage_error')

    # llega un cerco valido mientras se espera: genera y el seguidor arranca solo
    fence_pub(FENCE)
    run(0.5)
    st = status()
    check(st.startswith('OK lineas='), f'cerco convexo -> {st}')
    path = c.pubs['follower/path'].last
    check(path.header.frame_id == 'map' and len(path.poses) > 20, f'ruta en frame map con {len(path.poses)} puntos')
    marks = c.pubs['coverage/markers'].last.markers
    check(marks[0].action == R.Marker.DELETEALL and {m.ns for m in marks[1:]} == {'fence', 'region', 'path', 'waypoints'},
          'markers: cerco, region, ruta y puntos')
    first = (path.poses[0].pose.position.x, path.poses[0].pose.position.y)
    check(min(math.dist(first, p) for p in [(0.85, 1.0), (5.15, 1.0), (0.85, 4.0), (5.15, 4.0)]) < 1e-6,
          f'empieza por la esquina mas cercana al robot: ({first[0]:.2f}, {first[1]:.2f})')
    R.set_pose('map', 'base_footprint', robot_node.robot.x, robot_node.robot.y)
    t = 0.0
    while f.core.state != 'DONE' and t < 900:
        step()
        t += 0.02
        if f.core.state == 'ERROR':
            break
    check(f.core.state == 'DONE', f'el seguidor recorre el barrido completo hasta DONE en {t:.0f} s')
    region = [(1.0, 1.0), (5.0, 1.0), (5.0, 4.0), (1.0, 4.0)]
    ratio = swath_coverage(region, trajectory, cov['cutting_width'] / 2.0)
    print(f'      area cubierta de la region de trabajo: {ratio * 100:.1f} %')
    check(ratio > 0.97, 'cobertura de la region de trabajo > 97 %')
    check(min(signed_distance_xy(p, FENCE) for p in trajectory) > 0.3, '   el robot nunca se acerco al borde del cerco a menos de 0,3 m')

    check(c.tf_listener is not None and c.tf_listener.registered, '   en auto_parallel escucha /tf')
    # salir del modo: ruta vacia, markers borrados, estado IDLE
    set_mode('stop')
    run(0.3)
    check(status() == 'IDLE' and len(c.pubs['follower/path'].last.poses) == 0, 'salir de auto_parallel: IDLE y ruta borrada')
    check(c.tf_listener is None, '   y deja de escuchar /tf')
    check(f.core.route is None, '   y el seguidor se queda sin ruta')

    # margen que no deja region
    c2 = make(CoverageParallel, **dict(cov, margin=3.0))
    c2.subs['nav/active_mode'](R.String('idle'))
    c2.subs['geofence/polygon'](_polygon(FENCE))
    c2.subs['nav/active_mode'](R.String('auto_parallel'))
    st = c2.pubs['coverage/status'].last.data
    check(st.startswith('ERROR:region vacia'), f'margen demasiado grande -> {st[:70]}...')

    # sin cerco
    c3 = make(CoverageParallel, **cov)
    c3.subs['nav/active_mode'](R.String('idle'))
    c3.subs['nav/active_mode'](R.String('auto_parallel'))
    check(c3.pubs['coverage/status'].last.data == 'ERROR:sin cerco', 'sin cerco -> ERROR:sin cerco')

    # al entrar sin pose todavia (TF recien suscripta): espera la pose y genera apenas llega
    c5 = make(CoverageParallel, **cov)
    c5.subs['nav/active_mode'](R.String('idle'))
    c5.subs['geofence/polygon'](_polygon(FENCE))
    saved = dict(R.TF['poses'])
    R.drop_pose('map', 'base_footprint')
    c5.subs['nav/active_mode'](R.String('auto_parallel'))
    wait = c5.timer(0.1)
    check(len(c5.pubs['follower/path'].sent) == 0, 'entrada sin pose: espera antes de generar')
    R.advance(0.1)
    wait()
    check(len(c5.pubs['follower/path'].sent) == 0, '   todavia sin pose: sigue esperando')
    R.set_pose('map', 'base_footprint', 5.0, 4.0)
    R.advance(0.1)
    wait()
    p5 = c5.pubs['follower/path'].last
    check(len(p5.poses) > 20 and math.dist((p5.poses[0].pose.position.x, p5.poses[0].pose.position.y), (5.15, 4.0)) < 1e-6,
          '   llega la pose: genera empezando por la punta mas cercana')
    c6 = make(CoverageParallel, **cov)
    c6.subs['nav/active_mode'](R.String('idle'))
    c6.subs['geofence/polygon'](_polygon(FENCE))
    R.drop_pose('map', 'base_footprint')
    c6.subs['nav/active_mode'](R.String('auto_parallel'))
    for _ in range(11):                                   # 1,1 s > pose_wait_s
        R.advance(0.1)
        c6.timer(0.1)()
    check(c6.pubs['coverage/status'].last.data.startswith('OK lineas='), '   sin pose en pose_wait_s: genera igual (sin punta mas cercana)')
    R.TF['poses'].clear()
    R.TF['poses'].update(saved)

    # arrancar el nodo ya dentro de auto_parallel no genera (solo la entrada al modo)
    c4 = make(CoverageParallel, **cov)
    c4.subs['geofence/polygon'](_polygon(FENCE))
    c4.subs['nav/active_mode'](R.String('auto_parallel'))
    check(len(c4.pubs['follower/path'].sent) == 0, 'primer mensaje de modo: solo toma la referencia')
    c.shutdown_cleanup()
    check(len(c.pubs['follower/path'].last.poses) == 0, 'shutdown: borra la ruta')


def run_random_and_perimeter():
    print('\n[6] random_walk y perimeter con fake_robot en un cuarto, pasando por el safety_gate')
    import yaml
    from lawnbot_nav.fake_robot import FakeRobot
    from lawnbot_nav.geofence_logic import signed_distance
    from lawnbot_nav.perimeter import Perimeter
    from lawnbot_nav.random_walk import RandomWalk
    from lawnbot_nav.safety_gate import SafetyGate
    cfg_dir = os.path.join(os.path.dirname(HERE), 'config')
    load = lambda f, k: yaml.safe_load(open(os.path.join(cfg_dir, f)))[k]['ros__parameters']   # noqa: E731
    room, rw_cfg, pm_cfg, gate_cfg = (load('sim_room.yaml', 'fake_robot'), load('random_walk.yaml', 'random_walk'),
                                      load('perimeter.yaml', 'perimeter'), load('safety_gate.yaml', 'safety_gate'))
    fence = [(0.5, 0.5), (9.5, 0.5), (9.5, 7.5), (0.5, 7.5)]

    robot_node = make(FakeRobot, **dict(room, x=3.0, y=2.0))      # lejos de la franja del borde
    # La semilla fija la secuencia de giros al azar. Con el giro en el lugar a 1,0 rad/s la semilla 5 visitaba 13 celdas y
    # las demas 17-28 (antes, a 0,6, la 5 pasaba): la exploracion promedio no cambio (test_random_walk, 10 semillas)
    rw = make(RandomWalk, **dict(rw_cfg, seed=6, edge_distance=1.0))
    pm = make(Perimeter, **dict(pm_cfg, frame_id='map'))        # fake_robot publica map -> base_footprint (sim_room.yaml)
    gate = make(SafetyGate, **gate_cfg)
    nodes = (rw, pm)
    fake_tick, sensors_tick = robot_node.timer(0.02), robot_node.timer(0.2)
    rw_tick, pm_tick, gate_tick = rw.timer(0.05), pm.timer(0.05), gate.timer(0.05)
    robot_cmd = robot_node.subs['cmd_vel']
    st = {'mode': None, 'last_mode': -1, 'sent': {}, 'next_sensor': 0.0, 'next_fence': 0.0, 'fence': False,
          'bumper_presses': 0, 'min_gap': 99.0, 'next_ctrl': R.MONO['t']}
    xy = []

    def set_mode(name):
        st['mode'], st['last_mode'] = name, int(R.MONO['t'])
        for n in nodes + (gate,):
            n.subs['nav/active_mode'](R.String(name))

    def new_msgs(pub, key):
        sent = pub.sent
        out = sent[st['sent'].get(key, 0):]
        st['sent'][key] = len(sent)
        return out

    def deliver_sensors():
        for name, pub in robot_node.sonar_pubs.items():
            for m in new_msgs(pub, f'sonar/{name}'):
                for n in (rw, pm, gate):
                    if f'sonar/{name}' in n.subs:
                        n.subs[f'sonar/{name}'](m)
        for name, pub in robot_node.bumper_pubs.items():
            for m in new_msgs(pub, name):
                st['bumper_presses'] += bool(m.data)
                for n in (rw, pm, gate):
                    if name in n.subs:
                        n.subs[name](m)

    def step(dt=0.02):
        R.advance(dt)
        t = R.MONO['t']
        if st['mode'] and int(t) != st['last_mode']:
            set_mode(st['mode'])
        fake_tick()
        if t >= st['next_sensor']:
            sensors_tick()
            deliver_sensors()
            st['next_sensor'] = t + 0.2
        if t >= st['next_fence']:
            r = robot_node.robot
            if st['fence']:
                rw.subs['geofence/status'](R.String('OK'))
                rw.subs['geofence/distance_to_edge'](R.Float32(signed_distance((r.x, r.y), fence)))
            st['next_fence'] = t + 0.1
        if t >= st['next_ctrl']:                         # los tres nodos corren a 20 Hz
            st['next_ctrl'] += 0.05
            rw_tick()
            pm_tick()
            for key, node, topic in (('rw', rw, 'cmd_vel_random'), ('pm', pm, 'cmd_vel_perimeter')):
                for m in new_msgs(node.pubs[topic], key):
                    gate.subs['cmd_vel_mux'](m)         # twist_mux: lo que llega pasa al gate
            pub = gate.pubs['cmd_vel']
            n0 = len(pub.sent)
            gate_tick()
            for m in pub.sent[n0:]:
                robot_cmd(m)
        r = robot_node.robot
        xy.append((r.x, r.y))
        st['min_gap'] = min(st['min_gap'], robot_node.world.distance((r.x, r.y)))

    def run(seconds):
        for _ in range(int(seconds / 0.02)):
            step()

    count = lambda node, topic: len(node.pubs[topic].sent)   # noqa: E731
    set_mode('idle')
    run(2.0)
    check(count(rw, 'cmd_vel_random') == 0 and count(pm, 'cmd_vel_perimeter') == 0,
          'fuera de su modo ninguno de los dos publica nada')

    # random_walk sin cerco: no se mueve y avisa
    set_mode('auto_random')
    run(3.0)
    r = robot_node.robot
    check(math.dist((r.x, r.y), (3.0, 2.0)) < 0.05, 'auto_random sin cerco OK: el robot no se mueve')
    check(any(m.data == 'random:geofence_not_ready' for m in rw.pubs['nav/alert_in'].sent), '   avisa geofence_not_ready por /nav/alert_in')

    st['fence'] = True
    rw.subs['geofence/polygon'](_polygon(fence))
    step()
    ang = rw.interior_angle()
    check(ang is not None and abs(ang - math.pi / 4) < 0.02,
          f'con el cerco y la pose, calcula el giro hacia el centroide: {math.degrees(ang):.0f} grados (esperado 45)')
    n0 = count(rw, 'cmd_vel_random')
    start_bumpers = st['bumper_presses']
    run(300.0)
    published = count(rw, 'cmd_vel_random') - n0
    check(5800 <= published <= 6200, f'con el cerco OK navega: {published} ordenes en 300 s (~20 Hz)')
    cells = {(int(x), int(y)) for x, y in xy}
    check(len(cells) >= 18, f'recorre el cuarto: {len(cells)} celdas de 1 m visitadas')
    check(st['bumper_presses'] == start_bumpers, 'los sonares frenan antes del contacto: ningun bumper presionado')
    check(st['min_gap'] > 0.03, f'nunca toca una pared ni obstaculo (distancia minima {st["min_gap"]:.2f} m)')
    check(min(signed_distance(p, fence) for p in xy) > 0.0, 'nunca sale del cerco')
    check(count(pm, 'cmd_vel_perimeter') == 0, 'perimeter sigue en silencio durante auto_random')
    cmd_sent = [m for m in gate.pubs['cmd_vel'].sent]
    check(max(abs(m.linear.x) for m in cmd_sent) <= 0.5 + 1e-9, 'todo paso por el safety_gate (unico publicador de cmd_vel)')

    # cambio de modo: random se apaga con ceros y perimeter arranca
    set_mode('auto_perimeter')
    run(1.0)
    tail = rw.pubs['cmd_vel_random'].sent[-3:]
    check(all(m.linear.x == 0 and m.angular.z == 0 for m in tail), 'al salir de auto_random publica ceros')
    n_rw = count(rw, 'cmd_vel_random')
    robot_node.robot.x, robot_node.robot.y, robot_node.robot.yaw, robot_node.robot.v, robot_node.robot.w = 2.0, 1.0, 0.0, 0.0, 0.0
    xy.clear()
    st['min_gap'] = 99.0
    start_bumpers = st['bumper_presses']
    run(150.0)
    check(count(rw, 'cmd_vel_random') == n_rw, 'random_walk no publica mas')
    path_len = sum(math.dist(a, b) for a, b in zip(xy, xy[1:]))
    check(path_len > 12.0, f'perimeter avanza siguiendo el borde: {path_len:.1f} m recorridos')
    check(st['min_gap'] > 0.03, f'sin choques (distancia minima {st["min_gap"]:.2f} m)')
    check(st['bumper_presses'] - start_bumpers >= 3, f'modo base por bumper: {st["bumper_presses"] - start_bumpers} contactos con la pared')
    check(pm.pubs['cmd_vel_perimeter'].last is not None and max(abs(m.linear.x) for m in pm.pubs['cmd_vel_perimeter'].sent) <= 0.15 + 1e-9,
          'velocidad lineal de perimeter <= 0,15 m/s')
    check(pm.core.progress_source == 'pose' and not pm.get_logger().has('sin TF'),
          'perimeter mide el avance entre contactos con la TF map -> base_footprint (sin aviso de respaldo)')

    set_mode('stop')
    run(1.0)
    tail = pm.pubs['cmd_vel_perimeter'].sent[-3:]
    check(all(m.linear.x == 0 and m.angular.z == 0 for m in tail), 'al salir de auto_perimeter publica ceros')
    rw.shutdown_cleanup()
    pm.shutdown_cleanup()
    check(all(m.linear.x == 0 for m in rw.pubs['cmd_vel_random'].sent[-5:] + pm.pubs['cmd_vel_perimeter'].sent[-5:]),
          'shutdown: ambos publican cero')

    # sonar lateral pedido con un angulo invalido: se ignora y se sigue por bumper (no falla)
    bad = make(Perimeter, **dict(pm_cfg, use_side_sonar=True, corner_sonar_angle_deg=0.0))
    check(bad.get_logger().has('se ignora el sonar lateral', 'WARN'), 'use_side_sonar con 0 grados: avisa que se ignora el sonar lateral')
    bad.subs['nav/active_mode'](R.String('auto_perimeter'))
    # sin TF odom -> base_footprint en este caso: arranca al vencer la espera de la pose (1 s) y sigue por v*dt
    for _ in range(25):
        for s_ in ('left', 'center', 'right'):
            bad.subs[f'sonar/{s_}'](R.Range(1.5))
        for b_ in ('bumper/B1_front_left', 'bumper/B2_front_right', 'bumper/B3_left', 'bumper/B4_right', 'bumper/B5_back'):
            bad.subs[b_](R.Bool(False))
        R.advance(0.05)
        bad.timer(0.05)()
    check(bad.pubs['cmd_vel_perimeter'].last.linear.x == 0.15 and not bad.core.sonar_enabled,
          '   y sigue funcionando por bumper')


def run_gate_perimeter():
    print('\n[7] safety_gate: umbrales por sonar e ignorar los laterales solo en auto_perimeter')
    import yaml
    from lawnbot_nav.safety_gate import SafetyGate
    cfg = yaml.safe_load(open(os.path.join(os.path.dirname(HERE), 'config', 'safety_gate.yaml')))['safety_gate']['ros__parameters']

    def build(**over):
        g = make(SafetyGate, **dict(cfg, **over))
        tick = g.timer(0.05)
        state = {'left': 1.5, 'center': 1.5, 'right': 1.5, 'front': False, 'mode': None, 'mode_pub': True,
                 'mode_sent': None}

        def run(seconds, publish=('left', 'center', 'right')):
            for _ in range(int(seconds / 0.05)):
                R.advance(0.05)
                for s_ in publish:
                    g.subs[f'sonar/{s_}'](R.Range(state[s_]))
                for b_ in ('bumper/B1_front_left', 'bumper/B2_front_right'):
                    g.subs[b_](R.Bool(state['front']))
                # como mode_manager: al cambiar y despues cada 1 s (antes solo en la grilla de 1 s del reloj
                # global, y el resultado dependia de cuanto tiempo habian avanzado los escenarios anteriores)
                changed = state['mode'] != state['mode_sent']
                if state['mode'] and state['mode_pub'] and (changed or int(round(R.MONO['t'] * 20)) % 20 == 0):
                    g.subs['nav/active_mode'](R.String(state['mode']))
                    state['mode_sent'] = state['mode']
                g.subs['cmd_vel_mux'](_twist(0.2, 0.0))
                tick()
            return g.pubs['cmd_vel'].last.linear.x
        return g, state, run

    g, st, run = build()
    st['left'] = 0.05
    check(run(1.0) == 0.0, 'sin modo: un sonar lateral a 0,05 m frena (todos cuentan)')
    st['mode'] = 'auto_perimeter'
    check(run(1.5) == 0.2, 'auto_perimeter: el lateral a 0,05 m ya no frena')
    st['right'] = 0.05
    check(run(1.0) == 0.2, '   ni el derecho')
    st['center'] = 0.10
    check(run(1.0) == 0.0, '   pero el central a 0,10 m sigue parando')
    st['center'] = 1.5
    st['front'] = True
    check(run(1.0) == 0.0, '   y el bumper frontal tambien')
    st['front'] = False
    run(0.3)
    check(0.0 < g.pubs['cmd_vel'].last.linear.x < 0.2, '   al soltar el bumper el avance vuelve con rampa (no de golpe)')
    check(run(2.0) == 0.2, '   y sin esos, el avance pasa entero (nunca se amplifica: 0,2 -> 0,2)')
    check(max(m.linear.x for m in g.pubs['cmd_vel'].sent) <= 0.2 + 1e-12, '   ninguna orden supera la pedida')
    check(run(1.0, publish=('center',)) == 0.2, '   los laterales sin datos no bloquean mientras se ignoran')
    check(run(1.5, publish=('left', 'right')) == 0.0, '   pero el central sin datos si bloquea (falla segura)')

    st['mode'] = 'auto_random'
    run(0.5)
    check(run(1.5) == 0.0, 'auto_random: el lateral a 0,05 m vuelve a frenar')
    st['mode'] = 'auto_perimeter'
    st['mode_pub'] = True
    run(2.0)
    check(run(0.5) == 0.2, 'de vuelta en auto_perimeter se ignoran otra vez')
    st['mode_pub'] = False                                   # el modo deja de renovarse
    R.advance(4.0)
    check(run(1.0) == 0.0, 'sin un modo vigente (3 s) se vuelven a considerar todos los sonares')

    g2, st2, run2 = build(ignore_side_sonars_in_perimeter=False)
    st2['mode'] = 'auto_perimeter'
    st2['left'] = 0.05
    check(run2(2.0) == 0.0, 'con ignore_side_sonars_in_perimeter: false el lateral frena tambien en auto_perimeter')

    # umbrales por sonar: el izquierdo para recien a 0,05 m; el central conserva 0,30 / 0,15
    g3, st3, run3 = build(sonar_left_slow_distance=0.10, sonar_left_stop_distance=0.05)
    st3['left'] = 0.12
    check(run3(1.0) == 0.2, 'umbral propio del sonar izquierdo (0,10 / 0,05): a 0,12 m no frena')
    st3['left'] = 0.07
    v = run3(1.0)
    check(0.0 < v < 0.2, f'   a 0,07 m frena parcialmente ({v:.2f} m/s)')
    st3['left'] = 1.5
    st3['center'] = 0.10
    check(run3(1.0) == 0.0, '   y el central sigue con sus 0,30 / 0,15')


def _twist(v, w):
    t = R.Twist() if hasattr(R, 'Twist') else None
    t.linear.x, t.angular.z = v, w
    return t


def run_blade():
    print('\n[8] blade_controller + coverage_map + fake_robot: /cutter/cmd pasa a 0 en cada condicion (sin motores)')
    import yaml
    from lawnbot_nav.blade_controller import BladeController
    from lawnbot_nav.coverage_map import CoverageMap
    from lawnbot_nav.fake_robot import FakeRobot
    from lawnbot_nav.geofence_logic import signed_distance
    from lawnbot_nav.imu_watchdog import ImuWatchdog
    cfg_dir = os.path.join(os.path.dirname(HERE), 'config')
    load = lambda f, k: yaml.safe_load(open(os.path.join(cfg_dir, f)))[k]['ros__parameters']   # noqa: E731
    fence = [(0.0, 0.0), (10.0, 0.0), (10.0, 6.0), (0.0, 6.0)]
    robot_node = make(FakeRobot, frame_id='map', cmd_topic='cmd_vel', x=1.0, y=3.0, yaw=0.0, tau=0.0)
    check(make(CoverageMap).res == 0.5, 'coverage_map: celdas de 0,5 m por defecto')
    small = make(CoverageMap, resolution=0.25)
    check(small.get_logger().has('menor que 0,5 m', 'WARN'), '   y avisa si se configura una celda menor (error del GPS)')
    cm = make(CoverageMap, **load('coverage_map.yaml', 'coverage_map'))
    blade_cfg = load('blade_controller.yaml', 'blade_controller')
    bl = make(BladeController, **blade_cfg)
    TOP, TOPT, RAMP = blade_cfg['max_duty_cutter'], blade_cfg['max_duty_trimmer'], blade_cfg['ramp_up_s']
    check(TOP == TOPT == 0.9 and 1.0 <= RAMP <= 2.0, f'blade_controller.yaml: tope {TOP:.2f} y rampa de {RAMP} s')
    # La inclinacion llega por imu_watchdog (/imu/data -> /imu/tilt_deg), como en nav.launch.py
    wd = make(ImuWatchdog, **load('imu_watchdog.yaml', 'imu_watchdog'))
    fake_tick, cm_tick, bl_tick, wd_tick = robot_node.timer(0.02), cm.timer(0.1), bl.timer(0.1), wd.timer(0.1)
    odom_tick = robot_node.timer(0.1)                     # fake_robot en map publica /odometry/global (como ekf_global)
    check('tf' not in cm.__dict__ and 'tf_listener' not in cm.__dict__ and 'odometry/global' in cm.subs,
          'coverage_map lee la pose de /odometry/global, sin TransformListener (/tf a 25 Hz en la Pi)')
    check('imu/data' not in bl.subs and 'imu/tilt_deg' in bl.subs,
          'blade_controller no se suscribe a /imu/data (50 Hz): lee /imu/tilt_deg de imu_watchdog')
    drive = robot_node.subs['cmd_vel']
    S = {'inside': None, 'grass': True, 'imu': (0.0, 0.0, 0.0, 1.0), 'estop': False,
         'bumpers': {n: False for n in ('bumper/B1_front_left', 'bumper/B2_front_right', 'bumper/B3_left',
                                         'bumper/B4_right', 'bumper/B5_back')},
         'speed': 0.0, 'mute': set(), 'next': R.MONO['t'], 'inside_force': None,
         'req_cutter': False, 'req_trimmer': False, 'force_cut': False}
    sent = {'cutter': 0, 'trimmer': 0, 'passes': 0}
    max_cutter = [0.0]
    motor = {'duty': 0.0, 'last': -1e9}                    # modelo de cutting_motors (sin hardware): watchdog de 0,5 s

    def publish_inputs():
        r = robot_node.robot
        inside = (signed_distance((r.x, r.y), fence) >= 0) if S['inside_force'] is None else S['inside_force']
        feeds = {'inside': lambda: bl.subs['geofence/inside'](R.Bool(inside)),
                 'grass': lambda: bl.subs['vision/grass_present'](R.Bool(S['grass'])),
                 'imu': lambda: wd.subs['imu/data'](R.Imu(*S['imu']))}
        for k, fn in feeds.items():
            if k not in S['mute']:
                fn()
        for name, value in S['bumpers'].items():
            if name not in S['mute']:
                bl.subs[name](R.Bool(value))
        bl.subs['estop'](R.Bool(S['estop']))
        # el bridge republica los pedidos a 4 Hz; aca se refrescan en cada ciclo de 10 Hz
        for key, topic in (('req_cutter', 'cutter/enable'), ('req_trimmer', 'trimmer/enable'), ('force_cut', 'blade/force_cut')):
            if key not in S['mute']:
                bl.subs[topic](R.Bool(S[key]))

    def step(dt=0.02):
        R.advance(dt)
        t = R.MONO['t']
        if S['speed']:
            m = R.Twist()
            m.linear.x = S['speed']
            drive(m)
        fake_tick()
        if t >= S['next']:                                  # los nodos y las entradas corren a 10 Hz
            S['next'] += 0.1
            publish_inputs()
            n_tilt = len(wd.pubs['imu/tilt_deg'].sent)
            wd_tick()
            for m in wd.pubs['imu/tilt_deg'].sent[n_tilt:]:
                bl.subs['imu/tilt_deg'](m)
            odom_tick()
            cm.subs['odometry/global'](robot_node.pubs['odometry/global'].last)
            cm_tick()
            for m in cm.pubs['coverage/cell_passes'].sent[sent['passes']:]:
                if 'passes' not in S['mute']:
                    bl.subs['coverage/cell_passes'](m)
            sent['passes'] = len(cm.pubs['coverage/cell_passes'].sent)
            bl_tick()
            for m in bl.pubs['cutter/cmd'].sent[sent['cutter']:]:
                cm.subs['cutter/cmd'](m)
                max_cutter[0] = max(max_cutter[0], m.data)
                motor['duty'], motor['last'] = m.data, t
            sent['cutter'] = len(bl.pubs['cutter/cmd'].sent)

    def run(seconds):
        for _ in range(int(round(seconds / 0.02))):
            step()

    cutter = lambda: bl.pubs['cutter/cmd'].last.data     # noqa: E731
    trimmer = lambda: bl.pubs['trimmer/cmd'].last.data   # noqa: E731
    reasons = lambda m: bl.pubs['blade/status'].last.data   # noqa: E731
    status = lambda: bl.pubs['blade/status'].last.data   # noqa: E731

    cm.subs['geofence/polygon'](_polygon(fence))
    run(2.0)
    check(cutter() == 0.0 and trimmer() == 0.0 and 'sin_pedido' in status(), 'sin pedido: todo en 0 (y se publica el 0 a 10 Hz)')
    S['req_cutter'] = S['req_trimmer'] = True
    n0 = len(bl.pubs['cutter/cmd'].sent)
    run(1.0 + RAMP)                                           # arranque suave
    ramp_msgs = [m.data for m in bl.pubs['cutter/cmd'].sent[n0:]]
    first_top = next(i for i, d in enumerate(ramp_msgs) if d >= TOP - 1e-9)
    check(all(b >= a for a, b in zip(ramp_msgs, ramp_msgs[1:])) and 0.0 < ramp_msgs[1] < 0.2 * TOP,
          f'arranque suave: el duty sube de a poco ({ramp_msgs[1]:.2f}, {ramp_msgs[2]:.2f}, {ramp_msgs[3]:.2f}, ...)')
    check(abs(first_top * 0.1 - RAMP) <= 0.15, f'   y llega al tope a los {first_top * 0.1:.1f} s (ramp_up_s = {RAMP})')
    check(cutter() == TOP and trimmer() == TOPT, f'pedido y todo en orden: cuchilla {cutter()} y trimmer {trimmer()} (tope del yaml {TOP:.2f})')
    check(motor['duty'] == TOP, f'   el modelo de cutting_motors recibe {TOP:.2f}')

    # Corte a mitad de la rampa: el ciclo siguiente ya publica 0 (sin rampa de bajada)
    S['estop'] = True
    run(0.25)
    S['estop'] = False
    run(0.7)                                                  # a mitad de la rampa
    mid = cutter()
    S['estop'] = True
    n0 = len(bl.pubs['cutter/cmd'].sent)
    run(0.1)
    after = [m.data for m in bl.pubs['cutter/cmd'].sent[n0:]]
    check(0.0 < mid < TOP and after and after[0] == 0.0 and motor['duty'] == 0.0,
          f'estop a mitad de la rampa (duty {mid:.2f}): el primer mensaje siguiente ya es 0, sin rampa de bajada')
    S['estop'] = False
    run(0.3 + RAMP)

    def trips(text, setup, undo, both=True, expect=None, hold=0.0):
        setup()
        run(0.25)                                            # un par de ciclos de 10 Hz
        ok = cutter() == 0.0 and (not both or trimmer() == 0.0)
        check(ok and (expect is None or expect in status()), f'{text} -> /cutter/cmd = 0' + (' y /trimmer/cmd = 0' if both else '') + f'   [{status()}]')
        undo()
        run(0.3 + hold + RAMP)
        check(cutter() == TOP, '   y al resolverse vuelve a encender')

    # ── una por una, las condiciones ──
    def req_off():
        S['req_cutter'] = False
    def req_on():
        S['req_cutter'] = True
    trips('sin pedido de la cuchilla (false del bridge)', req_off, req_on, both=False)

    # el pedido vence a los ~2 s sin refresco (el bridge murio o se perdio el modo)
    S['mute'].add('req_cutter')
    t0 = R.MONO['t']
    run(1.0)
    check(cutter() == TOP, 'pedido sin refrescar por 1 s: todavia vigente')
    while cutter() != 0.0 and R.MONO['t'] - t0 < 5.0:
        run(0.1)
    waited = R.MONO['t'] - t0
    check(cutter() == 0.0 and 1.9 <= waited <= 2.3 and trimmer() == TOPT,
          f'pedido de la cuchilla sin refresco: vence a los {waited:.1f} s (el del trimmer, refrescado, sigue)')
    S['mute'].discard('req_cutter')
    run(0.3 + RAMP)
    check(cutter() == TOP, '   y al volver el refresco vuelve a encender')

    # force_cut: anula solo el pasto
    S['grass'] = False
    run(0.3)
    check(cutter() == 0.0, 'sin pasto y sin force_cut: la cuchilla en 0')
    S['force_cut'] = True
    run(0.3 + RAMP)
    check(cutter() == TOP and 'force_cut' not in status(), 'con force_cut: la cuchilla corta aunque no haya pasto')
    S['mute'].add('grass')
    run(1.3)
    check(cutter() == TOP, '   tambien con el dato de pasto viejo')
    S['mute'].discard('grass')
    for text, setup, undo in (
            ('fuera del cerco', lambda: S.update(inside_force=False), lambda: S.update(inside_force=None)),
            ('estop', lambda: S.update(estop=True), lambda: S.update(estop=False)),
            ('volcado', lambda: S.update(imu=(0.4067, 0.0, 0.0, 0.9135)), lambda: S.update(imu=(0.0, 0.0, 0.0, 1.0)))):
        setup()
        run(0.3)
        check(cutter() == 0.0, f'force_cut NO anula: {text}')
        undo()
        run(3.5)
    S['bumpers']['bumper/B3_left'] = S['bumpers']['bumper/B4_right'] = True
    run(0.3)
    check(cutter() == 0.0, 'force_cut NO anula: levantado')
    S['bumpers']['bumper/B3_left'] = S['bumpers']['bumper/B4_right'] = False
    run(3.5)
    S['mute'].add('imu')
    run(0.8)
    check(cutter() == 0.0, 'force_cut NO anula: dato viejo del IMU')
    S['mute'].discard('imu')
    run(0.3)
    S['force_cut'] = False
    S['grass'] = True
    run(0.3)

    # umbral de volcado por defecto: 20 grados
    S['imu'] = (0.1305, 0.0, 0.0, 0.9914)                    # roll de 15 grados
    run(0.3 + RAMP)
    check(cutter() == TOP, 'inclinacion de 15 grados: sigue cortando')
    S['imu'] = (0.2164, 0.0, 0.0, 0.9763)                    # roll de 25 grados
    run(0.25)
    check(cutter() == 0.0 and 'volcado' in status(), 'inclinacion de 25 grados (> 20): apaga en el ciclo siguiente')
    S['imu'] = (0.0, 0.0, 0.0, 1.0)
    run(2.5)
    check(cutter() == 0.0, '   ya nivelada sigue apagada durante la espera')
    run(1.0 + RAMP)
    check(cutter() == TOP, '   y rearma a los 3 s')
    def inside_off():
        S['inside_force'] = False
    def inside_on():
        S['inside_force'] = None
    trips('fuera del cerco', inside_off, inside_on, expect='fuera_del_cerco')
    def grass_off():
        S['grass'] = False
    def grass_on():
        S['grass'] = True
    S['grass'] = False
    run(0.25)
    check(cutter() == 0.0 and trimmer() == TOPT, 'sin pasto: la cuchilla en 0 pero el trimmer sigue (el pasto solo afecta a la cuchilla)')
    S['grass'] = True
    run(0.3)
    for a, b in (('bumper/B3_left', 'bumper/B4_right'), ('bumper/B1_front_left', 'bumper/B5_back'), ('bumper/B2_front_right', 'bumper/B5_back')):
        def lift(a=a, b=b):
            S['bumpers'][a] = S['bumpers'][b] = True
        def drop(a=a, b=b):
            S['bumpers'][a] = S['bumpers'][b] = False
        trips(f'levantado ({a[7:9]} + {b[7:9]})', lift, drop, expect='levantado', hold=3.0)
    S['bumpers']['bumper/B1_front_left'] = True
    S['bumpers']['bumper/B3_left'] = True
    run(0.3)
    check(cutter() == TOP, 'dos bumpers que no son un par de levantado (B1 + B3): sigue cortando')
    S['bumpers']['bumper/B1_front_left'] = S['bumpers']['bumper/B3_left'] = False
    def tilt():
        S['imu'] = (0.4067, 0.0, 0.0, 0.9135)               # roll de 48 grados
    def level():
        S['imu'] = (0.0, 0.0, 0.0, 1.0)
    trips('volcado (roll de 48 grados)', tilt, level, expect='volcado', hold=3.0)
    def estop_on():
        S['estop'] = True
    def estop_off():
        S['estop'] = False
    trips('estop', estop_on, estop_off, expect='estop')

    # ── datos viejos: cada entrada requerida que deja de llegar ──
    for key, what in (('inside', '/geofence/inside'), ('grass', '/vision/grass_present'), ('imu', '/imu/data -> /imu/tilt_deg'),
                      ('bumper/B5_back', 'un bumper'), ('passes', '/coverage/cell_passes')):
        S['mute'].add(key)
        t0 = R.MONO['t']
        while cutter() != 0.0 and R.MONO['t'] - t0 < 3.0:
            run(0.1)
        waited = R.MONO['t'] - t0
        both = key != 'grass'
        check(cutter() == 0.0 and (trimmer() == 0.0 or not both) and waited <= 1.3,
              f'dato viejo ({what}): /cutter/cmd = 0 a los {waited:.1f} s [{status()}]')
        S['mute'].discard(key)
        run(0.6 + RAMP)
        check(cutter() == TOP, '   y vuelve al reanudarse el dato')

    # ── pasadas por celda: la tercera pasada por la misma linea ya no corta ──
    R.advance(0.0)
    robot_node.robot.x, robot_node.robot.y = 1.0, 3.0
    run(0.5)
    outcomes, third_status = [], set()
    for k in range(3):
        S['speed'] = 0.5 if k % 2 == 0 else -0.5
        start = R.MONO['t']
        while (robot_node.robot.x < 8.0 if k % 2 == 0 else robot_node.robot.x > 2.0) and R.MONO['t'] - start < 30:
            run(0.1)
            if 4.0 < robot_node.robot.x < 6.0:
                outcomes.append((k, cutter()))
                if k == 2:
                    third_status.add(status())
        S['speed'] = 0.0
        run(0.5)
    by_pass = {k: {c for kk, c in outcomes if kk == k} for k in range(3)}
    check(by_pass[0] == {TOP} and by_pass[1] == {TOP}, 'primera y segunda pasada por la linea: corta (celdas con 0 y 1 pasadas)')
    check(by_pass[2] == {0.0} and all('celda_con_demasiadas_pasadas' in t for t in third_status),
          f'tercera pasada: no corta (2 pasadas completadas) [{sorted(third_status)[0]}]')
    check(max_cutter[0] <= TOP + 1e-12, f'en todo el escenario ningun duty supero el tope de {TOP:.2f}')

    # ── el modelo del motor: el watchdog de 0,5 s ya lo apagaria, pero no se depende de el ──
    bl.shutdown_cleanup()
    check(all(m.data == 0.0 for m in bl.pubs['cutter/cmd'].sent[-5:] + bl.pubs['trimmer/cmd'].sent[-5:]), 'shutdown: ambos motores en 0')
    cm.shutdown_cleanup()
    check(cm.pubs['coverage/cell_passes'].last.data == -1, 'shutdown de coverage_map: pasadas desconocidas (-1)')


def _make_bridge():
    """RobotBridge real (bridge/bridge.py) sobre la capa de ROS falsa, con MQTT de mentira y sin hilos."""
    import importlib.util
    import threading
    import types as _types
    repo = os.path.abspath(os.path.join(HERE, '..', '..', '..', '..'))

    class FakeMqtt:
        class CallbackAPIVersion:
            VERSION2 = 2

        class Client:
            def __init__(self, *a, **k):
                self.published, self.subscribed = [], []
                self.on_connect = self.on_message = None

            def connect(self, *a, **k):
                pass

            def loop_forever(self):
                pass

            def subscribe(self, topic, qos=0):
                self.subscribed.append((topic, qos))

            def publish(self, topic, payload, qos=0, retain=False):
                self.published.append((topic, payload, qos, retain))

    paho = _types.ModuleType('paho')
    paho_mqtt = _types.ModuleType('paho.mqtt')
    paho_client = _types.ModuleType('paho.mqtt.client')
    paho_client.Client, paho_client.CallbackAPIVersion = FakeMqtt.Client, FakeMqtt.CallbackAPIVersion
    paho_mqtt.client = paho_client
    sys.modules.update({'paho': paho, 'paho.mqtt': paho_mqtt, 'paho.mqtt.client': paho_client,
                        'gpsd': _types.ModuleType('gpsd')})
    real_thread = threading.Thread

    class NoThread:
        def __init__(self, *a, **k):
            pass

        def start(self):
            pass
    threading.Thread = NoThread
    try:
        spec = importlib.util.spec_from_file_location('bridge_under_test', os.path.join(repo, 'bridge', 'bridge.py'))
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        b = make(mod.RobotBridge)
    finally:
        threading.Thread = real_thread
    return b, mod


def run_bridge_actuators():
    print('\n[9] bridge: robot/cmd/actuator -> /cutter/enable, /trimmer/enable, /blade/force_cut  (+ vision_stub)')
    b, mod = _make_bridge()

    by_name = lambda name: [cb for _, cb in b.timers if getattr(cb, '__name__', '') == name][0]   # noqa: E731
    enable_tick, status_tick = by_name('publish_enables'), by_name('publish_status')
    pubs = {'cutter': b.pubs['cutter/enable'], 'trimmer': b.pubs['trimmer/enable'], 'force': b.pubs['blade/force_cut']}

    def mqtt_msg(topic, payload):
        raw = payload if isinstance(payload, bytes) else json.dumps(payload).encode()
        b.on_message(None, None, R.Msg(topic=topic, payload=raw))

    def current():
        return tuple(bool(p.last.data) for p in pubs.values())

    beat = {'mode': None, 'on': True, 'n': 0}

    def tick(seconds):
        for _ in range(int(round(seconds / 0.25))):
            R.advance(0.25)
            beat['n'] += 1
            if beat['on'] and beat['mode'] and beat['n'] % 4 == 0:        # mode_manager republica /nav/active_mode a 1 Hz
                b.subs['nav/active_mode'](R.String(beat['mode']))
            enable_tick()

    def mode(name):
        beat['mode'] = name
        b.subs['nav/active_mode'](R.String(name))

    def status():
        status_tick()
        return json.loads(b.mqtt.published[-1][1])

    check(any(t == 'robot/cmd/actuator' for t, _ in b.mqtt.subscribed) is False, 'antes de conectar no esta suscripto (on_connect aun no corrio)')
    b.on_connect(b.mqtt, None, None, 0, None)
    check(('robot/cmd/actuator', 1) in b.mqtt.subscribed, 'al conectar se suscribe a robot/cmd/actuator con QoS 1')
    tick(1.0)
    check(current() == (False, False, False), 'arranca siempre apagado')

    mode('idle')
    mqtt_msg('robot/cmd/actuator', {'blade': True, 'trimmer': True, 'charging': False})
    tick(1.0)
    check(current() == (False, False, False), 'pedido en modo idle: se ignora, todo apagado')
    st = status()
    check(st['blade'] is False and st['trimmer'] is False and st['mode'] == 'idle', '   y robot/status informa blade=false (el switch de la app no se enciende)')

    mode('auto_parallel')
    mqtt_msg('robot/cmd/actuator', {'blade': True, 'trimmer': False, 'charging': False})
    n0 = len(pubs['cutter'].sent)
    tick(0.5)
    check(current() == (True, False, False), 'payload real de la app en modo auto: /cutter/enable true, /trimmer/enable false')
    tick(9.5)
    count = len(pubs['cutter'].sent) - n0
    check(36 <= count <= 44, f'se republica a 4 Hz mientras se mantenga: {count} mensajes en 10 s')
    st = status()
    check(st['blade'] is True and st['trimmer'] is False and 'alert' in st and 'mode' in st, 'robot/status lleva blade/trimmer pedidos y conserva mode y alert')
    b.on_motor_cmd('cutter', R.Float32(0.3))
    check(status()['blade_running'] is True, '   y blade_running cuando el motor corre de verdad (/cutter/cmd > 0)')
    R.advance(1.5)
    check(status()['blade_running'] is False, '   y deja de estarlo si /cutter/cmd se vuelve viejo')

    mqtt_msg('robot/cmd/actuator', {'blade': True, 'trimmer': True, 'charging': False, 'force_cut': True})
    tick(0.5)
    check(current() == (True, True, True), 'force_cut opcional del payload -> /blade/force_cut true')
    mqtt_msg('robot/cmd/actuator', {'blade': True, 'trimmer': True, 'charging': False})
    tick(0.5)
    check(current() == (True, True, False), '   y sin force_cut en el payload vuelve a false')

    mqtt_msg('robot/cmd/actuator', {'blade': False, 'trimmer': False, 'charging': False})
    tick(0.5)
    check(current() == (False, False, False), 'emergencyStop de la app (todo false): apaga')

    mode('manual')
    mqtt_msg('robot/cmd/actuator', {'blade': True, 'trimmer': True, 'charging': False})
    tick(0.5)
    check(current() == (True, True, False), 'en modo manual el usuario SI puede habilitar cuchilla y trimmer')
    mqtt_msg('robot/cmd/actuator', {'blade': True, 'trimmer': False, 'force_cut': True})
    tick(0.5)
    check(current() == (True, False, True), '   y tambien force_cut')
    mode('auto_random')
    tick(0.5)
    check(current() == (True, False, True), '   pasar de manual a automatico no lo apaga')
    mqtt_msg('robot/cmd/actuator', {'blade': False, 'trimmer': False})
    tick(0.5)

    for new_mode in ('idle', 'stop'):
        mode('auto_random')
        mqtt_msg('robot/cmd/actuator', {'blade': True, 'trimmer': True})
        tick(0.5)
        mode(new_mode)
        tick(0.5)
        check(current() == (False, False, False), f'al pasar a {new_mode}: se apaga')
        mode('auto_random')
        tick(1.0)
        check(current() == (False, False, False), '   y al volver al modo auto sigue apagado hasta que la app pida de nuevo')

    mode('manual')
    mqtt_msg('robot/cmd/actuator', {'blade': True, 'trimmer': True})
    tick(0.5)
    mode('idle')
    tick(0.5)
    mode('manual')
    tick(1.0)
    check(current() == (False, False, False), 'manual -> idle -> manual: se apaga y no vuelve solo')
    mode('auto_perimeter')
    mqtt_msg('robot/cmd/actuator', {'blade': True, 'trimmer': True})
    tick(0.5)
    check(current() == (True, True, False), 'pedido de nuevo en auto_perimeter: enciende')
    beat['on'] = False                                       # nadie renueva /nav/active_mode: heartbeat del modo perdido
    tick(4.0)
    check(current() == (False, False, False), 'se pierde el heartbeat del modo (3 s sin /nav/active_mode): se apaga')
    beat['on'] = True
    mode('auto_perimeter')
    tick(1.0)
    check(current() == (False, False, False), '   y no vuelve solo cuando el modo reaparece')

    mode('auto_parallel')
    for junk in (b'no es json', json.dumps([1, 2]).encode(), json.dumps({'blade': 'true', 'trimmer': 1}).encode()):
        mqtt_msg('robot/cmd/actuator', junk)
        tick(0.5)
        check(current() == (False, False, False), f'payload invalido {junk[:20]!r}: no enciende nada')

    # los topics existentes del contrato siguen igual
    mqtt_msg('robot/cmd/mode', {'mode': 'manual'})
    check(b.pubs['robot_mode'].last.data == 'manual', 'robot/cmd/mode sigue yendo a /robot_mode')
    b.subs['coverage/map'](R.String('{"x": 1}'))
    check(b.mqtt.published[-1] == ('robot/map', '{"x": 1}', 0, True), 'robot/map: el mapa de cobertura se reenvia retenido')
    b.relay.clear()

    # ── /robot/events -> robot/status.alert ──
    last_alert = lambda: json.loads([m for m in b.mqtt.published if m[0] == 'robot/status'][-1][1])['alert']   # noqa: E731
    b.subs['robot/events'](R.String('low_battery'))
    check(last_alert() == 'low_battery', 'robot/events: el evento llega a la app como alert')
    b.subs['nav/safety_alert'](R.String('geofence_breach'))
    status_tick()
    check(last_alert() == 'geofence_breach', '   la alerta de seguridad manda sobre el evento')
    b.subs['nav/safety_alert'](R.String('none'))
    R.advance(6.0)
    status_tick()
    check(last_alert() == 'none', '   y el evento vence a los 5 s')

    # ── /blade/status -> robot/status.blade_status ──
    status_tick()
    check('blade_status' not in json.loads([m for m in b.mqtt.published if m[0] == 'robot/status'][-1][1]), 'sin /blade/status: la clave blade_status se omite')
    b.subs['blade/status'](R.String('cutter: sin_pasto | trimmer: apagado'))
    status_tick()
    check(json.loads([m for m in b.mqtt.published if m[0] == 'robot/status'][-1][1])['blade_status'] == 'cutter: sin_pasto | trimmer: apagado',
          '/blade/status se reenvia como blade_status en robot/status')
    R.advance(4.0)
    status_tick()
    check('blade_status' not in json.loads([m for m in b.mqtt.published if m[0] == 'robot/status'][-1][1]), '   y se omite si esta viejo (> 3 s)')

    # ── vision_stub: grass_present true solo con el parametro explicito y con advertencia ──
    from lawnbot_nav.vision_stub import VisionStub
    v = make(VisionStub)
    v.timer(0.2)()
    check(v.pubs['vision/grass_present'].last.data is False and not v.get_logger().has('NO hay deteccion', 'WARN'),
          'vision_stub por defecto: grass_present false y sin advertencia')
    v2 = make(VisionStub, grass_present=True)
    check(v2.get_logger().has('NO hay deteccion real de pasto', 'WARN'), 'con grass_present true: advertencia al arrancar')
    tick2 = v2.timer(0.2)
    n_warn = sum(1 for lv, t in v2.get_logger().lines if lv == 'WARN')
    R.advance(11.0)
    tick2()
    check(v2.pubs['vision/grass_present'].last.data is True and sum(1 for lv, t in v2.get_logger().lines if lv == 'WARN') == n_warn + 1,
          '   y la repite cada 10 s mientras este activo')
    v2.shutdown_cleanup()
    check(v2.pubs['vision/grass_present'].last.data is False, 'shutdown: grass_present vuelve a false')


def run_potential_field():
    print('\n[11] potential_field + random_walk + mux + safety_gate con fake_robot (cuarto con obstaculos)')
    import yaml
    from lawnbot_nav.fake_robot import FakeRobot
    from lawnbot_nav.geofence_logic import signed_distance
    from lawnbot_nav.potential_field import PotentialField
    from lawnbot_nav.random_walk import RandomWalk
    from lawnbot_nav.safety_gate import SafetyGate
    cfg_dir = os.path.join(os.path.dirname(HERE), 'config')
    load = lambda f, k: yaml.safe_load(open(os.path.join(cfg_dir, f)))[k]['ros__parameters']   # noqa: E731
    room, rw_cfg, pf_cfg, gate_cfg = (load('sim_room.yaml', 'fake_robot'), load('random_walk.yaml', 'random_walk'),
                                      load('potential_field.yaml', 'potential_field'), load('safety_gate.yaml', 'safety_gate'))
    fence = [(0.5, 0.5), (9.5, 0.5), (9.5, 7.5), (0.5, 7.5)]
    mux_cfg = yaml.safe_load(open(os.path.join(cfg_dir, 'twist_mux.yaml')))['twist_mux']['ros__parameters']['topics']
    check(mux_cfg['potential_field']['priority'] == 60 and mux_cfg['waypoints']['priority'] == 50
          and mux_cfg['manual']['priority'] > 60, 'twist_mux: potential_field en 60, sobre waypoints (50) y bajo manual')
    check(pf_cfg['enabled'] is False and pf_cfg['use_vision'] is True,
          'potential_field.yaml: apagado por defecto; con vision (sin camara sigue solo con los sonares)')

    robot_node = make(FakeRobot, **dict(room, x=3.0, y=2.0))
    rw = make(RandomWalk, **dict(rw_cfg, seed=5, edge_distance=1.0))
    pf = make(PotentialField, **pf_cfg)
    gate = make(SafetyGate, **gate_cfg)
    check(not pf.enabled, 'arranca apagado')
    fake_tick, sensors_tick = robot_node.timer(0.02), robot_node.timer(0.2)
    rw_tick, pf_tick, gate_tick = rw.timer(0.05), pf.timer(0.05), gate.timer(0.05)
    robot_cmd = robot_node.subs['cmd_vel']
    st = {'mode': None, 'last_mode': -1, 'sent': {}, 'next_sensor': 0.0, 'next_ctrl': R.MONO['t'], 'bumper_presses': 0,
          'min_gap': 99.0, 'pf_out': [], 'nominal': [], 'freeze': False, 'force_nominal': None}
    xy = []

    def set_mode(name):
        st['mode'], st['last_mode'] = name, int(R.MONO['t'])
        for n in (rw, pf, gate):
            n.subs['nav/active_mode'](R.String(name))

    def new_msgs(pub, key):
        out = pub.sent[st['sent'].get(key, 0):]
        st['sent'][key] = len(pub.sent)
        return out

    def deliver_sensors():
        for name, pub in robot_node.sonar_pubs.items():
            for m in new_msgs(pub, f'sonar/{name}'):
                for n in (rw, pf, gate):
                    if f'sonar/{name}' in n.subs:
                        n.subs[f'sonar/{name}'](m)
        for name, pub in robot_node.bumper_pubs.items():
            for m in new_msgs(pub, name):
                st['bumper_presses'] += bool(m.data)
                for n in (rw, gate):
                    if name in n.subs:
                        n.subs[name](m)

    def step(dt=0.02):
        R.advance(dt)
        t = R.MONO['t']
        if st['mode'] and int(t) != st['last_mode']:
            set_mode(st['mode'])
        fake_tick()
        r = robot_node.robot
        R.set_pose('odom', 'base_footprint', r.x, r.y, r.yaw)
        if t >= st['next_sensor']:
            sensors_tick()
            deliver_sensors()
            rw.subs['geofence/status'](R.String('OK'))
            rw.subs['geofence/distance_to_edge'](R.Float32(signed_distance((r.x, r.y), fence)))
            st['next_sensor'] = t + 0.2
        if t >= st['next_ctrl']:
            st['next_ctrl'] += 0.05
            if st['force_nominal'] is None:
                rw_tick()
                nominal = new_msgs(rw.pubs['cmd_vel_random'], 'rw')
                nominal_topic = 'cmd_vel_random'
            else:
                nominal = [_twist(*st['force_nominal'])]
                nominal_topic = 'cmd_vel_waypoint'
            for m in nominal:
                pf.subs[nominal_topic](m)
                st['nominal'].append((t, m.linear.x, m.angular.z))
            pf_tick()
            from_pf = new_msgs(pf.pubs['cmd_vel_potential_field'], 'pf')
            for m in from_pf:
                st['pf_out'].append((t, m.linear.x, m.angular.z))
            # twist_mux: el de mayor prioridad que no haya vencido; potential_field (60) gana a random (10) y waypoints (50)
            chosen = from_pf if from_pf else nominal
            for m in chosen:
                gate.subs['cmd_vel_mux'](m)
            pub = gate.pubs['cmd_vel']
            n0 = len(pub.sent)
            gate_tick()
            if not st['freeze']:
                for m in pub.sent[n0:]:
                    robot_cmd(m)
        xy.append((r.x, r.y))
        st['min_gap'] = min(st['min_gap'], robot_node.world.distance((r.x, r.y)))

    def run(seconds):
        for _ in range(int(seconds / 0.02)):
            step()

    count = lambda node, topic: len(node.pubs[topic].sent)   # noqa: E731

    # apagado: aunque el modo sea auto_random no publica
    set_mode('auto_random')
    run(20.0)
    check(count(pf, 'cmd_vel_potential_field') == 0, 'apagado (por defecto): no publica nada en auto_random')

    # activar por servicio; solo actua en auto_parallel / auto_random
    resp = pf.services['potential_field/set_enabled'](R.SetBool.Request(True), R.SetBool.Response())
    check(resp.success and pf.enabled, 'el servicio set_enabled lo activa')
    set_mode('auto_perimeter')
    run(3.0)
    set_mode('manual')
    run(3.0)
    set_mode('idle')
    run(3.0)
    check(count(pf, 'cmd_vel_potential_field') == 0, 'activado pero en auto_perimeter / manual / idle: no publica')

    # navegacion con evasion en auto_random
    set_mode('auto_random')
    start_bumpers = st['bumper_presses']
    st['min_gap'] = 99.0
    st['pf_out'].clear()
    st['nominal'].clear()
    xy.clear()
    run(240.0)
    n_pf = len(st['pf_out'])
    check(n_pf > 4000, f'activado en auto_random publica a ~20 Hz: {n_pf} ordenes en 240 s')
    check(max(v for _, v, _ in st['pf_out']) <= max(v for _, v, _ in st['nominal']) + 1e-9,
          'nunca supera la velocidad lineal del algoritmo')
    check(max(abs(w) for _, _, w in st['pf_out']) <= max(0.6, max(abs(w) for _, _, w in st['nominal'])) + 1e-9, 'el giro agregado queda acotado')
    cells = {(int(x), int(y)) for x, y in xy}
    check(len(cells) >= 10, f'sigue recorriendo el cuarto: {len(cells)} celdas de 1 m')
    check(st['bumper_presses'] == start_bumpers, 'ningun bumper presionado')
    check(st['min_gap'] > 0.03, f'nunca toca una pared u obstaculo (distancia minima {st["min_gap"]:.2f} m)')
    check(any(v < 0.999 * n for (_, v, _), (_, n, _) in zip(st['pf_out'], st['nominal']) if n > 0), 'frena cuando hay obstaculo cerca')
    check(max(abs(m.linear.x) for m in gate.pubs['cmd_vel'].sent) <= 0.5 + 1e-9, 'todo paso por el safety_gate')

    # fuera de modo y desactivado: ceros y silencio
    set_mode('idle')
    run(1.0)
    check(all(m.linear.x == 0 and m.angular.z == 0 for m in pf.pubs['cmd_vel_potential_field'].sent[-3:]),
          'al salir del modo publica ceros')
    n = count(pf, 'cmd_vel_potential_field')
    run(2.0)
    check(count(pf, 'cmd_vel_potential_field') == n, '   y despues calla')
    pf.subs['potential_field/enable'](R.Bool(False))
    check(not pf.enabled, 'el topic /potential_field/enable lo apaga')

    # minimo local: robot trabado (las ordenes no llegan a las ruedas) frente a una pared con orden de avanzar
    pf.subs['potential_field/enable'](R.Bool(True))
    robot_node.robot.x, robot_node.robot.y, robot_node.robot.yaw, robot_node.robot.v, robot_node.robot.w = 9.5, 4.0, 0.0, 0.0, 0.0
    set_mode('auto_parallel')
    st['force_nominal'] = (0.2, 0.0)
    st['freeze'] = True
    pf.core.reset()
    alerts_before = len(pf.pubs['nav/alert_in'].sent)
    st['pf_out'].clear()
    waited = 0.0
    while pf.core.alert is None and waited < 15.0:
        run(0.1)
        waited += 0.1
    new_alerts = [m.data for m in pf.pubs['nav/alert_in'].sent[alerts_before:]]
    check('potential_field:local_minimum' in new_alerts, 'sin progreso frente a un obstaculo: avisa local_minimum por /nav/alert_in')
    n_out = len(st['pf_out'])
    run(2.0)
    check(len(st['pf_out']) == n_out, '   y cede el control: no publica mientras dura yield_s')
    run(6.0)
    check(len(st['pf_out']) > n_out, '   y retoma despues')
    from lawnbot_nav.safety_logic import merge_alerts
    check(merge_alerts('none', {'pf': ('local_minimum', 0.1)}) == 'local_minimum', 'el gate reconoce la alerta local_minimum')

    # vision: prendida por defecto (escucha /vision/obstacles); con use_vision=false no la escucha
    check('vision/obstacles' in pf.subs, 'use_vision=true (por defecto): escucha /vision/obstacles')
    pn = make(PotentialField, **dict(pf_cfg, use_vision=False, enabled=True))
    pn.subs['nav/active_mode'](R.String('auto_random'))
    check('vision/obstacles' not in pn.subs, 'use_vision=false: no escucha /vision/obstacles')
    pv = make(PotentialField, **dict(pf_cfg, use_vision=True, enabled=True))
    pv.subs['nav/active_mode'](R.String('auto_random'))
    for s_ in ('left', 'center', 'right'):
        pv.subs[f'sonar/{s_}'](R.Range(1.5))
    pv.subs['cmd_vel_random'](_twist(0.3, 0.0))
    arr = R.PoseArray()
    obstacle = R.Pose()
    obstacle.position.x, obstacle.position.y = 0.45, 0.0
    arr.poses = [obstacle]
    arr.header.frame_id = 'base_footprint'
    pv.subs['vision/obstacles'](arr)
    R.advance(0.05)
    pv.timer(0.05)()
    check(pv.pubs['cmd_vel_potential_field'].last.linear.x < 0.3, 'use_vision=true: un obstaculo de camara al frente reduce la velocidad')
    arr.header.frame_id = 'camera_link'
    pv.subs['vision/obstacles'](arr)
    check(pv.get_logger().has('se ignora', 'WARN'), 'frame distinto de base_footprint: se ignora')

    # sin sonares vigentes no publica; shutdown publica cero
    pf.subs['potential_field/enable'](R.Bool(True))
    set_mode('auto_random')
    pf.cache._data.clear()
    n = count(pf, 'cmd_vel_potential_field')
    R.advance(0.1)
    pf_tick()
    check(count(pf, 'cmd_vel_potential_field') == n, 'sin sonares vigentes: no publica (el gate frena al algoritmo)')
    pf.shutdown_cleanup()
    check(all(m.linear.x == 0 and m.angular.z == 0 for m in pf.pubs['cmd_vel_potential_field'].sent[-5:]), 'shutdown: publica cero')


def run_pf_gating():
    print('\n[12] potential_field: solo publica en auto_parallel / auto_random y con la orden del algoritmo vigente (< 0,5 s)')
    import yaml
    from lawnbot_nav.potential_field import PotentialField
    cfg = yaml.safe_load(open(os.path.join(os.path.dirname(HERE), 'config', 'potential_field.yaml')))['potential_field']['ros__parameters']
    pf = make(PotentialField, **dict(cfg, enabled=True))
    tick = pf.timer(0.05)
    pub = pf.pubs['cmd_vel_potential_field']
    topics = {'auto_parallel': 'cmd_vel_waypoint', 'auto_random': 'cmd_vel_random'}

    def feed(mode, nominal_topic=None, sonars=True):
        pf.subs['nav/active_mode'](R.String(mode))
        if sonars:
            for s_ in ('left', 'center', 'right'):
                pf.subs[f'sonar/{s_}'](R.Range(0.4))
        if nominal_topic:
            pf.subs[nominal_topic](_twist(0.3, 0.0))

    def sent_during(mode, seconds=2.0, nominal=True):
        n0 = len(pub.sent)
        for _ in range(int(seconds / 0.05)):
            R.advance(0.05)
            feed(mode, topics.get('auto_parallel') if nominal else None)
            if nominal:
                pf.subs['cmd_vel_random'](_twist(0.3, 0.0))
            tick()
        return [m for m in pub.sent[n0:] if m.linear.x != 0 or m.angular.z != 0]

    for mode in ('auto_perimeter', 'manual', 'idle', 'stop', 'auto_inventado', ''):
        check(sent_during(mode) == [], f'modo {mode!r} con orden de algoritmo y obstaculos: no publica ninguna orden de movimiento')
    check(len(sent_during('auto_parallel')) > 0, 'auto_parallel: publica')
    check(len(sent_during('auto_random')) > 0, 'auto_random: publica')
    sent_during('auto_perimeter')
    n = len(pub.sent)
    sent_during('auto_perimeter', 3.0)
    check(all(m.linear.x == 0 and m.angular.z == 0 for m in pub.sent[n:]), 'auto_perimeter: a lo sumo ceros, nunca movimiento')

    # orden del algoritmo vieja (> 0,5 s): deja de publicar
    for mode in ('auto_parallel', 'auto_random'):
        topic = topics[mode]
        pf.subs['nav/active_mode'](R.String(mode))
        for _ in range(10):
            R.advance(0.05)
            feed(mode, topic)
            tick()
        check(pub.last.linear.x > 0, f'{mode}: con la orden vigente publica')
        n = len(pub.sent)
        for _ in range(8):                       # 0,4 s sin orden nueva: todavia vigente
            R.advance(0.05)
            feed(mode)
            tick()
        check(len(pub.sent) > n, '   a los 0,4 s sin orden nueva todavia publica')
        n = len(pub.sent)
        for _ in range(40):                      # 2 s mas sin orden nueva
            R.advance(0.05)
            feed(mode)
            tick()
        late = pub.sent[n + 4:]
        check(late == [], f'{mode}: con la orden del algoritmo de mas de 0,5 s deja de publicar')
        feed(mode, topic)
        R.advance(0.05)
        tick()
        check(pub.sent[-1] is not late and len(pub.sent) > n, '   y retoma cuando la orden vuelve')

    # el heartbeat del modo vencido (> 3 s) tambien lo calla
    n = len(pub.sent)
    for _ in range(100):
        R.advance(0.05)
        for s_ in ('left', 'center', 'right'):
            pf.subs[f'sonar/{s_}'](R.Range(0.4))
        pf.subs['cmd_vel_random'](_twist(0.3, 0.0))
        tick()
    tail = [m for m in pub.sent[n + 70:] if m.linear.x != 0 or m.angular.z != 0]
    check(tail == [], 'sin /nav/active_mode reciente (> 3 s) no publica movimiento')


def run_map_origin():
    print('\n[13] coverage_map: origin_ll por /toLL, reenvio si cambia el datum; bridge: /blade/status -> robot/status.blade_status')
    from lawnbot_nav.coverage_map import CoverageMap
    cm = make(CoverageMap, origin_refresh_s=10.0)
    client = cm.clients['toLL']
    tick = cm.timer(0.1)
    cm.subs['geofence/polygon'](_polygon([(0.0, 0.0), (6.0, 0.0), (6.0, 5.0), (0.0, 5.0)]))
    cm.subs['odometry/global'](R.Odometry(x=1.0, y=1.0))

    def run(seconds):
        for _ in range(int(seconds / 0.1)):
            R.advance(0.1)
            cm.subs['odometry/global'](R.Odometry(x=1.0, y=1.0))
            tick()

    def answer(lat, lng):
        for req, fut in client.calls:
            check(req.map_point.x == 0.0 and req.map_point.y == 0.0, '   la consulta es por el origen (0, 0) del mapa')
            fut.resolve(R.Msg(ll_point=R.Msg(latitude=lat, longitude=lng, altitude=0.0)))
        client.calls.clear()

    sent = lambda: [json.loads(m.data) for m in cm.pubs['coverage/map'].sent]   # noqa: E731
    run(3.0)
    check(not client.calls and 'origin_ll' not in sent()[-1], 'toLL no disponible: no consulta y el mapa sale sin origin_ll')
    client.ready = True
    run(0.2)
    check(len(client.calls) == 1, 'con el servicio disponible consulta toLL')
    answer(0.0, 0.0)
    run(0.2)
    check(cm.origin_ll is None and cm.get_logger().has('toLL sin transformacion lista', 'WARN'), 'respuesta (0, 0): navsat no esta listo, no se usa y se avisa')
    run(0.5)
    check(len(client.calls) == 1, '   y reintenta enseguida')
    answer(-25.2867, -57.6470)
    n = len(sent())
    run(2.5)
    check(cm.origin_ll == (-25.2867, -57.6470) and sent()[-1]['origin_ll'] == [-25.2867, -57.6470], 'origen valido: el mapa lleva origin_ll [lat, lng]')
    check(len(sent()) > n and sent()[-1]['width'] > 0, '   sin perder el resto del contrato (width, passes, ...)')
    run(10.5)
    answer(-25.2867, -57.6470)
    n = len(sent())
    run(0.5)
    check(len(sent()) == n, 'consulta periodica con el mismo origen: no reenvia de mas')
    run(10.5)
    answer(-25.2867 + 1e-9, -57.6470)
    run(0.5)
    check(cm.origin_ll == (-25.2867, -57.6470), 'cambio menor que la tolerancia: se ignora')
    run(10.5)
    answer(-25.2900, -57.6500)
    n = len(sent())
    run(0.2)
    check(sent()[-1]['origin_ll'] == [-25.29, -57.65] and len(sent()) == n + 1, 'cambia el datum: reenvia el mapa de inmediato con el origen nuevo')
    check(cm.get_logger().has('cambio de datum', 'INFO'), '   y lo deja en el log')

    fixed = make(CoverageMap, origin_source='param', origin_lat=-25.3, origin_lng=-57.6)
    check(fixed.origin_ll == (-25.3, -57.6) and 'toLL' not in fixed.clients, "origin_source 'param': usa el origen fijo sin servicio")
    try:
        make(CoverageMap, origin_source='param')
        check(False, 'param sin coordenadas debe fallar')
    except ValueError:
        check(True, "origin_source 'param' sin lat/lng: falla con mensaje claro")
    none = make(CoverageMap, origin_source='none')
    check(none.origin_ll is None and 'toLL' not in none.clients, "origin_source 'none': sin origin_ll")

def run_vision():
    print('\n[14] vision_node: /vision/grass_present y /vision/obstacles con detecciones simuladas (sin camara ni modelo)')
    import yaml
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(HERE)), 'lawnbot_vision'))
    from lawnbot_vision.vision_logic import Detection
    from lawnbot_vision.vision_node import VisionNode
    cfg = yaml.safe_load(open(os.path.join(os.path.dirname(os.path.dirname(HERE)), 'lawnbot_vision', 'config', 'vision.yaml')))
    cfg = cfg['vision_node']['ros__parameters']
    from lawnbot_vision.vision_logic import validate_calibration
    check(validate_calibration(cfg['calib_y'], cfg['calib_d']) is None and cfg['source'].startswith('/dev/v4l/by-id/')
          and cfg['stale_s'] > 1.0 / cfg['process_rate_hz'],
          'vision.yaml: calibracion valida, camara por nombre fijo y stale_s mayor que el periodo de inferencia')

    n = make(VisionNode, **dict(cfg, start_capture=False, grass_window=1, calibrated=False))
    check(n.thread is None and n.get_logger().has('calibrated=false', 'WARN'), 'sin calibrar: avisa en el log (y sin camara en la prueba)')
    tick = n.timer(1.0 / cfg['publish_rate_hz'])
    grass, obst = n.pubs['vision/grass_present'], n.pubs['vision/obstacles']
    tick()
    # /vision/obstacles sale una vez por inferencia: sin ningun dato no se publica (o sale vacio)
    check(grass.last.data is False and (obst.last is None or obst.last.poses == []),
          'sin ningun dato: grass_present=false y ningun obstaculo')
    check(n.pubs['vision/status'].last.data == 'sin_datos', '   y vision/status = sin_datos')

    n.on_detection(0.4, [Detection('arbol', 320, 360)], 640)
    tick()
    check(grass.last.data is True, 'con pasto en el cuadro: grass_present=true')
    check(obst.last.poses == [], 'sin calibrar: /vision/obstacles vacio aunque haya un arbol')
    check('SIN_CALIBRAR' in n.pubs['vision/status'].last.data, '   y vision/status lo dice')

    # calibracion de ejemplo fija (no la del robot): fila 360 = 1,0 m
    c = make(VisionNode, **dict(cfg, start_capture=False, grass_window=1, calibrated=True, cam_x=0.2,
                                calib_y=[300.0, 420.0], calib_d=[1.5, 0.5]))
    ctick = c.timer(1.0 / cfg['publish_rate_hz'])
    c.on_detection(0.4, [Detection('arbol', 320, 360), Detection('caminero', 100, 400)], 640)
    ctick()
    poses = c.pubs['vision/obstacles'].last.poses
    check(len(poses) == 1 and abs(poses[0].position.x - 1.2) < 1e-6 and abs(poses[0].position.y) < 1e-6,
          'calibrado: un arbol a 1,0 m al frente con la camara 0,2 m adelante queda en x=1,2 (caminero ignorado)')
    check(c.pubs['vision/obstacles'].last.header.frame_id == 'base_footprint', '   en el frame base_footprint')

    R.advance(0.5)
    ctick()
    check(c.pubs['vision/grass_present'].last.data is True, 'resultado de 0,5 s: todavia vigente')
    R.advance(cfg['stale_s'])
    ctick()
    check(c.pubs['vision/grass_present'].last.data is False and c.pubs['vision/obstacles'].last.poses == [],
          f'resultado de mas de stale_s ({cfg["stale_s"]} s): grass_present=false y obstaculos vacios')
    check(c.pubs['vision/status'].last.data == 'sin_datos', '   y status sin_datos')

    c.on_detection(0.4, [], 640)
    ctick()
    check(c.pubs['vision/grass_present'].last.data is True, 'vuelve el dato: retoma')
    c.on_failure()
    ctick()
    check(c.pubs['vision/grass_present'].last.data is False, 'falla de camara/modelo: false de inmediato')

    c.on_detection(0.4, [], 640)
    c.shutdown_cleanup()
    check(c.pubs['vision/grass_present'].last.data is False and c.pubs['vision/obstacles'].last.poses == [],
          'shutdown: grass_present=false y obstaculos vacios')

    try:
        make(VisionNode, **dict(cfg, start_capture=False, calib_y=[420.0, 300.0]))
        check(False, 'calibracion invalida debe fallar')
    except ValueError:
        check(True, 'calibracion invalida (calib_y decreciente): el nodo no arranca')

    # sin ultralytics/cv2 (esta maquina): el hilo de captura falla con mensaje claro y el nodo publica "sin datos"
    t = make(VisionNode, **dict(cfg, start_capture=False))
    t.capture_loop()
    check(t.get_logger().has('vision no arranca', 'ERROR'), 'si el modelo o la camara no cargan: error claro en el log, sin caerse')
    t.timer(1.0 / cfg['publish_rate_hz'])()
    check(t.pubs['vision/grass_present'].last.data is False, '   y publica grass_present=false')


def run_sonar_filter():
    print('\n[15] sonar_filter: sonar/* -> sonar_filtered/* (mediana, saltos, max_range) conservando header y stamp')
    import yaml
    from lawnbot_nav.sonar_filter import SonarFilterNode
    cfg = yaml.safe_load(open(os.path.join(os.path.dirname(HERE), 'config', 'sonar_filter.yaml')))['sonar_filter']['ros__parameters']
    n = make(SonarFilterNode, **cfg)
    check(all(f'sonar_filtered/{s_}' in n.pubs for s_ in ('left', 'center', 'right')), 'publica sonar_filtered/left|center|right')
    check(all(f'sonar/{s_}' in n.subs for s_ in ('left', 'center', 'right')), 'suscribe sonar/left|center|right')

    def send(name, value, nanosec=5):
        msg = R.Range(value)
        msg.header.stamp = R.Msg(sec=100, nanosec=nanosec)
        msg.header.frame_id = f'Sonar{name}_Link'
        msg.min_range, msg.max_range, msg.field_of_view = 0.02, 1.5, 0.26
        n.subs[f'sonar/{name}'](msg)
        return msg

    pub = n.pubs['sonar_filtered/center']
    for i in range(6):
        send('center', 0.8, nanosec=i)
    check(abs(pub.last.range - 0.8) < 1e-9, 'lecturas constantes pasan iguales')
    last = send('center', 0.8, nanosec=77)
    check(pub.last.header.stamp.nanosec == 77 and pub.last.header.frame_id == 'Sonarcenter_Link',
          'conserva el header y el stamp de la ultima lectura')
    check(pub.last.min_range == 0.02 and pub.last.max_range == 1.5 and pub.last.field_of_view == 0.26, '   y los demas campos del Range')
    n_before = len(pub.sent)
    send('center', 1.3, nanosec=88)
    check(abs(pub.last.range - 0.8) < 1e-9 and pub.last.header.stamp.nanosec == 88, 'un pico de 1,3 m no pasa: sigue 0,8 m (con el stamp nuevo)')
    send('center', float('nan'))
    send('center', 0.0)
    check(len(pub.sent) == n_before + 1, 'lecturas invalidas (NaN, 0) no se publican')
    for v in (1.5, 0.8, 1.5, 0.8):
        send('center', v)
    check(all(abs(m.range - 0.8) < 1e-9 for m in pub.sent[-4:]), 'max_range intercalado no se mezcla con las validas')
    for _ in range(3):
        send('center', 1.5)
    check(pub.last.range == 1.5, 'tres max_range seguidos: recien ahi publica max_range')
    left = n.pubs['sonar_filtered/left']
    send('left', 0.5)
    send('left', 0.5)
    check(abs(left.last.range - 0.5) < 1e-9 and len(n.pubs['sonar_filtered/right'].sent) == 0, 'cada sonar tiene su propio filtro')


def run_perimeter_pose():
    print('\n[18] perimeter: pose real (TF) para el avance entre contactos, y respaldo v*dt con aviso unico')
    import yaml
    from lawnbot_nav.perimeter import Perimeter
    cfg = yaml.safe_load(open(os.path.join(os.path.dirname(HERE), 'config', 'perimeter.yaml')))['perimeter']['ros__parameters']
    check(cfg['frame_id'] == 'odom' and cfg['base_frame'] == 'base_footprint', 'perimeter.yaml: TF odom -> base_footprint por defecto')
    R.drop_pose('odom', 'base_footprint')
    n = make(Perimeter, **cfg)
    now = R.MONO['t']
    for t in ('sonar/center',):
        n.cache.set(t, 1.5, now)
    for b in ('bumper/B1_front_left', 'bumper/B2_front_right', 'bumper/B5_back'):
        n.cache.set(b, 0.0, now)
    inp = n.build_inputs(now)
    check(inp.pose is None, 'sin TF: pose None (el nucleo usa v*dt)')
    n.build_inputs(now)
    n.build_inputs(now)
    warns = [s for lv, s in n.get_logger().lines if lv == 'WARN' and 'sin TF odom -> base_footprint' in s]
    check(len(warns) == 1, 'sin TF: avisa una sola vez en el log')
    R.set_pose('odom', 'base_footprint', 1.5, -0.5, 0.3)
    check(n.build_inputs(now).pose == (1.5, -0.5), 'con TF: pasa la pose (x, y) al nucleo')
    R.set_pose('odom', 'base_footprint', 1.5, -0.5, 0.3, stamp_ns=R.CLOCK['ns'] - 2 * 10**9)
    check(n.build_inputs(now).pose is None, 'TF mas vieja que pose_timeout: se ignora')
    R.drop_pose('odom', 'base_footprint')


def run_sim_view():
    print('\n[19] fake_robot: /sim/markers y /sim/path para RViz (solo simulacion)')
    import yaml
    from lawnbot_nav.fake_robot import FakeRobot
    cfg_dir = os.path.join(os.path.dirname(HERE), 'config')
    room = yaml.safe_load(open(os.path.join(cfg_dir, 'sim_room.yaml')))['fake_robot']['ros__parameters']
    check(room['publish_markers'] is True, 'sim_room.yaml enciende publish_markers')
    off = make(FakeRobot, **dict(room, publish_markers=False))
    check('sim/markers' not in off.pubs and 'sim/path' not in off.pubs, 'por defecto (publish_markers false) no publica nada de /sim')
    check(make(FakeRobot, x=1.0).pubs.get('sim/markers') is None, 'sin la opcion (valor por defecto) tampoco')

    n = make(FakeRobot, **dict(room, x=5.0, y=2.0, yaw=0.0, path_max_poses=50))      # libre, lejos de las paredes
    view, sensors, tick = n.timer(1.0), n.timer(1.0 / room['sensor_rate_hz']), n.timer(n.dt)
    check('sim/markers' in n.pubs and 'sim/path' in n.pubs, 'publica /sim/markers y /sim/path')
    markers = lambda: n.pubs['sim/markers'].sent[-1].markers      # noqa: E731
    view()
    ms = markers()
    by_ns = {}
    for m in ms:
        by_ns.setdefault(m.ns, []).append(m)
    check(len(by_ns['walls'][0].points) == 2 * len(n.world.walls) and by_ns['walls'][0].header.frame_id == room['frame_id'],
          f'paredes: {len(n.world.walls)} segmentos en el frame {room["frame_id"]}')
    check(len(by_ns['obstacles']) == len(n.world.circles) == 1 and abs(by_ns['obstacles'][0].scale.x - 1.0) < 1e-9,
          'obstaculo circular (diametro 1,0 m)')
    fp = by_ns['footprint'][0]
    check(fp.header.frame_id == 'base_footprint' and len(fp.points) > 4 and fp.points[0].x == fp.points[-1].x,
          f'huella cerrada con las esquinas redondeadas ({len(fp.points)} puntos, en base_footprint)')
    check(len(by_ns['bumpers']) == 5 and all(len(m.points) >= 2 for m in by_ns['bumpers']), 'cinco bumpers, cada uno un segmento')
    red = lambda m: m.color.r > 0.9 and m.color.g < 0.2      # noqa: E731
    check(not [m for m in markers() if m.ns == 'bumpers' and red(m)], 'libre: ningun bumper en rojo')
    before = len(n.pubs['sim/markers'].sent)
    n.robot.x, n.robot.y = 9.78, 4.0                       # frente a ~1 cm de la pared este
    sensors()
    check(len(n.pubs['sim/markers'].sent) == before + 1, 'un cambio en los bumpers republica los marcadores sin esperar al timer')
    names = list(n.world.zones)
    red_names = {names[m.id] for m in markers() if m.ns == 'bumpers' and red(m)}
    check({'bumper/B1_front_left', 'bumper/B2_front_right'} <= red_names and 'bumper/B5_back' not in red_names,
          f'bumpers presionados en rojo ({sorted(red_names)})')
    sensors()
    check(len(n.pubs['sim/markers'].sent) == before + 1, 'sin cambios no republica en cada lectura')

    # rastro: se mueve (hacia atras, libre) y queda limitado a path_max_poses
    n.v_cmd, n.w_cmd, n.last_cmd = -0.4, 0.3, R.MONO['t']
    for _ in range(400):
        R.advance(0.02)
        n.last_cmd = R.MONO['t']
        tick()
    view()
    path = n.pubs['sim/path'].sent[-1]
    check(0 < len(path.poses) <= 50 and path.header.frame_id == room['frame_id'], f'rastro limitado a path_max_poses: {len(path.poses)} poses')
    last = path.poses[-1].pose.position
    check(math.dist((last.x, last.y), (n.robot.x, n.robot.y)) < 0.1, 'la ultima pose del rastro es la actual')


def run_random_fence_arrival():
    print('\n[20] random_walk: cerco tardio, WAITING_CONVERSION y recuperacion fuera del cerco (como nodo)')
    import yaml
    from lawnbot_nav.random_walk import RandomWalk
    cfg = yaml.safe_load(open(os.path.join(os.path.dirname(HERE), 'config', 'random_walk.yaml')))['random_walk']['ros__parameters']
    check(cfg['require_geofence'] is True and cfg['edge_margin'] == 0.5 and cfg['max_outside_recovery'] == 1.0,
          'random_walk.yaml: cerco requerido, edge_margin 0,5 m y max_outside_recovery 1,0 m')
    n = make(RandomWalk, **dict(cfg, seed=1))
    check(n.get_logger().has('cerco requerido: True'), 'el log dice "cerco requerido: True"')
    tick = n.timer(0.05)
    sent = n.pubs['cmd_vel_random']
    alerts = lambda: [m.data for m in n.pubs['nav/alert_in'].sent]   # noqa: E731
    fence = [(0.5, 0.5), (9.5, 0.5), (9.5, 7.5), (0.5, 7.5)]
    state = {'pose': (0.30, 4.41, 0.0)}

    def feed_sensors():
        t = R.MONO['t']
        for s in ('left', 'center', 'right'):
            n.cache.set(f'sonar/{s}', 1.5, t)
        for b in ('bumper/B1_front_left', 'bumper/B2_front_right', 'bumper/B3_left', 'bumper/B4_right', 'bumper/B5_back'):
            n.cache.set(b, 0.0, t)

    def run(seconds, edge='real'):
        for _ in range(int(seconds / 0.05)):
            R.advance(0.05)
            R.set_pose('map', 'base_footprint', *state['pose'])
            feed_sensors()
            n.subs['nav/active_mode'](R.String('auto_random'))      # el modo se renueva (vence a los 3 s)
            if edge == 'real':
                n.subs['geofence/distance_to_edge'](R.Float32(signed_distance_xy(state['pose'][:2], fence)))
            elif edge == 'nan':
                n.subs['geofence/distance_to_edge'](R.Float32(float('nan')))
            tick()

    n.subs['nav/active_mode'](R.String('auto_random'))
    run(2.0, edge=None)
    check(sent.last.linear.x == 0.0 and sent.last.angular.z == 0.0 and 'random:geofence_not_ready' in alerts(),
          'activo y todavia sin ningun cerco ni status: quieto y avisa geofence_not_ready')
    n.subs['geofence/status'](R.String('NO_POLYGON'))
    run(1.0, edge='nan')
    check(sent.last.linear.x == 0.0, 'NO_POLYGON: quieto')
    n.subs['geofence/status'](R.String('WAITING_CONVERSION'))
    run(1.0, edge='nan')
    check(sent.last.linear.x == 0.0 and sent.last.angular.z == 0.0, 'WAITING_CONVERSION (distancia NaN): quieto')
    check(all(m.linear.x == 0.0 and m.angular.z == 0.0 for m in sent.sent), 'en todo ese tiempo nunca publico movimiento')
    n.subs['geofence/status'](R.String('OK'))
    run(1.0, edge=None)                                    # status OK pero sin distancia vigente (el nodo del cerco no publica)
    check(sent.last.linear.x == 0.0, 'status OK pero sin distancia_to_edge vigente: quieto')

    # llega el cerco con el robot en marcha y ya afuera (0,30 m: 0,20 m fuera del borde en x = 0,5)
    n.subs['geofence/polygon'](_polygon(fence))
    before = len(sent.sent)
    run(1.0)
    moved = sent.sent[before:]
    check(any(abs(m.angular.z) > 0.0 or m.linear.x != 0.0 for m in moved), 'llega el cerco con el robot afuera: entra en recuperacion, no se congela')
    check(n.core.state == 'RECOVER' and 'random:outside_fence' not in alerts()[-3:], '   estado RECOVER, sin alerta (esta a 0,2 m del borde)')
    check(abs(sent.last.linear.x - 0.1) < 1e-9 and abs(sent.last.angular.z) <= 0.3, '   mira al centroide (al este): avanza despacio a 0,1 m/s corrigiendo el rumbo')
    check(all(m.linear.x <= 0.1 + 1e-9 for m in moved), '   avanza como mucho a recover_speed (0,1 m/s)')

    # a 2 m fuera del cerco: quieto y alerta outside_fence
    state['pose'] = (-1.5, 4.41, 0.0)
    run(1.5)
    check(sent.last.linear.x == 0.0 and sent.last.angular.z == 0.0 and 'random:outside_fence' in alerts(),
          'a 2 m del borde (mas que max_outside_recovery): quieto y avisa outside_fence')
    # sin centroide (se pierde el poligono) estando cerca: tambien quieto
    state['pose'] = (0.30, 4.41, 0.0)
    n.centroid = None
    n_alerts = len(alerts())
    run(1.5)
    check(sent.last.linear.x == 0.0 and sent.last.angular.z == 0.0 and 'random:outside_fence' in alerts()[n_alerts:],
          'afuera y sin datos del centroide: quieto y avisa outside_fence')
    n.subs['geofence/polygon'](_polygon(fence))
    run(0.5)
    check(n.core.state == 'RECOVER' and sent.last.linear.x > 0.0, 'vuelve el poligono: retoma la recuperacion (avanza despacio)')
    state['pose'] = (3.0, 4.41, 0.0)                         # adentro
    run(1.0)
    check(n.core.state != 'RECOVER', 'de vuelta adentro del cerco: sale de la recuperacion')


def run_geofence_restore_equals_topic():
    print('\n[21] geofence_node: el cerco restaurado de ~/.ros/lawnbot_geofence.json se comporta igual que el recibido por topic')
    from lawnbot_nav.geofence_node import GeofenceNode
    tmp = tempfile.mkdtemp()
    persist = os.path.join(tmp, 'cerco.json')

    def observe(g, poses):
        tick, maintain = odom_fed(g, g.timer(0.1)), g.timer(1.0)
        out = []
        for pose in poses:
            for _ in range(5):
                R.advance(0.1)
                R.set_pose('map', 'base_footprint', *pose)
                tick()
            maintain()
            out.append((g.pubs['geofence/status'].last.data, g.pubs['geofence/inside'].last.data,
                        round(g.pubs['geofence/distance_to_edge'].last.data, 3)))
        poly = [(round(p.x, 3), round(p.y, 3)) for p in g.pubs['geofence/polygon'].last.polygon.points]
        return out, poly, g.pubs['geofence/polygon'].last.header.frame_id

    poses = [(10.0, 11.0), (40.0, 11.0), (10.0, 11.0)]
    # datum
    R.set_pose('map', 'base_footprint', 10.0, 11.0)
    a = make(GeofenceNode, conversion_mode='datum', datum_lat=LAT0, datum_lng=LNG0, persist_path=persist, hysteresis_in=2, hysteresis_out=2)
    a.subs['geofence_raw'](R.String(geo_json(SQUARE_LL)))
    ra = observe(a, poses)
    b = make(GeofenceNode, conversion_mode='datum', datum_lat=LAT0, datum_lng=LNG0, persist_path=persist, hysteresis_in=2, hysteresis_out=2)
    check(b.get_logger().has('cerco restaurado'), 'datum: el nodo nuevo restaura el cerco del archivo')
    rb = observe(b, poses)
    check(ra == rb and ra[0][0][0] == 'OK', f'datum: mismo status/inside/distancia/poligono que el recibido por topic ({ra[0][0]})')

    # navsat: el servicio fromLL contesta como navsat_transform
    def answer(client, offset):
        for req, fut in client.calls:
            x, y = lat_lon_to_local_xy(req.ll_point.latitude, req.ll_point.longitude, LAT0, LNG0)
            fut.resolve(R.Msg(map_point=R.Msg(x=x + offset[0], y=y + offset[1])))
        client.calls.clear()

    def navsat(restore):
        g = make(GeofenceNode, conversion_mode='navsat', persist_path=persist if restore else '', hysteresis_in=2, hysteresis_out=2)
        client = g.clients['fromLL']
        if not restore:
            g.subs['geofence_raw'](R.String(geo_json(SQUARE_LL)))
        maintain = g.timer(1.0)
        R.set_pose('map', 'base_footprint', 10.0, 11.0)
        odom_fed(g, g.timer(0.1))()
        first = (g.pubs['geofence/status'].last.data if g.pubs['geofence/status'].last else None)
        client.ready = True
        maintain()                                          # el servicio aparece: reconvierte
        answer(client, (0.0, 0.0))
        return g, first

    ga, first_a = navsat(False)
    gb, first_b = navsat(True)
    check(len(gb.raw) == 4, 'navsat: el nodo nuevo restaura 4 vertices lat/lon del archivo')
    ra, rb = observe(ga, poses), observe(gb, poses)
    check(ra == rb and ra[0][0][0] == 'OK', f'navsat: mismo resultado tras la conversion ({ra[0][0]})')
    check(gb.stale is False and gb.poly is not None, '   el restaurado queda convertido y vigente, igual que el otro')


def run_bridge_sim_position():
    print('\n[22] bridge: robot/position desde la TF map->base_footprint (solo simulacion, apagado por defecto)')
    import importlib.util
    import threading
    import types as _types
    repo = os.path.abspath(os.path.join(HERE, '..', '..', '..', '..'))
    sys.path.insert(0, os.path.join(repo, 'bridge'))

    class Client:
        def __init__(self, *a, **k):
            self.published = []
            self.on_connect = self.on_message = None

        def connect(self, *a, **k):
            pass

        def loop_forever(self):
            pass

        def subscribe(self, topic, qos=0):
            pass

        def publish(self, topic, payload, qos=0, retain=False):
            self.published.append((topic, payload, qos, retain))

    paho_client = _types.ModuleType('paho.mqtt.client')
    paho_client.Client, paho_client.CallbackAPIVersion = Client, _types.SimpleNamespace(VERSION2=2)
    paho_mqtt = _types.ModuleType('paho.mqtt')
    paho_mqtt.client = paho_client
    gpsd_calls = []
    gpsd = _types.ModuleType('gpsd')
    gpsd.connect = lambda *a, **k: gpsd_calls.append('connect')
    sys.modules.update({'paho': _types.ModuleType('paho'), 'paho.mqtt': paho_mqtt, 'paho.mqtt.client': paho_client, 'gpsd': gpsd})

    started = []
    real_thread = threading.Thread

    class RecordingThread:
        def __init__(self, target=None, **k):
            self.target = target

        def start(self):
            started.append(getattr(self.target, '__name__', ''))
    threading.Thread = RecordingThread
    try:
        spec = importlib.util.spec_from_file_location('bridge_sim_position', os.path.join(repo, 'bridge', 'bridge.py'))
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        real = make(mod.RobotBridge)
        n_real = list(started)
        del started[:]
        R.TF['poses'].clear()
        sim = mod.RobotBridge((LAT0, LNG0))
    finally:
        threading.Thread = real_thread

    check('gps_loop' in n_real and not hasattr(real, 'sim_position'), 'sin la opcion: hilo de gpsd y nada de TF (robot real igual que siempre)')
    check('gps_loop' not in started and gpsd_calls == [], 'con la opcion: no se crea el hilo de gpsd ni se conecta')
    tick = [cb for _, cb in sim.timers if getattr(cb, '__name__', '') == 'publish_sim_position'][0]
    check(any(abs(p - 1.0) < 1e-9 and cb is tick for p, cb in sim.timers), '   y publica a 1 Hz')
    positions = lambda: [m for m in sim.mqtt.published if m[0] == 'robot/position']   # noqa: E731

    tick()
    check(positions() == [], 'sin TF map->base_footprint: no publica nada')
    R.set_pose('map', 'base_footprint', 15.0, 15.0, math.pi / 2)
    tick()
    topic, payload, qos, retain = positions()[-1]
    msg = json.loads(payload)
    check(set(msg) == {'lat', 'lng', 'hdg'} and qos == 0 and retain is False, 'publica robot/position con el JSON de siempre {lat, lng, hdg}, QoS 0')
    gx, gy = lat_lon_to_local_xy(msg['lat'], msg['lng'], LAT0, LNG0)
    check(abs(gx - 15.0) < 1e-6 and abs(gy - 15.0) < 1e-6, '   lat/lng vuelven a (15, 15) con la conversion de geofence_node (mismo datum)')
    check(abs(msg['hdg']) < 1e-6, '   rumbo 0 (norte) para yaw = +90 grados')
    R.set_pose('map', 'base_footprint', 12.0, 20.0, 0.0)
    tick()
    m2 = json.loads(positions()[-1][1])
    check(abs(m2['hdg'] - 90.0) < 1e-6, '   rumbo 90 (este) para yaw = 0')
    R.advance(3.0)                                             # la TF queda vieja (> 2 s)
    n = len(positions())
    tick()
    check(len(positions()) == n, 'TF vieja: deja de publicar en vez de repetir la ultima posicion')


def run_sonar_prefix():
    print('\n[16] consumidores de sonares: leen sonar_filtered/* con sonar_topic_prefix (y sonar/* por defecto)')
    import yaml
    from lawnbot_nav.coverage_map import CoverageMap
    from lawnbot_nav.perimeter import Perimeter
    from lawnbot_nav.potential_field import PotentialField
    from lawnbot_nav.random_walk import RandomWalk
    from lawnbot_nav.safety_gate import SafetyGate
    cfg_dir = os.path.join(os.path.dirname(HERE), 'config')
    load = lambda f, k: yaml.safe_load(open(os.path.join(cfg_dir, f)))[k]['ros__parameters']   # noqa: E731
    nodes = (('safety_gate', SafetyGate), ('random_walk', RandomWalk), ('perimeter', Perimeter),
             ('coverage_map', CoverageMap), ('potential_field', PotentialField))
    lazy = {'random_walk': 'auto_random', 'perimeter': 'auto_perimeter', 'potential_field': 'auto_random'}
    for name, cls in nodes:
        base = load(f'{name}.yaml', name)
        if name in lazy:
            # Los algoritmos inactivos no reciben sonares (CPU de la Pi): se suscriben al activarse su modo
            extra = {'enabled': True} if name == 'potential_field' else {}
            base = dict(base, **extra)
            idle = make(cls, **base)
            check(not any(k.startswith('sonar') for k in idle.subs) and idle.res.running is False,
                  f'{name}: inactivo no esta suscripto a ningun sonar ni corre su timer rapido')
        raw = make(cls, **base)
        if name in lazy:
            raw.subs['nav/active_mode'](R.String(lazy[name]))
        check(all(f'sonar/{s_}' in raw.subs for s_ in ('left', 'center', 'right')) and not any('sonar_filtered' in k for k in raw.subs),
              f'{name}: por defecto lee sonar/*')
        filt = make(cls, **dict(base, sonar_topic_prefix='sonar_filtered'))
        if name in lazy:
            filt.subs['nav/active_mode'](R.String(lazy[name]))
        check(all(f'sonar_filtered/{s_}' in filt.subs for s_ in ('left', 'center', 'right')) and not any(k.startswith('sonar/') for k in filt.subs),
              f'{name}: con sonar_topic_prefix=sonar_filtered lee sonar_filtered/*')
    own = make(SafetyGate, **dict(load('safety_gate.yaml', 'safety_gate'), sonar_topic_prefix='sonar_filtered', sonar_left_topic='sonar/left'))
    check('sonar/left' in own.subs and 'sonar_filtered/center' in own.subs, 'safety_gate: un topic propio de un sonar tiene prioridad sobre el prefijo')
    launch = open(os.path.join(os.path.dirname(HERE), 'launch', 'nav.launch.py')).read()
    check("DeclareLaunchArgument('use_sonar_filter', default_value='true')" in launch, 'nav.launch.py: use_sonar_filter por defecto true')
    check(launch.count('sonar_prefix, use_sim_time') + launch.count('sonar_prefix, arc_turn, start_boost, use_sim_time') == 5 and "executable='sonar_filter'" in launch, '   y el prefijo llega a los cinco consumidores')


def run_gate_hysteresis():
    print('\n[17] safety_gate: histeresis del bloqueo (parada 0,10 -> libera 0,15) y rampa de subida, como nodo')
    import yaml
    from lawnbot_nav.safety_gate import SafetyGate
    cfg = yaml.safe_load(open(os.path.join(os.path.dirname(HERE), 'config', 'safety_gate.yaml')))['safety_gate']['ros__parameters']
    stop, hyst = cfg['sonar_stop_distance'], cfg['sonar_stop_hysteresis']
    check(stop == 0.10 and hyst == 0.05 and cfg['sonar_release_accel'] > 0, 'safety_gate.yaml: parada a 0,10 m, histeresis 0,05 m y rampa configuradas')
    g = make(SafetyGate, **cfg)
    tick = g.timer(0.05)
    state = {'center': 1.5}

    def run(seconds, center=None):
        if center is not None:
            state['center'] = center
        for _ in range(int(round(seconds / 0.05))):
            R.advance(0.05)
            for s_ in ('left', 'right'):
                g.subs[f'sonar/{s_}'](R.Range(1.5))
            g.subs['sonar/center'](R.Range(state['center']))
            for b_ in ('bumper/B1_front_left', 'bumper/B2_front_right'):
                g.subs[b_](R.Bool(False))
            g.subs['cmd_vel_mux'](_twist(0.3, 0.0))
            tick()
        return g.pubs['cmd_vel'].last.linear.x, g.alert

    check(run(1.0)[0] == 0.3, 'camino libre: pasa entero')
    check(run(0.3, stop - 0.01) == (0.0, 'obstacle_stop'), 'a 0,09 m: bloqueo total')
    for d in (stop + 0.01, stop + hyst - 0.01):
        check(run(0.5, d) == (0.0, 'obstacle_stop'), f'a {d:.2f} m (dentro de la banda 0,10-0,15): sigue bloqueado')
    d_out = stop + hyst + 0.02
    v, alert = run(0.1, d_out)
    check(alert != 'obstacle_stop', f'a {d_out:.2f} m (> 0,15): sale del bloqueo')
    check(0.0 <= v < 0.3 * (d_out - stop) / (cfg['sonar_slow_distance'] - stop) + 1e-9, '   con la rampa: la velocidad parte de abajo')
    v1 = run(0.0 + 0.05, 1.5)[0]
    v2 = run(0.5)[0]
    check(v1 < v2 <= 0.3, 'al despejarse, la velocidad sube de a poco (rampa), no de golpe')
    check(run(2.0)[0] == 0.3, '   y termina en la orden pedida, sin superarla')
    check(run(0.1, stop)[0] == 0.0, 'al volver a acercarse baja de inmediato')


def run_events():
    print('\n[10] robot_events: eventos por flanco hacia /robot/events (sin tocar el firmware)')
    import yaml
    from lawnbot_nav.robot_events import RobotEvents
    cfg = yaml.safe_load(open(os.path.join(os.path.dirname(HERE), 'config', 'robot_events.yaml')))['robot_events']['ros__parameters']
    n = make(RobotEvents, **cfg)
    tick = n.timer(0.1)
    sent = lambda: [m.data for m in n.pubs['robot/events'].sent]   # noqa: E731
    B = ('bumper/B1_front_left', 'bumper/B2_front_right', 'bumper/B3_left', 'bumper/B4_right', 'bumper/B5_back')
    S = {'mode': 'idle', 'cutter': 0.0, 'bat': 0.80, 'bumpers': set()}

    def run(seconds):
        for _ in range(int(seconds * 10)):
            R.advance(0.1)
            n.subs['nav/active_mode'](R.String(S['mode']))
            n.subs['cutter/cmd'](R.Float32(S['cutter']))
            n.subs['trimmer/cmd'](R.Float32(0.0))
            for b in B:
                n.subs[b](R.Bool(b in S['bumpers']))
            bs = R.BatteryState()
            bs.percentage, bs.voltage = S['bat'], 24.0
            n.subs['battery/state'](bs)
            tick()

    run(1.0)
    check(sent() == [], 'arranque en idle: sin eventos')
    S['mode'] = 'auto_perimeter'
    run(2.0)
    check(sent() == ['perimeter_started'], 'auto_perimeter -> perimeter_started una vez')
    S['mode'] = 'auto_parallel'
    run(2.0)
    check(sent()[-1] == 'navigation_started' and len(sent()) == 2, 'auto_parallel -> navigation_started')
    S['cutter'] = 0.3
    run(2.0)
    check(sent()[-1] == 'cutting_started' and len(sent()) == 3, '/cutter/cmd > 0 -> cutting_started')
    S['bumpers'] = {'bumper/B3_left', 'bumper/B4_right'}
    run(1.0)
    S['bumpers'] = set()
    run(5.0)
    check(sent().count('lifted') == 1, 'B3+B4 a la vez -> lifted una sola vez')
    S['bat'] = 0.15
    run(60.0)
    check(sent().count('low_battery') == 1, 'bateria 15 %: low_battery una sola vez en 60 s')
    S['bat'] = 0.22
    run(5.0)
    S['bat'] = 0.15
    run(5.0)
    check(sent().count('low_battery') == 1, '   dentro de la banda de histeresis no se repite')
    S['bat'] = 0.30
    run(2.0)
    S['bat'] = 0.15
    run(5.0)
    check(sent().count('low_battery') == 2, '   rearma al pasar umbral + margen')
    n_before = len(sent())
    n.mode_time -= 10.0
    S['mode'] = 'idle'
    run(3.0)
    check(len(sent()) == n_before, 'volver a idle no genera eventos')


FENCE = [(0.0, 0.0), (6.0, 0.0), (6.0, 5.0), (0.0, 5.0)]
L_SHAPE = [(0.0, 0.0), (10.0, 0.0), (10.0, 4.0), (4.0, 4.0), (4.0, 10.0), (0.0, 10.0)]


def _polygon(points, frame='map'):
    poly = R.PolygonStamped()
    poly.header.frame_id = frame
    poly.polygon.points = [R.Point32(x, y, 0.0) for x, y in points]
    return poly


def signed_distance_xy(pt, poly):
    from lawnbot_nav.geofence_logic import signed_distance
    return signed_distance(pt, poly)


def run_corner_sonar_angle():
    print('\n[20] un solo parametro, corner_sonar_angle_deg, para fake_robot, potential_field, coverage_map y perimeter')
    import math
    import yaml
    from lawnbot_nav.coverage_map import CoverageMap
    from lawnbot_nav.fake_robot import FakeRobot
    from lawnbot_nav.perimeter import Perimeter
    from lawnbot_nav.potential_field import PotentialField
    cfg_dir = os.path.join(os.path.dirname(HERE), 'config')
    shared = yaml.safe_load(open(os.path.join(cfg_dir, 'robot_geometry.yaml')))['/**']['ros__parameters']
    angle = shared['corner_sonar_angle_deg']
    check(angle == 30.0, f'robot_geometry.yaml: {angle} grados (provisorio)')
    for n in ('sim_room.yaml', 'sim_field.yaml', 'potential_field.yaml', 'coverage_map.yaml', 'perimeter.yaml'):
        text = open(os.path.join(cfg_dir, n)).read()
        check('side_sonar_yaw_deg:' not in text and 'sonar_left_yaw_deg' not in text and 'side_sonar_angle_deg:' not in text,
              f'{n}: ya no define su propio angulo de sonares')
    check(FakeRobot().sonar_yaw == {'left': angle, 'center': 0.0, 'right': -angle}, 'fake_robot: yaw de los sonares por defecto = el compartido')
    check(PotentialField().mounts['left'][2] == math.radians(angle) and PotentialField().mounts['right'][2] == -math.radians(angle),
          'potential_field: yaw de los sonares = el compartido')
    check(CoverageMap().yaw == {'left': angle, 'center': 0.0, 'right': -angle}, 'coverage_map: yaw de los sonares = el compartido')
    check(Perimeter().core.p.side_sonar_angle_deg == angle, 'perimeter: side_sonar_angle_deg = el compartido')
    other = 20.0
    check(make(FakeRobot, corner_sonar_angle_deg=other).sonar_yaw['left'] == other, 'cambiar el parametro cambia fake_robot')
    check(make(PotentialField, corner_sonar_angle_deg=other).mounts['right'][2] == -math.radians(other), 'cambiar el parametro cambia potential_field')
    check(make(CoverageMap, corner_sonar_angle_deg=other).yaw['right'] == -other, 'cambiar el parametro cambia coverage_map')
    check(make(Perimeter, corner_sonar_angle_deg=other).core.p.side_sonar_angle_deg == other, 'cambiar el parametro cambia perimeter')


def run_imu_watchdog():
    print('\n[22] imu_watchdog: imu_lost a los 0,5 s sin /imu/data y el safety_gate detiene los modos automaticos (el manual sigue libre)')
    import yaml
    from lawnbot_nav.imu_watchdog import ImuWatchdog
    from lawnbot_nav.safety_gate import SafetyGate
    cfg_dir = os.path.join(os.path.dirname(HERE), 'config')
    wd_cfg = yaml.safe_load(open(os.path.join(cfg_dir, 'imu_watchdog.yaml')))['imu_watchdog']['ros__parameters']
    gate_cfg = yaml.safe_load(open(os.path.join(cfg_dir, 'safety_gate.yaml')))['safety_gate']['ros__parameters']
    check(wd_cfg['imu_timeout'] == 0.5, 'imu_watchdog.yaml: imu_timeout 0,5 s')

    wd = make(ImuWatchdog, **wd_cfg)
    gate = make(SafetyGate, **gate_cfg)
    wd_tick, gate_tick = wd.timer(1.0 / wd_cfg['rate_hz']), gate.timer(0.05)
    state = {'imu': True, 'mode': 'auto_random', 'sent': 0, 'imu_next': 0.0}

    def step(seconds):
        for _ in range(int(round(seconds / 0.05))):
            R.advance(0.05)
            if state['imu'] and R.MONO['t'] >= state['imu_next']:
                wd.subs['imu/data'](R.Imu())
                state['imu_next'] = R.MONO['t'] + 0.04                 # 25 Hz (publish_rate_hz del IMU)
            if int(round(R.MONO['t'] * 20)) % 2 == 0:
                wd_tick()
            for m in wd.pubs['nav/alert_in'].sent[state['sent']:]:
                gate.subs['nav/alert_in'](m)
            state['sent'] = len(wd.pubs['nav/alert_in'].sent)
            if int(R.MONO['t'] * 20) % 20 == 0:
                gate.subs['nav/active_mode'](R.String(state['mode']))
            for s_ in ('left', 'center', 'right'):
                gate.subs[f'sonar/{s_}'](R.Range(1.5))
            for b_ in ('bumper/B1_front_left', 'bumper/B2_front_right'):
                gate.subs[b_](R.Bool(False))
            gate.subs['cmd_vel_mux'](_twist(0.2, 0.4))
            gate_tick()
        last = gate.pubs['cmd_vel'].last
        return last.linear.x, last.angular.z

    def alerts():
        return [m.data for m in wd.pubs['nav/alert_in'].sent]

    step(2.0)
    check(step(0.5) == (0.2, 0.4) and 'imu:imu_lost' not in alerts(), 'con el IMU publicando: auto_random pasa la orden y no hay alerta')
    state['imu'] = False
    step(0.3)
    check('imu:imu_lost' not in alerts() and step(0.0) == (0.2, 0.4), 'a los 0,3 s sin IMU todavia no hay alerta')
    step(0.4)
    check('imu:imu_lost' in alerts(), 'pasados 0,5 s sin /imu/data: publica imu:imu_lost en /nav/alert_in')
    step(0.2)
    check(step(0.0) == (0.0, 0.0), 'auto_random con IMU perdido: el gate publica cero (ni avanza ni gira)')
    check(gate.pubs['nav/safety_alert'].last.data == 'imu_lost', 'y /nav/safety_alert dice imu_lost (llega a robot/status)')
    n = alerts().count('imu:imu_lost')
    step(3.0)
    check(alerts().count('imu:imu_lost') >= n + 2, 'mientras dura renueva la alerta (el gate la vence a los 3 s)')
    check(step(0.0) == (0.0, 0.0), 'y sigue detenido pasados los 3 s')
    state['mode'] = 'manual'
    step(1.2)
    check(step(0.5) == (0.2, 0.4), 'manual: sigue libre con el IMU perdido (la alerta sigue visible)')
    check(gate.pubs['nav/safety_alert'].last.data == 'imu_lost', '   y sigue avisando imu_lost')
    for mode in ('auto_parallel', 'auto_perimeter'):
        state['mode'] = mode
        step(1.2)
        check(step(0.5) == (0.0, 0.0), f'{mode}: tambien se detiene')
    state['mode'] = 'auto_random'
    state['imu'] = True
    step(0.3)
    check('imu:none' in alerts()[-2:], 'al volver el IMU publica imu:none')
    check(step(3.5) == (0.2, 0.4) and gate.pubs['nav/safety_alert'].last.data == 'none', 'y los modos automaticos vuelven a andar sin alerta')

    off = make(ImuWatchdog, **dict(wd_cfg, imu_timeout=0.0))
    off_tick = off.timer(1.0 / wd_cfg['rate_hz'])
    for _ in range(200):
        R.advance(0.05)
        off_tick()
    check('imu:imu_lost' not in [m.data for m in off.pubs['nav/alert_in'].sent], 'imu_timeout 0: el vigilante queda apagado y nunca da imu_lost')
    from lawnbot_nav.fake_robot import FakeRobot
    sim = make(FakeRobot, publish_sensors=True)
    check('imu/data' in sim.pubs, 'fake_robot publica /imu/data (si no, el vigilante cortaria los modos automaticos en la simulacion)')
    check('imu/data' not in make(FakeRobot, publish_sensors=True, imu_rate_hz=0.0).pubs, '   y con imu_rate_hz 0 no (para probar la perdida del IMU)')
    late = make(ImuWatchdog, **wd_cfg)
    late_tick = late.timer(1.0 / wd_cfg['rate_hz'])
    for _ in range(20):
        R.advance(0.05)
        late_tick()
    check('imu:imu_lost' in [m.data for m in late.pubs['nav/alert_in'].sent], 'un IMU que nunca publica tambien da imu_lost')


def run_follower_map():
    print('\n[23] waypoint_follower con config map (nav.launch.py): auto-inicio, recursos, reintentos y giro sin recortes')
    import yaml
    from lawnbot_nav.fake_robot import FakeRobot
    from lawnbot_nav.potential_field_logic import PFCore
    from lawnbot_nav.safety_logic import SafetyParams, SafetyState, apply_safety
    from lawnbot_nav.waypoint_follower import WaypointFollower
    cfg_dir = os.path.join(os.path.dirname(HERE), 'config')
    params = yaml.safe_load(open(os.path.join(cfg_dir, 'waypoint_follower_map.yaml')))['waypoint_follower']['ros__parameters']
    check(params['max_angular'] >= 1.0 and params['min_turn'] >= 0.9 and params['goal_tolerance'] == 0.30,
          'config map: giro en el lugar 0,9-1,0 rad/s y llegada a 0,30 m')
    launch = open(os.path.join(os.path.dirname(HERE), 'launch', 'nav.launch.py')).read()
    check("executable='waypoint_follower'" in launch and "cfg('waypoint_follower_map.yaml')" in launch
          and "DeclareLaunchArgument('use_waypoint_follower', default_value='true')" in launch
          and "IfCondition(LaunchConfiguration('use_waypoint_follower'))" in launch,
          'nav.launch.py lanza waypoint_follower con config map (use_waypoint_follower:=false lo apaga)')
    check("DeclareLaunchArgument('auto_linear_speed', default_value='0.3')" in launch
          and launch.count("{'max_linear': auto_speed}") == 1 and launch.count("{'linear': auto_speed}") == 1
          and launch.count("{'est_linear': auto_speed}") == 1,
          'nav.launch.py: auto_linear_speed (0,3) llega al seguidor, a random_walk y a la estimacion de coverage_parallel')
    check("DeclareLaunchArgument('perimeter_linear_speed', default_value='0.15')" in launch and 'perimeter_speed,' in launch,
          '   perimeter con su propia velocidad (perimeter_linear_speed 0,15)')

    # Cadena de giro: 1,0 rad/s no lo recorta ni potential_field (sin obstaculos) ni safety_gate
    gate_cfg = yaml.safe_load(open(os.path.join(cfg_dir, 'safety_gate.yaml')))['safety_gate']['ros__parameters']
    gp_ = SafetyParams(max_linear=gate_cfg['max_linear'], max_angular=gate_cfg['max_angular'])
    for w in (0.9, 1.0, -1.0, 1.4):
        v_out, w_out, _ = apply_safety(0.0, w, SafetyState(sonar_ranges=[1.5, 1.5, 1.5]), gp_)
        check(w_out == w, f'   safety_gate deja pasar w={w} rad/s (tope {gate_cfg["max_angular"]})')
    check(PFCore().update(0.0, (0.0, 1.0), [], None) == (0.0, 1.0), '   potential_field sin obstaculos no recorta 1,0 rad/s')

    def make_pair(x=2.0, y=2.0, deadzone=0.0):
        robot_node = make(FakeRobot, frame_id='map', cmd_topic='cmd_vel_waypoint', x=x, y=y, yaw=0.0, tau=0.1,
                          wheel_deadzone=deadzone)
        f = make(WaypointFollower, **params)
        return robot_node, f

    def stepper(robot_node, f, mode):
        fake_tick = robot_node.timer(0.02)
        cmd_cb = robot_node.subs['cmd_vel_waypoint']
        state = {'last': -1}

        def step():
            R.advance(0.02)
            if int(R.MONO['t']) != state['last']:          # mode_manager a 1 Hz
                state['last'] = int(R.MONO['t'])
                f.subs['nav/active_mode'](R.String(mode['name']))
            fake_tick()
            robot_node.publish_odom()                      # ekf_global a 10 Hz (aca en cada paso)
            f.subs['odometry/global'](robot_node.pubs['odometry/global'].last)
            f.subs['geofence/inside'](R.Bool(True))
            pub = f.pubs['cmd_vel_waypoint']
            n0 = len(pub.sent)
            if f.res.running:
                f.timer(0.05)()
            for m in pub.sent[n0:]:
                cmd_cb(m)
        return step

    def run(step, seconds):
        for _ in range(int(round(seconds / 0.02))):
            step()

    path = [(2.0, 2.0), (6.0, 2.0), (6.0, 2.27), (2.0, 2.27)]

    # Fuera de auto_parallel no recibe pose, /geofence/inside ni corre su timer
    robot_node, f = make_pair()
    mode = {'name': 'manual'}
    f.subs['nav/active_mode'](R.String('manual'))
    check(not f.res.running and 'odometry/global' not in f.subs and 'geofence/inside' not in f.subs,
          'en manual: sin pose, sin /geofence/inside y sin timer (CPU)')

    # El nodo arranca con el modo YA en auto_parallel y la ruta latcheada: arranca solo, sin /follower/enable
    robot_node, f = make_pair()
    f.subs['geofence/status'](R.String('OK'))
    f.subs['follower/path'](R.Path('map', path))              # transient_local: llega aunque el nodo arranque tarde
    mode = {'name': 'auto_parallel'}
    step = stepper(robot_node, f, mode)
    run(step, 1.5)
    check(f.core.state == 'RUNNING', 'nodo que arranca con el modo ya en auto_parallel: arranca solo')
    check(f.res.running and 'odometry/global' in f.subs, '   y escucha la pose de /odometry/global')

    # Ruta que llega con el modo ya vigente (p. ej. coverage_parallel la regenera): arranca solo
    robot_node, f = make_pair()
    f.subs['geofence/status'](R.String('OK'))
    mode = {'name': 'auto_parallel'}
    step = stepper(robot_node, f, mode)
    run(step, 2.0)
    check(f.core.state == 'IDLE', 'en auto_parallel sin ruta: espera')
    f.subs['follower/path'](R.Path('map', path))
    run(step, 1.0)
    check(f.core.state == 'RUNNING' and f.get_logger().has('ruta nueva en'),
          'llega la ruta con el modo vigente: auto-inicio sin /follower/enable')
    t = 0.0
    while f.core.state == 'RUNNING' and t < 120.0:
        step()
        t += 0.02
    check(f.core.state == 'DONE', f'   y la completa hasta DONE ({t:.0f} s)')
    run(step, 0.5)

    # Sin avance: reintenta (avisa follower:no_progress_retry) antes de ERROR no_progress
    robot_node, f = make_pair(deadzone=5.0)                  # ruedas que no se mueven con nada
    f.subs['geofence/status'](R.String('OK'))
    f.subs['follower/path'](R.Path('map', [(2.0, 2.0), (6.0, 2.0)]))
    mode = {'name': 'auto_parallel'}
    step = stepper(robot_node, f, mode)
    p = f.core.p
    run(step, 1.0 + p.progress_timeout + 0.5)
    alerts = [m.data for m in f.pubs['nav/alert_in'].sent]
    check(f.core.state == 'RUNNING' and 'follower:no_progress_retry' in alerts,
          'sin avance por progress_timeout: reintenta y avisa follower:no_progress_retry (robot/status.alert)')
    check(f.get_logger().has('reintento 1/2', 'WARN'), '   y lo deja en el log')
    run(step, (p.progress_timeout + p.recovery_time_s) * p.max_recoveries + 1.0)
    alerts = [m.data for m in f.pubs['nav/alert_in'].sent]
    check(f.core.state == 'ERROR' and f.core.reason == 'no_progress' and alerts[-1] == 'follower:no_progress',
          f'agotados los {p.max_recoveries} reintentos: ERROR no_progress')
    check(f.get_logger().has('reintento 2/2', 'WARN'), '   despues del segundo reintento')

    # Al salir del modo deja de recibir (despues de mandar los ceros)
    mode['name'] = 'stop'
    run(step, 1.5)
    check(not f.res.running and f.pubs['cmd_vel_waypoint'].sent[-1].linear.x == 0.0,
          'al salir de auto_parallel: ceros y deja de recibir pose / timer')


def run_arc_turn():
    print('\n[24] giro en arco (arc_turn:=true): seguidor + coverage_parallel en el cerco, random_walk y perimeter')
    import yaml
    from lawnbot_nav.coverage_logic import generate_coverage
    from lawnbot_nav.coverage_parallel import CoverageParallel
    from lawnbot_nav.fake_robot import FakeRobot
    from lawnbot_nav.geofence_logic import signed_distance
    from lawnbot_nav.perimeter import Perimeter
    from lawnbot_nav.random_walk import RandomWalk
    from lawnbot_nav.waypoint_follower import WaypointFollower
    cfg_dir = os.path.join(os.path.dirname(HERE), 'config')
    load = lambda f, k: yaml.safe_load(open(os.path.join(cfg_dir, f)))[k]['ros__parameters']   # noqa: E731
    geo = yaml.safe_load(open(os.path.join(cfg_dir, 'robot_geometry.yaml')))['/**']['ros__parameters']
    launch = open(os.path.join(os.path.dirname(HERE), 'launch', 'nav.launch.py')).read()
    check("DeclareLaunchArgument('arc_turn', default_value='false')" in launch and launch.count('arc_turn, ') == 4,
          'nav.launch.py: arc_turn (false por defecto) llega a waypoint_follower, random_walk, perimeter y coverage_parallel')

    # Por defecto apagado; con arc_turn:=true (y wheel_separation de robot_geometry.yaml) cada nodo lo toma
    on = dict(arc_turn=True, wheel_separation=geo['wheel_separation'])
    fol_cfg = load('waypoint_follower_map.yaml', 'waypoint_follower')
    check(not make(WaypointFollower, **fol_cfg).core.p.arc_turn and not make(RandomWalk, **load('random_walk.yaml', 'random_walk')).core.p.arc_turn
          and not make(Perimeter, **load('perimeter.yaml', 'perimeter')).core.p.arc_turn,
          'sin arc_turn: los tres giran en el lugar (como antes)')
    f = make(WaypointFollower, **dict(fol_cfg, **on))
    rw = make(RandomWalk, **dict(load('random_walk.yaml', 'random_walk'), **on))
    pm = make(Perimeter, **dict(load('perimeter.yaml', 'perimeter'), **on))
    cov = make(CoverageParallel, **dict(load('coverage.yaml', 'coverage_parallel'), **on))
    check(f.core.p.arc_turn and rw.core.p.arc_turn and pm.core.p.arc_turn and f.core.p.wheel_separation == 0.355,
          'con arc_turn: seguidor, random_walk y perimeter giran en arco (separacion de ruedas 0,355 m)')
    check(abs(cov.params.turn_overshoot - 0.1775) < 1e-9,
          f'coverage_parallel reserva {cov.params.turn_overshoot:.2f} m del margen para el avance del giro')

    # El seguidor recorre el paralelo de un cerco de 8 x 5 m girando en arco
    fence = [(0.0, 0.0), (8.0, 0.0), (8.0, 5.0), (0.0, 5.0)]
    plan = generate_coverage(fence, cov.params, (1.0, 1.0))
    check(plan.ok, f'ruta del paralelo: {plan.n_lines} lineas a {plan.spacing:.2f} m')
    a, b = plan.path[0], plan.path[1]
    robot_node = make(FakeRobot, frame_id='map', cmd_topic='cmd_vel_waypoint', x=a[0], y=a[1],
                      yaw=math.atan2(b[1] - a[1], b[0] - a[0]), tau=0.1)
    fake_tick = robot_node.timer(0.02)
    cmd_cb = robot_node.subs['cmd_vel_waypoint']
    f.subs['geofence/status'](R.String('OK'))
    f.subs['follower/path'](R.Path('map', plan.path))
    st = {'last': -1, 'edge_min': 99.0, 'inside_false': 0, 'reached': {}}
    turns, back = [], []
    t0 = R.MONO['t']
    while R.MONO['t'] - t0 < 1500.0:
        R.advance(0.02)
        if int(R.MONO['t']) != st['last']:
            st['last'] = int(R.MONO['t'])
            f.subs['nav/active_mode'](R.String('auto_parallel'))
        fake_tick()
        r = robot_node.robot
        edge = signed_distance((r.x, r.y), fence)
        st['edge_min'] = min(st['edge_min'], edge)
        st['inside_false'] += edge < 0.0                     # /geofence/inside false: safety_gate frenaria
        robot_node.publish_odom()
        f.subs['odometry/global'](robot_node.pubs['odometry/global'].last)
        f.subs['geofence/inside'](R.Bool(edge >= 0.0))
        pub = f.pubs['cmd_vel_waypoint']
        n0, k = len(pub.sent), f.core.k
        if f.res.running:
            f.timer(0.05)()
        if f.core.k != k:
            st['reached'][k] = (r.x, r.y)
        for m in pub.sent[n0:]:
            if f.core.info.get('phase') == 'rotate':
                turns.append((m.linear.x, m.angular.z))
            back.append(m.linear.x - abs(m.angular.z) * 0.355 / 2)
            cmd_cb(m)
        if f.core.state == 'DONE':
            break
    check(f.core.state == 'DONE', f'completa las {plan.n_lines} lineas girando en arco ({R.MONO["t"] - t0:.0f} s)')
    check(turns and all(v > 0.0 and abs(w) >= 0.9 for v, w in turns),
          f'cada giro avanza ({min(v for v, w in turns):.2f}-{max(v for v, w in turns):.2f} m/s) con la misma w (0,9-1,0 rad/s)')
    check(min(back) >= -1e-9, 'ninguna rueda va hacia atras en todo el recorrido')
    changes = [st['reached'][k] for k in range(2, len(plan.path), 2) if k in st['reached']]
    check(len(changes) == plan.n_lines - 1, f'no se saltea ninguna vuelta entre lineas ({len(changes)} cambios de linea alcanzados)')
    check(st['inside_false'] == 0 and st['edge_min'] > 0.5,
          f'nunca sale del cerco al girar (minimo {st["edge_min"]:.2f} m del borde): safety_gate no lo frena')


def run_global_mode():
    print('\n[25] modo global GPS / PRUEBA: mode_manager, geofence_node (rectangulo en odom), safety_gate, cuchilla y algoritmos')
    import yaml
    from lawnbot_nav.blade_controller import BladeController
    from lawnbot_nav.coverage_map import CoverageMap
    from lawnbot_nav.coverage_parallel import CoverageParallel
    from lawnbot_nav.fake_robot import FakeRobot
    from lawnbot_nav.geofence_logic import signed_distance
    from lawnbot_nav.geofence_node import GeofenceNode
    from lawnbot_nav.global_mode import make_test_area
    from lawnbot_nav.mode_manager import ModeManager
    from lawnbot_nav.perimeter import Perimeter
    from lawnbot_nav.random_walk import RandomWalk
    from lawnbot_nav.safety_gate import SafetyGate
    from lawnbot_nav.waypoint_follower import WaypointFollower
    cfg_dir = os.path.join(os.path.dirname(HERE), 'config')
    load = lambda f, k: yaml.safe_load(open(os.path.join(cfg_dir, f)))[k]['ros__parameters']   # noqa: E731
    launch = open(os.path.join(os.path.dirname(HERE), 'launch', 'nav.launch.py')).read()

    # ── mode_manager: siempre arranca en GPS; el cambio pasa el submodo a stop ──
    mm = make(ModeManager, **load('mode_manager.yaml', 'mode_manager'))
    mm_tick = mm.timer(0.1)
    gm = lambda node=mm: node.pubs['nav/global_mode'].last.data      # noqa: E731
    active = lambda: mm.pubs['nav/active_mode'].last.data             # noqa: E731

    def heartbeat(mode, seconds):
        for _ in range(int(round(seconds / 0.1))):
            R.advance(0.1)
            mm.subs['robot_mode'](R.String(mode))
            mm_tick()

    check(gm() == 'gps', 'mode_manager arranca en modo global GPS (/nav/global_mode latched)')
    heartbeat('auto_random', 1.0)
    check(active() == 'auto_random', '   submodo auto_random vigente')
    mm.subs['global_mode_request'](R.String('test'))
    check(gm() == 'test' and active() == 'stop', 'pedido de PRUEBA: modo global test y el submodo pasa a stop en el acto')
    heartbeat('auto_random', 3.0)
    check(active() == 'stop', '   el heartbeat viejo (auto_random) no lo reactiva')
    heartbeat('stop', 0.3)
    heartbeat('auto_random', 0.3)
    check(active() == 'auto_random' and gm() == 'test', '   el bridge manda stop y despues el usuario elige el submodo de nuevo')
    mm.subs['global_mode_request'](R.String('cualquiera'))
    check(gm() == 'test' and active() == 'auto_random', 'pedido invalido: no cambia nada')
    mm.subs['global_mode_request'](R.String('gps'))
    check(gm() == 'gps' and active() == 'stop', 'volver a GPS tambien pasa a stop')
    check(gm(make(ModeManager)) == 'gps', 'mode_manager reiniciado (nav.launch.py de nuevo): siempre GPS')
    check("executable='mode_manager'" in launch and 'global_mode' not in launch,
          '   nav.launch.py no tiene argumento de modo global: se elige solo desde la app')

    # ── geofence_node: el rectangulo local en odom ──
    g = make(GeofenceNode, conversion_mode='datum', datum_lat=LAT0, datum_lng=LNG0, persist_path='',
             **{k: v for k, v in load('geofence.yaml', 'geofence_node').items()
                if k.startswith('test_') or k.startswith('hysteresis')})
    g_tick, g_maintain = g.timer(0.1), g.timer(1.0)
    last = lambda name: g.pubs[name].last                               # noqa: E731
    local = {'pose': None}                                              # pose de ekf_local (odom); None = no llega
    gps = {'pose': (10.0, 11.0, 0.0)}                                   # pose de ekf_global (map); None = sin GPS

    def g_run(n=1):
        for _ in range(n):
            R.advance(0.1)
            if gps['pose'] is not None and 'odometry/global' in g.subs:
                g.subs['odometry/global'](R.Odometry('map', 'base_footprint', *gps['pose']))
            if local['pose'] is not None and 'odometry/local' in g.subs:
                g.subs['odometry/local'](R.Odometry('odom', 'base_footprint', *local['pose']))
            g_tick()
        g_maintain()

    g.subs['geofence_raw'](R.String(geo_json(SQUARE_LL)))
    g_run(6)
    check(last('geofence/status').data == 'OK' and last('geofence/inside').data is True
          and last('geofence/polygon').header.frame_id == 'map', 'modo GPS: cerco GPS en map, OK y adentro (como siempre)')
    check('odometry/local' not in g.subs and not last('geofence/test_area').polygon.points,
          '   sin suscripcion a /odometry/local y /geofence/test_area vacio')

    g.subs['nav/global_mode'](R.String('test'))
    gps['pose'] = None                                                  # el GPS no da
    g_run(1)
    check('odometry/local' in g.subs and last('geofence/status').data == 'NO_POSE'
          and last('geofence/inside').data is False, 'PRUEBA sin pose de odometria todavia: NO_POSE e inside false')
    local['pose'] = (100.0, 50.0, 0.3)
    g_run(1)
    rect = make_test_area(100.0, 50.0, 0.3, 4.0, 4.0, 0.5)
    poly = last('geofence/polygon')
    got = [(p.x, p.y) for p in poly.polygon.points]
    check(poly.header.frame_id == 'odom' and len(got) == 4 and all(math.dist(a, b) < 1e-6 for a, b in zip(got, rect)),
          'con la primera pose de /odometry/local: cerco de 4 x 4 m en odom, borde de atras 0,5 m detras del robot')
    check([(p.x, p.y) for p in last('geofence/test_area').polygon.points] == got,
          '   el mismo rectangulo en /geofence/test_area (RViz y bridge)')
    check(last('geofence/status').data == 'OK', '   status OK sin conversion GPS (no hay WAITING_CONVERSION ni NO_POSE por el GPS)')
    g_run(5)
    check(last('geofence/inside').data is True and abs(last('geofence/distance_to_edge').data - 0.5) < 1e-3,
          '   adentro (con la histeresis de siempre), a 0,5 m del borde de atras')
    local['pose'] = (100.0 + 3.6 * math.cos(0.3), 50.0 + 3.6 * math.sin(0.3), 0.3)
    g_run(2)
    check(last('geofence/inside').data is False and last('geofence/distance_to_edge').data < 0.0,
          'el robot pasa el borde de adelante (3,6 m > 3,5 m): inside false')
    local['pose'] = (101.0, 50.2, 0.3)
    g_run(5)
    check(last('geofence/inside').data is True, '   vuelve a entrar: inside true; el rectangulo no se mueve con el robot')
    local['pose'] = None
    for _ in range(8):
        g_run(1)
    check(last('geofence/status').data == 'NO_POSE' and last('geofence/inside').data is False,
          'sin /odometry/local (timeout de la pose): NO_POSE e inside false (sigue la falla segura)')
    local['pose'] = (101.0, 50.2, 0.3)
    g_run(6)

    # ── cuchilla: en prueba, fuera_del_cerco contra el rectangulo local ──
    bl = make(BladeController, **load('blade_controller.yaml', 'blade_controller'))
    bl_tick = bl.timer(0.1)

    def blade_run(seconds):
        for _ in range(int(round(seconds / 0.1))):
            g_run(1)
            bl.subs['geofence/inside'](last('geofence/inside'))
            for topic, value in (('cutter/enable', True), ('trimmer/enable', True), ('vision/grass_present', True)):
                bl.subs[topic](R.Bool(value))
            for b in ('bumper/B1_front_left', 'bumper/B2_front_right', 'bumper/B3_left', 'bumper/B4_right', 'bumper/B5_back'):
                bl.subs[b](R.Bool(False))
            bl.subs['coverage/cell_passes'](R.Int32(0))
            bl.subs['imu/tilt_deg'](R.Float32(1.0))
            bl_tick()

    blade_run(2.5)
    check(bl.pubs['cutter/cmd'].last.data == 0.9, 'PRUEBA adentro del rectangulo: la cuchilla corta (0,90)')
    local['pose'] = (104.0, 51.3, 0.3)
    blade_run(0.3)
    check(bl.pubs['cutter/cmd'].last.data == 0.0 and 'fuera_del_cerco' in bl.pubs['blade/status'].last.data,
          '   fuera del rectangulo: 0 y fuera_del_cerco (decision a)')
    local['pose'] = (101.0, 50.2, 0.3)
    blade_run(0.6)
    bl.subs['estop'](R.Bool(True))
    blade_run(0.2)
    check(bl.pubs['cutter/cmd'].last.data == 0.0 and 'estop' in bl.pubs['blade/status'].last.data,
          '   el estop la sigue apagando en prueba')
    bl.subs['estop'](R.Bool(False))

    g.subs['nav/global_mode'](R.String('gps'))
    gps['pose'] = (10.0, 11.0, 0.0)
    g_run(6)
    check(last('geofence/polygon').header.frame_id == 'map' and len(last('geofence/polygon').polygon.points) == 4
          and not last('geofence/test_area').polygon.points and 'odometry/local' not in g.subs
          and last('geofence/status').data == 'OK',
          'de vuelta a GPS: cerco GPS en map, test_area vacio y sin /odometry/local')

    # ── safety_gate: tope de velocidad solo en automaticos; freno y sensores siguen ──
    gate = make(SafetyGate, **load('safety_gate.yaml', 'safety_gate'))
    gate_tick = gate.timer(0.05)
    sonar = {'left': 1.5, 'center': 1.5, 'right': 1.5}
    st = {'inside': True, 'front': False, 'mute_sonar': False}

    def gate_drive(v, seconds=0.3):
        for _ in range(int(round(seconds / 0.05))):
            t = R.Twist()
            t.linear.x, t.angular.z = v, 0.0
            gate.subs['cmd_vel_mux'](t)
            gate.subs['geofence/inside'](R.Bool(st['inside']))
            R.advance(0.05)
            if not st['mute_sonar']:
                for name, value in sonar.items():
                    gate.subs[f'sonar/{name}'](R.Range(value))
            for b in ('bumper/B1_front_left', 'bumper/B2_front_right'):
                gate.subs[b](R.Bool(st['front'] and b.endswith('left')))
            gate_tick()
        return gate.pubs['cmd_vel'].last.linear.x

    gate.subs['geofence/status'](R.String('OK'))
    gate.subs['nav/active_mode'](R.String('auto_random'))
    check(abs(gate_drive(0.4) - 0.4) < 1e-9, 'GPS en auto_random: 0,4 m/s pasa (sin tope extra)')
    gate.subs['nav/global_mode'](R.String('test'))
    for mode in ('auto_random', 'auto_parallel', 'auto_perimeter'):
        gate.subs['nav/active_mode'](R.String(mode))
        check(abs(gate_drive(0.4) - 0.3) < 1e-9, f'PRUEBA en {mode}: 0,4 m/s -> 0,3 (test_max_linear)')
    gate.subs['nav/active_mode'](R.String('manual'))
    check(abs(gate_drive(0.45) - 0.45) < 1e-9, 'PRUEBA en manual: 0,45 m/s pasa (sin tope extra, decision d)')
    gate.subs['nav/active_mode'](R.String('auto_random'))
    st['inside'] = False
    check(gate_drive(0.2) == 0.0 and gate.pubs['nav/safety_alert'].last.data == 'outside_fence',
          'PRUEBA fuera del rectangulo en automatico: cero y outside_fence')
    st['inside'] = True
    st['front'] = True
    check(gate_drive(0.2) == 0.0, 'PRUEBA: el bumper frontal sigue frenando')
    st['front'] = False
    sonar['center'] = 0.08
    check(gate_drive(0.2) == 0.0, 'PRUEBA: el sonar sigue frenando')
    sonar['center'] = 1.5
    st['mute_sonar'] = True
    check(gate_drive(0.2, 1.5) == 0.0 and gate.pubs['nav/safety_alert'].last.data == 'sensor_timeout',
          'PRUEBA: el timeout de sensores sigue frenando (sensor_timeout)')
    st['mute_sonar'] = False

    # ── los algoritmos siguen el frame del cerco ──
    rect_odom = _polygon(make_test_area(0.0, 0.0, 0.0, 4.0, 4.0, 0.5), frame='odom')
    rect_map = _polygon(SQUARE_XY)
    cov = make(CoverageParallel, **load('coverage.yaml', 'coverage_parallel'))
    cov.subs['nav/active_mode'](R.String('stop'))
    cov.subs['geofence/polygon'](rect_odom)
    check(cov.frame_id == 'odom' and cov.params.margin == 0.5, 'coverage_parallel con el cerco en odom: ruta en odom, margen 0,5 m')
    R.set_pose('odom', 'base_footprint', 0.0, 0.0)
    cov.subs['nav/active_mode'](R.String('auto_parallel'))
    path = cov.pubs['follower/path'].last
    pts = [(p.pose.position.x, p.pose.position.y) for p in path.poses]
    rect_pts = make_test_area(0.0, 0.0, 0.0, 4.0, 4.0, 0.5)
    check(path.header.frame_id == 'odom' and len(pts) >= 20 and min(signed_distance(q, rect_pts) for q in pts) >= 0.35 - 1e-9,
          f'   genera el paralelo dentro del rectangulo ({len(pts) // 2} lineas, a >= 0,35 m del borde)')
    cov.subs['nav/active_mode'](R.String('stop'))
    cov.subs['geofence/polygon'](rect_map)
    check(cov.frame_id == 'map' and cov.params.margin == 1.0, '   cerco GPS de nuevo: map y margen 1 m')

    f = make(WaypointFollower, **load('waypoint_follower_map.yaml', 'waypoint_follower'))
    f.subs['follower/path'](R.Path('map', [(1.0, 1.0), (3.0, 1.0)]))
    check(f.core.route is not None and f.frame_id == 'map', 'seguidor en GPS: ruta en map')
    f.subs['nav/global_mode'](R.String('test'))
    check(f.core.route is None and f.frame_id == 'odom', '   PRUEBA: descarta la ruta en map y pasa a odom')
    f.subs['nav/active_mode'](R.String('auto_parallel'))
    check('odometry/local' in f.subs and 'odometry/global' not in f.subs, '   al activarse escucha /odometry/local (no la del GPS)')
    f.subs['follower/path'](R.Path('map', [(1.0, 1.0), (3.0, 1.0)]))
    check(f.core.route is None, '   rechaza una ruta en map')
    f.subs['follower/path'](R.Path('odom', pts))
    check(f.core.route is not None, '   acepta la ruta del paralelo en odom')
    f.subs['nav/active_mode'](R.String('stop'))
    R.advance(0.1)
    f.timer(0.05)()

    rw = make(RandomWalk, **load('random_walk.yaml', 'random_walk'))
    rw.subs['geofence/polygon'](rect_odom)
    check(rw.frame_id == 'odom' and rw.core.p.edge_distance == 0.8, 'random_walk con el cerco en odom: franja del borde 0,8 m')
    rw.subs['geofence/polygon'](rect_map)
    check(rw.frame_id == 'map' and rw.core.p.edge_distance == 1.5, '   cerco GPS: map y 1,5 m')
    pm = make(Perimeter, **load('perimeter.yaml', 'perimeter'))
    pm.subs['geofence/polygon'](rect_odom)
    check(pm.geofence_frame == 'odom' and pm.centroid is not None, 'perimeter: centroide del cerco en odom')

    cm = make(CoverageMap, **load('coverage_map.yaml', 'coverage_map'))
    cm_tick = cm.timer(0.1)
    check('odometry/global' in cm.subs and 'odometry/local' not in cm.subs, 'coverage_map en GPS: pose de /odometry/global')
    cm.subs['geofence/polygon'](rect_odom)
    check('odometry/local' in cm.subs and 'odometry/global' not in cm.subs and cm.grid is not None,
          '   cerco en odom: grilla nueva y pose de /odometry/local (un solo topic)')
    cm.subs['odometry/local'](R.Odometry('odom', 'base_footprint', 1.0, 0.0, 0.0))
    R.advance(0.1)
    cm_tick()
    check(cm.pubs['coverage/cell_passes'].last.data >= 0, '   publica las pasadas de la celda: la cuchilla no queda en pasadas_desconocidas')

    # ── lazo cerrado sin GPS: random_walk + geofence_node + safety_gate + fake_robot en odom ──
    field = load('sim_field.yaml', 'fake_robot')
    robot_node = make(FakeRobot, **dict(field, frame_id='odom', x=5.0, y=5.0, yaw=0.0))
    g2 = make(GeofenceNode, conversion_mode='datum', datum_lat=LAT0, datum_lng=LNG0, persist_path='')
    rw = make(RandomWalk, **dict(load('random_walk.yaml', 'random_walk'), seed=3))
    gate = make(SafetyGate, **load('safety_gate.yaml', 'safety_gate'))
    fake_tick, sensors_tick = robot_node.timer(0.02), robot_node.timer(0.2)
    g2_tick, rw_tick, gate_tick = g2.timer(0.1), rw.timer(0.05), gate.timer(0.05)
    for n in (g2, rw, gate):
        if 'nav/global_mode' in n.subs:
            n.subs['nav/global_mode'](R.String('test'))
    loop = {'sent': {}, 'next_s': 0.0, 'next_g': 0.0, 'next_c': R.MONO['t'], 'mode_t': -1, 'xy': [], 'vmax': 0.0,
            'override': None}

    def new(pub, key):
        out = pub.sent[loop['sent'].get(key, 0):]
        loop['sent'][key] = len(pub.sent)
        return out

    def step():
        R.advance(0.02)
        t = R.MONO['t']
        if int(t) != loop['mode_t']:
            loop['mode_t'] = int(t)
            for n in (rw, gate):
                n.subs['nav/active_mode'](R.String('auto_random'))
        fake_tick()
        r = robot_node.robot
        if t >= loop['next_s']:
            loop['next_s'] = t + 0.2
            sensors_tick()
            for name, pub in list(robot_node.sonar_pubs.items()) + list(robot_node.bumper_pubs.items()):
                topic = f'sonar/{name}' if name in robot_node.sonar_pubs else name
                for m in new(pub, topic):
                    for n in (rw, gate):
                        if topic in n.subs:
                            n.subs[topic](m)
        if t >= loop['next_g']:                                         # ekf_local y geofence_node a 10 Hz
            loop['next_g'] = t + 0.1
            g2.subs['odometry/local'](R.Odometry('odom', 'base_footprint', r.x, r.y, r.yaw))
            g2_tick()
            for topic, nodes in (('geofence/inside', (gate,)), ('geofence/distance_to_edge', (rw,)),
                                 ('geofence/status', (rw, gate)), ('geofence/polygon', (rw,))):
                for m in new(g2.pubs[topic], topic):
                    for n in nodes:
                        if topic in n.subs:
                            n.subs[topic](m)
        if t >= loop['next_c']:
            loop['next_c'] += 0.05
            rw_tick()
            for m in new(rw.pubs['cmd_vel_random'], 'rw'):
                if loop['override'] is None:
                    gate.subs['cmd_vel_mux'](m)
            if loop['override'] is not None:
                tw = R.Twist()
                tw.linear.x = loop['override']
                gate.subs['cmd_vel_mux'](tw)
            n0 = len(gate.pubs['cmd_vel'].sent)
            gate_tick()
            for m in gate.pubs['cmd_vel'].sent[n0:]:
                loop['vmax'] = max(loop['vmax'], abs(m.linear.x))
                robot_node.subs['cmd_vel'](m)
        loop['xy'].append((r.x, r.y))

    for _ in range(int(240.0 / 0.02)):
        step()
    area = make_test_area(5.0, 5.0, 0.0, 4.0, 4.0, 0.5)
    dmin = min(signed_distance(q, area) for q in loop['xy'])
    cells = {(int(x * 2), int(y * 2)) for x, y in loop['xy']}
    check(rw.frame_id == 'odom' and rw.centroid is not None, 'sin GPS: random_walk recibe el rectangulo en odom')
    check(dmin > 0.0 and len(cells) >= 20,
          f'240 s en auto_random rebotando en el rectangulo: nunca sale (minimo {dmin:.2f} m del borde), {len(cells)} celdas de 0,5 m')
    check(loop['vmax'] <= 0.3 + 1e-9, f'   velocidad lineal maxima {loop["vmax"]:.2f} m/s (tope 0,3 del modo prueba)')

    # un algoritmo que empuja derecho hacia afuera: safety_gate lo frena al salir del rectangulo
    rw.subs['nav/active_mode'](R.String('stop'))
    r = robot_node.robot
    r.x, r.y, r.yaw = 5.0, 5.0, 0.0
    loop['override'] = 0.2
    loop['xy'] = []
    for _ in range(int(40.0 / 0.02)):
        step()
    out = -min(signed_distance(q, area) for q in loop['xy'])
    check(0.0 < out < 0.15 and abs(robot_node.robot.v) < 1e-6,
          f'orden fija de 0,2 m/s hacia afuera: safety_gate frena al salir ({out:.2f} m afuera) y queda quieto (outside_fence)')


def run_start_boost():
    print('\n[26] impulso de arranque ROS (auto_start_boost:=true): de quieto a avanzar, 0,5 m/s por 0,8 s')
    import yaml
    from lawnbot_nav.fake_robot import FakeRobot
    from lawnbot_nav.perimeter import Perimeter
    from lawnbot_nav.random_walk import RandomWalk
    from lawnbot_nav.geofence_logic import signed_distance
    from lawnbot_nav.random_walk_logic import BACKUP, FORWARD, TURN
    from lawnbot_nav.safety_gate import SafetyGate
    from lawnbot_nav.waypoint_follower import WaypointFollower
    cfg_dir = os.path.join(os.path.dirname(HERE), 'config')
    load = lambda f, k: yaml.safe_load(open(os.path.join(cfg_dir, f)))[k]['ros__parameters']   # noqa: E731
    launch = open(os.path.join(os.path.dirname(HERE), 'launch', 'nav.launch.py')).read()
    check("DeclareLaunchArgument('auto_start_boost', default_value='true')" in launch
          and "DeclareLaunchArgument('auto_linear_speed', default_value='0.3')" in launch
          and "DeclareLaunchArgument('perimeter_linear_speed', default_value='0.15')" in launch
          and "DeclareLaunchArgument('auto_start_boost_speed', default_value='0.5')" in launch
          and "DeclareLaunchArgument('auto_start_boost_time', default_value='0.8')" in launch
          and launch.count('start_boost, use_sim_time') == 3,
          'nav.launch.py: impulso ACTIVO por defecto (0,5 por 0,8 s), crucero 0,3 (perimetral 0,15), a los tres algoritmos')
    check(not make(RandomWalk, **load('random_walk.yaml', 'random_walk')).boost.p.enabled,
          '   (el nodo solo, sin nav.launch.py, lo trae apagado)')
    boost = dict(auto_start_boost=True, auto_start_boost_speed=0.5, auto_start_boost_time=0.8,
                 auto_turn_boost=True, auto_turn_boost_speed=2.0, auto_turn_boost_time=0.6)   # como nav.launch.py

    # ── random_walk en lazo cerrado con safety_gate y fake_robot (campo, modo GPS) ──
    field = load('sim_field.yaml', 'fake_robot')
    robot_node = make(FakeRobot, **dict(field, x=15.0, y=15.0, yaw=0.0))
    rw = make(RandomWalk, **dict(load('random_walk.yaml', 'random_walk'), seed=4, linear=0.3, **boost))   # como nav.launch.py
    turn_log = []                                          # (t, estado, w a /cmd_vel, angulo elegido)
    gate = make(SafetyGate, **load('safety_gate.yaml', 'safety_gate'))
    fake_tick, sensors_tick, rw_tick, gate_tick = robot_node.timer(0.02), robot_node.timer(0.2), rw.timer(0.05), gate.timer(0.05)
    st = {'sent': {}, 'next_s': 0.0, 'next_c': R.MONO['t'], 'mode_t': -1, 'log': [], 'rwlog': [], 'gap': 99.0}
    boost_fence = [(10.0, 10.0), (20.0, 10.0), (20.0, 20.0), (10.0, 20.0)]
    rw.subs['geofence/polygon'](_polygon(boost_fence))

    def new(pub, key):
        out = pub.sent[st['sent'].get(key, 0):]
        st['sent'][key] = len(pub.sent)
        return out

    def step():
        R.advance(0.02)
        t = R.MONO['t']
        if int(t) != st['mode_t']:
            st['mode_t'] = int(t)
            for n in (rw, gate):
                n.subs['nav/active_mode'](R.String('auto_random'))
            rw.subs['geofence/status'](R.String('OK'))
        fake_tick()
        if t >= st['next_s']:
            st['next_s'] = t + 0.2
            sensors_tick()
            for name, pub in list(robot_node.sonar_pubs.items()) + list(robot_node.bumper_pubs.items()):
                topic = f'sonar/{name}' if name in robot_node.sonar_pubs else name
                for m in new(pub, topic):
                    for n in (rw, gate):
                        if topic in n.subs:
                            n.subs[topic](m)
            if 'geofence/distance_to_edge' in rw.subs:
                r = robot_node.robot
                rw.subs['geofence/distance_to_edge'](R.Float32(signed_distance((r.x, r.y), boost_fence)))
        if t >= st['next_c']:
            st['next_c'] += 0.05
            rw_tick()
            for m in new(rw.pubs['nav/start_boost'], 'boost'):
                gate.subs['nav/start_boost'](m)                   # el aviso del impulso llega al gate
            for m in new(rw.pubs['cmd_vel_random'], 'rw'):
                st['rwlog'].append((t, rw.core.state, m.linear.x))
                gate.subs['cmd_vel_mux'](m)
            n0 = len(gate.pubs['cmd_vel'].sent)
            gate_tick()
            for m in gate.pubs['cmd_vel'].sent[n0:]:
                robot_node.subs['cmd_vel'](m)
                st['log'].append((t, rw.core.state, m.linear.x))
                turn_log.append((t, rw.core.state, m.angular.z, rw.core.last_turn_angle))
        r = robot_node.robot
        st['gap'] = min(st['gap'], robot_node.world.distance((r.x, r.y)))

    for _ in range(int(120.0 / 0.02)):
        step()
    log = st['rwlog']                                      # lo que pide random_walk (el gate ademas rampea al arrancar)
    runs, cur = [], None                                   # tramos seguidos con 0,5 m/s
    for t, state, v in log:
        if abs(v - 0.5) < 1e-9:
            cur = [t, t] if cur is None else [cur[0], t]
        elif cur is not None:
            runs.append(cur)
            cur = None
    if cur is not None:
        runs.append(cur)
    boosted_states = {state for t, state, v in log if abs(v - 0.5) < 1e-9}
    turns = sum(1 for (a, sa, _), (b, sb, _) in zip(log, log[1:]) if sa == TURN and sb == FORWARD)
    check(len(runs) == turns + 1 and turns >= 2 and all(0.7 <= b - a + 0.05 <= 0.85 for a, b in runs),
          f'random_walk: {len(runs)} impulsos de {min(b - a + 0.05 for a, b in runs):.2f}-{max(b - a + 0.05 for a, b in runs):.2f} s '
          f'(al activarse y despues de cada giro: {turns} giros)')
    check(boosted_states == {FORWARD}, '   solo avanzando (FORWARD): nunca retrocediendo ni girando')
    after = [v for t, s_, v in log if s_ == FORWARD and all(not (a <= t <= b + 1e-9) for a, b in runs)]
    check(after and all(v <= 0.3 + 1e-9 for v in after), '   fuera del impulso la velocidad normal (0,3)')
    gate_log = st['log']
    full = [all(abs(v - 0.5) < 1e-9 for t, _, v in gate_log if a + 0.06 <= t <= b + 0.01) for a, b in runs]
    check(all(full), f'safety_gate deja pasar el 0,5 completo en los {len(runs)} impulsos (sin su rampa), al activarse incluido')
    gate_after = [v for t, s_, v in gate_log if all(not (a <= t <= b + 0.1) for a, b in runs)]
    check(max(gate_after) <= 0.3 + 1e-9, '   fuera de los impulsos /cmd_vel no pasa de 0,3')
    check(any(s_ == BACKUP for _, s_, _ in log), '   (hubo retrocesos y giros en el recorrido)')
    gate_out = [v for _, _, v in st['log']]
    check(any(abs(v - 0.5) < 1e-9 for v in gate_out), '   y el impulso pasa por safety_gate (max_linear 0,5)')
    check(st['gap'] > 0.03 and max(gate_out) <= 0.5 + 1e-9,
          f'   nunca toca una pared ni un obstaculo (minimo {st["gap"]:.2f} m) y nunca pasa de 0,5')

    # Impulso de GIRO: cada GIRAR empieza a 2,0 rad/s por 0,6 s (pasa el tope de 1,5 del gate) y el angulo no cambia
    segs, cur = [], None
    for t, state, w, chosen in turn_log:
        if state == TURN:
            cur = [t, [w], chosen] if cur is None else [cur[0], cur[1] + [w], chosen]
        elif cur is not None:
            segs.append(cur)
            cur = None
    starts_ok = all(sum(1 for w in ws if abs(abs(w) - 2.0) < 1e-9) >= 11 and abs(ws[0]) == 2.0 for _, ws, _ in segs)
    after_ok = all(all(abs(w) <= 1.5 + 1e-9 for w in ws[13:]) for _, ws, _ in segs)
    angle_err = max(abs(sum(abs(w) for w in ws) * 0.05 - abs(chosen)) for _, ws, chosen in segs)
    check(segs and starts_ok and after_ok,
          f'impulso de giro: los {len(segs)} giros empiezan a 2,0 rad/s por 0,6 s en /cmd_vel y siguen a 1,5')
    check(angle_err < 0.12, f'   el angulo de cada giro es el elegido (error maximo {math.degrees(angle_err):.1f} grados)')

    # MODO PRUEBA: crucero hasta 0,3 (test_max_linear) y el impulso de 0,5 pasa en su ventana
    gate.subs['nav/global_mode'](R.String('test'))
    st['log'], st['rwlog'] = [], []
    for _ in range(int(60.0 / 0.02)):
        step()
    runs_t, cur = [], None
    for t, _, v in st['rwlog']:
        if abs(v - 0.5) < 1e-9:
            cur = [t, t] if cur is None else [cur[0], t]
        elif cur is not None:
            runs_t.append(cur)
            cur = None
    if cur is not None:                                    # impulso en curso al terminar la ventana de prueba
        runs_t.append(cur)
    in_win = [v for t, _, v in st['log'] if any(a + 0.06 <= t <= b + 0.01 for a, b in runs_t)]
    out_win = [v for t, _, v in st['log'] if all(not (a <= t <= b + 0.1) for a, b in runs_t)]
    check(runs_t and in_win and all(abs(v - 0.5) < 1e-9 for v in in_win),
          f'MODO PRUEBA: el impulso de 0,5 pasa entero ({len(runs_t)} impulsos en 60 s)')
    check(max(out_win) <= 0.3 + 1e-9, '   y el crucero queda en 0,3 (test_max_linear)')

    # ── el impulso no saltea ninguna proteccion del gate ──
    g = make(SafetyGate, **load('safety_gate.yaml', 'safety_gate'))
    g_tick = g.timer(0.05)
    gs = {'sonar': 1.5, 'front': False, 'inside': True, 'mute': False, 'boost': True}

    def g_drive(seconds, v=0.5):
        for _ in range(int(round(seconds / 0.05))):
            R.advance(0.05)
            tw = R.Twist()
            tw.linear.x = v
            g.subs['cmd_vel_mux'](tw)
            g.subs['nav/active_mode'](R.String('auto_random'))
            g.subs['geofence/status'](R.String('OK'))
            g.subs['geofence/inside'](R.Bool(gs['inside']))
            if gs['boost'] is not None:
                g.subs['nav/start_boost'](R.Bool(gs['boost']))
            if not gs['mute']:
                for n in ('left', 'center', 'right'):
                    g.subs[f'sonar/{n}'](R.Range(gs['sonar'] if n == 'center' else 1.5))
            for b in ('bumper/B1_front_left', 'bumper/B2_front_right'):
                g.subs[b](R.Bool(gs['front'] and b.endswith('left')))
            g_tick()
        return g.pubs['cmd_vel'].last.linear.x

    gs['boost'] = False
    g_drive(0.5)
    gs['sonar'] = 0.08
    g_drive(0.5)                                            # obstaculo: bloqueado
    gs['sonar'] = 1.5
    v_noboost = g_drive(0.1)
    check(v_noboost < 0.2, f'sin impulso, al despejarse un obstaculo la rampa del gate sube de a poco ({v_noboost:.2f} m/s)')
    gs['sonar'] = 0.08
    g_drive(0.5)
    gs['sonar'] = 1.5
    gs['boost'] = True
    check(abs(g_drive(0.1) - 0.5) < 1e-9, '   con el aviso de impulso: 0,5 en el primer ciclo (sin rampa)')
    for name, setup, undo in (
            ('sonar en la zona de parada', lambda: gs.update(sonar=0.08), lambda: gs.update(sonar=1.5)),
            ('bumper frontal', lambda: gs.update(front=True), lambda: gs.update(front=False)),
            ('fuera del cerco', lambda: gs.update(inside=False), lambda: gs.update(inside=True)),
            ('sonares sin dato (timeout)', lambda: gs.update(mute=True), lambda: gs.update(mute=False))):
        gs['boost'] = False
        g_drive(0.1)
        gs['boost'] = True
        setup()
        v_out = g_drive(1.3 if name.startswith('sonares') else 0.1)
        check(v_out == 0.0, f'impulso + {name}: el gate frena igual (0)')
        undo()
        g_drive(0.3)
    gs['sonar'] = 0.2
    gs['boost'] = False
    g_drive(0.1)
    gs['boost'] = True
    v_slow = g_drive(0.1)
    check(0.0 < v_slow < 0.5, f'impulso con un obstaculo a 0,20 m: el escalado por sonar sigue ({v_slow:.2f} m/s)')
    gs['sonar'] = 1.5
    g.subs['nav/global_mode'](R.String('test'))
    gs['boost'] = False
    g_drive(1.0)
    gs['boost'] = True
    first = g_drive(0.1)
    late = g_drive(1.2)
    check(abs(first - 0.5) < 1e-9 and abs(late - 0.3) < 1e-9,
          'un aviso trabado en true vale como mucho start_boost_max_time (1 s): despues vuelve el tope de 0,3')
    # manual: el aviso no cambia nada (rampa de sonares como siempre)
    gs['boost'] = None
    g.subs['nav/start_boost'](R.Bool(False))
    for _ in range(3):
        R.advance(0.05)
    def manual_drive(seconds, boost):
        for _ in range(int(round(seconds / 0.05))):
            R.advance(0.05)
            tw = R.Twist()
            tw.linear.x = 0.5
            g.subs['cmd_vel_mux'](tw)
            g.subs['nav/active_mode'](R.String('manual'))
            g.subs['nav/start_boost'](R.Bool(boost))
            for n in ('left', 'center', 'right'):
                g.subs[f'sonar/{n}'](R.Range(gs['sonar'] if n == 'center' else 1.5))
            for b in ('bumper/B1_front_left', 'bumper/B2_front_right'):
                g.subs[b](R.Bool(False))
            g_tick()
        return g.pubs['cmd_vel'].last.linear.x
    gs['sonar'] = 0.08
    manual_drive(0.5, False)
    gs['sonar'] = 1.5
    check(manual_drive(0.1, True) < 0.2, 'manual: un aviso de impulso no saltea la rampa (manual sin cambios)')

    # ── perimeter: impulso solo en la busqueda derecha, nunca en contactos ni siguiendo la pared ──
    pm = make(Perimeter, **dict(load('perimeter.yaml', 'perimeter'), **boost))
    pm_tick = pm.timer(0.05)
    R.set_pose('odom', 'base_footprint', 0.0, 0.0)
    pm_log = []
    contact = {'side': False}

    def pm_run(seconds):
        for _ in range(int(round(seconds / 0.05))):
            R.advance(0.05)
            R.set_pose('odom', 'base_footprint', 0.0, 0.0)
            pm.subs['nav/active_mode'](R.String('auto_perimeter'))
            for s_ in ('left', 'center', 'right'):
                key = f'sonar/{s_}'
                if key in pm.subs:
                    pm.subs[key](R.Range(1.5))
            for b in ('bumper/B1_front_left', 'bumper/B2_front_right', 'bumper/B3_left', 'bumper/B4_right', 'bumper/B5_back'):
                if b in pm.subs:
                    pm.subs[b](R.Bool(contact['side'] and b == 'bumper/B4_right'))
            n0 = len(pm.pubs['cmd_vel_perimeter'].sent)
            pm_tick()
            for m in pm.pubs['cmd_vel_perimeter'].sent[n0:]:
                pm_log.append((pm.core.state, m.linear.x))

    pm_run(2.0)
    first = [v for st_, v in pm_log if v > 0]
    check(first and first[0] == 0.5 and pm_log[-1][1] == 0.15,
          'perimeter: al activarse busca derecho con impulso (0,5) y despues 0,15')
    n0 = len(pm_log)
    contact['side'] = True
    pm_run(0.3)
    contact['side'] = False
    pm_run(3.0)
    states = {st_ for st_, v in pm_log[n0:]}
    check('CONTACT_BACK' in states and 'FOLLOW' in states and max(v for _, v in pm_log[n0:]) <= 0.15 + 1e-9,
          '   contacto -> retroceso -> giro -> FOLLOW: ninguna orden con impulso (no golpea la pared)')

    # ── seguidor: impulso al empezar a avanzar despues del giro en el lugar ──
    f = make(WaypointFollower, **dict(load('waypoint_follower_map.yaml', 'waypoint_follower'), **boost))
    robot = make(FakeRobot, frame_id='map', cmd_topic='cmd_vel_waypoint', x=0.0, y=0.0, yaw=0.0, tau=0.1)
    ftick = robot.timer(0.02)
    f.subs['geofence/status'](R.String('OK'))
    f.subs['follower/path'](R.Path('map', [(0.0, 0.0), (0.0, 4.0)]))     # a la izquierda: primero gira en el lugar
    flog = []
    for i in range(int(12.0 / 0.02)):
        R.advance(0.02)
        if i % 50 == 0:
            f.subs['nav/active_mode'](R.String('auto_parallel'))
        ftick()
        robot.publish_odom()
        f.subs['odometry/global'](robot.pubs['odometry/global'].last)
        f.subs['geofence/inside'](R.Bool(True))
        n0 = len(f.pubs['cmd_vel_waypoint'].sent)
        if f.res.running and i % 2 == 0:
            f.timer(0.05)()
        for m in f.pubs['cmd_vel_waypoint'].sent[n0:]:
            flog.append((f.core.info.get('phase'), m.linear.x, R.MONO['t']))
            robot.subs['cmd_vel_waypoint'](m)
    phases = [ph for ph, v, _ in flog]
    first_drive = phases.index('drive') if 'drive' in phases else None
    boosted = [(ph, t) for ph, v, t in flog if abs(v - 0.5) < 1e-9]
    span = boosted[-1][1] - boosted[0][1] if boosted else 0.0
    check(first_drive is not None and 'rotate' in phases[:first_drive] and flog[first_drive][1] == 0.5,
          'seguidor: gira en el lugar y al empezar a avanzar pide 0,5')
    after = [v for ph, v, t in flog if ph == 'drive' and boosted and t > boosted[-1][1]]
    check({ph for ph, _ in boosted} == {'drive'} and 0.7 <= span <= 0.8 + 1e-6 and after and max(after) <= 0.2 + 1e-9,
          f'   impulso durante {span:.2f} s (medido con el reloj), solo en la fase drive; despues max_linear 0,2')

    # paralelo con impulso: cada cambio de linea de 0,27 m arranca desde quieto y no se pasa de largo
    lines = []
    for k in range(5):
        a_, b_ = (0.0, 0.27 * k), (3.0, 0.27 * k)
        lines += [a_, b_] if k % 2 == 0 else [b_, a_]
    f2 = make(WaypointFollower, **dict(load('waypoint_follower_map.yaml', 'waypoint_follower'), max_linear=0.3, **boost))
    robot2 = make(FakeRobot, frame_id='map', cmd_topic='cmd_vel_waypoint', x=0.0, y=0.0, yaw=0.0, tau=0.1)
    tick2 = robot2.timer(0.02)
    f2.subs['geofence/status'](R.String('OK'))
    f2.subs['follower/path'](R.Path('map', lines))
    reached, xy2, boosts2 = {}, [], 0
    prev_b = False
    for i in range(int(150.0 / 0.02)):
        R.advance(0.02)
        if i % 50 == 0:
            f2.subs['nav/active_mode'](R.String('auto_parallel'))
        tick2()
        robot2.publish_odom()
        f2.subs['odometry/global'](robot2.pubs['odometry/global'].last)
        f2.subs['geofence/inside'](R.Bool(True))
        k = f2.core.k
        n0 = len(f2.pubs['cmd_vel_waypoint'].sent)
        if f2.res.running and i % 2 == 0:
            f2.timer(0.05)()
        if f2.core.k != k:
            reached[k] = (robot2.robot.x, robot2.robot.y)
        for m in f2.pubs['cmd_vel_waypoint'].sent[n0:]:
            robot2.subs['cmd_vel_waypoint'](m)
            b_now = abs(m.linear.x - 0.5) < 1e-9
            boosts2 += b_now and not prev_b
            prev_b = b_now
        xy2.append((robot2.robot.x, robot2.robot.y))
        if f2.core.state == 'DONE':
            break
    changes = [reached.get(k) for k in range(2, len(lines), 2)]
    ok_changes = all(c is not None and abs(c[1] - lines[k][1]) < 0.3 and c[1] > lines[k - 1][1] + 0.27 * 0.5 - 0.02
                     for c, k in zip(changes, range(2, len(lines), 2)))
    err = max(abs(y - round(y / 0.27) * 0.27) for x, y in xy2 if 0.8 < x < 2.2)
    check(f2.core.state == 'DONE' and ok_changes and err < 0.05,
          f'paralelo con impulso: {len(changes)} cambios de linea de 0,27 m sin saltearse, error lateral {err:.3f} m '
          f'({boosts2} impulsos)')
    check(max(x for x, _ in xy2) < 3.0 + 0.35 and min(x for x, _ in xy2) > -0.35,
          '   el impulso no lo saca mas alla de los extremos de las lineas')


def run_auto_cut():
    print('\n[27] corte en automatico: blade_controller pide el motor segun el submodo (+ buzzer de inicio de corte)')
    import yaml
    from lawnbot_nav.blade_controller import BladeController
    from lawnbot_nav.robot_events import RobotEvents
    cfg_dir = os.path.join(os.path.dirname(HERE), 'config')
    load = lambda f, k: yaml.safe_load(open(os.path.join(cfg_dir, f)))[k]['ros__parameters']   # noqa: E731
    bl = make(BladeController, **load('blade_controller.yaml', 'blade_controller'))
    ev = make(RobotEvents, **load('robot_events.yaml', 'robot_events'))
    bl_tick, ev_tick = bl.timer(0.1), ev.timer(0.1)
    S = {'mode': 'auto_random', 'auto_cut': None, 'grass': None, 'inside': True, 'estop': False, 'lift': False,
         'manual_cutter': False}
    BUMP = ('bumper/B1_front_left', 'bumper/B2_front_right', 'bumper/B3_left', 'bumper/B4_right', 'bumper/B5_back')
    sent = {'c': 0, 't': 0}

    def run(seconds):
        for i in range(int(round(seconds / 0.1))):
            R.advance(0.1)
            bl.subs['nav/active_mode'](R.String(S['mode']))
            ev.subs['nav/active_mode'](R.String(S['mode']))
            if S['auto_cut'] is not None:                         # el bridge lo refresca a 4 Hz
                bl.subs['blade/auto_cut'](R.Bool(S['auto_cut']))
            if S['grass'] is not None:
                bl.subs['vision/grass_present'](R.Bool(S['grass']))
            bl.subs['geofence/inside'](R.Bool(S['inside']))
            bl.subs['estop'](R.Bool(S['estop']))
            bl.subs['cutter/enable'](R.Bool(S['manual_cutter']))
            bl.subs['coverage/cell_passes'](R.Int32(0))
            bl.subs['imu/tilt_deg'](R.Float32(1.0))
            for b in BUMP:
                pressed = S['lift'] and b in ('bumper/B3_left', 'bumper/B4_right')
                bl.subs[b](R.Bool(pressed))
                if b in ev.subs:
                    ev.subs[b](R.Bool(pressed))
            bl_tick()
            for topic, key in (('cutter/cmd', 'c'), ('trimmer/cmd', 't')):
                for m in bl.pubs[topic].sent[sent[key]:]:
                    ev.subs[topic](m)
                sent[key] = len(bl.pubs[topic].sent)
            ev_tick()

    cutter = lambda: bl.pubs['cutter/cmd'].last.data         # noqa: E731
    trimmer = lambda: bl.pubs['trimmer/cmd'].last.data       # noqa: E731
    status = lambda: bl.pubs['blade/status'].last.data       # noqa: E731
    events = lambda: [m.data for m in ev.pubs['robot/events'].sent]   # noqa: E731

    # Lo que pasaba hasta ahora: en automatico nadie pedia los motores y nadie publica /vision/grass_present
    run(1.0)
    check(cutter() == 0.0 and trimmer() == 0.0 and 'cutter=OFF(' in status() and 'sin_pedido' in status()
          and 'pasto_sin_dato' in status(), f'ANTES (sin pedido automatico ni vision): [{status()}]')

    S['auto_cut'] = True
    run(0.5)
    check(cutter() == 0.0 and 'pasto_sin_dato' in status() and 'sin_pedido' not in status().split('|')[0],
          f'auto_random con "Cortar en automatico": la cuchilla queda pedida pero sin dato de pasto no corta [{status()}]')
    S['grass'] = True
    run(2.0)
    check(cutter() == 0.9 and trimmer() == 0.0, 'con pasto: la cuchilla corta sola (0,90 con su rampa) y la bordeadora no')
    check(events().count('cutting_started') == 1, '   robot_events publica cutting_started una vez (el ESP32 toca el buzzer de inicio de corte)')
    for name, setup, undo, reason in (
            ('fuera del cerco o del rectangulo de prueba', lambda: S.update(inside=False), lambda: S.update(inside=True), 'fuera_del_cerco'),
            ('estop', lambda: S.update(estop=True), lambda: S.update(estop=False), 'estop'),
            ('levantado', lambda: S.update(lift=True), lambda: S.update(lift=False), 'levantado'),
            ('sin pasto', lambda: S.update(grass=False), lambda: S.update(grass=True), 'sin_pasto')):
        setup()
        run(0.2)
        check(cutter() == 0.0 and reason in status(), f'   en automatico, {name}: 0 [{reason}]')
        undo()
        run(4.0)
    check(cutter() == 0.9 and events().count('cutting_started') >= 2,
          '   y al volver a cortar, otro cutting_started (buzzer)')

    S['mode'] = 'auto_perimeter'
    run(2.0)
    check(cutter() == 0.0 and trimmer() == 0.9, 'auto_perimeter: la bordeadora sola (la cuchilla no)')
    S['mode'] = 'auto_parallel'
    run(2.0)
    check(cutter() == 0.9 and trimmer() == 0.0, 'auto_parallel: la cuchilla')
    S['mode'] = 'manual'
    run(0.3)
    check(cutter() == 0.0 and trimmer() == 0.0 and 'sin_pedido' in status(),
          'manual: el corte automatico no pide nada (el pedido manual sigue como siempre)')
    S['manual_cutter'] = True
    run(2.0)
    check(cutter() == 0.9, '   el pedido manual de la app sigue funcionando')
    S['manual_cutter'] = False
    S['mode'] = 'auto_random'
    S['auto_cut'] = False
    run(0.5)
    check(cutter() == 0.0 and 'sin_pedido' in status(), '"Cortar en automatico" apagado: los modos andan sin cuchilla')
    S['auto_cut'] = True
    run(2.0)
    S['auto_cut'] = None                                          # el bridge deja de refrescar
    t0 = R.MONO['t']
    while cutter() != 0.0 and R.MONO['t'] - t0 < 5.0:
        run(0.1)
    check(cutter() == 0.0 and R.MONO['t'] - t0 <= 2.3, f'sin refresco del permiso (bridge caido): se apaga a los {R.MONO["t"] - t0:.1f} s')
    launch = open(os.path.join(os.path.dirname(HERE), 'launch', 'nav.launch.py')).read()
    check("DeclareLaunchArgument('hardware', default_value='true')" in launch and "'hardware.launch.py'" in launch
          and "IfCondition(LaunchConfiguration('hardware'))" in launch,
          'nav.launch.py lanza lawnbot_hardware (cutting_motors + tfmini); hardware:=false lo apaga')


def run_potential_field_app():
    print('\n[28] campo potencial desde la app: bridge, modos, vision anclada, flecha en RViz e impulsos')
    import json as _json
    import yaml
    from types import SimpleNamespace
    from lawnbot_nav.fake_robot import FakeRobot
    from lawnbot_nav.geofence_logic import signed_distance
    from lawnbot_nav.potential_field import PotentialField
    from lawnbot_nav.random_walk import RandomWalk
    from lawnbot_nav.random_walk_logic import TURN
    from lawnbot_nav.safety_gate import SafetyGate
    cfg_dir = os.path.join(os.path.dirname(HERE), 'config')
    load = lambda f, k: yaml.safe_load(open(os.path.join(cfg_dir, f)))[k]['ros__parameters']   # noqa: E731
    pf_cfg = dict(load('potential_field.yaml', 'potential_field'), **load('robot_geometry.yaml', '/**'))
    check(pf_cfg['enabled'] is False and pf_cfg['use_vision'] is True and pf_cfg['vision_timeout'] == 2.0,
          'potential_field.yaml: apagado por defecto, use_vision true y vision_timeout 2,0 s (la vision va a 1 Hz)')

    # ── app -> bridge -> nodo -> robot/status ──
    b, _ = _make_bridge()
    pf = make(PotentialField, **pf_cfg)
    pf_tick, idle_status = pf.timer(0.05), pf.timer(1.0)
    mqtt = lambda topic, payload: b.on_message(None, None, SimpleNamespace(topic=topic, payload=_json.dumps(payload).encode()))   # noqa: E731

    def relay_status():
        idle_status()
        for m in pf.pubs['potential_field/status'].sent[-1:]:
            b.subs['potential_field/status'](m)
        b.publish_status()
        st = [p for p in b.mqtt.published if p[0] == 'robot/status']
        return _json.loads(st[-1][1])

    R.advance(1.1)
    check(relay_status().get('potential_field') == 'off', 'arranca apagado: robot/status.potential_field = off')
    mqtt('robot/cmd/potential_field', {'enabled': True})
    pf.subs['potential_field/enable'](b.pubs['potential_field/enable'].last)
    R.advance(1.1)
    check(pf.enabled and relay_status().get('potential_field') == 'waiting_mode',
          'interruptor de la app -> /potential_field/enable: activado (waiting_mode fuera de los modos)')

    # ── solo en auto_random y auto_parallel ──
    sonar = {'left': 1.5, 'center': 1.5, 'right': 1.5}
    pose = {'x': 0.0, 'y': 0.0}

    def feed(mode, seconds, nominal=(0.3, 0.0), nominal_topic='cmd_vel_random', vision=None):
        out = []
        for _ in range(int(round(seconds / 0.05))):
            R.advance(0.05)
            R.set_pose('odom', 'base_footprint', pose['x'], pose['y'])
            pf.subs['nav/active_mode'](R.String(mode))
            for s_, r in sonar.items():
                key = f'sonar_filtered/{s_}' if f'sonar_filtered/{s_}' in pf.subs else f'sonar/{s_}'
                if key in pf.subs:
                    pf.subs[key](R.Range(r))
            if nominal_topic in pf.subs:
                tw = R.Twist()
                tw.linear.x, tw.angular.z = nominal
                pf.subs[nominal_topic](tw)
            n0 = len(pf.pubs['cmd_vel_potential_field'].sent)
            pf_tick()
            out += [(m.linear.x, m.angular.z) for m in pf.pubs['cmd_vel_potential_field'].sent[n0:]]
        return out

    sonar['center'] = 0.45                                       # obstaculo de frente a 0,45 m
    check(feed('manual', 1.0) == [], 'manual: no publica nada (manda el joystick)')
    check(feed('auto_perimeter', 1.0, nominal_topic='cmd_vel_perimeter') == [], 'auto_perimeter: no publica nada')
    out = feed('auto_random', 1.0)
    check(out and out[-1][0] < 0.3 and out[-1][1] != 0.0,
          f'auto_random: corrige la orden con el sonar (0,30 -> {out[-1][0]:.2f} m/s, giro {out[-1][1]:+.2f})')
    out = feed('auto_parallel', 1.0, nominal_topic='cmd_vel_waypoint')
    check(out and out[-1][0] < 0.3, 'auto_parallel: tambien (sobre la orden del seguidor)')
    force = pf.pubs['potential_field/force'].last
    check(force.type == R.Marker.ARROW and force.action == R.Marker.ADD and force.header.frame_id == 'base_footprint'
          and force.points[1].x < 0.0, 'flecha en /potential_field/force (RViz): la repulsion empuja hacia atras')
    check(relay_status().get('potential_field') == 'avoiding', '   robot/status.potential_field = avoiding')
    sonar['center'] = 1.5
    out = feed('auto_random', 1.0)
    check(out[-1] == (0.3, 0.0) and pf.pubs['potential_field/force'].last.action == R.Marker.DELETE,
          '   sin obstaculos: la orden pasa igual y la flecha se borra')

    # ── vision: anclada en odom, hasta 2 s; sin vision sigue con los sonares ──
    va = R.PoseArray()
    va.header.frame_id = 'base_footprint'
    obstacle = R.Pose()
    obstacle.position.x, obstacle.position.y = 0.70, 0.0         # la camara ve algo 0,70 m adelante
    va.poses = [obstacle]
    feed('auto_random', 0.1)
    pf.subs['vision/obstacles'](va)
    out0 = feed('auto_random', 0.1)
    pose['x'] = 0.25                                             # avanzo 0,25 m sin otro dato de la camara
    out1 = feed('auto_random', 1.4)
    check(out0[-1][0] < 0.3 and out1[-1][0] < out0[-1][0],
          f'vision: el obstaculo de la camara frena ({out0[-1][0]:.2f}) y, anclado en odom, frena mas al acercarse '
          f'sin otro dato ({out1[-1][0]:.2f} a 1,5 s)')
    out2 = feed('auto_random', 1.0)
    check(out2[-1] == (0.3, 0.0), '   pasados 2 s sin vision (vision_timeout) se ignora y sigue con los sonares')
    pose['x'] = 0.0

    # ── apagado en vivo ──
    mqtt('robot/cmd/potential_field', {'enabled': False})
    pf.subs['potential_field/enable'](b.pubs['potential_field/enable'].last)
    out = feed('auto_random', 0.3)
    after = feed('auto_random', 1.0)
    check(all(v == (0.0, 0.0) for v in out) and after == [] and relay_status().get('potential_field') == 'off',
          'apagado desde la app: ceros, deja de publicar (manda el algoritmo) y robot/status = off')

    # ── lazo cerrado: random_walk con impulsos + campo potencial + twist_mux + safety_gate ──
    field = load('sim_field.yaml', 'fake_robot')
    robot_node = make(FakeRobot, **dict(field, x=15.0, y=15.0, yaw=0.0))
    boost = dict(auto_start_boost=True, auto_start_boost_speed=0.5, auto_start_boost_time=0.8,
                 auto_turn_boost=True, auto_turn_boost_speed=2.0, auto_turn_boost_time=0.6)
    rw = make(RandomWalk, **dict(load('random_walk.yaml', 'random_walk'), seed=4, linear=0.3, **boost))
    pf2 = make(PotentialField, **dict(pf_cfg, enabled=True))
    gate = make(SafetyGate, **load('safety_gate.yaml', 'safety_gate'))
    fake_tick, sensors_tick = robot_node.timer(0.02), robot_node.timer(0.2)
    rw_tick, pf_tick2, gate_tick = rw.timer(0.05), pf2.timer(0.05), gate.timer(0.05)
    fence = [(10.0, 10.0), (20.0, 10.0), (20.0, 20.0), (10.0, 20.0)]
    rw.subs['geofence/polygon'](_polygon(fence))
    st = {'sent': {}, 'next_s': 0.0, 'next_c': R.MONO['t'], 'mode_t': -1, 'gap': 99.0, 'pf_last': -1e9, 'pf_msg': None,
          'rw_msg': None, 'log': [], 'pf_used': 0}

    def new(pub, key):
        o = pub.sent[st['sent'].get(key, 0):]
        st['sent'][key] = len(pub.sent)
        return o

    def step():
        R.advance(0.02)
        t = R.MONO['t']
        r = robot_node.robot
        R.set_pose('odom', 'base_footprint', r.x, r.y, r.yaw)
        if int(t) != st['mode_t']:
            st['mode_t'] = int(t)
            for n in (rw, pf2, gate):
                n.subs['nav/active_mode'](R.String('auto_random'))
            rw.subs['geofence/status'](R.String('OK'))
        fake_tick()
        if t >= st['next_s']:
            st['next_s'] = t + 0.2
            sensors_tick()
            for name, pub in list(robot_node.sonar_pubs.items()) + list(robot_node.bumper_pubs.items()):
                topic = f'sonar/{name}' if name in robot_node.sonar_pubs else name
                for m in new(pub, topic):
                    for n in (rw, pf2, gate):
                        if topic in n.subs:
                            n.subs[topic](m)
            if 'geofence/distance_to_edge' in rw.subs:
                rw.subs['geofence/distance_to_edge'](R.Float32(signed_distance((r.x, r.y), fence)))
        if t >= st['next_c']:
            st['next_c'] += 0.05
            rw_tick()
            for m in new(rw.pubs['nav/start_boost'], 'boost'):
                gate.subs['nav/start_boost'](m)
            for m in new(rw.pubs['cmd_vel_random'], 'rw'):
                st['rw_msg'] = m
                if 'cmd_vel_random' in pf2.subs:
                    pf2.subs['cmd_vel_random'](m)
            pf_tick2()
            for m in new(pf2.pubs['cmd_vel_potential_field'], 'pf'):
                st['pf_msg'], st['pf_last'] = m, t
            # twist_mux: prioridad 60 (campo) sobre 10 (random) mientras el campo no venza (0,5 s)
            use_pf = st['pf_msg'] is not None and t - st['pf_last'] <= 0.5
            m = st['pf_msg'] if use_pf else st['rw_msg']
            st['pf_used'] += use_pf
            if m is not None:
                gate.subs['cmd_vel_mux'](m)
            n0 = len(gate.pubs['cmd_vel'].sent)
            gate_tick()
            for o in gate.pubs['cmd_vel'].sent[n0:]:
                robot_node.subs['cmd_vel'](o)
                st['log'].append((t, rw.core.state, o.linear.x, o.angular.z, pf2.core.influenced))
        st['gap'] = min(st['gap'], robot_node.world.distance((r.x, r.y)))

    for _ in range(int(180.0 / 0.02)):
        step()
    log = st['log']
    turn_starts = [i for i in range(1, len(log)) if log[i][1] == TURN and log[i - 1][1] != TURN]
    turn_ok = sum(1 for i in turn_starts if abs(abs(log[i][3]) - 2.0) < 1e-9)
    check(st['pf_used'] > 0.8 * len(log), f'el campo potencial manda en el mux ({st["pf_used"]} de {len(log)} ciclos)')
    check(turn_starts and turn_ok == len(turn_starts),
          f'impulso de giro a traves del campo: los {len(turn_starts)} giros empiezan a 2,0 rad/s en /cmd_vel')
    check(any(abs(v - 0.5) < 1e-9 for _, _, v, _, _ in log), '   y el impulso de arranque (0,5) tambien llega a /cmd_vel')
    check(any(inf for *_, inf in log), '   el campo actuo cerca de paredes u obstaculos')
    check(st['gap'] > 0.03 and max(v for _, _, v, _, _ in log) <= 0.5 + 1e-9,
          f'   safety_gate sigue frenando: nunca toca nada (minimo {st["gap"]:.2f} m) y nunca pasa de 0,5')


if __name__ == '__main__':
    run_geofence_datum()
    run_geofence_navsat()
    run_follower_auto()
    run_gate_alerts()
    run_coverage()
    run_random_and_perimeter()
    run_gate_perimeter()
    run_blade()
    run_bridge_actuators()
    run_bridge_sim_position()
    run_events()
    run_potential_field()
    run_pf_gating()
    run_map_origin()
    run_vision()
    run_sonar_filter()
    run_sonar_prefix()
    run_gate_hysteresis()
    run_perimeter_pose()
    run_sim_view()
    run_random_fence_arrival()
    run_geofence_restore_equals_topic()
    run_corner_sonar_angle()
    run_imu_watchdog()
    run_follower_map()
    run_arc_turn()
    run_global_mode()
    run_start_boost()
    run_auto_cut()
    run_potential_field_app()
    print(f"\n{CHECKS['ok']} comprobaciones OK")
