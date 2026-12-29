#!/usr/bin/env python3
"""Simula los modos de navegacion con los NODOS REALES de lawnbot_nav y graba un video estilo RViz (sin ROS).

Como el fake_phyphox del celular, pero para todo el robot: `fake_robot` hace de sensores (sonares, bumpers, IMU) en un mundo
con paredes y obstaculos, y alrededor corre la misma cadena que en la Pi (nav.launch.py):

    app simulada ── /robot_mode (heartbeat 1 Hz), /geofence_raw (cerco en lat/lon) ──► mode_manager, geofence_node
    fake_robot ── sonar/*, bumper/*, imu/data, TF ──► sonar_filter ─► random_walk, perimeter, potential_field, coverage_map
    coverage_parallel ─► /follower/path ─► waypoint_follower ─► cmd_vel_waypoint ┐
    random_walk, perimeter, potential_field ───────────────────► cmd_vel_<algo> ─┴► twist_mux ─► safety_gate ─► /cmd_vel
                                                                                                    (a fake_robot)

Usa la capa de ROS falsa de tools/fake_ros.py (reloj simulado: corre mucho mas rapido que el tiempo real). Solo twist_mux
(paquete externo) esta reimplementado aca, con las prioridades de config/twist_mux.yaml.

Uso (desde la carpeta del paquete, en una maquina SIN ROS 2; necesita matplotlib y ffmpeg para el video):

    python3 tools/sim_modes.py --list
    python3 tools/sim_modes.py parallel                      # -> sim_videos/parallel.mp4 (+ .csv y resumen)
    python3 tools/sim_modes.py all --gif                     # todos los escenarios, tambien en GIF
    python3 tools/sim_modes.py random --seconds 600 --speed 20
    python3 tools/sim_modes.py parallel --pose-error 0.5     # localizacion con error tipo GPS (rastro real vs estimado)
    python3 tools/sim_modes.py parallel --no-video           # solo la simulacion y el resumen

No reemplaza la prueba con ROS real (ver tools/grabar_rviz.sh y launch/sim_demo.launch.py para grabar el RViz de verdad).
"""
import argparse
import base64
import csv
import json
import math
import os
import random
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)
sys.path.insert(0, HERE)
sys.path.insert(0, PKG)
import fake_ros as R   # noqa: E402

R.install()

import yaml  # noqa: E402

from lawnbot_nav.geofence_logic import signed_distance  # noqa: E402
from lawnbot_nav.sim_scenarios import DATUM_LAT as LAT0, DATUM_LNG as LNG0, fence_json  # noqa: E402

CFG = os.path.join(PKG, 'config')
LATCHED_TOPICS = {'geofence/polygon', 'geofence/status', 'nav/active_mode', 'follower/path', 'coverage/status',
                  'coverage/markers', 'nav/safety_alert'}


def load(name, key=None):
    with open(os.path.join(CFG, name)) as f:
        data = yaml.safe_load(f)
    key = key or next(iter(data))
    return dict(data[key]['ros__parameters'])


from lawnbot_nav.sim_scenarios import SCENARIOS  # noqa: E402


# ── twist_mux (paquete externo, reimplementado) ──────────────
class TwistMux:
    def __init__(self, cfg):
        self.name = 'twist_mux'
        self.inputs = sorted(cfg['topics'].values(), key=lambda t: -t['priority'])
        self.last = {}
        self.pubs = {'cmd_vel_mux': R.Pub()}
        self.subs = {t['topic']: (lambda m, t=t['topic']: self.last.__setitem__(t, (m, R.MONO['t'])))
                     for t in self.inputs}
        self.winner = None

    def on_any(self):
        now = R.MONO['t']
        for t in self.inputs:
            got = self.last.get(t['topic'])
            if got and now - got[1] <= t['timeout']:
                if got[1] == now or self.winner != t['topic']:
                    self.winner = t['topic']
                    self.pubs['cmd_vel_mux'].publish(got[0])
                return
        self.winner = None


# ── la app simulada ──────────────────────────────────────────
class AppSim:
    """Hace de bridge/app: heartbeat de /robot_mode a 1 Hz, el cerco en /geofence_raw y potential_field/enable."""

    def __init__(self, mode, fence, pf, bypass=False):
        self.name = 'app'
        self.mode, self.fence, self.pf, self.bypass = mode, fence, pf, bypass
        self.pubs = {'robot_mode': R.Pub(), 'geofence_raw': R.Pub(), 'potential_field/enable': R.Pub(),
                     'bypass/enable': R.Pub()}
        self.subs = {}
        self.next_beat = 0.0
        self.sent_fence = False

    def tick(self, t):
        if not self.sent_fence:
            self.pubs['geofence_raw'].publish(R.String(fence_json(self.fence)))
            self.pubs['potential_field/enable'].publish(R.Bool(self.pf))
            self.pubs['bypass/enable'].publish(R.Bool(self.bypass))
            self.sent_fence = True
        if t >= self.next_beat:
            self.next_beat = t + 1.0
            self.pubs['robot_mode'].publish(R.String(self.mode if t >= 2.0 else 'idle'))


# ── error de localizacion (tipo GPS/EKF) ─────────────────────
class PoseError:
    """Error lento (Ornstein-Uhlenbeck) entre la pose real y la que ven los nodos por TF."""

    def __init__(self, sigma, tau=20.0, seed=1):
        self.sigma, self.tau, self.rng = sigma, tau, random.Random(seed)
        self.ex = self.ey = 0.0

    def step(self, dt):
        if self.sigma <= 0:
            return 0.0, 0.0
        a = math.exp(-dt / self.tau)
        b = self.sigma * math.sqrt(1 - a * a)
        self.ex = a * self.ex + b * self.rng.gauss(0, 1)
        self.ey = a * self.ey + b * self.rng.gauss(0, 1)
        return self.ex, self.ey


def noisy_sonars(world, rng):
    """Sonares con ruido como en las pruebas del filtro: sigma 3 cm, 6 % de picos hacia abajo, 8 % sin eco."""
    clean = world.sonars

    def sonars(pose, yaw_offsets=None):
        out = {}
        for k, v in clean(pose, yaw_offsets).items():
            u = rng.random()
            if u < 0.08:
                v = 1.5
            elif u < 0.14:
                v = v * rng.uniform(0.3, 0.8)
            else:
                v = v + rng.gauss(0, 0.03)
            out[k] = min(1.5, max(0.02, v))
        return out
    world.sonars = sonars


# ── simulacion ───────────────────────────────────────────────
def make(cls, **params):
    R.NodeBase.PARAM_OVERRIDES = params
    return cls()


class Sim:
    def __init__(self, sc, pose_error=0.0, noise=False, sonar_filter=True):
        from lawnbot_nav.coverage_map import CoverageMap
        from lawnbot_nav.coverage_parallel import CoverageParallel
        from lawnbot_nav.fake_robot import FakeRobot
        from lawnbot_nav.geofence_node import GeofenceNode
        from lawnbot_nav.imu_watchdog import ImuWatchdog
        from lawnbot_nav.mode_manager import ModeManager
        from lawnbot_nav.obstacle_bypass import ObstacleBypass
        from lawnbot_nav.perimeter import Perimeter
        from lawnbot_nav.potential_field import PotentialField
        from lawnbot_nav.random_walk import RandomWalk
        from lawnbot_nav.safety_gate import SafetyGate
        from lawnbot_nav.sonar_filter import SonarFilterNode
        from lawnbot_nav.waypoint_follower import WaypointFollower

        R.CLOCK['ns'], R.MONO['t'], R.TF['poses'] = 0, 1000.0, {}
        self.t0 = R.MONO['t']
        ov = sc.get('overrides', {})
        geo = load('robot_geometry.yaml', '/**')
        prefix = {'sonar_topic_prefix': 'sonar_filtered' if sonar_filter else 'sonar'}
        x, y, yaw = sc['start']
        world = load(sc['world'], 'fake_robot')
        # El robot simulado publica odom -> base_footprint (como el EKF local) y map -> odom es la identidad (sin GPS).
        self.robot = make(FakeRobot, **dict(world, **geo, frame_id='odom', x=x, y=y, yaw=yaw, tau=0.1,
                                            publish_markers=False))
        if noise:
            noisy_sonars(self.robot.world, random.Random(7))
        persist = os.path.join(tempfile.mkdtemp(), 'cerco.json')
        fol = dict(load('waypoint_follower_map.yaml'))
        self.nodes = [
            self.robot,
            make(ModeManager, **load('mode_manager.yaml')),
            make(GeofenceNode, **dict(load('geofence.yaml'), conversion_mode='datum', datum_lat=LAT0, datum_lng=LNG0,
                                      persist_path=persist)),
            make(CoverageParallel, **load('coverage.yaml')),
            make(WaypointFollower, **fol),
            make(RandomWalk, **dict(load('random_walk.yaml'), **prefix, **ov.get('random_walk', {}))),
            make(Perimeter, **dict(load('perimeter.yaml'), **geo, **prefix, **ov.get('perimeter', {}))),
            make(PotentialField, **dict(load('potential_field.yaml'), **geo, **prefix)),
            make(CoverageMap, **dict(load('coverage_map.yaml'), **geo, **prefix, origin_source='none',
                                     count_only_when_cutting=False)),
            make(ImuWatchdog, **load('imu_watchdog.yaml')),
            make(ObstacleBypass, **dict(load('obstacle_bypass.yaml'), **prefix)),
            make(SafetyGate, **dict(load('safety_gate.yaml'), **prefix)),
        ]
        if sonar_filter:
            self.nodes.append(make(SonarFilterNode, **load('sonar_filter.yaml')))
        self.by_name = {type(n).__name__: n for n in self.nodes}
        self.mux = TwistMux(load('twist_mux.yaml'))
        self.app = AppSim(sc['mode'], sc['fence'], sc['potential_field'], sc.get('bypass', False))
        self.all = self.nodes + [self.mux, self.app]
        self.sent_idx = {}
        self.seen_subs = {}
        self.last_msg = {}
        self.next_fire = {}
        self.err = PoseError(pose_error)
        self.est = (x, y, yaw)
        self.bumper_hits = 0
        self._pressed = set()

    def node(self, name):
        return self.by_name[name]

    # Entrega de mensajes: todo lo publicado llega a quien este suscripto (como DDS, sin perdidas)
    def route(self):
        moved = True
        while moved:
            moved = False
            for n in self.all:
                for topic, pub in list(n.pubs.items()):
                    key = (id(n), topic)
                    i = self.sent_idx.get(key, 0)
                    if i >= len(pub.sent):
                        continue
                    msgs = pub.sent[i:]
                    self.sent_idx[key] = len(pub.sent)
                    self.last_msg[topic] = msgs[-1]
                    for m in msgs:
                        for d in self.all:
                            if d is not n and topic in d.subs:
                                d.subs[topic](m)
                    if topic in self.mux.subs:
                        self.mux.on_any()
                    moved = True
            # suscripciones nuevas (un algoritmo que se activa) reciben el ultimo mensaje latched
            for d in self.nodes:
                for topic in list(d.subs.keys()):
                    cb = d.subs[topic]
                    if self.seen_subs.get((id(d), topic)) is not cb:
                        self.seen_subs[(id(d), topic)] = cb
                        if topic in LATCHED_TOPICS and topic in self.last_msg:
                            cb(self.last_msg[topic])
                            moved = True

    def publish_tf(self, dt):
        r = self.robot.robot
        ex, ey = self.err.step(dt)
        ex_, ey_ = r.x + ex, r.y + ey
        self.est = (ex_, ey_, r.yaw)
        for key in (('odom', 'base_footprint'), ('map', 'base_footprint')):
            R.set_pose(*key, ex_, ey_, r.yaw)
        R.set_pose('map', 'odom', 0.0, 0.0, 0.0)
        R.set_pose('odom', 'map', 0.0, 0.0, 0.0)

    def step(self, dt=0.01):
        R.advance(dt)
        t = R.MONO['t']
        self.app.tick(t - self.t0)
        for n in self.nodes:
            for tm in n._timer_objs:
                nf = self.next_fire.get(id(tm))
                if nf is None:
                    nf = self.next_fire[id(tm)] = t
                if t + 1e-9 >= nf:
                    self.next_fire[id(tm)] = nf + tm.period
                    tm.fire()
                    if n is self.robot and tm.period == self.robot.dt:
                        self.publish_tf(tm.period)
                    self.route()
        self.mux.on_any()
        self.route()
        pressed = {k for k, v in self.robot.current_bumpers().items() if v}
        self.bumper_hits += len(pressed - self._pressed)
        self._pressed = pressed

    def lidar_now(self):
        """Ultima lectura del lidar si es reciente (sin retorno fake_robot no publica, como el nodo real)."""
        pub = self.robot.pubs.get('tfmini/range')
        if pub is None or not pub.sent:
            return None
        m = pub.sent[-1]
        age = R.CLOCK['ns'] - (m.header.stamp.sec * 10**9 + m.header.stamp.nanosec)
        return m.range if age <= 0.5e9 else None

    def snapshot(self):
        r = self.robot.robot
        g = self.node('SafetyGate').pubs['cmd_vel'].last
        lm = self.last_msg
        sonars = {k: lm[f'sonar/{k}'].range for k in ('left', 'center', 'right') if f'sonar/{k}' in lm}
        cov = lm.get('coverage/map')
        path = lm.get('follower/path')
        fol = self.node('WaypointFollower').core
        mode = lm['nav/active_mode'].data if 'nav/active_mode' in lm else '-'
        algo = {'auto_random': self.node('RandomWalk').core, 'auto_perimeter': self.node('Perimeter').core}.get(mode)
        return {
            't': R.MONO['t'] - self.t0, 'x': r.x, 'y': r.y, 'yaw': r.yaw, 'v': r.v, 'w': r.w,
            'est': self.est,
            'cmd': (g.linear.x, g.angular.z) if g else (0.0, 0.0),
            'mode': mode, 'mux': self.mux.winner,
            'sonars': sonars, 'pressed': sorted(self._pressed),
            'follower': fol.state, 'algo_state': getattr(algo, 'state', None) if algo else None,
            'coverage_status': lm['coverage/status'].data if 'coverage/status' in lm else '',
            'pf': lm['potential_field/status'].data if 'potential_field/status' in lm else '',
            'bypass': lm['bypass/status'].data if 'bypass/status' in lm else '',
            'lidar': self.lidar_now(),
            'safety': lm['nav/safety_alert'].data if 'nav/safety_alert' in lm else '',
            'geofence': lm['geofence/status'].data if 'geofence/status' in lm else '',
            'grid': cov.data if cov is not None else None,
            'path': [(p.pose.position.x, p.pose.position.y) for p in path.poses] if path is not None else [],
        }


def run(name, sc, seconds, fps_sim, pose_error, noise, quiet=False):
    sim = Sim(sc, pose_error=pose_error, noise=noise)
    snaps, trail = [], []
    dt, every = 0.01, max(1, int(round(1.0 / fps_sim / 0.01)))
    min_gap, n = 99.0, int(seconds / dt)
    stuck_window = 90.0                 # s sin moverse 0,3 m en modo automatico = atascado (corta la simulacion)
    sim.stuck_at = None
    for k in range(n):
        sim.step(dt)
        r = sim.robot.robot
        if k % 10 == 0:
            trail.append((R.MONO['t'] - sim.t0, r.x, r.y, r.yaw, *sim.est[:2]))
            min_gap = min(min_gap, sim.robot.world.distance((r.x, r.y)))
        if k % every == 0:
            snaps.append(sim.snapshot())
        if k % 100 == 0 and k * dt > stuck_window + 5:
            back = [p for p in trail if p[0] >= trail[-1][0] - stuck_window]
            if max(math.dist((p[1], p[2]), (r.x, r.y)) for p in back) < 0.3:
                sim.stuck_at = (round(back[0][0], 1), round(r.x, 2), round(r.y, 2))
                snaps.append(sim.snapshot())
                print(f'  ATASCADO: sin moverse 0,3 m desde t={back[0][0]:.0f} s en ({r.x:.2f}, {r.y:.2f})')
                break
        if sc['mode'] == 'auto_parallel' and sim.node('WaypointFollower').core.state in ('DONE', 'ERROR') and k * dt > 30:
            snaps.append(sim.snapshot())
            break
        if not quiet and k % 6000 == 0:
            print(f'  t={k * dt:5.0f} s  modo={snaps[-1]["mode"]:<15} pos=({r.x:5.2f}, {r.y:5.2f})', flush=True)
    return sim, snaps, trail, min_gap


def summary(name, sc, sim, snaps, trail, min_gap):
    from lawnbot_nav.coverage_logic import swath_coverage
    pts = [(x, y) for _, x, y, *_ in trail]
    dist = sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))
    cov = load('coverage.yaml')
    ratio = swath_coverage(sc['fence'], pts, cov['cutting_width'] / 2.0) if pts else 0.0
    outside = min(signed_distance(p, sc['fence']) for p in pts) if pts else 0.0
    last = snaps[-1]
    alerts = sorted({m.data for n in sim.nodes for t, p in n.pubs.items() if t == 'nav/alert_in' for m in p.sent})
    return {
        'escenario': name, 'modo': sc['mode'], 'segundos_simulados': round(last['t'], 1),
        'distancia_m': round(dist, 1), 'cobertura_del_cerco_pct': round(100 * ratio, 1),
        'distancia_minima_a_obstaculos_m': round(min_gap, 3), 'contactos_de_bumper': sim.bumper_hits,
        'minima_distancia_al_borde_del_cerco_m': round(outside, 2),
        'estado_final_seguidor': last['follower'], 'coverage_status': last['coverage_status'],
        'alertas': alerts,
        'atascado_desde_t_x_y': sim.stuck_at,
    }


# ── video estilo RViz ────────────────────────────────────────
BG, GRID = '#303030', '#5a5a5e'
PASSES_CMAP = None      # se arma al importar matplotlib (1, 2, 3, 4+ pasadas)


def cov_short(status):
    if status.startswith('OK'):
        kv = dict(p.split('=', 1) for p in status.split() if '=' in p)
        return f"OK, {kv.get('lineas', '?')} lineas, {kv.get('longitud', '?')} m"
    return status[:34]


def decode_grid(text):
    d = json.loads(text)
    passes = list(base64.b64decode(d['passes']))
    return d, passes


def render(name, sc, sim, snaps, trail, out_dir, speed, fps, gif, width_px=1280):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap
    from matplotlib.patches import Circle, Polygon, Wedge
    global PASSES_CMAP
    PASSES_CMAP = ListedColormap(['#2f6b33', '#3f8f44', '#5db862', '#8fe394'])

    world = sim.robot.world
    fence = sc['fence']
    fx = [p[0] for p in fence]
    fy = [p[1] for p in fence]
    pad = 1.5
    xmin, xmax, ymin, ymax = min(fx) - pad, max(fx) + pad, min(fy) - pad, max(fy) + pad
    # si el mundo es chico (cuarto) se muestra entero
    wx = [c for a, b in world.walls for c in (a[0], b[0])]
    wy = [c for a, b in world.walls for c in (a[1], b[1])]
    if max(wx) - min(wx) < 15:
        xmin, xmax, ymin, ymax = min(wx) - 0.7, max(wx) + 0.7, min(wy) - 0.7, max(wy) + 0.7

    W, H = width_px / 100, 7.2
    fig = plt.figure(figsize=(W, H), dpi=100, facecolor=BG)
    ax = fig.add_axes([0.0, 0.0, 0.70, 1.0], facecolor=BG)
    side = fig.add_axes([0.70, 0.0, 0.30, 1.0], facecolor='#262626')
    side.axis('off')

    footprint = world.footprint.outline if world.footprint is not None else [
        (-0.2463, -0.2127), (0.2137, -0.2127), (0.2137, 0.2113), (-0.2463, 0.2113)]
    zones = world.zones
    from lawnbot_nav.robot_geometry import LIDAR_MOUNT, LIDAR_YAW_DEG, SONAR_MOUNTS
    syaw = sim.robot.sonar_yaw

    def tf(pose, pts):
        c, s = math.cos(pose[2]), math.sin(pose[2])
        return [(pose[0] + c * a - s * b, pose[1] + s * a + c * b) for a, b in pts]

    frame_dt = speed / fps
    tmp = tempfile.mkdtemp(prefix=f'sim_{name}_')
    mp4 = os.path.join(out_dir, f'{name}.mp4')
    ff = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgba',
                           '-s', f'{int(W * 100)}x{int(H * 100)}', '-r', str(fps), '-i', '-',
                           '-vf', 'pad=ceil(iw/2)*2:ceil(ih/2)*2', '-pix_fmt', 'yuv420p', '-c:v', 'libx264',
                           '-crf', '23', '-preset', 'veryfast', mp4], stdin=subprocess.PIPE)

    tt = [s['t'] for s in snaps]
    t_end = tt[-1]
    n_frames = int(t_end / frame_dt) + 1 + fps          # +1 s quieto al final
    si = 0
    grid_cache = {}
    for fi in range(n_frames):
        t = min(fi * frame_dt, t_end)
        while si + 1 < len(snaps) and snaps[si + 1]['t'] <= t:
            si += 1
        s = snaps[si]
        ax.clear()
        ax.set_facecolor(BG)
        ax.set_xlim(xmin, xmax)
        ax.set_ylim(ymin, ymax)
        ax.set_aspect('equal')
        ax.set_xticks([])
        ax.set_yticks([])
        for sp in ax.spines.values():
            sp.set_visible(False)
        for gx in range(math.floor(xmin), math.ceil(xmax) + 1):
            ax.axvline(gx, color=GRID, lw=0.5, zorder=0)
        for gy in range(math.floor(ymin), math.ceil(ymax) + 1):
            ax.axhline(gy, color=GRID, lw=0.5, zorder=0)

        # mapa de cobertura (coverage_map, /coverage/map): pasadas por celda
        if s['grid']:
            if s['grid'] not in grid_cache:
                grid_cache.clear()
                grid_cache[s['grid']] = decode_grid(s['grid'])
            d, passes = grid_cache[s['grid']]
            import numpy as np
            arr = np.array(passes, dtype=float).reshape(d['height'], d['width'])
            arr = np.ma.masked_where(arr <= 0, arr)
            x0, y0, res = d['origin'][0], d['origin'][1], d['resolution']
            ax.imshow(arr, origin='lower', cmap=PASSES_CMAP, vmin=0.5, vmax=4.5, alpha=0.6, zorder=1,
                      extent=(x0, x0 + d['width'] * res, y0, y0 + d['height'] * res), interpolation='nearest')

        ax.add_patch(Polygon(fence, closed=True, fill=False, ec='#39d353', lw=2.0, zorder=3))
        for a, b in world.walls:
            ax.plot([a[0], b[0]], [a[1], b[1]], color='#d9d9d9', lw=3, solid_capstyle='round', zorder=4)
        for cx, cy, r in world.circles:
            ax.add_patch(Circle((cx, cy), r, fc='#d98c33', ec='#ffb366', zorder=4))

        if s['path']:
            px, py = zip(*s['path'])
            ax.plot(px, py, color='#4fc3f7', lw=0.8, alpha=0.7, zorder=5)

        tr = [p for p in trail if p[0] <= t]
        if len(tr) > 1:
            ax.plot([p[1] for p in tr], [p[2] for p in tr], color='#ffeb3b', lw=1.4, zorder=6)
            if sim.err.sigma > 0:
                ax.plot([p[4] for p in tr], [p[5] for p in tr], color='#ff6ec7', lw=0.9, alpha=0.8, zorder=6)

        pose = (s['x'], s['y'], s['yaw'])
        # sonares: cono de 15 grados con el alcance medido (rojo cerca, verde lejos)
        for k, rng in s['sonars'].items():
            mx, my = SONAR_MOUNTS[k]
            (ox, oy), = tf(pose, [(mx, my)])
            ang = math.degrees(pose[2]) + syaw[k]
            col = '#ff5252' if rng < 0.3 else ('#ffb74d' if rng < 0.6 else '#66bb6a')
            ax.add_patch(Wedge((ox, oy), rng, ang - 7.5, ang + 7.5, fc=col, alpha=0.35, ec=col, lw=0.5, zorder=7))
        if s['lidar'] is not None:      # haz del lidar del costado derecho (TF-Mini)
            (lx, ly), = tf(pose, [LIDAR_MOUNT])
            ang = pose[2] + math.radians(LIDAR_YAW_DEG)
            ax.plot([lx, lx + s['lidar'] * math.cos(ang)], [ly, ly + s['lidar'] * math.sin(ang)],
                    color='#ff1744', lw=1.6, zorder=7)
            ax.plot([lx + s['lidar'] * math.cos(ang)], [ly + s['lidar'] * math.sin(ang)], 'o', color='#ff1744', ms=3,
                    zorder=7)
        ax.add_patch(Polygon(tf(pose, footprint), closed=True, fc='#1e88e5', ec='white', lw=1.0, alpha=0.9, zorder=8))
        for bname, pts in zones.items():
            if bname in s['pressed'] and pts:
                q = tf(pose, pts)
                ax.plot([p[0] for p in q], [p[1] for p in q], color='#ff1744', lw=4, zorder=9)
        hx, hy = tf(pose, [(0.32, 0.0)])[0]
        ax.annotate('', xy=(hx, hy), xytext=(pose[0], pose[1]),
                    arrowprops=dict(arrowstyle='->', color='white', lw=1.5), zorder=10)
        ax.text(xmin + 0.15, ymin + 0.15, '1 m', color='#aaaaaa', fontsize=8, zorder=10)

        # panel lateral
        side.clear()
        side.axis('off')
        side.set_xlim(0, 1)
        side.set_ylim(0, 1)
        lines = [
            ('lawnbot_nav - simulacion', 13, 'white', 'bold'),
            (sc['title'], 9, '#cfcfcf', 'normal'),
            ('', 6, 'white', 'normal'),
            (f't = {s["t"]:6.1f} s   (x{speed:g})', 12, '#ffeb3b', 'bold'),
            (f'/nav/active_mode: {s["mode"]}', 10, 'white', 'normal'),
            (f'twist_mux gana:   {s["mux"] or "-"}', 10, 'white', 'normal'),
            (f'/cmd_vel:  v={s["cmd"][0]:+.2f} m/s  w={s["cmd"][1]:+.2f} rad/s', 10, 'white', 'normal'),
            (f'geofence: {s["geofence"]}', 10, 'white', 'normal'),
        ]
        if sc['mode'] == 'auto_parallel':
            lines += [(f'seguidor: {s["follower"]}', 10, 'white', 'normal'),
                      (f'coverage: {cov_short(s["coverage_status"])}', 9, 'white', 'normal')]
        if s['algo_state']:
            lines.append((f'estado: {s["algo_state"]}', 10, 'white', 'normal'))
        if sc.get('bypass'):
            col = '#ff9800' if s['bypass'] in ('TURN', 'FOLLOW', 'ROUND') else 'white'
            lines.append((f'obstacle_bypass: {s["bypass"] or "-"}', 10, col, 'normal'))
        if sc['potential_field']:
            col = '#ff9800' if s['pf'] == 'avoiding' else 'white'
            lines.append((f'potential_field: {s["pf"] or "-"}', 10, col, 'normal'))
        if sim.stuck_at and t >= t_end:
            lines.append((f'ATASCADO desde t={sim.stuck_at[0]:.0f} s', 12, '#ff5252', 'bold'))
        if s['safety']:
            lines.append((f'safety_gate: {s["safety"][:30]}', 9, '#cfcfcf' if s['safety'] == 'none' else '#ff8a80', 'normal'))
        son = '  '.join(f'{k[0].upper()}={v:.2f}' for k, v in s['sonars'].items())
        lidar = f'{s["lidar"]:.2f} m' if s['lidar'] is not None else 'sin retorno'
        lines += [(f'sonares [m]: {son}', 9, '#cfcfcf', 'normal'),
                  (f'lidar (derecha): {lidar}', 9, '#ff8a80' if s['lidar'] is not None else '#cfcfcf', 'normal'),
                  (f'bumpers: {", ".join(p.split("/")[1][:2] for p in s["pressed"]) or "-"}', 9,
                   '#ff8a80' if s['pressed'] else '#cfcfcf', 'normal'),
                  ('', 6, 'white', 'normal'),
                  ('Referencias', 10, 'white', 'bold'),
                  ('verde: cerco   gris: paredes   naranja: obstaculos', 8, '#cfcfcf', 'normal'),
                  ('amarillo: rastro real   celeste: ruta planificada', 8, '#cfcfcf', 'normal'),
                  ('verde claro: celdas cortadas (coverage_map)', 8, '#cfcfcf', 'normal'),
                  ('rojo: haz del lidar del costado (TF-Mini)', 8, '#cfcfcf', 'normal')]
        if sim.err.sigma > 0:
            lines.append((f'rosa: pose estimada (error ~{sim.err.sigma:.1f} m)', 8, '#ff6ec7', 'normal'))
        y = 0.96
        for text, size, col, weight in lines:
            side.text(0.05, y, text, fontsize=size, color=col, weight=weight, va='top', family='monospace'
                      if size <= 10 and weight == 'normal' else None, wrap=True)
            y -= 0.010 + size * 0.0036
        fig.canvas.draw()
        ff.stdin.write(fig.canvas.buffer_rgba().tobytes())
    ff.stdin.close()
    ff.wait()
    plt.close(fig)
    outs = [mp4]
    if gif:
        g = os.path.join(out_dir, f'{name}.gif')
        pal = os.path.join(tmp, 'pal.png')
        flt = 'fps=8,scale=720:-1:flags=lanczos'
        subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-i', mp4, '-vf', f'{flt},palettegen=max_colors=96', pal],
                       check=True)
        subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-i', mp4, '-i', pal, '-lavfi',
                        f'{flt}[x];[x][1:v]paletteuse=dither=bayer:bayer_scale=4', g], check=True)
        outs.append(g)
    return outs


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('scenario', nargs='?', default='all', help=f"uno de {', '.join(SCENARIOS)} o 'all'")
    ap.add_argument('--list', action='store_true', help='lista los escenarios')
    ap.add_argument('--out', default='sim_videos', help='carpeta de salida (por defecto sim_videos/)')
    ap.add_argument('--seconds', type=float, help='segundos simulados (por defecto, los del escenario)')
    ap.add_argument('--speed', type=float, help='aceleracion del video (por defecto, la del escenario)')
    ap.add_argument('--fps', type=int, default=15)
    ap.add_argument('--gif', action='store_true', help='ademas del MP4, un GIF liviano')
    ap.add_argument('--no-video', action='store_true', help='solo simular y escribir CSV y resumen')
    ap.add_argument('--pose-error', type=float, default=0.0,
                    help='error de localizacion [m] (lento, tipo GPS): los nodos ven la pose con este error')
    ap.add_argument('--noise', action='store_true', help='sonares con ruido, picos y ecos perdidos')
    ap.add_argument('--suffix', default='', help='se agrega al nombre de los archivos (p. ej. _gps)')
    a = ap.parse_args()
    if a.list:
        for k, sc in SCENARIOS.items():
            print(f'{k:16} {sc["title"]}\n{"":16} {sc["note"]}')
        return
    names = list(SCENARIOS) if a.scenario == 'all' else [a.scenario]
    for nm in names:
        if nm not in SCENARIOS:
            sys.exit(f"escenario desconocido '{nm}' (ver --list)")
    os.makedirs(a.out, exist_ok=True)
    results = []
    for nm in names:
        sc = SCENARIOS[nm]
        speed = a.speed or sc['speed']
        print(f'\n== {nm}: {sc["title"]}')
        fps_sim = max(1.0, a.fps / speed)
        out_name = nm + a.suffix
        sim, snaps, trail, min_gap = run(nm, sc, a.seconds or sc['seconds'], fps_sim * 2, a.pose_error, a.noise)
        res = summary(nm, sc, sim, snaps, trail, min_gap)
        results.append(res)
        with open(os.path.join(a.out, f'{out_name}.csv'), 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['t', 'x', 'y', 'yaw', 'x_estimada', 'y_estimada'])
            w.writerows([[f'{v:.3f}' for v in row] for row in trail])
        for k, v in res.items():
            print(f'  {k}: {v}')
        if not a.no_video:
            outs = render(out_name, sc, sim, snaps, trail, a.out, speed, a.fps, a.gif)
            print('  video: ' + ', '.join(outs))
    with open(os.path.join(a.out, 'resumen.json'), 'w') as f:
        json.dump(results, f, indent=2, ensure_ascii=False)


if __name__ == '__main__':
    main()
