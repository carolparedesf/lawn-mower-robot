#!/usr/bin/env python3
"""gps_anchor: fija el origen del mapa una sola vez y no lo vuelve a mover.

Modos (parametro `mode`, lo pasa localization.launch.py segun gps_mode):
  anchor  con el robot quieto (segun /odom/unfiltered) promedia /gps/fix_all (todos los fixes, aunque haya
          pocos satelites) y el yaw del IMU durante `window_s`, o menos si el error del promedio ya bajo de
          `target_sigma_m`. Si el robot se mueve, empieza de nuevo.
  base    el robot arranca en un punto fijo marcado en el patio, mirando hacia una marca: usa la posicion y
          el rumbo guardados en `base_path` sin esperar al GPS. Si no hay base guardada, cae a anchor.
  survey  mide la base: promedia como anchor pero mas tiempo (300 s por defecto), la guarda en `base_path`
          y NO llama al datum. Se corre una vez, con el robot quieto en el punto base y mirando a la marca:
            ros2 run berryimu_gps gps_anchor --ros-args -r __node:=gps_survey -p mode:=survey
          El rumbo guardado es el del IMU con los motores quietos; `base_yaw_true_deg` lo reemplaza por un
          rumbo verdadero medido a mano (grados ENU: 0 = este, 90 = norte; p. ej. de una imagen satelital).

En anchor y base se llama una vez al servicio `datum` de navsat_transform (que arranca con
wait_for_datum: true). Desde ahi fromLL convierte el cerco con ese origen fijo y el EKF global no fusiona
GPS: el mapa no salta. Publica ~/status (/gps_anchor/status; /gps_survey/status al medir) y guarda el ancla en `persist_path`.
"""
import json
import math
import os
import time

import rclpy
from geographic_msgs.msg import GeoPose
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from robot_localization.srv import SetDatum
from sensor_msgs.msg import Imu, NavSatFix
from std_msgs.msg import String

from berryimu_gps.anchor_logic import AnchorEstimator, base_yaw_imu

SURVEY_DEFAULTS = {'window_s': 300.0, 'min_window_s': 120.0, 'target_sigma_m': 0.3}
ANCHOR_DEFAULTS = {'window_s': 60.0, 'min_window_s': 20.0, 'target_sigma_m': 0.5}


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class GpsAnchor(Node):
    def __init__(self):
        super().__init__('gps_anchor')
        d = self.declare_parameter
        self.mode = d('mode', 'anchor').value                 # anchor | base | survey
        defaults = SURVEY_DEFAULTS if self.mode == 'survey' else ANCHOR_DEFAULTS
        d('window_s', defaults['window_s'])
        d('min_window_s', defaults['min_window_s'])
        d('target_sigma_m', defaults['target_sigma_m'])
        d('min_fixes', 10)
        d('max_fix_error_m', 25.0)
        d('still_lin_eps', 0.01)        # m/s
        d('still_ang_eps', 0.02)        # rad/s
        d('still_time_s', 1.0)
        d('datum_service', 'datum')
        d('persist_path', '~/.ros/lawnbot_anchor.json')
        d('base_path', '~/.ros/lawnbot_base.json')
        d('base_yaw_true_deg', float('nan'))
        d('magnetic_declination_radians', -0.27273)   # la misma que navsat.yaml
        gp = self.get_parameter
        self.est = AnchorEstimator(gp('window_s').value, gp('min_window_s').value, gp('min_fixes').value,
                                   gp('target_sigma_m').value, gp('max_fix_error_m').value)
        self.lin_eps = gp('still_lin_eps').value
        self.ang_eps = gp('still_ang_eps').value
        self.still_time = gp('still_time_s').value
        self.persist = os.path.expanduser(gp('persist_path').value)
        self.base_path = os.path.expanduser(gp('base_path').value)
        self.base_yaw_true = gp('base_yaw_true_deg').value
        self.declination = gp('magnetic_declination_radians').value

        self.still_since = None
        self.last_odom = None
        self.done = False
        self.pending = None             # futuro de la llamada al servicio
        self.result = None              # (lat, lon, yaw, texto)
        self.last_log = 0.0

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(String, '~/status', latched)   # /gps_anchor/status o /gps_survey/status
        self.client = self.create_client(SetDatum, gp('datum_service').value)
        self.create_subscription(Odometry, '/odom/unfiltered', self.on_odom, 10)
        self.create_subscription(NavSatFix, '/gps/fix_all', self.on_fix, 10)
        self.create_subscription(Imu, '/imu/data', self.on_imu, 10)

        self.base = None
        if self.mode == 'base':
            self.base = self.load_base()
            if self.base is None:
                self.mode = 'anchor'
                self.set_status(f'WARN: no hay base en {self.base_path}; se usa el modo anchor '
                                '(medila con mode:=survey)')
        if self.mode == 'base':
            self.set_status(f'BASE: lat {self.base["lat"]:.7f} lon {self.base["lon"]:.7f} '
                            f'yaw {math.degrees(self.base["yaw"]):.1f} deg; el robot tiene que estar en el '
                            'punto base mirando hacia la marca')
        elif self.mode == 'survey':
            self.set_status(f'SURVEY: midiendo la base ({gp("window_s").value:.0f} s), robot quieto en el punto base')
        else:
            self.set_status('WAITING: dejar el robot quieto para promediar el GPS')
        self.create_timer(1.0, self.tick)

    # ── Utilidades ───────────────────────────────────────────

    def now(self):
        return time.monotonic()

    def set_status(self, text):
        self.status_pub.publish(String(data=text))
        self.get_logger().info(text)

    def load_base(self):
        try:
            with open(self.base_path) as f:
                b = json.load(f)
            b = {'lat': float(b['lat']), 'lon': float(b['lon']), 'yaw': float(b['yaw'])}
            if any(math.isnan(v) for v in b.values()):
                return None
            return b
        except (OSError, ValueError, KeyError, TypeError):
            return None

    def save(self, path, data):
        if not path:
            return
        try:
            os.makedirs(os.path.dirname(path), exist_ok=True)
            with open(path, 'w') as f:
                json.dump(data, f, indent=2)
        except OSError as e:
            self.get_logger().warn(f'no se pudo guardar {path}: {e}')

    def still(self):
        t = self.now()
        return (self.still_since is not None and self.last_odom is not None and t - self.last_odom < 0.5
                and t - self.still_since >= self.still_time)

    # ── Entradas ─────────────────────────────────────────────

    def on_odom(self, msg):
        t = self.now()
        self.last_odom = t
        if abs(msg.twist.twist.linear.x) < self.lin_eps and abs(msg.twist.twist.angular.z) < self.ang_eps:
            if self.still_since is None:
                self.still_since = t
        else:
            self.still_since = None

    def collecting(self):
        return not self.done and self.pending is None and self.mode in ('anchor', 'survey')

    def on_fix(self, msg):
        if not self.collecting() or msg.status.status < 0:
            return
        sigma = math.sqrt(max(msg.position_covariance[0], msg.position_covariance[4], 0.0)) \
            if msg.position_covariance_type else float('nan')
        if not self.est.add_fix(self.now(), msg.latitude, msg.longitude, sigma, self.still()):
            self.set_status('WAITING: el robot se movio, se reinicia el promedio del GPS')

    def on_imu(self, msg):
        if self.collecting():
            self.est.add_yaw(yaw_from_quat(msg.orientation), self.still())

    # ── Ciclo ────────────────────────────────────────────────

    def tick(self):
        if self.done:
            return
        if self.pending is not None:
            if self.pending.done():
                self.finish()
            return
        if self.mode == 'base':
            b = self.base
            self.call_datum(b['lat'], b['lon'], b['yaw'], f'BASE fija ({self.base_path})')
            return
        t = self.now()
        r = self.est.estimate()
        if r is not None and t - self.last_log >= 10.0:
            self.last_log = t
            self.set_status(f'AVERAGING: {r.n} fixes en {r.duration_s:.0f} s, dispersion {r.spread_m:.1f} m, '
                            f'error del promedio ~{r.sigma_m:.1f} m')
        if not self.est.ready(t):
            return
        if self.mode == 'survey':
            yaw = base_yaw_imu(r.yaw if r.yaw is not None else float('nan'), self.base_yaw_true,
                               self.declination)
            self.save(self.base_path, {'lat': r.lat, 'lon': r.lon, 'yaw': yaw, 'sigma_m': r.sigma_m,
                                       'spread_m': r.spread_m, 'n': r.n, 'duration_s': r.duration_s,
                                       'yaw_source': 'manual' if not math.isnan(self.base_yaw_true) else 'imu',
                                       'stamp': time.time()})
            self.done = True
            self.set_status(f'SURVEYED: base guardada en {self.base_path}: lat {r.lat:.7f} lon {r.lon:.7f} '
                            f'yaw {math.degrees(yaw):.1f} deg, error estimado ~{r.sigma_m:.1f} m')
            return
        self.call_datum(r.lat, r.lon, r.yaw if r.yaw is not None else 0.0,
                        f'{r.n} fixes en {r.duration_s:.0f} s, error estimado ~{r.sigma_m:.1f} m')
        self.anchor_extra = {'sigma_m': r.sigma_m, 'spread_m': r.spread_m, 'n': r.n,
                             'duration_s': r.duration_s}

    def call_datum(self, lat, lon, yaw, text):
        if not self.client.service_is_ready():
            if self.now() - self.last_log >= 10.0:
                self.last_log = self.now()
                self.set_status('WAITING: servicio datum de navsat_transform no disponible')
            return
        req = SetDatum.Request()
        geo = GeoPose()
        geo.position.latitude = lat
        geo.position.longitude = lon
        geo.position.altitude = 0.0
        geo.orientation.z = math.sin(yaw / 2.0)
        geo.orientation.w = math.cos(yaw / 2.0)
        req.geo_pose = geo
        self.result = (lat, lon, yaw, text)
        self.pending = self.client.call_async(req)

    def finish(self):
        lat, lon, yaw, text = self.result
        try:
            self.pending.result()
        except Exception as e:      # noqa: BLE001
            self.set_status(f'ERROR: fallo el servicio datum ({e}); se reintenta')
            self.pending = None
            return
        self.done = True
        self.set_status(f'ANCHORED: lat {lat:.7f} lon {lon:.7f} yaw {math.degrees(yaw):.1f} deg, {text}')
        data = {'mode': self.mode, 'lat': lat, 'lon': lon, 'yaw': yaw, 'stamp': time.time()}
        data.update(getattr(self, 'anchor_extra', {}))
        self.save(self.persist, data)


def main(args=None):
    rclpy.init(args=args)
    node = GpsAnchor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
