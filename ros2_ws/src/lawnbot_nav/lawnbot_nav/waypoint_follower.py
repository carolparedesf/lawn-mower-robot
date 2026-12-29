#!/usr/bin/env python3
"""Seguidor de waypoints (pure pursuit). Publica en /cmd_vel_waypoint (entrada de twist_mux).

No arranca solo: espera std_msgs/Bool true en /follower/enable, o entra automaticamente al pasar
a un modo de auto_start_modes (solo con cerco OK y el robot dentro). Acepta rutas por
/follower/path. La logica esta en pure_pursuit.py y auto_start.py.
Se pausa (y exige `false` + `true` para reanudar) ante: cualquier mensaje en /cmd_vel_manual,
/estop true, o salir de allowed_modes. Con TF caida o pose vieja publica cero.
"""
import math
import signal
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool, Float32, String
from tf2_ros import Buffer, TransformListener

from lawnbot_nav.auto_start import (BLOCKED, START, TIMEOUT, AutoStart,
                                    AutoStartInputs)
from lawnbot_nav.pure_pursuit import (DONE, ERROR, IDLE, RUNNING, FollowerParams,
                                      WaypointFollowerCore)
from lawnbot_nav.route_anchor import (JUMP, REANCHOR, reanchor_decision,
                                      transform_points)
from lawnbot_nav.tf_utils import lookup_pose

LATCHED = QoSProfile(
    history=HistoryPolicy.KEEP_LAST, depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL)

MODE_STALE_S = 3.0   # /nav/active_mode se republica cada 1 s


class WaypointFollower(Node):
    def __init__(self):
        super().__init__('waypoint_follower')

        d = self.declare_parameter
        d('frame_id', 'odom')
        d('base_frame', 'base_footprint')
        d('waypoints', [0.0, 0.0])           # lista plana [x0, y0, x1, y1, ...] en metros
        d('relative_to_start', True)
        d('loop', False)
        d('lookahead_distance', 0.5)
        d('max_linear', 0.2)
        d('min_linear', 0.0)
        d('max_angular', 0.6)
        d('min_turn', 0.0)
        d('goal_tolerance', 0.2)
        d('rotate_in_place_angle', 0.7)
        d('rotate_exit_ratio', 0.5)
        d('turn_gain', 1.5)
        d('slowdown_radius', 0.6)
        d('progress_timeout', 20.0)
        d('tf_abort_s', 3.0)
        d('pose_timeout', 0.5)
        d('rate_hz', 20.0)
        d('route_tolerance_ratio', 0.4)
        d('min_route_tolerance', 0.05)
        d('allowed_modes', ['manual', 'auto_parallel'])
        d('require_active_mode', True)
        d('pause_on_manual', True)
        d('output_topic', 'cmd_vel_waypoint')
        d('auto_start_modes', [''])           # [''] = ninguno (ROS 2 no admite listas vacias tipadas)
        d('auto_start_timeout_s', 30.0)
        d('require_geofence_for_auto_start', True)
        d('max_path_points', 1000)
        # Rutas en otro frame (p. ej. map, con GPS) seguidas en frame_id (odom, sin saltos). '' = mismo frame_id.
        # La ruta se ancla a frame_id al recibirla y al iniciar; luego solo se re-ancla al llegar a cada
        # waypoint, si la correccion esta entre reanchor_min_shift y reanchor_max_shift (mayor = salto de GPS).
        d('route_frame', '')
        d('reanchor_min_shift', 0.15)
        d('reanchor_max_shift', 1.5)

        gp = self.get_parameter
        flat = [float(x) for x in gp('waypoints').value]
        if len(flat) % 2 != 0:
            raise ValueError('waypoints debe tener cantidad par de valores [x0, y0, x1, y1, ...]')
        waypoints = list(zip(flat[0::2], flat[1::2]))

        self.core = WaypointFollowerCore(FollowerParams(
            waypoints=waypoints,
            relative_to_start=gp('relative_to_start').value,
            loop=gp('loop').value,
            lookahead_distance=gp('lookahead_distance').value,
            max_linear=gp('max_linear').value,
            min_linear=gp('min_linear').value,
            max_angular=gp('max_angular').value,
            min_turn=gp('min_turn').value,
            goal_tolerance=gp('goal_tolerance').value,
            rotate_in_place_angle=gp('rotate_in_place_angle').value,
            rotate_exit_ratio=gp('rotate_exit_ratio').value,
            turn_gain=gp('turn_gain').value,
            slowdown_radius=gp('slowdown_radius').value,
            progress_timeout=gp('progress_timeout').value,
            tf_abort_s=gp('tf_abort_s').value,
            route_tolerance_ratio=gp('route_tolerance_ratio').value,
            min_route_tolerance=gp('min_route_tolerance').value))

        self.frame_id = gp('frame_id').value
        rf = gp('route_frame').value
        self.route_frame = rf if rf and rf != gp('frame_id').value else ''
        self.reanchor_min = gp('reanchor_min_shift').value
        self.reanchor_max = gp('reanchor_max_shift').value
        self.route_src = None       # ruta en route_frame, deduplicada, esperando o ya anclada
        self.route_pending = False  # recibida pero todavia sin TF para anclarla
        self.last_k = None
        self.base_frame = gp('base_frame').value
        self.pose_timeout = gp('pose_timeout').value
        self.allowed_modes = list(gp('allowed_modes').value)
        self.require_mode = gp('require_active_mode').value
        self.pause_on_manual = gp('pause_on_manual').value
        self.max_path_points = gp('max_path_points').value
        self.require_geofence = gp('require_geofence_for_auto_start').value
        auto_modes = [m for m in gp('auto_start_modes').value if m]
        self.auto = AutoStart(auto_modes, gp('auto_start_timeout_s').value)
        self.geofence_status = ''
        self.geofence_inside = False
        self.last_alert_pub = 0.0

        self.active_mode = None
        self.active_mode_time = 0.0
        self.estop = False
        self.last_state = None
        self.zeros_pending = 0   # ceros a publicar tras dejar RUNNING

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.pub = self.create_publisher(Twist, gp('output_topic').value, 10)
        self.state_pub = self.create_publisher(String, 'follower/state', LATCHED)
        self.alert_pub = self.create_publisher(String, 'nav/alert_in', 10)
        self.create_subscription(Path, 'follower/path', self.on_path, LATCHED)
        self.create_subscription(String, 'geofence/status', self.on_geofence_status, LATCHED)
        self.create_subscription(Bool, 'geofence/inside', self.on_geofence_inside, 10)
        self.create_subscription(Bool, 'follower/enable', self.on_enable, 10)
        self.create_subscription(String, 'nav/active_mode', self.on_mode, LATCHED)
        self.create_subscription(Twist, 'cmd_vel_manual', self.on_manual, 10)
        self.create_subscription(Bool, 'estop', self.on_estop, 10)
        # obstacle_bypass rodeando un obstaculo: el tiempo del rodeo no cuenta como falta de avance
        self.bypass_t = None
        self.create_subscription(Bool, 'bypass/active', self.on_bypass, 10)
        self.create_subscription(Float32, 'bypass/rejoin', self.on_rejoin, 10)

        self.create_timer(1.0 / gp('rate_hz').value, self.tick)
        self.create_timer(1.0, self.log_status)
        self.publish_state()
        self.get_logger().info(
            f'waypoint_follower listo: {len(waypoints)} waypoints, frame {self.frame_id}, '
            f'relative_to_start={self.core.p.relative_to_start}, auto_start_modes={auto_modes}, '
        f'esperando /follower/enable o ruta en /follower/path')

    # ── Entradas ─────────────────────────────────────────────

    def on_enable(self, msg):
        if not msg.data:
            self.core.disable()
            self.send_zero()
            self.get_logger().info('enable=false: PAUSED')
            return
        if self.estop:
            self.get_logger().warn('enable rechazado: /estop activo')
            return
        if not self.mode_ok():
            self.get_logger().warn(
                f"enable rechazado: modo activo '{self.active_mode}' no esta en {self.allowed_modes}")
            return
        pose = self.get_pose()
        if pose is None:
            self.get_logger().warn(f'enable rechazado: sin pose {self.frame_id} -> {self.base_frame}')
            return
        self.refresh_anchor()
        self.get_logger().info(f'enable: {self.core.enable(pose, time.monotonic())}')

    def on_mode(self, msg):
        self.active_mode = msg.data
        self.active_mode_time = time.monotonic()
        if self.auto.on_mode(msg.data, self.active_mode_time):
            self.core.rearm()       # elegir el modo de nuevo es una accion consciente
            self.get_logger().info(f"modo '{msg.data}': auto-inicio armado (espera ruta y cerco OK)")

    def on_geofence_status(self, msg):
        self.geofence_status = msg.data

    def on_geofence_inside(self, msg):
        self.geofence_inside = bool(msg.data)

    def on_path(self, msg):
        expected = self.route_frame or self.frame_id
        if msg.header.frame_id and msg.header.frame_id != expected:
            self.get_logger().warn(
                f"ruta rechazada: frame '{msg.header.frame_id}' distinto de '{expected}'")
            return
        if len(msg.poses) > self.max_path_points:
            self.get_logger().warn(f'ruta rechazada: {len(msg.poses)} puntos (maximo {self.max_path_points})')
            return
        points = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        if any(not (math.isfinite(x) and math.isfinite(y)) for x, y in points):
            self.get_logger().warn('ruta rechazada: coordenadas no finitas')
            return
        was_running = self.core.state == RUNNING
        if points and self.route_frame:
            dedup = []
            for pt in points:
                if not dedup or math.dist(dedup[-1], pt) > 1e-6:
                    dedup.append(pt)
            if was_running:
                self.get_logger().warn('ruta rechazada: el seguidor esta en RUNNING')
                return
            self.route_src = dedup
            self.route_pending = True
            self.anchor_pending_route()
            return
        if not points:
            self.route_src = None
            self.route_pending = False
            if was_running:
                self.core.clear_route()
                self.send_zero()
            else:
                self.core.clear_route()
            self.get_logger().info('ruta vacia: borrada')
            return
        self.get_logger().info(self.core.set_route(points))

    def on_manual(self, msg):
        # Cualquier mensaje manual (incluido un cero) pausa: el operador toma el control
        if self.pause_on_manual and self.core.state == RUNNING:
            self.core.pause('manual')
            self.send_zero()
            self.get_logger().warn('comando manual recibido: PAUSED (publicar enable false y luego true)')

    def on_estop(self, msg):
        self.estop = bool(msg.data)
        if self.estop and self.core.state == RUNNING:
            self.core.pause('estop')
            self.send_zero()
            self.get_logger().warn('/estop activo: PAUSED (publicar enable false y luego true)')

    # ── Utilidades ───────────────────────────────────────────

    def mode_ok(self):
        if not self.require_mode:
            return True
        fresh = time.monotonic() - self.active_mode_time <= MODE_STALE_S
        return fresh and self.active_mode in self.allowed_modes

    def get_pose(self):
        return lookup_pose(self, self.tf_buffer, self.frame_id, self.base_frame, self.pose_timeout)

    def refresh_anchor(self):
        """Antes de una corrida nueva, vuelve a anclar la ruta con la TF de ahora."""
        if self.route_frame and self.route_src is not None and self.core.state in (IDLE, DONE, ERROR):
            if self.route_transform() is not None:   # sin TF se queda el anclaje anterior
                self.route_pending = True
                self.anchor_pending_route()

    def route_transform(self):
        """(tx, ty, yaw) de route_frame en frame_id, o None sin TF."""
        p = lookup_pose(self, self.tf_buffer, self.frame_id, self.route_frame, self.pose_timeout)
        return None if p is None else (p.x, p.y, p.yaw)

    def anchor_pending_route(self):
        """Ancla la ruta recibida en route_frame a frame_id (solo fuera de RUNNING)."""
        if not self.route_pending or self.core.state == RUNNING:
            return
        tf = self.route_transform()
        if tf is None:
            return
        self.route_pending = False
        self.get_logger().info(
            f'{self.core.set_route(transform_points(self.route_src, tf))} '
            f'(anclada de {self.route_frame} a {self.frame_id})')

    def reanchor_on_waypoint(self, pose):
        """Al pasar a un waypoint nuevo, corrige la deriva de la odometria con la TF actual."""
        k = self.core.k
        if k == self.last_k:
            return
        self.last_k = k
        if not self.route_frame or self.route_src is None or k == 0:
            return
        tf = self.route_transform()
        if tf is None:
            return
        cand = transform_points(self.route_src, tf)
        decision, shift = reanchor_decision(self.core.wps, cand, k, self.reanchor_min, self.reanchor_max)
        if decision == REANCHOR and self.core.retarget_route(cand, pose):
            self.get_logger().info(f'ruta re-anclada en el waypoint {k + 1}: correccion {shift:.2f} m')
        elif decision == JUMP:
            self.get_logger().warn(
                f'correccion de {shift:.2f} m en el waypoint {k + 1} ignorada (probable salto de GPS)')

    def send_zero(self):
        self.pub.publish(Twist())

    # ── Ciclo ────────────────────────────────────────────────

    def send_alert(self, alert):
        self.alert_pub.publish(String(data=f'follower:{alert}'))

    def try_auto_start(self, now):
        pose = self.get_pose()
        inputs = AutoStartInputs(
            follower_idle=self.core.state == IDLE, has_route=self.core.route is not None,
            mode_ok=self.mode_ok(), estop=self.estop, pose_ok=pose is not None,
            geofence_required=self.require_geofence, geofence_status=self.geofence_status,
            geofence_inside=self.geofence_inside)
        action, alert = self.auto.evaluate(now, inputs)
        if action == START:
            self.refresh_anchor()
            self.get_logger().info(f'auto-inicio: {self.core.enable(pose, now)}')
            self.send_alert('none')
        elif action in (BLOCKED, TIMEOUT) and alert and now - self.last_alert_pub >= 1.0:
            self.last_alert_pub = now
            self.send_alert(alert)
            if action == TIMEOUT:
                self.get_logger().warn('auto-inicio cancelado: se agoto la espera')
            else:
                self.get_logger().warn(
                    f'auto-inicio bloqueado ({alert}): cerco {self.geofence_status}, '
                    f'dentro={self.geofence_inside}')

    def on_rejoin(self, msg):
        """El rodeo termino y el robot volvio a la ruta en la abscisa msg.data (m): saltar los waypoints que quedaron atras."""
        pose = self.get_pose()
        if pose is not None and self.core.skip_to(float(msg.data), pose, time.monotonic()):
            self.get_logger().info(f'rodeo terminado: sigue desde el waypoint {self.core.k + 1}/{len(self.core.wps)}')

    def on_bypass(self, msg):
        if msg.data:
            self.bypass_t = time.monotonic()

    def tick(self):
        now = time.monotonic()
        if self.bypass_t is not None and now - self.bypass_t <= 0.5 and self.core.state == RUNNING:
            self.core.hold_progress(now)
        self.anchor_pending_route()
        self.try_auto_start(now)
        if self.core.state == ERROR and now - self.last_alert_pub >= 1.0:
            self.last_alert_pub = now
            self.send_alert(self.core.reason)
        if self.core.state == RUNNING and not self.mode_ok():
            self.core.pause('modo')
            self.get_logger().warn(
                f"modo activo '{self.active_mode}' fuera de {self.allowed_modes}: PAUSED "
                '(publicar enable false y luego true)')

        v = w = 0.0
        if self.core.state == RUNNING:
            pose = self.get_pose()
            if pose is None:
                v, w = self.core.pose_unavailable(now)
            else:
                v, w = self.core.update(pose, now)
                if self.core.state == RUNNING:
                    self.reanchor_on_waypoint(pose)
        else:
            self.last_k = None

        if self.core.state == RUNNING:
            self.zeros_pending = 3
            cmd = Twist()
            cmd.linear.x = float(v)
            cmd.angular.z = float(w)
            self.pub.publish(cmd)
        elif self.zeros_pending > 0:
            # Al dejar RUNNING (pausa, fin o error) se publica cero unas veces; luego silencio
            self.zeros_pending -= 1
            self.send_zero()

        if self.core.state != self.last_state:
            if self.core.state not in (RUNNING,) and self.core.reason:
                self.get_logger().info(f'{self.core.state}: {self.core.reason}')
            self.last_state = self.core.state
            self.publish_state()

    def publish_state(self):
        self.state_pub.publish(String(data=self.core.state))

    def log_status(self):
        c = self.core
        if c.state != RUNNING:
            self.state_pub.publish(String(data=c.state))
            return
        i = c.info
        if not i:
            return
        self.get_logger().info(
            f"waypoint {i['k'] + 1}/{i['n']} | dist {i['dist']:.2f} m | "
            f"error rumbo {math.degrees(i['alpha']):6.1f} deg | "
            f"v {i['v']:.2f} m/s  w {i['w']:.2f} rad/s | {i['phase']}")
        self.state_pub.publish(String(data=c.state))

    def shutdown_cleanup(self):
        """Publica cero varias veces antes de apagar."""
        for _ in range(5):
            try:
                self.send_zero()
            except Exception:
                break
            time.sleep(0.02)


def main(args=None):
    # Sin el manejador de senales de rclpy para poder publicar cero antes de cerrar
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)

    def _stop(signum, frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, _stop)
    node = WaypointFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown_cleanup()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
