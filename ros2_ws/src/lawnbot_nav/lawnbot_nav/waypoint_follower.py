#!/usr/bin/env python3
"""Seguidor de waypoints (pure pursuit). Publica en /cmd_vel_waypoint (entrada de twist_mux).

No arranca solo: espera std_msgs/Bool true en /follower/enable, o entra automaticamente en un modo de
auto_start_modes (solo con cerco OK y el robot dentro): al entrar al modo, si el nodo arranca con el modo ya
vigente y cuando llega una ruta nueva con el modo vigente. Acepta rutas por /follower/path (transient_local:
un nodo que arranca tarde recibe la ultima). La logica esta en pure_pursuit.py y auto_start.py.

Pose: con `pose_topic` (config map: /odometry/global de ekf_global) lee ese Odometry; vacio usa la TF
frame_id -> base_frame. La pose, /geofence/inside y el timer de rate_hz existen solo mientras el modo esta en
allowed_modes (o siempre con require_active_mode false): en la Pi cada mensaje recibido cuesta ~3 ms de CPU.

Sin avance (progress_timeout) reintenta hasta max_recoveries veces (girar mas fuerte o avanzar un poco) y avisa
'follower:no_progress_retry' por /nav/alert_in (llega a robot/status.alert); despues ERROR no_progress.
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
from std_msgs.msg import Bool, String
from tf2_ros import Buffer

from lawnbot_nav.active_resources import ActiveResources, Sub
from lawnbot_nav.auto_start import (BLOCKED, START, TIMEOUT, AutoStart,
                                    AutoStartInputs)
from lawnbot_nav.global_mode import FENCE_FRAME, POSE_TOPIC, TEST, parse_global_mode
from lawnbot_nav.odom_pose import FencePose, OdomPose
from lawnbot_nav.start_boost import BoostNotifier, StartBoost, declare_boost_params
from lawnbot_nav.pure_pursuit import (ERROR, IDLE, RUNNING, FollowerParams,
                                      WaypointFollowerCore)
from lawnbot_nav.tf_utils import lookup_pose
from lawnbot_nav.turn_limits import ARC_LINEAR, WHEEL_SEPARATION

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
        d('pass_fraction', 0.5)
        d('rotate_in_place_angle', 0.7)
        d('rotate_exit_ratio', 0.5)
        d('turn_gain', 1.5)
        d('slowdown_radius', 0.6)
        d('progress_timeout', 20.0)
        d('max_recoveries', 2)
        d('recovery_angular', 1.4)
        d('recovery_linear', 0.08)
        d('recovery_time_s', 2.0)
        d('tf_abort_s', 3.0)
        d('pose_topic', '')                   # nav_msgs/Odometry de base_frame en frame_id; '' = TF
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
        # Modo global (global_mode.py): con true, en modo prueba la ruta y la pose pasan a odom (/odometry/local)
        d('follow_global_mode', False)
        d('test_pose_topic', POSE_TOPIC[FENCE_FRAME[TEST]])
        d('arc_turn', False)                  # pasto: girar avanzando (ninguna rueda hacia atras) en vez de en el lugar
        d('arc_linear', ARC_LINEAR)           # m/s: piso de v del giro en arco
        d('wheel_separation', WHEEL_SEPARATION)   # config/robot_geometry.yaml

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
            pass_fraction=gp('pass_fraction').value,
            rotate_in_place_angle=gp('rotate_in_place_angle').value,
            rotate_exit_ratio=gp('rotate_exit_ratio').value,
            turn_gain=gp('turn_gain').value,
            slowdown_radius=gp('slowdown_radius').value,
            progress_timeout=gp('progress_timeout').value,
            max_recoveries=gp('max_recoveries').value,
            recovery_angular=gp('recovery_angular').value,
            recovery_linear=gp('recovery_linear').value,
            recovery_time_s=gp('recovery_time_s').value,
            tf_abort_s=gp('tf_abort_s').value,
            route_tolerance_ratio=gp('route_tolerance_ratio').value,
            min_route_tolerance=gp('min_route_tolerance').value,
            arc_turn=gp('arc_turn').value,
            arc_linear=gp('arc_linear').value,
            wheel_separation=gp('wheel_separation').value))

        self.frame_id = gp('frame_id').value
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

        self.retry_alert = False             # aviso no_progress_retry vigente
        self.boost = StartBoost(declare_boost_params(self))   # impulso de arranque (nav.launch.py lo prende)
        # Sin impulso a menos de esto del waypoint: en el cambio de linea (0,27 m) 0,5 m/s por 0,8 s lo pasaria de largo
        self.declare_parameter('auto_start_boost_min_goal_dist', 0.15)
        self.boost_min_goal = self.get_parameter('auto_start_boost_min_goal_dist').value

        # Pose: Odometry (pose_topic) o TF. Junto con /geofence/inside y el timer, solo con el modo en allowed_modes
        pose_topic = gp('pose_topic').value
        self.follow_global = gp('follow_global_mode').value and bool(pose_topic)
        if self.follow_global:
            self.odom_pose = FencePose(self, self.base_frame, {self.frame_id: pose_topic,
                                                               FENCE_FRAME[TEST]: gp('test_pose_topic').value},
                                       frame=self.frame_id, subscribe=False)
        else:
            self.odom_pose = (OdomPose(self, pose_topic, self.frame_id, self.base_frame, subscribe=False)
                              if pose_topic else None)
        self.gps_frame = self.frame_id
        self.tf_buffer = None if self.odom_pose else Buffer()
        self.res = ActiveResources(self, 1.0 / gp('rate_hz').value, self.tick, self.fast_subs(), tf_buffer=self.tf_buffer)

        self.pub = self.create_publisher(Twist, gp('output_topic').value, 10)
        # Impulso de arranque en curso, para safety_gate (rampa de sonares y tope del modo prueba)
        self.boost_note = BoostNotifier(lambda a: self.boost_pub.publish(Bool(data=a)))
        self.boost_pub = self.create_publisher(Bool, 'nav/start_boost', 10)
        self.state_pub = self.create_publisher(String, 'follower/state', LATCHED)
        self.alert_pub = self.create_publisher(String, 'nav/alert_in', 10)
        self.create_subscription(Path, 'follower/path', self.on_path, LATCHED)
        self.create_subscription(String, 'geofence/status', self.on_geofence_status, LATCHED)
        self.create_subscription(Bool, 'follower/enable', self.on_enable, 10)
        self.create_subscription(String, 'nav/active_mode', self.on_mode, LATCHED)
        self.create_subscription(Twist, 'cmd_vel_manual', self.on_manual, 10)
        self.create_subscription(Bool, 'estop', self.on_estop, 10)
        if self.follow_global:
            self.create_subscription(String, 'nav/global_mode', self.on_global_mode, LATCHED)

        self.create_timer(1.0, self.log_status)
        if not self.require_mode:
            self.res.start()
        self.publish_state()
        self.get_logger().info(
            f'waypoint_follower listo: {len(waypoints)} waypoints, frame {self.frame_id}, '
            f'relative_to_start={self.core.p.relative_to_start}, auto_start_modes={auto_modes}, '
            f'pose {"/" + pose_topic if pose_topic else "TF"}, llegada a {self.core.tol:.2f} m, '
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
        self.get_logger().info(f'enable: {self.core.enable(pose, time.monotonic())}')

    def on_mode(self, msg):
        self.active_mode = msg.data
        self.active_mode_time = time.monotonic()
        if msg.data in self.allowed_modes:
            self.res.start()        # pose, /geofence/inside y timer (idempotente)
        if self.auto.on_mode(msg.data, self.active_mode_time):
            self.core.rearm()       # elegir el modo (o arrancar con el modo vigente) es una accion consciente
            self.get_logger().info(f"modo '{msg.data}': auto-inicio armado (espera ruta y cerco OK)")

    def fast_subs(self):
        """Suscripciones que existen solo mientras el modo esta en allowed_modes: /geofence/inside y la pose."""
        fast = [Sub(Bool, 'geofence/inside', self.on_geofence_inside, 10, required=False)]
        if self.odom_pose:
            msg_type, topic, callback, qos = self.odom_pose.sub_args()
            fast.append(Sub(msg_type, topic, callback, qos, required=False))
        return fast

    def on_global_mode(self, msg):
        """Modo GPS: ruta y pose en map. Modo prueba: en odom. Al cambiar se descarta la ruta (era del otro frame)."""
        mode = parse_global_mode(msg.data)
        frame = FENCE_FRAME[TEST] if mode == TEST else self.gps_frame
        if mode is None or frame == self.frame_id:
            return
        if self.core.state == RUNNING:
            self.send_zero()
        self.core.disable()
        self.core.clear_route()
        self.frame_id = frame
        self.odom_pose.set_frame(frame)
        self.res.set_subs(self.fast_subs())
        self.get_logger().warn(f"modo global '{mode}': ruta descartada; pose y rutas en {frame} (/{self.odom_pose.topic})")

    def on_geofence_status(self, msg):
        self.geofence_status = msg.data

    def on_geofence_inside(self, msg):
        self.geofence_inside = bool(msg.data)

    def on_path(self, msg):
        if msg.header.frame_id and msg.header.frame_id != self.frame_id:
            self.get_logger().warn(
                f"ruta rechazada: frame '{msg.header.frame_id}' distinto de '{self.frame_id}'")
            return
        if len(msg.poses) > self.max_path_points:
            self.get_logger().warn(f'ruta rechazada: {len(msg.poses)} puntos (maximo {self.max_path_points})')
            return
        points = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        if any(not (math.isfinite(x) and math.isfinite(y)) for x, y in points):
            self.get_logger().warn('ruta rechazada: coordenadas no finitas')
            return
        was_running = self.core.state == RUNNING
        if not points:
            if was_running:
                self.core.clear_route()
                self.send_zero()
            else:
                self.core.clear_route()
            self.get_logger().info('ruta vacia: borrada')
            return
        self.get_logger().info(self.core.set_route(points))
        mode = self.active_mode if self.mode_ok() else None
        if self.core.state == IDLE and self.auto.on_route(mode, time.monotonic()):
            self.core.rearm()
            self.get_logger().info(f"ruta nueva en '{mode}': auto-inicio armado")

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
        if not self.res.running:
            return None
        if self.odom_pose is not None:
            return self.odom_pose.get(self.pose_timeout)
        return lookup_pose(self, self.tf_buffer, self.frame_id, self.base_frame, self.pose_timeout)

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

    def tick(self):
        now = time.monotonic()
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
            # Impulso de arranque solo en la fase de avance ('drive'), no en giros ni reintentos
            info = self.core.info
            v, w = self.boost.apply(v, w, now, info.get('phase') == 'drive'
                                    and info.get('dist', 0.0) > self.boost_min_goal)
        else:
            self.boost.arm(now)                  # sin navegar = parado: el proximo avance lleva impulso
        self.boost_note.update(self.boost.active)
        self.handle_recovery_events(now)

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

        # Inactivo (modo fuera de allowed_modes) y ceros enviados: deja de recibir y de despertar
        if self.require_mode and self.core.state != RUNNING and self.zeros_pending == 0 and not self.mode_ok():
            self.res.stop()

    def handle_recovery_events(self, now):
        """Reintentos por falta de avance: log y aviso no_progress_retry mientras duran."""
        for event in self.core.events:
            if event[0] == 'recovering':
                _, n, kind = event
                what = 'giro mas fuerte' if kind == 'recover_turn' else 'avanzar un poco'
                self.get_logger().warn(
                    f'sin avance hace {self.core.p.progress_timeout:.0f} s: reintento {n}/'
                    f'{self.core.p.max_recoveries} ({what})')
                self.retry_alert = True
                self.last_alert_pub = -math.inf      # avisar ya, sin esperar el segundo
            elif event[0] == 'recovered':
                self.get_logger().info('avance recuperado tras el reintento')
        self.core.events.clear()
        # El aviso dura lo que dura la maniobra (y vence en safety_gate a los alert_ttl s)
        if self.retry_alert and (self.core.state != RUNNING or self.core.recovery is None):
            self.retry_alert = False
            if self.core.state != ERROR:     # en ERROR manda no_progress (misma fuente: lo reemplaza)
                self.send_alert('none')
        if self.retry_alert and now - self.last_alert_pub >= 1.0:
            self.last_alert_pub = now
            self.send_alert('no_progress_retry')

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
