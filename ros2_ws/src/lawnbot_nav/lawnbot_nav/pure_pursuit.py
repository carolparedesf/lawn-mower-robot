"""Seguidor de waypoints (pure pursuit) sin dependencias de ROS.

Maquina de estados + controlador. El nodo waypoint_follower solo aporta pose (TF), entradas
(enable, modo, estop, manual) y publica el resultado; todo lo demas se prueba aqui.
"""
import math
from dataclasses import dataclass, field
from typing import List, Tuple

from lawnbot_nav.turn_limits import ARC_LINEAR, WHEEL_SEPARATION, turn_command

IDLE = 'IDLE'
RECOVER_TURN = 'recover_turn'        # reintento: giro en el lugar mas fuerte
RECOVER_FORWARD = 'recover_forward'  # reintento: avanzar un poco (destraba las ruedas locas al girar)
RUNNING = 'RUNNING'
PAUSED = 'PAUSED'
DONE = 'DONE'
ERROR = 'ERROR'


@dataclass
class Pose:
    x: float
    y: float
    yaw: float


@dataclass
class FollowerParams:
    waypoints: List[Tuple[float, float]] = field(default_factory=list)
    relative_to_start: bool = True
    loop: bool = False
    lookahead_distance: float = 0.5
    max_linear: float = 0.2
    min_linear: float = 0.0          # piso de v al avanzar (zona muerta del PWM); 0 = sin piso
    max_angular: float = 0.6
    min_turn: float = 0.0            # piso de w al girar en el lugar; 0 = sin piso
    goal_tolerance: float = 0.2      # distancia de llegada a un waypoint [m]
    # En tramos cortos (p. ej. el cambio de linea de la cobertura, mas corto que goal_tolerance) el waypoint
    # siguiente ya estaria "alcanzado" al llegar al anterior y se saltearia la vuelta: ahi solo cuenta como
    # alcanzado tras recorrer esta fraccion del tramo (o al quedar a menos de la tolerancia de ruta)
    pass_fraction: float = 0.5
    rotate_in_place_angle: float = 0.7   # |error de rumbo| que dispara el giro en el lugar [rad]
    rotate_exit_ratio: float = 0.5       # histeresis: sale del giro por debajo de angle*ratio
    turn_gain: float = 1.5
    slowdown_radius: float = 0.6
    progress_timeout: float = 20.0       # 0 = desactivado
    progress_distance_eps: float = 0.03  # [m] de acercamiento que cuenta como avance
    progress_heading_eps: float = 0.03   # [rad] de reduccion de error de rumbo que cuenta como avance
    tf_abort_s: float = 3.0              # sin pose por mas de esto -> ERROR
    # Sin avance por progress_timeout: hasta max_recoveries reintentos antes de ERROR no_progress. Girando en el
    # lugar el primero es un giro mas fuerte (recovery_angular); los demas (y al conducir) avanzan un poco.
    max_recoveries: int = 2
    recovery_angular: float = 1.4        # rad/s (safety_gate deja pasar hasta 1,5)
    recovery_linear: float = 0.08        # m/s
    recovery_time_s: float = 2.0
    # Tolerancia "cercana" de la ruta: min(goal_tolerance, ratio * tramo mas corto). A menos de esto el waypoint
    # cuenta como alcanzado aunque no se haya recorrido pass_fraction del tramo.
    route_tolerance_ratio: float = 0.4
    min_route_tolerance: float = 0.05
    # Giro en arco (pasto): los giros (y el reintento de giro) avanzan a max(arc_linear, |w| * wheel_separation / 2)
    # en vez de v = 0, con la misma w: ninguna rueda va hacia atras (turn_limits.py)
    arc_turn: bool = False
    arc_linear: float = ARC_LINEAR
    wheel_separation: float = WHEEL_SEPARATION


def wrap_pi(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def clamp(x: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, x))


class WaypointFollowerCore:
    def __init__(self, params: FollowerParams):
        self.p = params
        self.state = IDLE
        self.reason = ''
        # Un True de enable solo se acepta si esta armado: se desarma al pausar por manual,
        # estop o modo, y se vuelve a armar con un False.
        self.armed = True
        self.wps: List[Tuple[float, float]] = []
        self.route = None            # ruta absoluta recibida por topic (reemplaza a p.waypoints)
        self.k = 0
        self.laps = 0
        self.seg_start = (0.0, 0.0)
        self.rotating = False
        self.lost_since = None
        self.info = {}
        self.tol_close = params.goal_tolerance
        self.recoveries = 0          # reintentos usados en el waypoint actual
        self.recovery = None         # (tipo, hasta, signo) mientras dura un reintento
        self.events = []             # avisos para el nodo: ('recovering', n, tipo) | ('recovered',)
        self._reset_progress(0.0)

    # ── Comandos externos ────────────────────────────────────

    def enable(self, pose: Pose, now: float) -> str:
        if not self.armed:
            return 'enable ignorado: publicar false y luego true para volver a habilitar'
        if self.state == RUNNING:
            return 'ya estaba en RUNNING (sin cambios)'
        if not self.p.waypoints and not self.route:
            return 'sin waypoints configurados'
        if self.state == PAUSED:
            self.state = RUNNING
            self.reason = ''
            self.lost_since = None
            self.recovery = None
            self._reset_progress(now)
            return 'reanudado'
        # IDLE, DONE o ERROR: corrida nueva
        self._anchor(pose)
        self.tol_close = self._close_tolerance()
        self.k = 0
        self.recoveries = 0
        self.recovery = None
        self.laps = 0
        self.seg_start = (pose.x, pose.y)
        self.rotating = False
        self.lost_since = None
        self.state = RUNNING
        self.reason = ''
        self._reset_progress(now)
        return 'iniciado'

    def disable(self) -> None:
        """enable=false: pausa y deja el enable armado para el proximo true."""
        self.armed = True
        if self.state == RUNNING:
            self.state = PAUSED
            self.reason = 'enable=false'

    def rearm(self) -> None:
        """Vuelve a aceptar `enable` (p. ej. al elegir de nuevo un modo automatico)."""
        self.armed = True

    def set_route(self, points) -> str:
        """Carga una ruta absoluta (en el frame del seguidor). Rechazada si esta en RUNNING."""
        if self.state == RUNNING:
            return 'ruta rechazada: el seguidor esta en RUNNING'
        pts = []
        for pt in points:
            if not pts or math.dist(pts[-1], pt) > 1e-6:
                pts.append((float(pt[0]), float(pt[1])))
        if not pts:
            self.clear_route()
            return 'ruta vacia: borrada'
        self.route = pts
        self.wps = list(pts)
        self.tol_close = self._close_tolerance()
        self.k = 0
        self.state = IDLE
        self.reason = ''
        return (f'ruta cargada: {len(pts)} puntos, llegada a {self.tol:.2f} m '
                f'(en tramos cortos: pasar {self.p.pass_fraction:.0%} del tramo o quedar a {self.tol_close:.2f} m)')

    def clear_route(self) -> None:
        """Borra la ruta recibida; si estaba navegando pasa a IDLE (el nodo publica cero)."""
        self.route = None
        self.wps = []
        self.k = 0
        self.tol_close = self.p.goal_tolerance
        self.state = IDLE
        self.reason = ''

    def pause(self, reason: str) -> None:
        """Pausa externa (manual, estop, modo): exige false y luego true para reanudar."""
        if self.state == RUNNING:
            self.state = PAUSED
            self.reason = reason
            self.armed = False

    # ── Ciclo de control ─────────────────────────────────────

    def pose_unavailable(self, now: float):
        """Llamar en cada ciclo sin pose valida. Devuelve (0, 0)."""
        if self.state != RUNNING:
            return 0.0, 0.0
        if self.lost_since is None:
            self.lost_since = now
        self.progress_t = now   # el tiempo sin pose no cuenta como falta de avance
        if now - self.lost_since > self.p.tf_abort_s:
            self.state = ERROR
            self.reason = 'tf_lost'
        return 0.0, 0.0

    def update(self, pose: Pose, now: float):
        """Devuelve (v, w). Cero salvo en RUNNING."""
        if self.state != RUNNING:
            return 0.0, 0.0
        self.lost_since = None
        p = self.p
        pos = (pose.x, pose.y)

        # Avanzar de waypoint al llegar (ver _reached)
        for _ in range(len(self.wps) + 1):
            goal = self.wps[self.k]
            if not self._reached(pos, goal):
                break
            self.seg_start = goal
            self.k += 1
            self._reset_progress(now)
            self.rotating = False
            if self.recovery is not None or self.recoveries:
                self.events.append(('recovered',))
            self.recovery = None
            self.recoveries = 0
            if self.k >= len(self.wps):
                if p.loop:
                    self.k = 0
                    self.laps += 1
                else:
                    self.state = DONE
                    self.reason = 'completed'
                    self.info = {'k': len(self.wps), 'n': len(self.wps), 'dist': 0.0,
                                 'alpha': 0.0, 'v': 0.0, 'w': 0.0, 'phase': 'done'}
                    return 0.0, 0.0

        goal = self.wps[self.k]
        target = self._lookahead_point(pos, goal)
        dx, dy = target[0] - pos[0], target[1] - pos[1]
        c, s = math.cos(pose.yaw), math.sin(pose.yaw)
        xr = c * dx + s * dy
        yr = -s * dx + c * dy
        ld = max(math.hypot(dx, dy), 1e-3)
        alpha = math.atan2(yr, xr)
        d_goal = math.dist(pos, goal)

        if self.recovery is not None:
            kind, until, sign = self.recovery
            # El giro de reintento termina al quedar alineado (no gira a ciegas todo el tiempo)
            aligned = kind == RECOVER_TURN and abs(alpha) < p.rotate_in_place_angle * p.rotate_exit_ratio
            if now < until and not aligned:
                v, w = (self._turn(sign * p.recovery_angular) if kind == RECOVER_TURN else (p.recovery_linear, 0.0))
                self.info = {'k': self.k, 'n': len(self.wps), 'dist': d_goal, 'alpha': alpha,
                             'v': v, 'w': w, 'phase': kind, 'tol': self.tol}
                return v, w
            self.recovery = None             # fin del reintento: vuelve al control normal
            self.rotating = False
            self._reset_progress(now)

        # Giro en el lugar con histeresis
        if self.rotating:
            if abs(alpha) < p.rotate_in_place_angle * p.rotate_exit_ratio:
                self.rotating = False
        elif abs(alpha) > p.rotate_in_place_angle:
            self.rotating = True

        if self.rotating:
            mag = min(max(p.turn_gain * abs(alpha), p.min_turn), p.max_angular)
            v, w = self._turn(math.copysign(mag, alpha))
            phase = 'rotate'
        else:
            kappa = 2.0 * yr / (ld * ld)
            v = p.max_linear * max(0.0, math.cos(alpha))
            if p.slowdown_radius > 0.0:
                v *= min(1.0, d_goal / p.slowdown_radius)
            if abs(kappa) > 1e-9 and v * abs(kappa) > p.max_angular:
                v = p.max_angular / abs(kappa)
            if p.min_linear > 0.0:
                v = max(v, min(p.min_linear, p.max_linear))
            v = min(v, p.max_linear)
            w = clamp(v * kappa, -p.max_angular, p.max_angular)
            phase = 'drive'

        self._track_progress(phase, d_goal, abs(alpha), now)
        if p.progress_timeout > 0.0 and now - self.progress_t > p.progress_timeout:
            if self.recoveries < p.max_recoveries:
                self.recoveries += 1
                kind = RECOVER_TURN if (phase == 'rotate' and self.recoveries == 1) else RECOVER_FORWARD
                sign = math.copysign(1.0, alpha) if alpha else 1.0
                self.recovery = (kind, now + p.recovery_time_s, sign)
                self.events.append(('recovering', self.recoveries, kind))
                v, w = (self._turn(sign * p.recovery_angular) if kind == RECOVER_TURN else (p.recovery_linear, 0.0))
                phase = kind
            else:
                self.state = ERROR
                self.reason = 'no_progress'
                v = w = 0.0

        self.info = {'k': self.k, 'n': len(self.wps), 'dist': d_goal, 'alpha': alpha,
                     'v': v, 'w': w, 'phase': phase, 'tol': self.tol}
        return v, w

    # ── Internos ─────────────────────────────────────────────

    def _turn(self, w: float):
        """Giro en el lugar, o en arco con arc_turn (turn_limits.turn_command)."""
        return turn_command(w, self.p.arc_turn, self.p.arc_linear, self.p.wheel_separation)

    def _anchor(self, pose: Pose) -> None:
        if self.route is not None:          # las rutas por topic siempre son absolutas
            self.wps = list(self.route)
        elif self.p.relative_to_start:
            c, s = math.cos(pose.yaw), math.sin(pose.yaw)
            self.wps = [(pose.x + c * x - s * y, pose.y + s * x + c * y)
                        for x, y in self.p.waypoints]
        else:
            self.wps = list(self.p.waypoints)

    @property
    def tol(self) -> float:
        """Distancia de llegada a un waypoint (goal_tolerance)."""
        return self.p.goal_tolerance

    def _reached(self, pos, goal) -> bool:
        """Llegada: a menos de tol_close, o a menos de goal_tolerance habiendo recorrido pass_fraction del tramo."""
        d = math.dist(pos, goal)
        if d < self.tol_close:
            return True
        if d >= self.p.goal_tolerance:
            return False
        a = self.seg_start
        abx, aby = goal[0] - a[0], goal[1] - a[1]
        length2 = abx * abx + aby * aby
        if length2 < 1e-9:
            return True
        t = ((pos[0] - a[0]) * abx + (pos[1] - a[1]) * aby) / length2
        return t >= self.p.pass_fraction

    def _close_tolerance(self) -> float:
        wps = self.wps
        legs = [math.dist(a, b) for a, b in zip(wps, wps[1:])]
        if self.p.loop and len(wps) > 1:
            legs.append(math.dist(wps[-1], wps[0]))
        legs = [d for d in legs if d > 1e-6]
        if not legs:
            return self.p.goal_tolerance
        return min(self.p.goal_tolerance,
                   max(self.p.min_route_tolerance, self.p.route_tolerance_ratio * min(legs)))

    def _lookahead_point(self, pos, goal):
        a = self.seg_start
        abx, aby = goal[0] - a[0], goal[1] - a[1]
        length2 = abx * abx + aby * aby
        if length2 < 1e-9:
            return goal
        t = clamp(((pos[0] - a[0]) * abx + (pos[1] - a[1]) * aby) / length2, 0.0, 1.0)
        proj = (a[0] + t * abx, a[1] + t * aby)
        if math.dist(proj, goal) <= self.p.lookahead_distance:
            return goal
        length = math.sqrt(length2)
        return (proj[0] + abx / length * self.p.lookahead_distance,
                proj[1] + aby / length * self.p.lookahead_distance)

    def _reset_progress(self, now: float) -> None:
        self.phase = None
        self.best_dist = math.inf
        self.best_alpha = math.inf
        self.progress_t = now

    def _track_progress(self, phase, d_goal, abs_alpha, now) -> None:
        """Avanzar = acercarse al waypoint (al conducir) o reducir el error de rumbo (al girar)."""
        if phase != self.phase:
            self.phase = phase
            self.best_dist = d_goal
            self.best_alpha = abs_alpha
            self.progress_t = now
        elif phase == 'drive':
            if d_goal < self.best_dist - self.p.progress_distance_eps:
                self.best_dist = d_goal
                self.progress_t = now
        else:
            if abs_alpha < self.best_alpha - self.p.progress_heading_eps:
                self.best_alpha = abs_alpha
                self.progress_t = now
