"""Rodeo de obstaculos sobre la ruta con el lidar del costado (algoritmo "bug"). Sin ROS.

Mientras el seguidor recorre la ruta (auto_parallel), si los sonares delanteros ven un obstaculo cerca:
  1. TURN: gira a la izquierda en el lugar hasta que el lidar (costado derecho) ve el obstaculo y el frente queda libre.
  2. FOLLOW: avanza bordeandolo con el obstaculo a la derecha, a `target_distance` del costado (control PD con el lidar).
     Si el frente se cierra, vuelve a TURN; si el lidar lo pierde (se termino el borde), ROUND.
  3. ROUND: arco hacia la derecha para doblar la esquina del obstaculo, hasta que el lidar lo vuelve a ver.
  4. Sale (vuelve a IDLE y le devuelve el control al seguidor) cuando cruza de nuevo la ruta, al menos `exit_progress`
     metros mas adelante (a lo largo de la ruta) que donde encontro el obstaculo: el "m-line" del bug2. Publica esa
     abscisa y el seguidor salta los waypoints que quedaron atras. Si el obstaculo tapa el final de la ruta, la da por
     terminada.
Se rinde (FAILED, alerta bypass_failed) si recorre mas de `max_travel` o tarda mas de `max_time_s`, o si se acerca al borde
del cerco; queda quieto `fail_hold_s` y el seguidor decide (no_progress -> ERROR). Tras salir no se vuelve a activar
durante `cooldown_s`.
"""
import math
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

IDLE = 'IDLE'
TURN = 'TURN'
FOLLOW = 'FOLLOW'
ROUND = 'ROUND'
FAILED = 'FAILED'

Point = Tuple[float, float]


@dataclass
class BypassParams:
    trigger_distance: float = 0.45       # m: sonar central mas cerca que esto = obstaculo en la ruta
    trigger_corner_distance: float = 0.35  # m: idem con los sonares de las esquinas
    clear_distance: float = 0.60         # m: frente libre para dejar de girar
    front_block_distance: float = 0.35   # m: bordeando, el frente se cierra -> girar mas
    corner_block_distance: float = 0.25  # m: idem con el sonar izquierdo (el derecho mira al obstaculo)
    turn_speed: float = 0.5              # rad/s
    max_turn_deg: float = 200.0          # giro maximo buscando el obstaculo con el lidar

    target_distance: float = 0.25        # m entre el costado derecho y el obstaculo
    lidar_inset: float = 0.016
    detect_distance: float = 0.8         # m: el lidar "ve" el obstaculo a menos de esto
    lost_distance: float = 0.7           # m: bordeando, mas lejos = se termino el borde
    kp: float = 2.0
    kd: float = 1.5
    linear: float = 0.18                 # m/s bordeando
    max_angular: float = 0.6
    lidar_forward_offset: float = 0.108  # m que sigue derecho al perder el borde antes de doblar
    round_linear: float = 0.12           # m/s del arco al doblar la esquina
    round_radius: float = 0.40           # m del arco (centro de giro)

    exit_progress: float = 0.30          # m a lo largo de la ruta mas alla del punto de encuentro
    exit_window: float = 6.0             # m: solo se busca la salida hasta aqui
    exit_tolerance: float = 0.12         # m de la ruta para considerar que la cruzo
    min_travel: float = 0.6              # m recorridos antes de poder salir
    max_travel: float = 15.0
    max_time_s: float = 120.0
    edge_margin: float = 0.25            # m: mas cerca del borde del cerco = se rinde
    cooldown_s: float = 3.0
    fail_hold_s: float = 25.0


@dataclass
class BypassInputs:
    following: bool                      # el seguidor esta recorriendo la ruta (auto_parallel y RUNNING)
    center: Optional[float] = None
    left: Optional[float] = None
    right: Optional[float] = None
    front_bumper: bool = False
    lidar: Optional[float] = None        # rango del lidar (None sin lectura reciente)
    lidar_stamp: Optional[float] = None
    pose: Optional[Tuple[float, float, float]] = None   # (x, y, yaw) en el frame de la ruta
    edge_distance: Optional[float] = None


def project(route: Sequence[Point], p: Point, s_min: float = 0.0, s_max: float = math.inf):
    """Punto de la polilinea mas cercano a p con abscisa en [s_min, s_max]: (distancia, abscisa). (inf, None) sin ruta."""
    best = (math.inf, None)
    s0 = 0.0
    for a, b in zip(route, route[1:]):
        L = math.dist(a, b)
        if L < 1e-9:
            continue
        lo, hi = max(0.0, (s_min - s0) / L), min(1.0, (s_max - s0) / L)
        if lo <= hi:
            t = ((p[0] - a[0]) * (b[0] - a[0]) + (p[1] - a[1]) * (b[1] - a[1])) / (L * L)
            t = max(lo, min(hi, t))
            q = (a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]))
            d = math.dist(p, q)
            if d < best[0]:
                best = (d, s0 + t * L)
        s0 += L
    return best


class BypassCore:
    def __init__(self, params: BypassParams):
        self.p = params
        self.route: List[Point] = []
        self.reset(0.0)

    def reset(self, now: float) -> None:
        self.state = IDLE
        self.since = self.since_start = now
        self.alert: Optional[str] = None
        self.hit_s: Optional[float] = None
        self.hit_point: Optional[Point] = None
        self.travel = 0.0
        self.turned = 0.0
        self.cooldown_until = now
        self.lost_at: Optional[float] = None
        self.rate = 0.0
        self._prev_lidar: Optional[Tuple[float, float]] = None
        self._last_pose: Optional[Tuple[float, float, float]] = None
        self._last_now: Optional[float] = None
        self.bypasses = 0
        self.rejoin_s: Optional[float] = None   # al volver a la ruta: abscisa donde la retomo (el nodo la publica)

    def set_route(self, points: Sequence[Point]) -> None:
        self.route = [tuple(p) for p in points]

    @property
    def active(self) -> bool:
        """Esta maniobrando (publica ordenes y el seguidor espera)."""
        return self.state in (TURN, FOLLOW, ROUND)

    def update(self, inp: BypassInputs, now: float):
        """(v, w) mientras rodea; None cuando no tiene nada que decir (el seguidor manda)."""
        p = self.p
        self._last_now = now
        if inp.pose is not None and self._last_pose is not None and self.active:
            self.travel += math.dist(inp.pose[:2], self._last_pose[:2])
            self.turned += abs(math.atan2(math.sin(inp.pose[2] - self._last_pose[2]),
                                          math.cos(inp.pose[2] - self._last_pose[2])))
        self._last_pose = inp.pose
        self._lidar_rate(inp)

        if self.state == FAILED:
            if now - self.since >= p.fail_hold_s or not inp.following:
                self._idle(now, cooldown=p.cooldown_s)
            return None
        if self.state == IDLE:
            self.alert = None
            if not inp.following or now < self.cooldown_until or inp.pose is None or len(self.route) < 2:
                return None
            blocked = ((inp.center is not None and inp.center < p.trigger_distance)
                       or (inp.left is not None and inp.left < p.trigger_corner_distance)
                       or (inp.right is not None and inp.right < p.trigger_corner_distance)
                       or inp.front_bumper)
            if not blocked:
                return None
            _, s = project(self.route, inp.pose[:2])
            self.hit_s, self.hit_point = s, inp.pose[:2]
            self.travel = self.turned = 0.0
            self.bypasses += 1
            self._set(TURN, now)

        if not inp.following:                           # salio del modo o el seguidor paro: suelta
            self._idle(now)
            return None
        if now - self.since_start > p.max_time_s or self.travel > p.max_travel:
            return self._fail(now)
        if inp.edge_distance is not None and inp.edge_distance < p.edge_margin and self.travel > 0.2:
            return self._fail(now)

        gap = None if inp.lidar is None else inp.lidar - p.lidar_inset
        front_blocked = ((inp.center is not None and inp.center < p.front_block_distance)
                         or (inp.left is not None and inp.left < p.corner_block_distance) or inp.front_bumper)

        if self.state in (FOLLOW, ROUND):
            s_back = self._back_on_route(inp)
            if s_back is not None:
                self.rejoin_s = s_back
                self._idle(now, cooldown=p.cooldown_s)
                return None

        if self.state == TURN:
            front_clear = ((inp.center is None or inp.center > p.clear_distance)
                           and (inp.left is None or inp.left > p.clear_distance * 0.7) and not inp.front_bumper)
            if gap is not None and gap < p.detect_distance and front_clear:
                self._set(FOLLOW, now)
            elif now - self.since > math.radians(p.max_turn_deg) / p.turn_speed:
                return self._fail(now)
            else:
                return 0.0, p.turn_speed

        if self.state == FOLLOW:
            if front_blocked:
                self._set(TURN, now)
                return 0.0, p.turn_speed
            if gap is None or gap > p.lost_distance:
                if self.lost_at is None:
                    self.lost_at = now
                if now - self.lost_at >= p.lidar_forward_offset / p.linear:
                    self._set(ROUND, now)
                else:
                    return p.linear, 0.0
            else:
                self.lost_at = None
                err = gap - p.target_distance
                w = -(p.kp * err + p.kd * self.rate)
                w = max(-p.max_angular, min(p.max_angular, w))
                return p.linear * max(0.4, 1.0 - 0.6 * abs(w) / p.max_angular), w

        if self.state == ROUND:
            if front_blocked:
                self._set(TURN, now)
                return 0.0, p.turn_speed
            if gap is not None and gap < p.lost_distance:
                self.lost_at = None
                self._set(FOLLOW, now)
                return p.linear, 0.0
            return p.round_linear, -p.round_linear / p.round_radius
        return None

    # ── internos ─────────────────────────────────────────────

    def _back_on_route(self, inp: BypassInputs) -> Optional[float]:
        """Abscisa de la ruta donde la cruzo de vuelta (mas alla del obstaculo), o None."""
        p = self.p
        if inp.pose is None or self.hit_s is None or self.travel < p.min_travel:
            return None
        total = sum(math.dist(a, b) for a, b in zip(self.route, self.route[1:]))
        if self.hit_s + p.exit_progress >= total:       # el obstaculo tapa el final de la ruta: no hay a donde volver
            return total
        d, s = project(self.route, inp.pose[:2], self.hit_s + p.exit_progress, self.hit_s + p.exit_window)
        if d < p.exit_tolerance:
            return s
        if self.hit_s + p.exit_window >= total and self._past_route_end(inp.pose[:2]):
            return total
        return None

    def _past_route_end(self, pt: Point) -> bool:
        """Cruzo la prolongacion del ultimo tramo, pasado el final (el obstaculo tapaba el final de la ruta)."""
        a, b = self.route[-2], self.route[-1]
        L = math.dist(a, b)
        if L < 1e-9:
            return False
        ux, uy = (b[0] - a[0]) / L, (b[1] - a[1]) / L
        along = (pt[0] - b[0]) * ux + (pt[1] - b[1]) * uy
        lateral = abs((pt[0] - b[0]) * uy - (pt[1] - b[1]) * ux)
        return 0.0 <= along <= 1.5 and lateral < self.p.exit_tolerance

    def _lidar_rate(self, inp: BypassInputs) -> None:
        if inp.lidar is None or inp.lidar_stamp is None:
            self._prev_lidar, self.rate = None, 0.0
            return
        if self._prev_lidar is not None and inp.lidar_stamp > self._prev_lidar[0]:
            raw = (inp.lidar - self._prev_lidar[1]) / (inp.lidar_stamp - self._prev_lidar[0])
            self.rate = 0.5 * self.rate + 0.5 * max(-0.5, min(0.5, raw))
        if self._prev_lidar is None or inp.lidar_stamp > self._prev_lidar[0]:
            self._prev_lidar = (inp.lidar_stamp, inp.lidar)

    def _set(self, state: str, now: float) -> None:
        if self.state == IDLE:
            self.since_start = now
        self.state = state
        self.since = now

    def _idle(self, now: float, cooldown: float = 0.0) -> None:
        self.state = IDLE
        self.since = now
        self.cooldown_until = now + cooldown
        self.lost_at = None

    def _fail(self, now: float):
        self.state = FAILED
        self.since = now
        self.alert = 'bypass_failed'
        return None
