"""Impulso de arranque a nivel ROS (opcional, apagado por defecto): al pasar de quieto a avanzar, un submodo automatico
pide auto_start_boost_speed (0,5 m/s) durante auto_start_boost_time (0,8 s) y despues su velocidad normal. Ayuda a vencer
la friccion estatica en el pasto (el firmware ademas tiene su impulso por rueda, lib/pid/WheelKick.h).

"Quieto" = la orden lineal fue <= still_speed (parado, girando en el lugar o retrocediendo) durante al menos still_s.
Solo se aplica en las fases de crucero que indica cada nodo (`eligible`): seguidor en 'drive', random_walk en FORWARD,
perimeter solo en SEARCH_FORWARD (en FOLLOW curva hacia la pared despues de cada contacto); nunca en maniobras de contacto,
recuperacion ni retrocesos. La velocidad angular no
cambia. Mientras dura, el nodo publica /nav/start_boost true (BoostNotifier) y safety_gate, solo en esa ventana, no aplica
su rampa de liberacion de sonares y en MODO PRUEBA deja pasar el impulso por encima de test_max_linear. Todo lo demas del
gate (sonares, bumpers, cerco, timeouts, IMU, max_linear 0,5) sigue igual y frena aunque haya impulso. Sin ROS.

IMPULSO DE GIRO (turn_*): al EMPEZAR cada giro en el lugar (orden con |v| <= still_speed y |w| > 0, cuando antes no giraba
en el lugar en ese sentido) se pide turn_speed (2,0 rad/s) durante turn_time (0,6 s), en el mismo sentido, y despues el
giro normal. Tambien avisa por /nav/start_boost (safety_gate deja pasar hasta start_boost_max_angular en la ventana).
apply() devuelve el giro de mas en este ciclo (turn_extra(dt)) para que los giros por tiempo (random_walk, perimeter)
descuenten ese angulo y el angulo total ordenado no cambie.
"""
from dataclasses import dataclass
from typing import Optional, Tuple


@dataclass
class StartBoostParams:
    enabled: bool = False
    speed: float = 0.5          # m/s durante el impulso
    time_s: float = 0.8         # s
    still_s: float = 0.2        # s quieto antes de que un arranque cuente como "desde quieto"
    still_speed: float = 0.01   # m/s: por debajo cuenta como quieto
    turn_enabled: bool = False
    turn_speed: float = 2.0     # rad/s durante el impulso de giro
    turn_time: float = 0.6      # s


PARAMS = (('auto_start_boost', 'enabled'), ('auto_start_boost_speed', 'speed'), ('auto_start_boost_time', 'time_s'),
          ('auto_start_boost_still_s', 'still_s'), ('auto_turn_boost', 'turn_enabled'),
          ('auto_turn_boost_speed', 'turn_speed'), ('auto_turn_boost_time', 'turn_time'))


def declare_boost_params(node) -> StartBoostParams:
    """Declara auto_start_boost* en el nodo y devuelve los parametros."""
    defaults = StartBoostParams()
    for name, field in PARAMS:
        node.declare_parameter(name, getattr(defaults, field))
    return StartBoostParams(**{field: node.get_parameter(name).value for name, field in PARAMS})


class BoostNotifier:
    """Publica el estado del impulso para safety_gate: true en cada ciclo con impulso y un false al terminar."""

    def __init__(self, publish):
        self.publish = publish
        self.prev = False

    def update(self, active: bool) -> None:
        if active or self.prev:
            self.publish(bool(active))
        self.prev = bool(active)


class StartBoost:
    def __init__(self, params: StartBoostParams):
        self.p = params
        self.still_since: Optional[float] = None
        self.until: Optional[float] = None
        self.armed = False                         # viene parado: el proximo avance lleva impulso sin esperar still_s
        self.turn_sign = 0                         # sentido del giro en el lugar en curso (0: no gira en el lugar)
        self.turn_until: Optional[float] = None
        self.last_turn_extra = 0.0                 # rad/s de mas en el ultimo apply (para descontar el angulo)

    def hold(self, now: float) -> None:
        """El robot esta (o queda) quieto: el proximo avance despues de still_s lleva impulso."""
        self.until = None
        if self.still_since is None:
            self.still_since = now

    def arm(self, now: float) -> None:
        """El robot viene parado (submodo recien activado, seguidor sin navegar): el proximo avance lleva impulso aunque
        sea en este mismo ciclo."""
        self.until = None
        self.armed = True
        self.turn_sign, self.turn_until = 0, None   # parado: el proximo giro en el lugar tambien lleva impulso

    @property
    def active(self) -> bool:
        """Algun impulso (lineal o de giro) en curso: es lo que se avisa por /nav/start_boost."""
        return self.until is not None or self.turn_until is not None

    def turn_extra(self, dt: float) -> float:
        """Angulo [rad] ordenado de mas por el impulso de giro en el ultimo ciclo de duracion dt."""
        return self.last_turn_extra * dt

    def _turn(self, v: float, w: float, now: float) -> float:
        p = self.p
        self.last_turn_extra = 0.0
        in_place = abs(v) <= p.still_speed and abs(w) > 1e-3
        sign = (1 if w > 0 else -1) if in_place else 0
        if not p.turn_enabled or sign == 0:
            self.turn_sign, self.turn_until = sign, None
            return w
        if sign != self.turn_sign:                  # empieza un giro en el lugar (o cambia de sentido)
            self.turn_sign = sign
            self.turn_until = now + p.turn_time
        if self.turn_until is not None:
            if now < self.turn_until:
                boosted = sign * max(abs(w), p.turn_speed)
                self.last_turn_extra = abs(boosted) - abs(w)
                return boosted
            self.turn_until = None
        return w

    def apply(self, v: float, w: float, now: float, eligible: bool) -> Tuple[float, float]:
        """eligible: fase de crucero para el impulso LINEAL. El de giro vale en cualquier giro en el lugar."""
        w = self._turn(v, w, now)
        return self._linear(v, w, now, eligible)

    def _linear(self, v: float, w: float, now: float, eligible: bool) -> Tuple[float, float]:
        p = self.p
        if not p.enabled:
            return v, w
        if v <= p.still_speed:
            self.hold(now)
            return v, w
        if self.until is None and eligible and (
                self.armed or (self.still_since is not None and now - self.still_since >= p.still_s)):
            self.until = now + p.time_s
        self.still_since = None
        self.armed = False
        if self.until is not None:
            if now < self.until and eligible:
                return max(v, p.speed), w
            self.until = None                      # vencio o dejo la fase de crucero: no vuelve hasta otro arranque
        return v, w
