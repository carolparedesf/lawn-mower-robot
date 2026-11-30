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


PARAMS = (('auto_start_boost', 'enabled'), ('auto_start_boost_speed', 'speed'), ('auto_start_boost_time', 'time_s'),
          ('auto_start_boost_still_s', 'still_s'))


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

    @property
    def active(self) -> bool:
        return self.until is not None

    def apply(self, v: float, w: float, now: float, eligible: bool) -> Tuple[float, float]:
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
