"""Modo GLOBAL del robot, independiente del submodo (manual, auto_random, auto_parallel, auto_perimeter). Sin ROS.

- GPS (por defecto, siempre al arrancar): el cerco es el de la app, convertido a `map` con el GPS. Como siempre.
- PRUEBA ('test'): para probar cuando el GPS no da. El cerco es un rectangulo LOCAL en `odom` (odometria de ruedas + IMU)
  armado delante del robot desde la pose en que se activa el modo. Todo lo que dependia del GPS (conversion del cerco,
  pose en `map`) se reemplaza por ese rectangulo; todo lo demas (e-stop, bumpers, sonares, levantado, vuelco, timeouts de
  sensores, freno de safety_gate al salir del cerco, apagado de la cuchilla) sigue igual, ahora contra el rectangulo.

El frame del cerco publicado en /geofence/polygon dice en que modo esta: `map` = GPS, `odom` = PRUEBA. Los algoritmos
siguen ese frame (asi no hay carrera entre el cambio de modo y la llegada del cerco nuevo).
"""
import math
from typing import List, Optional, Tuple

GPS = 'gps'
TEST = 'test'
GLOBAL_MODES = (GPS, TEST)

FENCE_FRAME = {GPS: 'map', TEST: 'odom'}
# Pose del robot en cada frame del cerco: ekf_global (map, necesita GPS) o ekf_local (odom, ruedas + IMU)
POSE_TOPIC = {'map': 'odometry/global', 'odom': 'odometry/local'}

# Submodos que no mueven el robot: no hace falta forzar 'stop' si ya esta en uno de estos
STILL_MODES = ('idle', 'stop')


def parse_global_mode(text) -> Optional[str]:
    """'gps' | 'test' (tambien 'prueba'), sin importar mayusculas ni espacios; None si no es valido."""
    if not isinstance(text, str):
        return None
    t = text.strip().lower()
    if t == 'prueba':
        t = TEST
    return t if t in GLOBAL_MODES else None


def mode_of_frame(frame_id: str) -> str:
    """Modo global que corresponde al frame de un cerco: odom = PRUEBA, cualquier otro (map) = GPS."""
    return TEST if (frame_id or '').lstrip('/') == FENCE_FRAME[TEST] else GPS


def fence_frame(frame_id: str, default: str = 'map') -> str:
    """Frame del cerco a usar: el del poligono recibido si es map u odom; si viene vacio, `default`."""
    f = (frame_id or '').lstrip('/')
    return f if f in FENCE_FRAME.values() else default


def make_test_area(x: float, y: float, yaw: float, width: float, length: float,
                   back: float = 0.5) -> List[Tuple[float, float]]:
    """Rectangulo del modo prueba (antihorario) en el frame de la pose: `length` m a lo largo del rumbo del robot,
    empezando `back` m detras de el (asi arranca adentro y no sobre el borde), y `width` m centrado a los costados."""
    if width <= 0.0 or length <= 0.0:
        raise ValueError('el rectangulo de prueba necesita ancho y largo mayores que 0')
    back = min(max(back, 0.0), length)
    c, s = math.cos(yaw), math.sin(yaw)
    local = [(-back, -width / 2.0), (length - back, -width / 2.0), (length - back, width / 2.0), (-back, width / 2.0)]
    return [(x + c * u - s * v, y + s * u + c * v) for u, v in local]


class GlobalModeArbiter:
    """Estado del modo global en mode_manager. Al cambiarlo, el submodo vigente pasa a 'stop' hasta que llegue un pedido
    de submodo distinto del que habia (el bridge manda 'stop' enseguida). Asi un algoritmo que corria en un frame no sigue
    en el otro con una ruta o un cerco viejos."""

    def __init__(self):
        self.mode = GPS
        self.hold_for: Optional[str] = None       # submodo pedido al cambiar el modo global (se fuerza 'stop')

    def request(self, text, requested_submode: str) -> Tuple[bool, str]:
        """Pedido de modo global. Devuelve (cambio, motivo). Un valor invalido no cambia nada."""
        mode = parse_global_mode(text)
        if mode is None:
            return False, f"modo global desconocido '{text}' (gps | test)"
        if mode == self.mode:
            return False, f'ya en modo {mode}'
        self.mode = mode
        self.hold_for = None if requested_submode in STILL_MODES else requested_submode
        return True, f'modo global -> {mode}'

    def submode(self, requested: str, resolved: str) -> str:
        """Submodo efectivo: 'stop' mientras siga pedido el submodo que corria al cambiar el modo global."""
        if self.hold_for is not None:
            if requested == self.hold_for and resolved not in STILL_MODES:
                return 'stop'
            self.hold_for = None
        return resolved
