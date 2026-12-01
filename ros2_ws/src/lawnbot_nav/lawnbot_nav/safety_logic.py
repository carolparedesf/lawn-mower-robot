"""Reglas del safety_gate sin dependencias de ROS (se prueban aparte).

Solo se limita o anula: ningun factor supera 1 ni invierte el signo de la orden.
"""
import math
from dataclasses import dataclass, field
from typing import Optional, Dict, List, Tuple, Union

ALERT_NONE = 'none'
ALERT_SENSOR_TIMEOUT = 'sensor_timeout'
ALERT_BUMPER_FRONT = 'bumper_front'
ALERT_BUMPER_BACK = 'bumper_back'
ALERT_OBSTACLE_STOP = 'obstacle_stop'
ALERT_OBSTACLE_NEAR = 'obstacle_near'
ALERT_IMU_LOST = 'imu_lost'
ALERT_OUTSIDE_FENCE = 'outside_fence'
# Aviso suave de geofence_node (robot a menos de inner_margin_m del borde): no frena, prioridad baja
ALERT_NEAR_FENCE_EDGE = 'geofence_breach'

# De mayor a menor prioridad. Las alertas de otros nodos llegan por /nav/alert_in ('fuente:alerta')
ALERT_PRIORITY = (
    ALERT_SENSOR_TIMEOUT, ALERT_BUMPER_FRONT, ALERT_BUMPER_BACK, ALERT_OBSTACLE_STOP,
    'estop', ALERT_IMU_LOST, ALERT_OUTSIDE_FENCE, 'tf_lost', 'no_progress', 'perimeter_blocked', 'perimeter_lost', 'perimeter_misconfigured',
    'random_blocked', 'local_minimum', 'geofence_not_ready', 'coverage_error', 'no_pose',
    'auto_start_timeout', 'no_progress_retry', ALERT_OBSTACLE_NEAR, ALERT_NEAR_FENCE_EDGE,
)


# Sonares que pueden ignorarse en auto_perimeter. El central y los bumpers nunca.
SIDE_SONARS = ('left', 'right')
PERIMETER_MODE = 'auto_perimeter'
# Modos automaticos: sin IMU el rumbo no es confiable y se detienen. 'manual' sigue libre (lo maneja una persona)
AUTOMATIC_MODES = ('auto_parallel', 'auto_random', 'auto_perimeter')


@dataclass
class SafetyParams:
    sonar_slow_distance: float = 0.30
    sonar_stop_distance: float = 0.15
    max_linear: float = 0.5
    max_angular: float = 1.5
    # Umbrales propios por sonar: nombre -> (slow, stop). Los que falten usan los globales.
    sonar_thresholds: Dict[str, Tuple[float, float]] = field(default_factory=dict)
    # Solo con SonarLimiter (estado): el bloqueo total entra a <= stop y sale a > stop + sonar_stop_hysteresis; y la
    # reduccion de velocidad por sonar se relaja como maximo a sonar_release_accel [m/s^2] (baja de inmediato).
    sonar_stop_hysteresis: float = 0.05        # m (0 = sin histeresis)
    sonar_release_accel: float = 0.5           # m/s^2 (0 = sin rampa)

    def thresholds(self, name) -> Tuple[float, float]:
        slow, stop = self.sonar_thresholds.get(name, (self.sonar_slow_distance, self.sonar_stop_distance))
        return slow, max(stop, 0.0)


@dataclass
class SafetyState:
    # Distancias [m] de los sonares habilitados con dato reciente (NaN = lectura invalida): lista
    # (umbrales globales) o {nombre: distancia} (umbrales por sonar)
    sonar_ranges: Union[List[float], Dict[str, float]] = field(default_factory=list)
    front_pressed: bool = False
    back_pressed: bool = False
    # Algun sensor requerido (sonar habilitado o bumper frontal) sin datos recientes
    stale: bool = False
    # Se perdio el IMU y el modo vigente es automatico: velocidad lineal y angular a cero (ver imu_blocks_motion)
    imu_lost_auto: bool = False
    # Robot fuera del cerco (/geofence/inside false) con un modo automatico vigente: velocidad lineal y angular a cero
    # (ver fence_blocks_motion). En manual no: hay que poder volver a meterlo
    outside_fence_auto: bool = False


def clamp_magnitude(value: float, limit: float) -> float:
    if value == 0.0:
        return 0.0
    return math.copysign(min(abs(value), abs(limit)), value)


def sonar_scale(distance: float, slow: float, stop: float) -> float:
    """1.0 lejos, 0.0 en la zona de parada, lineal entre ambas."""
    if slow <= stop:
        return 0.0 if distance <= stop else 1.0
    if distance >= slow:
        return 1.0
    if distance <= stop:
        return 0.0
    return (distance - stop) / (slow - stop)


class SonarLimiter:
    """Estado del limitador por sonar: histeresis del bloqueo total y rampa de subida del factor de avance.

    El factor (0..1) multiplica el avance pedido, asi que nunca lo amplifica ni lo invierte. Baja de inmediato; sube
    como maximo `sonar_release_accel / max_linear` por segundo (el factor equivale a una velocidad permitida de
    factor * max_linear [m/s], que crece como mucho sonar_release_accel m/s^2). Arranca en 1.0 (sin limite).
    """

    def __init__(self):
        self.blocked: Dict[object, bool] = {}
        self.factor = 1.0
        self.last_time = None

    def update(self, now: float, readings, params: SafetyParams, force_zero: bool = False, no_ramp: bool = False):
        """readings: lista de (nombre o None, distancia). Devuelve (factor, stop_hit, near_hit).

        no_ramp: durante el impulso de arranque de un algoritmo el factor sube de inmediato al que permiten los sonares
        (sin la rampa de liberacion). Bajar, bloquear y la histeresis siguen igual."""
        raw = 1.0
        stop_hit = near_hit = False
        blocked: Dict[object, bool] = {}
        for i, (name, distance) in enumerate(readings):
            key = name if name is not None else i
            if math.isnan(distance):
                if key in self.blocked:
                    blocked[key] = self.blocked[key]          # sin dato valido: conserva el estado
                    if blocked[key]:
                        raw, stop_hit, near_hit = 0.0, True, True
                continue
            slow, stop = params.thresholds(name)
            limit = stop + (params.sonar_stop_hysteresis if self.blocked.get(key, False) else 0.0)
            is_blocked = distance <= limit
            blocked[key] = is_blocked
            if is_blocked:
                raw, stop_hit = 0.0, True
            else:
                raw = min(raw, sonar_scale(distance, slow, stop))
            near_hit = near_hit or is_blocked or distance < slow
        self.blocked = blocked                                 # los sonares que ya no cuentan se olvidan

        dt = 0.0 if self.last_time is None else max(0.0, min(now - self.last_time, 0.5))
        self.last_time = now
        if force_zero:
            self.factor = 0.0
        elif raw <= self.factor:
            self.factor = raw                                  # baja de inmediato
        elif params.sonar_release_accel > 0.0 and params.max_linear > 0.0 and not no_ramp:
            rate = params.sonar_release_accel / params.max_linear
            self.factor = min(raw, self.factor + rate * dt)
        else:
            self.factor = raw
        return self.factor, stop_hit, near_hit


def apply_safety(v: float, w: float, state: SafetyState, params: SafetyParams,
                 limiter: Optional[SonarLimiter] = None, now: float = 0.0, boost: bool = False,
                 boost_max_angular: float = 0.0):
    """Devuelve (v, w, alerta). |v_out| <= |v_in| y |w_out| <= |w_in| siempre.

    Sin `limiter` las reglas de sonar son instantaneas y sin estado; con un SonarLimiter (el safety_gate lo usa)
    se agregan la histeresis del bloqueo y la rampa de subida."""
    v_in, w_in = v, w
    v = clamp_magnitude(v, params.max_linear)
    # Durante el impulso de arranque reconocido el tope angular sube a boost_max_angular (impulso de giro); nada mas
    w = clamp_magnitude(w, max(params.max_angular, boost_max_angular) if boost else params.max_angular)

    readings = (list(state.sonar_ranges.items()) if isinstance(state.sonar_ranges, dict)
                else [(None, d) for d in state.sonar_ranges])
    forced = state.front_pressed or state.stale
    if limiter is not None:
        forward_factor, stop_hit, near_hit = limiter.update(now, readings, params, force_zero=forced, no_ramp=boost)
    else:
        forward_factor = 1.0
        stop_hit = near_hit = False
        for name, distance in readings:
            if math.isnan(distance):
                continue
            slow, stop = params.thresholds(name)
            forward_factor = min(forward_factor, sonar_scale(distance, slow, stop))
            stop_hit = stop_hit or distance <= stop
            near_hit = near_hit or distance < slow
    if forced:
        forward_factor = 0.0
    forward_factor = max(0.0, min(1.0, forward_factor))

    if v > 0.0:
        v *= forward_factor
    elif v < 0.0 and state.back_pressed:
        v = 0.0

    if state.imu_lost_auto:
        v = w = 0.0                                            # rumbo no confiable: ni avanza ni gira (manual no entra aqui)
    if state.outside_fence_auto:
        v = w = 0.0                                            # fuera del cerco en automatico (manual no entra aqui)

    # Garantia final: nunca amplificar
    v = clamp_magnitude(v, abs(v_in))
    w = clamp_magnitude(w, abs(w_in))

    if state.stale:
        alert = ALERT_SENSOR_TIMEOUT
    elif state.front_pressed:
        alert = ALERT_BUMPER_FRONT
    elif state.back_pressed:
        alert = ALERT_BUMPER_BACK
    elif stop_hit:
        alert = ALERT_OBSTACLE_STOP
    elif near_hit:
        alert = ALERT_OBSTACLE_NEAR
    else:
        alert = ALERT_NONE
    return v, w, alert


def imu_is_lost(now: float, last_msg: Optional[float], started: float, timeout: float) -> bool:
    """El IMU esta perdido si no llega un /imu/data hace mas de `timeout` s. Sin ningun mensaje todavia cuenta el tiempo desde
    `started` (el arranque del vigilante), asi un IMU que nunca arranca tambien se detecta. timeout <= 0 apaga el vigilante."""
    if timeout <= 0.0:
        return False
    reference = started if last_msg is None else last_msg
    return now - reference > timeout


def imu_blocks_motion(active_alerts, mode, mode_fresh: bool) -> bool:
    """Hay que anular el movimiento: alerta imu_lost vigente y modo automatico vigente (manual, idle, stop y modo viejo no)."""
    return ALERT_IMU_LOST in active_alerts and mode_fresh and mode in AUTOMATIC_MODES


def fence_blocks_motion(inside: Optional[bool], inside_age: float, fence_status: Optional[str], mode,
                        mode_fresh: bool, timeout: float) -> bool:
    """Hay que frenar por el cerco: modo automatico vigente, hay un cerco cargado y /geofence/inside es false (ya con
    la histeresis de geofence_node) o dejo de llegar (mas viejo que `timeout`: falla segura).

    Sin geofence_node (nunca llego /geofence/status) o sin cerco (NO_POLYGON) no frena: no hay de que estar afuera.
    En manual, idle, stop o con el modo viejo tampoco."""
    if not mode_fresh or mode not in AUTOMATIC_MODES:
        return False
    if fence_status is None or fence_status == 'NO_POLYGON':
        return False
    if inside is None or inside_age > timeout:
        return True
    return not inside


def fence_alert(blocking: bool, inside: Optional[bool], inside_age: float, fence_status: Optional[str],
                timeout: float) -> bool:
    """Publicar outside_fence: cuando se frena por el cerco, y tambien en cualquier otro modo (manual incluido, sin
    frenar) si el cerco esta OK y /geofence/inside reciente dice false: el robot esta afuera de verdad."""
    if blocking:
        return True
    return fence_status == 'OK' and inside is False and inside_age <= timeout


def ignored_sonars(ignore_sides: bool, mode, mode_fresh: bool) -> Tuple[str, ...]:
    """Sonares que no cuentan en este momento: solo los laterales, solo en auto_perimeter y solo si el
    modo es vigente. El sonar central nunca se ignora."""
    if ignore_sides and mode_fresh and mode == PERIMETER_MODE:
        return SIDE_SONARS
    return ()


def speed_cap_for_test_mode(global_mode, mode, mode_fresh: bool, cap: float, boost: bool = False,
                            boost_cap: float = 0.0) -> Optional[float]:
    """Tope extra de la velocidad lineal en MODO PRUEBA (global_mode 'test'): `cap` m/s salvo en manual vigente (ahi
    la persona maneja y prueba la traccion). Con el modo viejo o desconocido tambien se aplica (falla segura).
    Durante el impulso de arranque reconocido (`boost`) el tope sube a max(cap, boost_cap).
    None = sin tope extra (modo GPS, o cap <= 0)."""
    if global_mode != 'test' or cap <= 0.0:
        return None
    if mode_fresh and mode == 'manual':
        return None
    return max(cap, boost_cap) if boost else cap


class StartBoostWindow:
    """safety_gate: reconoce el impulso de arranque de un algoritmo (/nav/start_boost true mientras dura).

    Vale solo si el aviso es reciente (ttl), el submodo vigente es automatico y no pasaron mas de max_time desde que
    empezo (un aviso trabado en true no habilita nada para siempre: hay que volver a false para otro impulso). Lo unico que
    habilita es saltear la rampa de liberacion de los sonares y, en MODO PRUEBA, el tope del impulso. Nada mas."""

    def __init__(self, max_time: float = 1.0, ttl: float = 0.3):
        self.max_time = max_time
        self.ttl = ttl
        self.last_true: Optional[float] = None
        self.onset: Optional[float] = None

    def on_signal(self, active: bool, now: float) -> None:
        if active:
            if self.onset is None or self.last_true is None or now - self.last_true > self.ttl:
                self.onset = now
            self.last_true = now
        else:
            self.last_true = None
            self.onset = None

    def active(self, now: float, mode, mode_fresh: bool) -> bool:
        if self.last_true is None or self.onset is None:
            return False
        if not mode_fresh or mode not in AUTOMATIC_MODES:
            return False
        return now - self.last_true <= self.ttl and now - self.onset <= self.max_time


def parse_alert_in(text: str):
    """'fuente:alerta' -> (fuente, alerta). Sin ':' la fuente es 'desconocida'."""
    source, sep, alert = text.partition(':')
    if not sep:
        return 'desconocida', source.strip()
    return source.strip(), alert.strip()


def merge_alerts(local_alert: str, external, ttl: float = 3.0, priority=ALERT_PRIORITY) -> str:
    """Alerta unica a publicar: la de mayor prioridad entre la local y las externas vigentes.

    `external` es {fuente: (alerta, edad_en_segundos)}; las mas viejas que `ttl` se ignoran.
    """
    active = [local_alert] if local_alert and local_alert != ALERT_NONE else []
    active += [alert for alert, age in external.values()
               if alert and alert != ALERT_NONE and age <= ttl]
    if not active:
        return ALERT_NONE
    order = {name: i for i, name in enumerate(priority)}
    return min(active, key=lambda a: order.get(a, len(priority)))
