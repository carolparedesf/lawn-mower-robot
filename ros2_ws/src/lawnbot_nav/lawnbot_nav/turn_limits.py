"""Velocidad de giro comun a los algoritmos (waypoint_follower, random_walk, perimeter).

En el piso, a 0,6 rad/s el robot no llegaba a girar en el lugar (zona muerta del PWM; prueba del 29/11) y en el pasto
tampoco a 0,9-1,0 (prueba del 30/11), pero si con el maximo del joystick en manual (1,5). Todo giro en el lugar va entre
min_turn (1,4) y max_angular (1,5) rad/s. safety_gate deja pasar hasta 1,5 (2,0 durante el impulso de giro, ver
start_boost.py) y twist_mux no limita.

Giro en arco (arc_turn, para el pasto, donde el robot no gira en el lugar): en vez de v = 0 se avanza a la vez, con la
MISMA velocidad angular. Para que ninguna rueda vaya hacia atras la rueda interior tiene que ir a v - |w| * b / 2 >= 0,
asi que v = max(arc_linear, |w| * wheel_separation / 2). Con b = 0,355 m y w = 1,4-1,5 rad/s eso da 0,25-0,27 m/s:
la rueda interior queda casi quieta y el robot pivotea sobre ella (radio b / 2 = 0,18 m).
"""
MAX_ANGULAR = 1.5       # rad/s (= maximo del joystick en manual, que en el pasto si gira)
MIN_TURN = 1.4          # rad/s: minimo efectivo al girar en el lugar
ARC_LINEAR = 0.09       # m/s: piso de la velocidad lineal del giro en arco
WHEEL_SEPARATION = 0.355   # m (config/robot_geometry.yaml)


def in_place_turn_speed(speed: float, min_turn: float = MIN_TURN, max_angular: float = MAX_ANGULAR) -> float:
    """|speed| acotado a [min_turn, max_angular] (si min_turn > max_angular manda max_angular)."""
    return max(min(abs(speed), max_angular), min(min_turn, max_angular))


def arc_turn_linear(w: float, arc_linear: float = ARC_LINEAR, wheel_separation: float = WHEEL_SEPARATION) -> float:
    """Velocidad lineal [m/s] de un giro en arco con velocidad angular w: ninguna rueda hacia atras."""
    return max(arc_linear, abs(w) * max(wheel_separation, 0.0) / 2.0)


def turn_command(w: float, arc_turn: bool, arc_linear: float = ARC_LINEAR,
                 wheel_separation: float = WHEEL_SEPARATION):
    """(v, w) de un giro: en el lugar (v = 0) o, con arc_turn, avanzando lo justo para que ninguna rueda retroceda."""
    if not arc_turn or w == 0.0:
        return 0.0, w
    return arc_turn_linear(w, arc_linear, wheel_separation), w
