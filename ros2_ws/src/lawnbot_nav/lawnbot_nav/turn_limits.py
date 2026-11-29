"""Velocidad de giro en el lugar comun a los algoritmos (waypoint_follower, random_walk, perimeter).

En el piso, a 0,6 rad/s el robot no llegaba a girar en el lugar (zona muerta del PWM; prueba del 29/11). Todo giro en el
lugar va entre min_turn (0,9) y max_angular (1,0) rad/s, como el minimo de 0,8 rad/s de la app en manual. safety_gate
deja pasar hasta 1,5 y twist_mux no limita.
"""
MAX_ANGULAR = 1.0       # rad/s
MIN_TURN = 0.9          # rad/s: minimo efectivo al girar en el lugar


def in_place_turn_speed(speed: float, min_turn: float = MIN_TURN, max_angular: float = MAX_ANGULAR) -> float:
    """|speed| acotado a [min_turn, max_angular] (si min_turn > max_angular manda max_angular)."""
    return max(min(abs(speed), max_angular), min(min_turn, max_angular))
