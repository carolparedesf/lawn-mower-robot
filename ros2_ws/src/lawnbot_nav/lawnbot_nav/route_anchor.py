"""Anclaje de rutas del frame del cerco (map, con GPS) al frame del seguidor (odom, sin saltos).

El GPS salta: si el seguidor persigue la ruta en map, cada salto mueve el objetivo y desvia las lineas
paralelas. En cambio la ruta se convierte a odom con la transformada map -> odom de ese momento y se sigue
en odom (odometria + giroscopo, continua). Solo al llegar a un waypoint (fin de linea o giro) se vuelve a
anclar, y solo si la correccion es razonable: ni ruido chico ni un salto del GPS.
Sin dependencias de ROS (se prueba aparte).
"""
import math
from typing import List, Sequence, Tuple

Point = Tuple[float, float]
# (tx, ty, yaw): un punto p en el frame de origen queda en (tx + R(yaw) p) en el frame destino
Transform2D = Tuple[float, float, float]

KEEP = 'keep'          # correccion menor que min_shift: no vale la pena mover la ruta
REANCHOR = 'reanchor'  # correccion razonable: se aplica
JUMP = 'jump'          # correccion mayor que max_shift: probable salto del GPS, se ignora


def transform_points(points: Sequence[Point], tf: Transform2D) -> List[Point]:
    tx, ty, yaw = tf
    c, s = math.cos(yaw), math.sin(yaw)
    return [(tx + c * x - s * y, ty + s * x + c * y) for x, y in points]


def reanchor_decision(current: Sequence[Point], candidate: Sequence[Point], k: int,
                      min_shift: float, max_shift: float):
    """Compara el waypoint k (el proximo objetivo) en la ruta vigente y en la recien anclada.

    Devuelve (decision, desplazamiento en m)."""
    if not current or len(current) != len(candidate) or not 0 <= k < len(current):
        return KEEP, 0.0
    shift = math.dist(current[k], candidate[k])
    if shift > max_shift:
        return JUMP, shift
    if shift < min_shift:
        return KEEP, shift
    return REANCHOR, shift
