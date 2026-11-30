"""Modo global (GPS / Prueba) en el bridge, sin ROS: el pedido de la app y lo que se informa en robot/status.

  robot/cmd/global_mode  {"mode": "gps" | "test"}  ->  /global_mode_request (mode_manager decide y publica /nav/global_mode)
  robot/status.global_mode <- /nav/global_mode ("gps" | "test"; "gps" hasta recibir el primero: el robot siempre arranca asi)
  robot/status.test_area   <- {"width", "length"} [m] del rectangulo local (/geofence/test_area), solo en modo prueba

Al pedir un cambio el bridge pasa el submodo a "stop" (mode_manager tambien lo fuerza): el usuario elige el submodo despues.
"""
import math

GLOBAL_MODES = ('gps', 'test')


def parse_command(payload):
    """'gps' | 'test' del payload de robot/cmd/global_mode, o None si no es valido."""
    if not isinstance(payload, dict):
        return None
    mode = payload.get('mode')
    if not isinstance(mode, str):
        return None
    mode = mode.strip().lower()
    return mode if mode in GLOBAL_MODES else None


def area_size(points):
    """(ancho, largo) [m] del rectangulo de prueba a partir de sus 4 vertices (antihorario: atras-derecha, adelante-derecha,
    adelante-izquierda, atras-izquierda), o None si no es un rectangulo de 4 vertices."""
    if len(points) != 4:
        return None
    length = math.dist(points[0], points[1])
    width = math.dist(points[1], points[2])
    return round(width, 2), round(length, 2)


def status_fields(global_mode, area):
    """Claves de robot/status: global_mode siempre; test_area solo en modo prueba con el rectangulo armado."""
    mode = global_mode if global_mode in GLOBAL_MODES else 'gps'
    fields = {'global_mode': mode}
    if mode == 'test' and area is not None:
        fields['test_area'] = {'width': area[0], 'length': area[1]}
    return fields
