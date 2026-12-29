"""Escenarios de simulacion de los modos de navegacion (sin ROS).

Los usan tools/sim_modes.py (simulacion sin ROS con video estilo RViz) y launch/sim_demo.launch.py (ROS real + RViz), asi
los dos muestran lo mismo: mundo (config/sim_*.yaml), arranque del robot, cerco en metros del frame map, modo y si va
potential_field. `overrides` son parametros extra para la simulacion sin ROS (semillas, para que sea reproducible).
"""
import math

DATUM_LAT, DATUM_LNG = -25.3000, -57.6000     # datum del cerco (geofence_node en conversion_mode datum)

SCENARIOS = {
    'parallel': dict(
        title='auto_parallel: barrido en lineas paralelas + seguidor pure pursuit',
        world='sim_field.yaml', mode='auto_parallel', seconds=900, speed=12,
        start=(15.0, 15.0, 0.0), fence=[(9.6, 13.6), (18.2, 13.6), (18.2, 20.4), (9.6, 20.4)],
        potential_field=True,
        note='Cerco de 8,6 x 6,8 m en el campo; un obstaculo (r 0,3 m) queda dentro: lo esquiva potential_field.'),
    'parallel_no_pf': dict(
        title='auto_parallel SIN potential_field (el gate frena ante el obstaculo)',
        world='sim_field.yaml', mode='auto_parallel', seconds=600, speed=12,
        start=(15.0, 15.0, 0.0), fence=[(9.6, 13.6), (18.2, 13.6), (18.2, 20.4), (9.6, 20.4)],
        potential_field=False,
        note='Igual que parallel pero sin evasion: se ve que pasa cuando la ruta cruza el obstaculo.'),
    'parallel_bypass': dict(
        title='auto_parallel + rodeo con el lidar (obstacle_bypass)',
        world='sim_field.yaml', mode='auto_parallel', seconds=900, speed=12,
        start=(15.0, 15.0, 0.0), fence=[(9.6, 13.6), (18.2, 13.6), (18.2, 20.4), (9.6, 20.4)],
        potential_field=False, bypass=True,
        note='Mismo cerco y obstaculo que parallel: lo bordea con el lidar a 25 cm y vuelve a la linea del otro lado.'),
    'random': dict(
        title='auto_random: rebote aleatorio dentro del cerco',
        world='sim_room.yaml', mode='auto_random', seconds=600, speed=15,
        start=(3.0, 2.0, 0.0), fence=[(0.5, 0.5), (9.5, 0.5), (9.5, 7.5), (0.5, 7.5)],
        potential_field=False, overrides={'random_walk': {'seed': 5}},
        note='Cuarto de 10 x 8 m con un bloque y un obstaculo redondo; cerco a 0,5 m de las paredes.'),
    'random_pf': dict(
        title='auto_random + potential_field (esquiva antes de llegar al obstaculo)',
        world='sim_room.yaml', mode='auto_random', seconds=600, speed=15,
        start=(3.0, 2.0, 0.0), fence=[(0.5, 0.5), (9.5, 0.5), (9.5, 7.5), (0.5, 7.5)],
        potential_field=True, overrides={'random_walk': {'seed': 5}},
        note='Igual que random con la evasion por campo de potencial encendida.'),
    'perimeter': dict(
        title='auto_perimeter: seguimiento del borde con el lidar',
        world='sim_room.yaml', mode='auto_perimeter', seconds=300, speed=8,
        start=(2.0, 1.0, 0.0), fence=[(0.2, 0.2), (9.8, 0.2), (9.8, 7.8), (0.2, 7.8)],
        potential_field=False, overrides={'perimeter': {'seed': 3, 'use_lidar': True}},
        note='Sigue las paredes del cuarto con el lidar a 0,25 m; bumpers de respaldo (velocidad 0,15 m/s).'),
    'field_random': dict(
        title='auto_random en el campo 30 x 30 m (pared recta y barrera en L)',
        world='sim_field.yaml', mode='auto_random', seconds=900, speed=20,
        start=(15.0, 15.0, 0.0), fence=[(7.0, 8.0), (23.0, 8.0), (23.0, 22.0), (7.0, 22.0)],
        potential_field=True, overrides={'random_walk': {'seed': 11}},
        note='Cerco de 16 x 14 m alrededor de la pared y la L del mundo field.'),
}


def meters_per_degree(lat0):
    """(m por grado de longitud, m por grado de latitud), la misma formula que geofence_logic."""
    phi = math.radians(lat0)
    lat = 111132.92 - 559.82 * math.cos(2 * phi) + 1.175 * math.cos(4 * phi) - 0.0023 * math.cos(6 * phi)
    lng = 111412.84 * math.cos(phi) - 93.5 * math.cos(3 * phi) + 0.118 * math.cos(5 * phi)
    return lng, lat


def xy_to_ll(x, y, lat0=DATUM_LAT, lng0=DATUM_LNG):
    """Metros (este, norte) del frame map -> (lat, lng) con el datum dado."""
    mx, my = meters_per_degree(lat0)
    return lat0 + y / my, lng0 + x / mx


def fence_json(points, lat0=DATUM_LAT, lng0=DATUM_LNG):
    """JSON de /geofence_raw (el formato de la app) para un cerco en metros del frame map."""
    import json
    pts = [xy_to_ll(x, y, lat0, lng0) for x, y in points]
    return json.dumps({'points': [{'lat': a, 'lng': b} for a, b in pts]})


def parse_fence(text):
    """'x1,y1,x2,y2,...' -> [(x1, y1), ...]. ValueError si no son pares."""
    vals = [float(v) for v in text.replace(';', ',').split(',') if v.strip()]
    if len(vals) < 8 or len(vals) % 2:
        raise ValueError('el cerco necesita al menos 4 puntos x,y')
    return list(zip(vals[0::2], vals[1::2]))
