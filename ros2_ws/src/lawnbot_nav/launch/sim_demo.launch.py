"""Demo de un modo de navegacion en simulacion, con el stack real (nav.launch.py) y RViz.

    ros2 launch lawnbot_nav sim_demo.launch.py scenario:=parallel
    ros2 launch lawnbot_nav sim_demo.launch.py scenario:=random rviz:=false
    ros2 launch lawnbot_nav sim_demo.launch.py scenario:=perimeter fence:="0.2,0.2,9.8,0.2,9.8,7.8,0.2,7.8"

Escenarios (los mismos que tools/sim_modes.py, en lawnbot_nav/sim_scenarios.py): parallel, parallel_no_pf, random, random_pf,
perimeter, field_random, parallel_bypass. Lanza:
  - fake_robot con el mundo del escenario (config/sim_room.yaml o sim_field.yaml): sonares, bumpers e IMU simulados.
    Publica odom -> base_footprint (como el EKF local) y aca se agrega map -> odom fijo (identidad, sin GPS).
  - waypoint_follower (config map, como robot.launch.py con follower:=true): recorre las rutas de auto_parallel.
  - nav.launch.py con el cerco en modo datum (sin navsat) y sin guardar el cerco en ~/.ros (no pisa el de la app).
  - sim_app: hace de app (cerco por /geofence_raw, heartbeat de /robot_mode y potential_field/enable).
  - RViz con config/sim.rviz centrado en el cerco (record:=true lo deja sin paneles, para grabar: tools/grabar_rviz.sh).
NO correr junto al robot real ni con ekf_local (habria dos fuentes de la TF odom -> base_footprint). Usar otro ROS_DOMAIN_ID.
"""
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from lawnbot_nav.sim_scenarios import DATUM_LAT, DATUM_LNG, SCENARIOS, parse_fence


def rviz_config(share, fence, record):
    """sim.rviz con la camara centrada en el cerco; con record, sin paneles laterales."""
    with open(os.path.join(share, 'config', 'sim.rviz')) as f:
        cfg = yaml.safe_load(f)
    xs, ys = [p[0] for p in fence], [p[1] for p in fence]
    view = cfg['Visualization Manager']['Views']['Current']
    view['X'], view['Y'] = (min(xs) + max(xs)) / 2.0, (min(ys) + max(ys)) / 2.0
    win = cfg.setdefault('Window Geometry', {})
    width, height = (1280, 720) if record else (win.get('Width', 1300), win.get('Height', 900))
    usable_w = width if record else width - 330
    view['Scale'] = 0.85 * min(usable_w / (max(xs) - min(xs) + 3.0), height / (max(ys) - min(ys) + 3.0))
    if record:
        win.update({'Width': width, 'Height': height, 'X': 0, 'Y': 0, 'Hide Left Dock': True, 'Hide Right Dock': True})
    out = os.path.join(tempfile.gettempdir(), 'lawnbot_sim_demo.rviz')
    with open(out, 'w') as f:
        yaml.safe_dump(cfg, f, sort_keys=False)
    return out


def setup(context):
    share = get_package_share_directory('lawnbot_nav')
    name = LaunchConfiguration('scenario').perform(context)
    if name not in SCENARIOS:
        raise ValueError(f"scenario '{name}' invalido: use {', '.join(SCENARIOS)}")
    sc = SCENARIOS[name]
    fence_txt = LaunchConfiguration('fence').perform(context)
    fence = parse_fence(fence_txt) if fence_txt else sc['fence']
    mode = LaunchConfiguration('mode').perform(context) or sc['mode']
    pf = LaunchConfiguration('potential_field').perform(context)
    pf = sc['potential_field'] if pf == '' else pf.lower() == 'true'
    x, y, yaw = sc['start']
    cfg = lambda n: os.path.join(share, 'config', n)   # noqa: E731

    actions = [
        Node(package='tf2_ros', executable='static_transform_publisher', name='map_to_odom_sim',
             arguments=['--frame-id', 'map', '--child-frame-id', 'odom']),
        Node(package='lawnbot_nav', executable='fake_robot', name='fake_robot', output='screen',
             parameters=[cfg(sc['world']), cfg('robot_geometry.yaml'),
                         {'frame_id': 'odom', 'x': x, 'y': y, 'yaw': yaw, 'tau': 0.1}]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'nav.launch.py')),
            launch_arguments={'geofence_conversion_mode': 'datum', 'datum_lat': str(DATUM_LAT),
                              'datum_lng': str(DATUM_LNG),
                              'geofence_persist_path': os.path.join(tempfile.gettempdir(), 'lawnbot_sim_geofence.json'),
                              }.items()),
        # nav.launch.py no trae el seguidor (en el robot lo agrega robot.launch.py con follower:=true): sin el, auto_parallel
        # genera la ruta pero nadie la recorre. Misma configuracion que el robot (rutas en map, auto-inicio).
        Node(package='lawnbot_nav', executable='waypoint_follower', name='waypoint_follower', output='screen',
             parameters=[cfg('waypoint_follower_map.yaml')]),
        Node(package='lawnbot_nav', executable='sim_app', name='sim_app', output='screen',
             parameters=[{'mode': mode, 'fence': [float(v) for p in fence for v in p], 'potential_field': pf,
                          'bypass': sc.get('bypass', False),
                          'datum_lat': DATUM_LAT, 'datum_lng': DATUM_LNG}]),
    ]
    if LaunchConfiguration('rviz').perform(context).lower() == 'true':
        record = LaunchConfiguration('record').perform(context).lower() == 'true'
        actions.append(Node(package='rviz2', executable='rviz2', name='rviz2', output='log',
                            arguments=['-d', rviz_config(share, fence, record)]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('scenario', default_value='parallel',
                              description='parallel, parallel_no_pf, parallel_bypass, random, random_pf, perimeter o '
                                          'field_random'),
        DeclareLaunchArgument('mode', default_value='', description='pisa el modo del escenario (auto_parallel, ...)'),
        DeclareLaunchArgument('fence', default_value='', description="pisa el cerco: 'x1,y1,x2,y2,...' en m del frame map"),
        DeclareLaunchArgument('potential_field', default_value='', description="'true'/'false' pisa el del escenario"),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('record', default_value='false', description='RViz de 1280x720 sin paneles (para grabar)'),
        OpaqueFunction(function=setup),
    ])
