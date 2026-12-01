import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = get_package_share_directory('lawnbot_nav')
    cfg = lambda name: os.path.join(share, 'config', name)  # noqa: E731
    use_sim_time = {'use_sim_time': LaunchConfiguration('use_sim_time')}
    # Con use_sonar_filter (por defecto true) sonar_filter publica sonar_filtered/* y los consumidores leen eso;
    # con false leen sonar/* directo. Si el filtro se cae, los consumidores ven datos viejos y el gate bloquea el avance.
    use_filter = LaunchConfiguration('use_sonar_filter')
    sonar_prefix = {'sonar_topic_prefix': ParameterValue(
        PythonExpression(["'sonar_filtered' if '", use_filter, "'.lower() == 'true' else 'sonar'"]), value_type=str)}

    # Velocidad lineal de los modos automaticos (m/s): seguidor (auto_parallel), random_walk y la estimacion de tiempo de
    # coverage_parallel. perimeter va aparte (perimeter_linear_speed): sigue el borde por contacto con el bumper a 5 Hz
    auto_speed = ParameterValue(LaunchConfiguration('auto_linear_speed'), value_type=float)
    perimeter_speed = {'linear': ParameterValue(LaunchConfiguration('perimeter_linear_speed'), value_type=float)}
    # Giro en arco (pasto, donde el robot no gira en el lugar): seguidor, random_walk y perimeter giran avanzando lo justo
    # para que ninguna rueda vaya hacia atras (v = max(arc_linear, |w| * wheel_separation / 2), wheel_separation de
    # robot_geometry.yaml); coverage_parallel reserva ese avance dentro del margen del cerco. Apagado por defecto.
    arc_turn = {'arc_turn': ParameterValue(LaunchConfiguration('arc_turn'), value_type=bool)}
    # Impulso de arranque (start_boost.py, activo por defecto): en los submodos automaticos, cada vez que pasan de quieto a
    # avanzar se pide auto_start_boost_speed (0,5) durante auto_start_boost_time (0,8 s) y despues la velocidad normal
    # (auto_linear_speed 0,3). safety_gate no le aplica su rampa de sonares y en modo prueba lo deja pasar sobre 0,3
    start_boost = {
        'auto_start_boost': ParameterValue(LaunchConfiguration('auto_start_boost'), value_type=bool),
        'auto_start_boost_speed': ParameterValue(LaunchConfiguration('auto_start_boost_speed'), value_type=float),
        'auto_start_boost_time': ParameterValue(LaunchConfiguration('auto_start_boost_time'), value_type=float),
        # Impulso de GIRO: al empezar cada giro en el lugar, auto_turn_boost_speed (2,0 rad/s) por auto_turn_boost_time (0,6 s)
        'auto_turn_boost': ParameterValue(LaunchConfiguration('auto_turn_boost'), value_type=bool),
        'auto_turn_boost_speed': ParameterValue(LaunchConfiguration('auto_turn_boost_speed'), value_type=float),
        'auto_turn_boost_time': ParameterValue(LaunchConfiguration('auto_turn_boost_time'), value_type=float),
    }

    geofence_args = {
        'conversion_mode': ParameterValue(LaunchConfiguration('geofence_conversion_mode'), value_type=str),
        'datum_lat': ParameterValue(LaunchConfiguration('datum_lat'), value_type=float),
        'datum_lng': ParameterValue(LaunchConfiguration('datum_lng'), value_type=float),
    }

    # Cadena: bridge -> /cmd_vel_manual, algoritmos -> /cmd_vel_<algoritmo>
    #         twist_mux -> /cmd_vel_mux -> safety_gate -> /cmd_vel (unico publicador) -> ESP32
    # Los tres modos automaticos tienen nodo real: coverage_parallel + waypoint_follower, random_walk y perimeter.
    # waypoint_follower (config map, waypoint_follower_map.yaml) se lanza aca; use_waypoint_follower:=false lo
    # apaga (p. ej. para lanzarlo aparte con waypoint_follower.launch.py). No lanzar los dos a la vez.

    # Vision real (lawnbot_vision) OPCIONAL, apagada por defecto hasta probarla. Si esta encendida, vision_stub no se
    # lanza aunque se pida (publican los mismos topics). FindPackageShare solo se resuelve si vision:=true.
    vision = LaunchConfiguration('vision')
    stub_on = PythonExpression(["'", LaunchConfiguration('use_vision_stub'), "'.lower() == 'true' and '",
                                vision, "'.lower() != 'true'"])

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('use_sonar_filter', default_value='true'),
        # Cerco: navsat (servicio fromLL, el real) o datum (plano local, pruebas sin GPS). El nodo no aplica
        # conversion_mode en caliente con `ros2 param set`: se elige aqui al lanzar. Estos argumentos pisan geofence.yaml.
        DeclareLaunchArgument('geofence_conversion_mode', default_value='navsat'),
        DeclareLaunchArgument('datum_lat', default_value='0.0'),
        DeclareLaunchArgument('datum_lng', default_value='0.0'),
        # Camara sin calibrar: vision_stub publica obstaculos vacios y grass_present=false (la cuchilla no enciende)
        DeclareLaunchArgument('use_vision_stub', default_value='false'),
        # PELIGRO: con true el stub afirma que hay pasto sin ninguna deteccion. Solo para pruebas de banco con los
        # motores de corte desconectados. Apagado por defecto; mientras este activo el log lo advierte cada 10 s.
        DeclareLaunchArgument('vision_stub_grass_present', default_value='false'),
        DeclareLaunchArgument('vision', default_value='false'),
        # Hardware de la Pi (lawnbot_hardware/hardware.launch.py): cutting_motors_node (motores de corte, necesita pigpiod) y
        # tfmini_node. Por defecto se lanza aca: NO lanzar ademas hardware.launch.py en otra ventana (dos cutting_motors
        # pelearian por el PWM). hardware:=false para simulacion o para lanzarlo aparte.
        DeclareLaunchArgument('hardware', default_value='true'),
        DeclareLaunchArgument('use_waypoint_follower', default_value='true'),
        # Crucero de los automaticos 0,3 m/s; el perimetral va aparte (perimeter_linear_speed 0,15)
        DeclareLaunchArgument('auto_linear_speed', default_value='0.3'),
        DeclareLaunchArgument('perimeter_linear_speed', default_value='0.15'),
        DeclareLaunchArgument('arc_turn', default_value='false'),
        # Impulso de arranque SIEMPRE activo en los automaticos (en el pasto no arrancaban): auto_start_boost:=false lo apaga
        DeclareLaunchArgument('auto_start_boost', default_value='true'),
        DeclareLaunchArgument('auto_start_boost_speed', default_value='0.5'),
        DeclareLaunchArgument('auto_start_boost_time', default_value='0.8'),
        # Impulso de GIRO, activo por defecto (en el pasto a 1,0 rad/s no giraba): auto_turn_boost:=false lo apaga
        DeclareLaunchArgument('auto_turn_boost', default_value='true'),
        DeclareLaunchArgument('auto_turn_boost_speed', default_value='2.0'),
        DeclareLaunchArgument('auto_turn_boost_time', default_value='0.6'),

        Node(package='lawnbot_nav', executable='mode_manager', name='mode_manager',
             output='screen', parameters=[cfg('mode_manager.yaml'), use_sim_time]),

        Node(package='lawnbot_nav', executable='sonar_filter', name='sonar_filter',
             output='screen', parameters=[cfg('sonar_filter.yaml'), use_sim_time],
             condition=IfCondition(use_filter)),

        Node(package='twist_mux', executable='twist_mux', name='twist_mux',
             output='screen', parameters=[cfg('twist_mux.yaml'), use_sim_time],
             remappings=[('cmd_vel_out', 'cmd_vel_mux')]),

        Node(package='lawnbot_nav', executable='geofence_node', name='geofence_node',
             output='screen', parameters=[cfg('geofence.yaml'), geofence_args, use_sim_time]),

        Node(package='lawnbot_nav', executable='coverage_parallel', name='coverage_parallel',
             output='screen', parameters=[cfg('coverage.yaml'), cfg('robot_geometry.yaml'), {'est_linear': auto_speed},
                                          arc_turn, use_sim_time]),

        Node(package='lawnbot_nav', executable='waypoint_follower', name='waypoint_follower',
             output='screen', parameters=[cfg('waypoint_follower_map.yaml'), cfg('robot_geometry.yaml'),
                                          {'max_linear': auto_speed}, arc_turn, start_boost, use_sim_time],
             condition=IfCondition(LaunchConfiguration('use_waypoint_follower'))),

        Node(package='lawnbot_nav', executable='random_walk', name='random_walk',
             output='screen', parameters=[cfg('random_walk.yaml'), cfg('robot_geometry.yaml'), {'linear': auto_speed},
                                          sonar_prefix, arc_turn, start_boost, use_sim_time]),

        Node(package='lawnbot_nav', executable='imu_watchdog', name='imu_watchdog',
             output='screen', parameters=[cfg('imu_watchdog.yaml'), use_sim_time]),

        Node(package='lawnbot_nav', executable='perimeter', name='perimeter',
             output='screen', parameters=[cfg('perimeter.yaml'), cfg('robot_geometry.yaml'), perimeter_speed,
                                          sonar_prefix, arc_turn, start_boost, use_sim_time]),

        Node(package='lawnbot_nav', executable='coverage_map', name='coverage_map',
             output='screen', parameters=[cfg('coverage_map.yaml'), cfg('robot_geometry.yaml'), sonar_prefix, use_sim_time]),

        Node(package='lawnbot_nav', executable='blade_controller', name='blade_controller',
             output='screen', parameters=[cfg('blade_controller.yaml'), use_sim_time]),

        Node(package='lawnbot_nav', executable='potential_field', name='potential_field',
             output='screen', parameters=[cfg('potential_field.yaml'), cfg('robot_geometry.yaml'), sonar_prefix, use_sim_time]),

        Node(package='lawnbot_nav', executable='robot_events', name='robot_events',
             output='screen', parameters=[cfg('robot_events.yaml'), use_sim_time]),

        Node(package='lawnbot_nav', executable='vision_stub', name='vision_stub', output='screen',
             parameters=[{'grass_present': ParameterValue(LaunchConfiguration('vision_stub_grass_present'),
                                                          value_type=bool)}],
             condition=IfCondition(stub_on)),

        Node(package='lawnbot_vision', executable='vision_node', name='vision_node', output='screen',
             parameters=[PathJoinSubstitution([FindPackageShare('lawnbot_vision'), 'config', 'vision.yaml']),
                         use_sim_time],
             condition=IfCondition(vision)),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([FindPackageShare('lawnbot_hardware'), 'launch', 'hardware.launch.py'])),
            condition=IfCondition(LaunchConfiguration('hardware'))),

        Node(package='lawnbot_nav', executable='safety_gate', name='safety_gate',
             output='screen', parameters=[cfg('safety_gate.yaml'), sonar_prefix, use_sim_time]),
    ])
