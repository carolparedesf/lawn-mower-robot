"""Robot completo con un solo comando:  ros2 launch lawnbot_bringup robot.launch.py

Levanta, en este orden logico (ROS los arranca en paralelo):
  agente micro-ROS (ESP32)  -> odom/unfiltered, sonar/*, bumper/*, battery/state; recibe cmd_vel, estop
  IMU y GPS (BerryIMU)      -> imu/data, gps/fix
  localizacion              -> robot_state_publisher (URDF), ekf_local, ekf_global, navsat_transform
  hardware de la Pi         -> TF-Mini y motores de corte (requiere pigpiod)
  navegacion                -> modos, twist_mux, safety_gate (unico publicador de /cmd_vel), cerco, cuchilla
  seguidor de lineas        -> waypoint_follower con las rutas de coverage_parallel (config map)
  puente de la app          -> bridge.py (apagado por defecto: hoy corre como bridge.service)
  rastros                   -> path_recorder: path/local, path/global, path/gps, path/raw en RViz + CSV en ~/mow_tests

Argumentos para apagar partes durante las pruebas, por ejemplo:
  ros2 launch lawnbot_bringup robot.launch.py hardware:=false follower:=false
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def include(pkg, name, condition=None, **args):
    path = os.path.join(get_package_share_directory(pkg), 'launch', name)
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path),
        launch_arguments={k: v for k, v in args.items()}.items(),
        condition=condition)


def generate_launch_description():
    arg = LaunchConfiguration
    return LaunchDescription([
        # El firmware tiene el dominio fijo en 42: todos los nodos del launch lo heredan
        DeclareLaunchArgument('domain_id', default_value='42'),
        DeclareLaunchArgument('esp32_port', default_value='/dev/esp32'),
        DeclareLaunchArgument('esp32_baud', default_value='921600'),
        DeclareLaunchArgument('agent', default_value='true', description='agente micro-ROS'),
        DeclareLaunchArgument('imu_gps', default_value='true', description='BerryIMU + GPS'),
        DeclareLaunchArgument('localization', default_value='true', description='URDF + EKF + navsat'),
        DeclareLaunchArgument('gps_mode', default_value='anchor', choices=['anchor', 'base', 'full'],
                              description='anchor: GPS promediado una vez al arrancar | base: punto base medido '
                                          '(gps_anchor mode:=survey) | full: GPS fusionado siempre'),
        DeclareLaunchArgument('hardware', default_value='true', description='TF-Mini + motores de corte'),
        DeclareLaunchArgument('nav', default_value='true', description='nav.launch.py'),
        DeclareLaunchArgument('follower', default_value='true', description='seguidor de lineas paralelas'),
        DeclareLaunchArgument('vision', default_value='false', description='camara + modelo'),
        DeclareLaunchArgument('use_sonar_filter', default_value='true'),
        DeclareLaunchArgument('paths', default_value='true', description='path_recorder (rastros en RViz + CSV)'),
        DeclareLaunchArgument('app', default_value='false', description='bridge.py (si no corre como servicio)'),
        DeclareLaunchArgument('bridge_path', default_value=os.path.expanduser('~/mow_v2/bridge/bridge.py')),

        SetEnvironmentVariable('ROS_DOMAIN_ID', arg('domain_id')),

        include('lawnbot_hardware', 'agent.launch.py', IfCondition(arg('agent')),
                esp32_port=arg('esp32_port'), baud=arg('esp32_baud')),
        include('berryimu_gps', 'berryimu_gps.launch.py', IfCondition(arg('imu_gps'))),
        include('lawnbot_localization', 'localization.launch.py', IfCondition(arg('localization')),
                gps_mode=arg('gps_mode')),
        include('lawnbot_hardware', 'hardware.launch.py', IfCondition(arg('hardware'))),
        include('lawnbot_nav', 'nav.launch.py', IfCondition(arg('nav')),
                vision=arg('vision'), use_sonar_filter=arg('use_sonar_filter')),
        include('lawnbot_nav', 'waypoint_follower.launch.py', IfCondition(arg('follower')),
                config='map'),

        Node(package='lawnbot_localization', executable='path_recorder', name='path_recorder', output='screen',
             condition=IfCondition(arg('paths'))),

        ExecuteProcess(cmd=['python3', arg('bridge_path')], output='screen',
                       condition=IfCondition(arg('app'))),
    ])
