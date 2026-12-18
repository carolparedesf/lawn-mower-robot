"""Prueba minima en el piso: ESP32 + IMU + localizacion + cadena de seguridad, sin modos automaticos.

  ros2 launch lawnbot_bringup test.launch.py
  # en otra terminal (con ROS_DOMAIN_ID=42):
  ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/cmd_vel_manual

teleop -> /cmd_vel_manual -> twist_mux -> /cmd_vel_mux -> safety_gate -> /cmd_vel -> ESP32.
Sirve para revisar odometria, TF en RViz, sonares y bumpers antes de lanzar robot.launch.py.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def include(pkg, name, **args):
    path = os.path.join(get_package_share_directory(pkg), 'launch', name)
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path), launch_arguments=args.items())


def generate_launch_description():
    nav_cfg = lambda name: os.path.join(  # noqa: E731
        get_package_share_directory('lawnbot_nav'), 'config', name)
    arg = LaunchConfiguration
    return LaunchDescription([
        DeclareLaunchArgument('domain_id', default_value='42'),
        DeclareLaunchArgument('esp32_port', default_value='/dev/esp32'),
        SetEnvironmentVariable('ROS_DOMAIN_ID', arg('domain_id')),

        include('lawnbot_hardware', 'agent.launch.py', esp32_port=arg('esp32_port')),
        include('berryimu_gps', 'berryimu_gps.launch.py'),
        include('lawnbot_localization', 'localization.launch.py'),

        Node(package='twist_mux', executable='twist_mux', name='twist_mux', output='screen',
             parameters=[nav_cfg('twist_mux.yaml')], remappings=[('cmd_vel_out', 'cmd_vel_mux')]),
        # Sin sonar_filter: lee sonar/* directo
        Node(package='lawnbot_nav', executable='safety_gate', name='safety_gate', output='screen',
             parameters=[nav_cfg('safety_gate.yaml'), {'sonar_topic_prefix': 'sonar'}]),
        # Rastros en RViz (path/local, path/raw, ...) + CSV en ~/mow_tests
        Node(package='lawnbot_localization', executable='path_recorder', name='path_recorder', output='screen'),
    ])
