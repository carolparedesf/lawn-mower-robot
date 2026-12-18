"""Agente micro-ROS para el ESP32, con reinicio automatico si se cae.

Requiere el paquete micro_ros_agent compilado en el workspace de la Pi.
El firmware usa ROS_DOMAIN_ID=42: exportarlo antes de lanzar (export ROS_DOMAIN_ID=42).
Puerto fijo por regla udev (docs/setup_usb.md): /dev/esp32.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('esp32_port', default_value='/dev/esp32'),
        DeclareLaunchArgument('baud', default_value='921600'),   # igual que Serial.begin() del firmware
        Node(
            package='micro_ros_agent',
            executable='micro_ros_agent',
            name='micro_ros_agent',
            output='screen',
            arguments=['serial', '--dev', LaunchConfiguration('esp32_port'),
                       '-b', LaunchConfiguration('baud'), '-v4'],
            respawn=True,
            respawn_delay=2.0,
        ),
    ])
