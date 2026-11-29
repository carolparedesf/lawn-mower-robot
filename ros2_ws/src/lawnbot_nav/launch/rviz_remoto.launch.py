"""RViz en la laptop para ver el robot REAL por WiFi (DDS). Ver docs/setup_rviz_remoto.md.

Abre SOLO rviz2 con config/robot_real.rviz: nada de robot_state_publisher, joint_state_publisher ni display.launch
(los TF y /robot_description ya los publica la Pi). Antes de abrir revisa el entorno y avisa si:
  - ROS_DOMAIN_ID no es el del robot (42; usar el alias `verrobot`),
  - ROS_LOCALHOST_ONLY=1 (asi la laptop no ve nada de la red),
  - no esta mow_simplified compilado en la laptop (sin el, RViz no encuentra las mallas del robot).
Avisa y abre igual (para probar la config con la simulacion en otro dominio: dominio_robot:=<ese dominio>).

  verrobot
  source ~/lawn-mower-robot/ros2_ws/install/setup.bash
  ros2 launch lawnbot_nav rviz_remoto.launch.py
"""
import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ROBOT_DOMAIN = '42'

# La terminal de VS Code instalado como snap deja variables de GTK/GIO que apuntan a sus propias librerias y esquemas:
# rviz2 se cae al abrir ("Settings schema 'org.gnome.settings-daemon.plugins.xsettings' does not contain a key named
# 'antialiasing'"). Se le pasan limpias solo a rviz2.
SNAP_GTK_VARS = ('GSETTINGS_SCHEMA_DIR', 'GIO_MODULE_DIR', 'GTK_PATH', 'GTK_EXE_PREFIX', 'GTK_IM_MODULE_FILE',
                 'GIO_LAUNCHED_DESKTOP_FILE', 'GIO_LAUNCHED_DESKTOP_FILE_PID')


def clean_snap_env(env):
    """Copia del entorno sin las variables de GTK/GIO del snap de VS Code (None si no hace falta tocarlo)."""
    if env.get('SNAP_NAME') != 'code' and not any(k in env for k in ('XDG_DATA_DIRS_VSCODE_SNAP_ORIG',)):
        return None
    out = {k: v for k, v in env.items() if k not in SNAP_GTK_VARS}
    if 'XDG_DATA_DIRS_VSCODE_SNAP_ORIG' in env:
        out['XDG_DATA_DIRS'] = env['XDG_DATA_DIRS_VSCODE_SNAP_ORIG']
    return out


def environment_warnings(env, expected_domain=ROBOT_DOMAIN, have_meshes=True):
    """Lista de avisos sobre el entorno (vacia si esta todo bien). Sin ROS: se prueba en test/test_rviz_remoto.py."""
    warnings = []
    domain = env.get('ROS_DOMAIN_ID', '')
    if domain.strip() != str(expected_domain):
        shown = domain if domain else 'sin definir (= 0)'
        warnings.append(f'ROS_DOMAIN_ID es {shown}, el robot usa {expected_domain}: RViz no va a ver nada del robot. '
                        f'Cerrar y correr `verrobot` (export ROS_DOMAIN_ID={expected_domain}; export ROS_LOCALHOST_ONLY=0).')
    if env.get('ROS_LOCALHOST_ONLY', '0').strip() == '1':
        warnings.append('ROS_LOCALHOST_ONLY=1: la laptop no ve la red. `verrobot` lo pone en 0.')
    if not have_meshes:
        warnings.append('mow_simplified no esta compilado en la laptop: el modelo del robot se va a ver sin mallas. '
                        'cd ~/lawn-mower-robot/ros2_ws && colcon build --packages-select mow_simplified && '
                        'source install/setup.bash')
    return warnings


def _check_and_open(context, *args, **kwargs):
    try:
        get_package_share_directory('mow_simplified')
        have_meshes = True
    except PackageNotFoundError:
        have_meshes = False
    expected = LaunchConfiguration('dominio_robot').perform(context)
    actions = []
    warnings = environment_warnings(os.environ, expected, have_meshes)
    for text in warnings:
        actions.append(LogInfo(msg=f'[rviz_remoto] AVISO: {text}'))
    if not warnings:
        actions.append(LogInfo(msg=f'[rviz_remoto] dominio {expected}: abriendo RViz con '
                                   f'{LaunchConfiguration("rviz_config").perform(context)}'))
    env = clean_snap_env(os.environ)
    if env is not None:
        actions.append(LogInfo(msg='[rviz_remoto] terminal de VS Code (snap): rviz2 se abre sin sus variables de GTK/GIO'))
    actions.append(Node(package='rviz2', executable='rviz2', name='rviz_remoto', output='screen',
                        arguments=['-d', LaunchConfiguration('rviz_config').perform(context)], env=env))
    return actions


def generate_launch_description():
    share = get_package_share_directory('lawnbot_nav')
    return LaunchDescription([
        DeclareLaunchArgument('rviz_config', default_value=os.path.join(share, 'config', 'robot_real.rviz')),
        # Dominio que se espera (el del robot). Solo para probar la config con la simulacion en otro dominio
        DeclareLaunchArgument('dominio_robot', default_value=ROBOT_DOMAIN),
        OpaqueFunction(function=_check_and_open),
    ])
