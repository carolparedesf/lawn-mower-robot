import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    loc_share = get_package_share_directory('lawnbot_localization')
    urdf_path = os.path.join(
        get_package_share_directory('mow_simplified'), 'urdf', 'mow_simplified.urdf')
    with open(urdf_path, 'r') as f:
        robot_description = f.read()

    use_sim_time = LaunchConfiguration('use_sim_time')
    gps_mode = LaunchConfiguration('gps_mode')
    anchor = PythonExpression(["'", gps_mode, "' in ('anchor', 'base')"])   # mapa fijo, datum de gps_anchor
    ekf_global_cfg = PythonExpression([
        "'", os.path.join(loc_share, 'config', 'ekf_global_anchor.yaml'), "' if '", gps_mode,
        "' in ('anchor', 'base') else '", os.path.join(loc_share, 'config', 'ekf_global.yaml'), "'"])
    cfg = lambda name: os.path.join(loc_share, 'config', name)  # noqa: E731

    # TF: unica fuente por transformada
    #   map  -> odom           : ekf_global
    #   odom -> base_footprint : ekf_local
    #   base_footprint -> ...  : robot_state_publisher (URDF, fijos)
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        # anchor: el GPS se promedia con el robot quieto al arrancar (gps_anchor), fija el origen del mapa una
        #         vez y despues se navega solo con ruedas + IMU (el mapa no salta).
        # base:   el robot arranca en el punto base medido una vez (gps_anchor mode:=survey), sin esperar al GPS.
        # full:   el EKF global fusiona cada fix (comportamiento anterior, para comparar).
        DeclareLaunchArgument('gps_mode', default_value='anchor', choices=['anchor', 'base', 'full']),

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description,
                         'use_sim_time': use_sim_time}],
        ),

        # Las ruedas son joints continuos: sin /joint_states robot_state_publisher no publica su TF
        # (RViz: "No transform from [BL_wheel_Link]"). Se integran desde la odometria del ESP32.
        Node(
            package='mow_simplified',
            executable='joint_state_from_odom.py',
            name='joint_state_from_odom',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
        ),

        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_local',
            output='screen',
            parameters=[cfg('ekf_local.yaml'), {'use_sim_time': use_sim_time}],
            remappings=[('odometry/filtered', 'odometry/local')],
        ),

        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_global',
            output='screen',
            parameters=[ekf_global_cfg, {'use_sim_time': use_sim_time}],
            remappings=[('odometry/filtered', 'odometry/global')],
        ),

        Node(
            package='robot_localization',
            executable='navsat_transform_node',
            name='navsat_transform',
            output='screen',
            parameters=[cfg('navsat.yaml'), {
                'use_sim_time': use_sim_time,
                # anchor: navsat espera el datum de gps_anchor en vez de tomar el primer fix
                'wait_for_datum': ParameterValue(anchor, value_type=bool)}],
            remappings=[
                ('imu', '/imu/data'),
                ('gps/fix', '/gps/fix'),
                ('odometry/filtered', '/odometry/global'),
                ('odometry/gps', '/odometry/gps'),
                ('gps/filtered', '/gps/filtered'),
            ],
        ),

        Node(
            package='berryimu_gps',
            executable='gps_anchor',
            name='gps_anchor',
            output='screen',
            condition=IfCondition(anchor),
            parameters=[{'use_sim_time': use_sim_time, 'datum_service': '/datum', 'mode': gps_mode}],
        ),
    ])
