"""RViz remoto: launch/rviz_remoto.launch.py (avisos del entorno) y config/robot_real.rviz (displays y QoS)."""
import importlib.util
import os
import unittest

import yaml

PKG = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
RVIZ = os.path.join(PKG, 'config', 'robot_real.rviz')
LAUNCH = os.path.join(PKG, 'launch', 'rviz_remoto.launch.py')

try:
    _spec = importlib.util.spec_from_file_location('rviz_remoto_launch', LAUNCH)
    launch_mod = importlib.util.module_from_spec(_spec)
    _spec.loader.exec_module(launch_mod)
    HAVE_LAUNCH = True
except ImportError:            # sin ROS (launch / launch_ros)
    HAVE_LAUNCH = False


def displays():
    cfg = yaml.safe_load(open(RVIZ))
    return cfg, {d['Topic']['Value'] if 'Topic' in d else d.get('Description Topic', {}).get('Value'): d
                 for d in cfg['Visualization Manager']['Displays'] if 'Topic' in d or 'Description Topic' in d}


class Config(unittest.TestCase):
    def test_topics_pedidos(self):
        _, by_topic = displays()
        expected = {
            '/robot_description': 'rviz_default_plugins/RobotModel',
            '/odometry/local': 'rviz_default_plugins/Odometry',
            '/odometry/global': 'rviz_default_plugins/Odometry',
            '/odometry/gps': 'rviz_default_plugins/Odometry',
            '/geofence/polygon': 'rviz_default_plugins/Polygon',
            '/geofence/margin': 'rviz_default_plugins/Polygon',
            '/geofence/test_area': 'rviz_default_plugins/Polygon',
            '/potential_field/force': 'rviz_default_plugins/Marker',
            '/follower/path': 'rviz_default_plugins/Path',
            '/coverage/markers': 'rviz_default_plugins/MarkerArray',
            '/vision/obstacles': 'rviz_default_plugins/PoseArray',
            '/sonar_filtered/left': 'rviz_default_plugins/Range',
            '/sonar_filtered/center': 'rviz_default_plugins/Range',
            '/sonar_filtered/right': 'rviz_default_plugins/Range',
        }
        for topic, cls in expected.items():
            self.assertIn(topic, by_topic)
            self.assertEqual(by_topic[topic]['Class'], cls, topic)
        cfg, _ = displays()
        classes = [d['Class'] for d in cfg['Visualization Manager']['Displays']]
        self.assertIn('rviz_default_plugins/TF', classes)
        self.assertEqual(by_topic['/robot_description']['Description Source'], 'Topic')

    def test_odometrias_de_distinto_color(self):
        _, t = displays()
        colors = {t[k]['Shape'].get('Color') for k in ('/odometry/local', '/odometry/global')}
        self.assertEqual(len(colors), 2)

    def test_qos_latched_y_rapidos(self):
        _, t = displays()
        for topic in ('/robot_description', '/geofence/polygon', '/geofence/margin', '/geofence/test_area', '/follower/path', '/coverage/markers'):
            qos = t[topic].get('Topic') or t[topic]['Description Topic']
            self.assertEqual(qos['Durability Policy'], 'Transient Local', topic)    # latched en la Pi
            self.assertEqual(qos['Reliability Policy'], 'Reliable', topic)
        for topic in ('/odometry/local', '/odometry/global', '/odometry/gps', '/sonar_filtered/center'):
            self.assertEqual(t[topic]['Topic']['Reliability Policy'], 'Best Effort', topic)

    def test_sin_camara_y_vista_cenital_en_map(self):
        cfg, _ = displays()
        text = open(RVIZ).read().lower()
        for forbidden in ('rviz_default_plugins/image', 'rviz_default_plugins/camera', 'image_raw', '/camera'):
            self.assertNotIn(forbidden, text)
        vm = cfg['Visualization Manager']
        self.assertEqual(vm['Global Options']['Fixed Frame'], 'map')
        self.assertEqual(vm['Views']['Current']['Class'], 'rviz_default_plugins/TopDownOrtho')

    def test_el_launch_abre_solo_rviz(self):
        text = open(LAUNCH).read()
        self.assertIn("executable='rviz2'", text)
        self.assertEqual(text.count('Node(package'), 1)
        for other in ('robot_state_publisher', 'joint_state_publisher', 'display.launch'):
            self.assertNotIn(f"executable='{other}'", text)
            self.assertNotIn(f"IncludeLaunchDescription", text)


@unittest.skipUnless(HAVE_LAUNCH, 'sin launch/launch_ros')
class Avisos(unittest.TestCase):
    def test_dominio_42_sin_avisos(self):
        self.assertEqual(launch_mod.environment_warnings({'ROS_DOMAIN_ID': '42', 'ROS_LOCALHOST_ONLY': '0'}), [])

    def test_otro_dominio_avisa(self):
        w = launch_mod.environment_warnings({'ROS_DOMAIN_ID': '77'})
        self.assertEqual(len(w), 1)
        self.assertIn('ROS_DOMAIN_ID es 77', w[0])
        self.assertIn('verrobot', w[0])

    def test_sin_dominio_avisa(self):
        self.assertIn('sin definir', launch_mod.environment_warnings({})[0])

    def test_localhost_only_y_mallas(self):
        w = launch_mod.environment_warnings({'ROS_DOMAIN_ID': '42', 'ROS_LOCALHOST_ONLY': '1'}, have_meshes=False)
        self.assertEqual(len(w), 2)
        self.assertIn('ROS_LOCALHOST_ONLY=1', w[0])
        self.assertIn('mow_simplified', w[1])

    def test_entorno_del_snap_de_vscode(self):
        env = {'SNAP_NAME': 'code', 'GSETTINGS_SCHEMA_DIR': '/snap/x', 'GTK_PATH': '/snap/y', 'ROS_DOMAIN_ID': '42',
               'XDG_DATA_DIRS': '/snap/code/281/usr/share:/usr/share', 'XDG_DATA_DIRS_VSCODE_SNAP_ORIG': '/usr/share'}
        out = launch_mod.clean_snap_env(env)
        self.assertNotIn('GSETTINGS_SCHEMA_DIR', out)
        self.assertNotIn('GTK_PATH', out)
        self.assertEqual((out['XDG_DATA_DIRS'], out['ROS_DOMAIN_ID']), ('/usr/share', '42'))
        self.assertIsNone(launch_mod.clean_snap_env({'ROS_DOMAIN_ID': '42', 'XDG_DATA_DIRS': '/usr/share'}))

    def test_dominio_esperado_configurable(self):
        self.assertEqual(launch_mod.environment_warnings({'ROS_DOMAIN_ID': '77'}, expected_domain='77'), [])


if __name__ == '__main__':
    unittest.main()
