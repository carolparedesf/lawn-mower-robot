"""El nombre fijo /dev/camera: si no existe se dice claro y no se prueba otro /dev/videoN (sin ROS)."""
import os
import sys
import unittest

import yaml

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG = os.path.join(os.path.dirname(HERE), 'config', 'vision.yaml')


class CameraDeviceTests(unittest.TestCase):
    def test_vision_yaml_usa_el_nombre_fijo(self):
        cfg = yaml.safe_load(open(CONFIG))['vision_node']['ros__parameters']
        self.assertEqual(cfg['source'], '/dev/camera')

    def test_ruta_inexistente_falla_con_mensaje_claro(self):
        try:
            import cv2  # noqa: F401
        except ImportError:
            self.skipTest('requiere OpenCV')
        from lawnbot_vision.detector import Camera, CameraUnavailable
        missing = '/dev/camera-que-no-existe'
        with self.assertRaises(CameraUnavailable) as ctx:
            Camera(missing)
        msg = str(ctx.exception)
        self.assertIn(missing, msg)
        self.assertIn('udev', msg)

    def test_un_enlace_dev_se_considera_dispositivo(self):
        from lawnbot_vision.detector import source_kind
        self.assertEqual(source_kind('/dev/camera'), 'device')
        self.assertEqual(source_kind('0'), 'index')


if __name__ == '__main__':
    unittest.main()
