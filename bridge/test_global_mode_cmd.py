"""Modo global (GPS / Prueba) en el bridge: robot/cmd/global_mode y robot/status.global_mode / test_area."""
import json
import os
import sys
import time
import unittest
from types import SimpleNamespace

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import global_mode_cmd as g   # noqa: E402

try:
    import importlib.util
    _spec = importlib.util.spec_from_file_location('bridge_node_gm', os.path.join(HERE, 'bridge.py'))
    _module = importlib.util.module_from_spec(_spec)
    _spec.loader.exec_module(_module)
    RobotBridge = _module.RobotBridge
    from actuator_relay import ActuatorRelay
    from estop_latch import EstopLatch
    import fused_position
    import gpsd_stream
    HAVE_ROS = True
except (ImportError, SystemExit):
    HAVE_ROS = False


class ParseTests(unittest.TestCase):
    def test_validos(self):
        self.assertEqual(g.parse_command({'mode': 'gps'}), 'gps')
        self.assertEqual(g.parse_command({'mode': ' TEST '}), 'test')

    def test_invalidos(self):
        for p in ({}, {'mode': 'prueba2'}, {'mode': 3}, [], 'test', None, {'mode': None}):
            self.assertIsNone(g.parse_command(p), p)


class StatusTests(unittest.TestCase):
    RECT = [(-0.5, -2.0), (3.5, -2.0), (3.5, 2.0), (-0.5, 2.0)]

    def test_tamano_del_rectangulo(self):
        self.assertEqual(g.area_size(self.RECT), (4.0, 4.0))
        self.assertEqual(g.area_size([(0, 0), (5, 0), (5, 3), (0, 3)]), (3.0, 5.0))      # ancho 3, largo 5
        self.assertIsNone(g.area_size([]))

    def test_campos(self):
        self.assertEqual(g.status_fields('gps', (4.0, 4.0)), {'global_mode': 'gps'})
        self.assertEqual(g.status_fields('test', (4.0, 4.0)),
                         {'global_mode': 'test', 'test_area': {'width': 4.0, 'length': 4.0}})
        self.assertEqual(g.status_fields('test', None), {'global_mode': 'test'})       # rectangulo todavia sin armar
        self.assertEqual(g.status_fields(None, None), {'global_mode': 'gps'})


class _Log:
    def info(self, *_):
        pass


@unittest.skipUnless(HAVE_ROS, 'rclpy/paho no disponibles')
class BridgeFlowTests(unittest.TestCase):
    def make(self):
        calls, published = [], []

        class Fake:
            on_message = RobotBridge.on_message
            request_global_mode = RobotBridge.request_global_mode
            on_global_mode = RobotBridge.on_global_mode
            on_test_area = RobotBridge.on_test_area
            publish_status = RobotBridge.publish_status
            effective_mode = RobotBridge.effective_mode
            actuator_mode_ok = RobotBridge.actuator_mode_ok
            motor_running = RobotBridge.motor_running
            send_stop = lambda s: calls.append('send_stop')
            publish_mode = lambda s: calls.append(('publish_mode', s.requested_mode))
            get_logger = lambda s: _Log()

        f = Fake()
        f.requested_mode = 'auto_random'
        f.global_mode_pub = SimpleNamespace(publish=lambda m: calls.append(('global_request', m.data)))
        f.estop_latch = EstopLatch()
        f.event, f.event_time, f.alert = None, 0.0, 'none'
        f.active_mode, f.active_mode_time = 'auto_random', time.monotonic()
        f.battery_pct, f.battery_time = None, 0.0
        f.blade_status, f.blade_status_time = None, 0.0
        f.relay, f.motor_cmd, f.sim_datum = ActuatorRelay(), {}, None
        f.position, f.gps = fused_position.PositionSelector(), gpsd_stream.GpsdState()
        f.global_mode, f.test_area = 'gps', None
        f.auto_cut = True
        f.pf_status, f.pf_status_time = None, 0.0
        f.mqtt = SimpleNamespace(publish=lambda topic, payload, **kw: published.append((topic, json.loads(payload))))
        return f, calls, published

    def msg(self, payload):
        return SimpleNamespace(topic='robot/cmd/global_mode', payload=json.dumps(payload).encode())

    def test_pedido_de_prueba_pasa_a_stop_y_despues_pide_el_modo(self):
        f, calls, _ = self.make()
        f.on_message(None, None, self.msg({'mode': 'test'}))
        self.assertEqual(calls, ['send_stop', ('publish_mode', 'stop'), ('global_request', 'test')])
        self.assertEqual(f.requested_mode, 'stop')

    def test_pedido_invalido_no_hace_nada(self):
        f, calls, _ = self.make()
        f.on_message(None, None, self.msg({'mode': 'xx'}))
        self.assertEqual(calls, [])
        self.assertEqual(f.requested_mode, 'auto_random')

    def test_status_informa_el_modo_del_robot_y_el_area(self):
        f, _, published = self.make()
        f.publish_status()
        self.assertEqual(published[-1][1]['global_mode'], 'gps')
        self.assertNotIn('test_area', published[-1][1])
        f.on_global_mode(SimpleNamespace(data='test'))
        pts = [SimpleNamespace(x=x, y=y) for x, y in StatusTests.RECT]
        f.on_test_area(SimpleNamespace(polygon=SimpleNamespace(points=pts)))
        st = published[-1][1]
        self.assertEqual((st['global_mode'], st['test_area']), ('test', {'width': 4.0, 'length': 4.0}))


if __name__ == '__main__':
    unittest.main()
