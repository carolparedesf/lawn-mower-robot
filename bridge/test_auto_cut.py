"""Corte en automatico en el bridge: robot/cmd/auto_cut -> /blade/auto_cut (4 Hz) y robot/status.auto_cut."""
import importlib.util
import json
import os
import sys
import time
import unittest
from types import SimpleNamespace

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from actuator_relay import ActuatorRelay, parse_auto_cut   # noqa: E402

try:
    _spec = importlib.util.spec_from_file_location('bridge_node_ac', os.path.join(HERE, 'bridge.py'))
    _module = importlib.util.module_from_spec(_spec)
    _spec.loader.exec_module(_module)
    RobotBridge = _module.RobotBridge
    from estop_latch import EstopLatch
    import fused_position
    import gpsd_stream
    HAVE_ROS = True
except (ImportError, SystemExit):
    HAVE_ROS = False


class ParseTests(unittest.TestCase):
    def test_parse(self):
        self.assertIs(parse_auto_cut({'enabled': True}), True)
        self.assertIs(parse_auto_cut({'enabled': False}), False)
        for bad in ({}, {'enabled': 'true'}, {'enabled': 1}, None, [True]):
            self.assertIsNone(parse_auto_cut(bad), bad)


class _Log:
    def info(self, *_):
        pass


@unittest.skipUnless(HAVE_ROS, 'rclpy/paho no disponibles')
class BridgeTests(unittest.TestCase):
    def make(self):
        pubs, published = {'cutter': [], 'trimmer': [], 'force': [], 'auto': []}, []

        class Fake:
            on_message = RobotBridge.on_message
            publish_enables = RobotBridge.publish_enables
            publish_status = RobotBridge.publish_status
            effective_mode = RobotBridge.effective_mode
            actuator_mode_ok = RobotBridge.actuator_mode_ok
            motor_running = RobotBridge.motor_running
            get_logger = lambda s: _Log()

        f = Fake()
        f.cutter_enable_pub = SimpleNamespace(publish=lambda m: pubs['cutter'].append(m.data))
        f.trimmer_enable_pub = SimpleNamespace(publish=lambda m: pubs['trimmer'].append(m.data))
        f.force_cut_pub = SimpleNamespace(publish=lambda m: pubs['force'].append(m.data))
        f.auto_cut_pub = SimpleNamespace(publish=lambda m: pubs['auto'].append(m.data))
        f.requested_mode, f.active_mode, f.active_mode_time = 'auto_random', 'auto_random', time.monotonic()
        f.estop_latch, f.event, f.event_time, f.alert = EstopLatch(), None, 0.0, 'none'
        f.battery_pct, f.battery_time, f.blade_status, f.blade_status_time = None, 0.0, None, 0.0
        f.relay, f.motor_cmd, f.sim_datum = ActuatorRelay(), {}, None
        f.position, f.gps = fused_position.PositionSelector(), gpsd_stream.GpsdState()
        f.global_mode, f.test_area, f.auto_cut = 'gps', None, True
        f.pf_status, f.pf_status_time = None, 0.0
        f.mqtt = SimpleNamespace(publish=lambda topic, payload, **kw: published.append((topic, json.loads(payload))))
        return f, pubs, published

    def msg(self, payload):
        return SimpleNamespace(topic='robot/cmd/auto_cut', payload=json.dumps(payload).encode())

    def test_prendido_por_defecto_y_se_republica(self):
        f, pubs, published = self.make()
        f.publish_enables()
        f.publish_status()
        self.assertEqual(pubs['auto'], [True])
        self.assertIs(published[-1][1]['auto_cut'], True)
        self.assertEqual(pubs['cutter'], [False])                           # el pedido MANUAL no cambia

    def test_apagarlo_desde_la_app(self):
        f, pubs, published = self.make()
        f.on_message(None, None, self.msg({'enabled': False}))
        self.assertIs(f.auto_cut, False)
        self.assertEqual(pubs['auto'][-1], False)
        self.assertIs(published[-1][1]['auto_cut'], False)
        f.on_message(None, None, self.msg({'enabled': 'no'}))                # invalido: no cambia
        self.assertIs(f.auto_cut, False)


if __name__ == '__main__':
    unittest.main()


@unittest.skipUnless(HAVE_ROS, 'rclpy/paho no disponibles')
class PotentialFieldBridgeTests(unittest.TestCase):
    """robot/cmd/potential_field -> /potential_field/enable y robot/status.potential_field."""

    def make(self):
        f, pubs, published = BridgeTests.make(self)
        pubs['pf'] = []
        f.pf_enable_pub = SimpleNamespace(publish=lambda m: pubs['pf'].append(m.data))
        f.on_pf_status = RobotBridge.on_pf_status.__get__(f)
        return f, pubs, published

    def msg(self, payload):
        return SimpleNamespace(topic='robot/cmd/potential_field', payload=json.dumps(payload).encode())

    def test_activar_y_desactivar(self):
        f, pubs, _ = self.make()
        f.on_message(None, None, self.msg({'enabled': True}))
        f.on_message(None, None, self.msg({'enabled': False}))
        f.on_message(None, None, self.msg({'enabled': 'si'}))                # invalido: nada
        self.assertEqual(pubs['pf'], [True, False])

    def test_estado_en_robot_status(self):
        f, _, published = self.make()
        f.publish_status()
        self.assertNotIn('potential_field', published[-1][1])                # sin dato del nodo: se omite
        f.on_pf_status(SimpleNamespace(data='avoiding'))
        self.assertEqual(published[-1][1]['potential_field'], 'avoiding')
        f.pf_status_time -= 5.0                                               # viejo
        f.publish_status()
        self.assertNotIn('potential_field', published[-1][1])
