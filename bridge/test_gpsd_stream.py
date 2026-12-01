"""Cliente del stream de gpsd (gpsd_stream.py) y su uso en el bridge: fix crudo y robot/status "gps"."""
import importlib.util
import json
import os
import sys
import unittest
from types import SimpleNamespace

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import fused_position as fp  # noqa: E402
import gpsd_stream as gs  # noqa: E402

try:
    _spec = importlib.util.spec_from_file_location('bridge_node_gs', os.path.join(HERE, 'bridge.py'))
    _module = importlib.util.module_from_spec(_spec)
    _spec.loader.exec_module(_module)
    RobotBridge = _module.RobotBridge
    HAVE_ROS = True
except Exception:  # sin rclpy/paho
    HAVE_ROS = False

LAT, LNG = -25.3311779, -57.5759


def tpv(mode=3, **kw):
    report = {'class': 'TPV', 'mode': mode, 'lat': LAT, 'lon': LNG, 'track': 45.0, 'eph': 22.018,
              'epx': 19.744, 'epy': 20.231}
    report.update(kw)
    return json.dumps(report).encode()


def sky(**kw):
    report = {'class': 'SKY', 'hdop': 1.84, 'uSat': 5, 'nSat': 14,
              'satellites': [{'PRN': i, 'used': i < 5} for i in range(14)]}
    report.update(kw)
    return json.dumps(report).encode()


class Lectura(unittest.TestCase):
    def test_tpv_y_sky_como_los_manda_gpsd_en_la_pi(self):
        st = gs.GpsdState()
        self.assertEqual(st.on_line(tpv(), 1.0), 'TPV')
        self.assertEqual(st.on_line(sky(), 1.0), 'SKY')
        self.assertEqual(st.summary(1.5, 'gps_raw'),
                         {'mode': 3, 'sats': 5, 'hdop': 1.84, 'eph': 22.0, 'quality': 'fair'})
        self.assertEqual(st.fix(1.5), (LAT, LNG, 45.0))

    def test_sats_usados_sin_usat_cuenta_la_lista(self):
        st = gs.GpsdState()
        st.on_line(sky(uSat=None), 0.0)
        self.assertEqual(st.sats_used(0.0), 5)

    def test_sky_parcial_no_pisa_el_completo(self):
        st = gs.GpsdState()
        st.on_line(sky(), 0.0)
        st.on_line(json.dumps({'class': 'SKY', 'device': '/dev/ttyUSB1'}).encode(), 0.5)
        self.assertEqual((st.sats_used(0.6), st.hdop(0.6)), (5, 1.84))

    def test_eph_desde_epx_epy_si_falta(self):
        st = gs.GpsdState()
        st.on_line(tpv(eph=None), 0.0)
        self.assertAlmostEqual(st.eph(0.0), 28.27, places=2)

    def test_sin_fix_no_hay_fix_crudo(self):
        st = gs.GpsdState()
        st.on_line(tpv(mode=1, lat=None, lon=None), 0.0)
        self.assertIsNone(st.fix(0.0))
        self.assertEqual(st.summary(0.0, 'none')['quality'], 'bad')

    def test_reportes_viejos_no_se_informan(self):
        st = gs.GpsdState(stale_s=3.0)
        st.on_line(tpv(), 0.0)
        st.on_line(sky(), 0.0)
        self.assertEqual(st.summary(3.5, 'none'), {'quality': 'bad'})
        self.assertIsNone(st.fix(3.5))

    def test_lineas_que_no_son_json(self):
        st = gs.GpsdState()
        self.assertIsNone(st.on_line(b'no es json', 0.0))
        self.assertIsNone(st.on_line(b'[1, 2]', 0.0))
        self.assertIsNone(st.tpv)

    def test_split_lines(self):
        lines, rest = gs.split_lines(b'{"a":1}\n{"b"', b':2}\n{"c"')
        self.assertEqual((lines, rest), ([b'{"a":1}', b'{"b":2}'], b'{"c"'))


class Calidad(unittest.TestCase):
    def test_verde_amarillo_rojo(self):
        q = gs.gps_quality
        self.assertEqual(q('fused', 3, 4.0, 1.2), 'good')
        self.assertEqual(q('fused', 3, 8.0, 2.5), 'good')                    # en el limite de gps_node
        self.assertEqual(q('fused', 3, 8.1, 1.2), 'fair')
        self.assertEqual(q('fused', 3, 4.0, 2.6), 'fair')
        self.assertEqual(q('fused', 2, 4.0, 1.2), 'fair')                    # 2D
        self.assertEqual(q('gps_raw', 3, 4.0, 1.2), 'fair')                  # sin fusion
        self.assertEqual(q('fused', 3, None, 1.2), 'fair')                   # sin dato de error
        self.assertEqual(q('none', 3, 4.0, 1.2), 'bad')
        self.assertEqual(q('gps_raw', 1, None, None), 'bad')
        self.assertEqual(q('gps_raw', None, None, None), 'bad')


@unittest.skipUnless(HAVE_ROS, 'rclpy/paho no disponibles')
class EnElBridge(unittest.TestCase):
    def make(self):
        class Fake:
            on_gpsd_line = RobotBridge.on_gpsd_line
            publish_status = RobotBridge.publish_status

        f = Fake()
        f.gps = gs.GpsdState()
        f.position = fp.PositionSelector()
        f.diag = fp.Diagnosis(0.0)
        sent = []
        f.mqtt = SimpleNamespace(publish=lambda topic, payload, **kw: sent.append((topic, json.loads(payload))))
        f.sent = sent
        # estado minimo que lee publish_status
        f.active_mode, f.active_mode_time, f.battery_pct, f.battery_time = None, 0.0, None, 0.0
        f.alert, f.event, f.event_time, f.sim_datum = 'none', None, 0.0, None
        f.estop_latch = SimpleNamespace(active=False)
        f.global_mode, f.test_area = 'gps', None
        f.auto_cut = True
        f.pf_status, f.pf_status_time = None, 0.0
        f.relay = SimpleNamespace(outputs=lambda ok: (False, False, False))
        f.actuator_mode_ok = lambda: False
        f.motor_running = lambda name: False
        f.blade_status, f.blade_status_time = None, 0.0
        return f

    def test_tpv_con_fix_alimenta_el_gps_crudo(self):
        f = self.make()
        now = _module.time.monotonic()
        f.on_gpsd_line(tpv(), now)
        self.assertEqual(f.position.source(now), fp.SOURCE_GPS_RAW)
        self.assertEqual(f.position.payload(now)[1], {'lat': LAT, 'lng': LNG, 'hdg': 45.0})
        self.assertEqual(f.diag.raw[0], fp.RAW_OK)

    def test_tpv_sin_fix_lo_dice_el_diagnostico(self):
        f = self.make()
        f.on_gpsd_line(tpv(mode=1, lat=None, lon=None), 1.0)
        self.assertEqual(f.diag.raw, (fp.RAW_NO_FIX, 'gpsd sin fix (mode 1)'))
        self.assertIsNone(f.position.raw)

    def test_robot_status_lleva_gps_y_position_source(self):
        f = self.make()
        now = _module.time.monotonic()
        f.on_gpsd_line(tpv(), now)
        f.on_gpsd_line(sky(), now)
        f.publish_status()
        topic, status = f.sent[-1]
        self.assertEqual(topic, 'robot/status')
        self.assertEqual(status['position_source'], 'gps_raw')
        self.assertEqual(status['gps'], {'mode': 3, 'sats': 5, 'hdop': 1.84, 'eph': 22.0, 'quality': 'fair'})


@unittest.skipUnless(HAVE_ROS, 'rclpy/paho no disponibles')
class HiloContraGpsdFalso(unittest.TestCase):
    """gps_loop real contra un servidor TCP que hace de gpsd (puerto efimero)."""

    def test_watch_stream_partido_y_reconexion(self):
        import socket
        import threading
        import time

        server = socket.socket()
        server.bind(('127.0.0.1', 0))
        server.listen(2)
        port = server.getsockname()[1]
        received, connections = [], []

        def serve():
            for _ in range(2):                       # dos conexiones: la segunda es la reconexion
                conn, _ = server.accept()
                connections.append(conn)
                received.append(conn.recv(200))
                data = tpv() + b'\n' + sky() + b'\n'
                conn.sendall(data[:30])              # una linea partida en dos envios
                time.sleep(0.05)
                conn.sendall(data[30:])
                time.sleep(0.2)
                conn.close()                         # gpsd se cae: el bridge reintenta

        threading.Thread(target=serve, daemon=True).start()

        class Log:
            def info(self, *a, **k):
                pass
            warn = info

        class Fake:
            gps_loop = RobotBridge.gps_loop
            on_gpsd_line = RobotBridge.on_gpsd_line
            get_logger = lambda s: Log()

        f = Fake()
        f.gps, f.position, f.diag = gs.GpsdState(), fp.PositionSelector(), fp.Diagnosis(0.0)
        old = (gs.GPSD_PORT, fp.GPSD_RETRY_S)
        gs.GPSD_PORT, fp.GPSD_RETRY_S = port, 0.1
        try:
            threading.Thread(target=f.gps_loop, daemon=True).start()
            deadline = time.monotonic() + 5.0
            while len(received) < 2 and time.monotonic() < deadline:
                time.sleep(0.05)
            time.sleep(0.1)
        finally:
            gs.GPSD_PORT, fp.GPSD_RETRY_S = old
            server.close()
        self.assertEqual(len(received), 2, 'reconecto despues de que gpsd cerro la conexion')
        self.assertTrue(received[0].startswith(b'?WATCH={"enable":true,"json":true}'))
        now = time.monotonic()
        self.assertEqual(f.gps.sats_used(now), 5)
        self.assertEqual(f.position.payload(now)[1], {'lat': LAT, 'lng': LNG, 'hdg': 45.0})


if __name__ == '__main__':
    unittest.main()
