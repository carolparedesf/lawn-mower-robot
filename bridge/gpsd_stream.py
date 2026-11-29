"""Cliente del stream JSON de gpsd (?WATCH) para el bridge, sin ROS.

Reemplaza a gpsd-py3: de los reportes TPV y SKY salen el fix crudo de respaldo para robot/position (ver
fused_position.py) y el estado del GPS para robot/status:

  "gps": {"mode": 3, "sats": 5, "hdop": 1.84, "eph": 22.0, "quality": "fair"}

- mode: 0/1 sin fix, 2 = 2D, 3 = 3D (TPV)
- sats: satelites USADOS en el fix (SKY uSat, o los "used" de la lista)
- hdop: del SKY
- eph: error horizontal al 95 % [m] del TPV (si falta: hypot(epx, epy))
- quality: "good" (verde), "fair" (ambar) o "bad" (rojo), ver gps_quality()

La conexion (socket) la hace bridge.py en su hilo; aca solo se interpretan las lineas, para poder probarlo.
"""
import json
import math

GPSD_HOST = '127.0.0.1'
GPSD_PORT = 2947
WATCH_COMMAND = b'?WATCH={"enable":true,"json":true}\n'
SOCKET_TIMEOUT_S = 5.0
REPORT_STALE_S = 3.0        # TPV o SKY mas viejo que esto no se informa

# Calidad: los mismos limites con los que gps_node deja pasar un fix a navsat_transform (berryimu_gps/config/gps.yaml)
GOOD_MAX_EPH_M = 8.0
GOOD_MAX_HDOP = 2.5
QUALITY_GOOD = 'good'
QUALITY_FAIR = 'fair'
QUALITY_BAD = 'bad'


def _num(value):
    try:
        v = float(value)
    except (TypeError, ValueError):
        return None
    return v if math.isfinite(v) else None


class GpsdState:
    """Ultimo TPV y SKY de gpsd, con el instante (monotonic) en que llegaron."""

    def __init__(self, stale_s=REPORT_STALE_S):
        self.stale_s = stale_s
        self.tpv = None
        self.tpv_t = None
        self.sky = None
        self.sky_t = None

    def on_line(self, line, now):
        """Una linea del stream. Devuelve la clase del reporte ('TPV', 'SKY', ...) o None si no es JSON valido."""
        try:
            report = json.loads(line)
        except (ValueError, TypeError):
            return None
        if not isinstance(report, dict):
            return None
        cls = report.get('class')
        if cls == 'TPV':
            self.tpv, self.tpv_t = report, now
        elif cls == 'SKY':
            # gpsd manda SKY parciales (sin satelites ni DOP) entre los completos: no pisan los datos buenos
            if 'satellites' in report or 'uSat' in report or 'hdop' in report:
                self.sky, self.sky_t = report, now
        return cls

    def _fresh_tpv(self, now):
        if self.tpv is None or now - self.tpv_t > self.stale_s:
            return None
        return self.tpv

    def mode(self, now):
        tpv = self._fresh_tpv(now)
        if tpv is None:
            return None
        try:
            return int(tpv.get('mode', 0))
        except (TypeError, ValueError):
            return 0

    def fix(self, now):
        """(lat, lon, track) del ultimo TPV con fix 2D/3D vigente, o None."""
        tpv = self._fresh_tpv(now)
        if tpv is None or (self.mode(now) or 0) < 2:
            return None
        lat, lon = _num(tpv.get('lat')), _num(tpv.get('lon'))
        if lat is None or lon is None:
            return None
        return lat, lon, _num(tpv.get('track'))

    def eph(self, now):
        tpv = self._fresh_tpv(now)
        if tpv is None:
            return None
        eph = _num(tpv.get('eph'))
        if eph is None:
            epx, epy = _num(tpv.get('epx')), _num(tpv.get('epy'))
            if epx is not None and epy is not None:
                eph = math.hypot(epx, epy)
        return eph

    def _fresh_sky(self, now):
        if self.sky is None or now - self.sky_t > self.stale_s:
            return None
        return self.sky

    def sats_used(self, now):
        sky = self._fresh_sky(now)
        if sky is None:
            return None
        used = sky.get('uSat')
        if isinstance(used, int):
            return used
        sats = sky.get('satellites')
        if isinstance(sats, list):
            return sum(1 for s in sats if isinstance(s, dict) and s.get('used'))
        return None

    def hdop(self, now):
        sky = self._fresh_sky(now)
        return None if sky is None else _num(sky.get('hdop'))

    def summary(self, now, position_source):
        """Diccionario para robot/status "gps" (claves sin dato se omiten; quality siempre va)."""
        out = {}
        mode = self.mode(now)
        if mode is not None:
            out['mode'] = mode
        sats = self.sats_used(now)
        if sats is not None:
            out['sats'] = sats
        hdop = self.hdop(now)
        if hdop is not None:
            out['hdop'] = round(hdop, 2)
        eph = self.eph(now)
        if eph is not None:
            out['eph'] = round(eph, 1)
        out['quality'] = gps_quality(position_source, mode, eph, hdop)
        return out


def gps_quality(position_source, mode, eph, hdop):
    """Indicador de la app.

    bad (rojo): sin posicion (position_source "none"), sin datos de gpsd o sin fix.
    good (verde): posicion fusionada con fix 3D, eph <= GOOD_MAX_EPH_M y HDOP <= GOOD_MAX_HDOP (conocido).
    fair (ambar): cualquier otro caso (GPS crudo, fix 2D, eph o HDOP altos o desconocidos).
    """
    if position_source == 'none' or mode is None or mode < 2:
        return QUALITY_BAD
    if (position_source == 'fused' and mode >= 3 and eph is not None and eph <= GOOD_MAX_EPH_M
            and hdop is not None and hdop <= GOOD_MAX_HDOP):
        return QUALITY_GOOD
    return QUALITY_FAIR


def split_lines(buffer, chunk):
    """Agrega chunk (bytes) al buffer; devuelve (lineas completas, resto)."""
    buffer += chunk
    *lines, rest = buffer.split(b'\n')
    return lines, rest
