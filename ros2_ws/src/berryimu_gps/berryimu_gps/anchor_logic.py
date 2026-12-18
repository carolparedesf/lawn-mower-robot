"""Promedio de fixes GPS con el robot quieto para fijar el origen del mapa (gps_mode:=anchor). Sin ROS.

Un GPS comun salta 3-10 m entre fixes; fusionarlo todo el tiempo mueve el mapa y el cerco con ese ruido.
En modo anchor se promedian los fixes con el robot quieto, se fija el datum una vez y despues el robot
navega solo con ruedas + IMU. Si el robot se mueve durante la toma, se descarta lo juntado y se empieza
de nuevo (los fixes de otro lugar no se pueden promediar).
"""
import math
from dataclasses import dataclass
from typing import List, Optional, Tuple

EARTH_R = 6371000.0


@dataclass
class AnchorResult:
    lat: float
    lon: float
    yaw: Optional[float]        # rad, ENU del IMU (sin declinacion); None si no hubo IMU
    sigma_m: float              # error estimado del promedio [m] (dispersion / sqrt(n))
    spread_m: float             # dispersion de los fixes [m]
    n: int
    duration_s: float


class AnchorEstimator:
    def __init__(self, window_s=60.0, min_window_s=20.0, min_fixes=10, target_sigma_m=0.5,
                 max_fix_error_m=25.0):
        self.window_s = window_s            # tiempo de toma normal [s]
        self.min_window_s = min_window_s    # antes de esto nunca se ancla, aunque el error ya sea chico [s]
        self.min_fixes = min_fixes
        self.target_sigma = target_sigma_m  # si el error del promedio baja de esto, se ancla antes [m]
        self.max_fix_error = max_fix_error_m  # fixes con sigma reportado mayor se ignoran (basura) [m]
        self.reset()

    def reset(self):
        self.fixes: List[Tuple[float, float, float]] = []     # (lat, lon, peso)
        self.yaws: List[float] = []
        self.t_first: Optional[float] = None
        self.t_last: Optional[float] = None

    def add_fix(self, t, lat, lon, sigma_m, still):
        """Devuelve False si el robot se movio y se reinicio la toma."""
        if not still:
            had = bool(self.fixes)
            self.reset()
            return not had
        if lat is None or lon is None or math.isnan(lat) or math.isnan(lon):
            return True
        if sigma_m is None or math.isnan(sigma_m) or sigma_m <= 0.0:
            sigma_m = self.max_fix_error / 2.0
        if sigma_m > self.max_fix_error:
            return True
        if self.t_first is None:
            self.t_first = t
        self.t_last = t
        self.fixes.append((lat, lon, 1.0 / (sigma_m * sigma_m)))
        return True

    def add_yaw(self, yaw, still):
        if still and yaw is not None and not math.isnan(yaw):
            self.yaws.append(yaw)
            if len(self.yaws) > 3000:
                del self.yaws[:1000]

    def elapsed(self, t):
        return 0.0 if self.t_first is None else t - self.t_first

    def _local(self):
        """Fixes en metros (este, norte) respecto del primero, con su peso."""
        lat0, lon0, _ = self.fixes[0]
        k = math.cos(math.radians(lat0))
        return [((lon - lon0) * math.radians(1) * EARTH_R * k, (lat - lat0) * math.radians(1) * EARTH_R, w)
                for lat, lon, w in self.fixes]

    def estimate(self) -> Optional[AnchorResult]:
        if not self.fixes:
            return None
        pts = self._local()
        wsum = sum(w for _, _, w in pts)
        e = sum(x * w for x, _, w in pts) / wsum
        n_ = sum(y * w for _, y, w in pts) / wsum
        n = len(pts)
        spread = math.sqrt(sum((x - e) ** 2 + (y - n_) ** 2 for x, y, _ in pts) / n)
        # Fixes consecutivos estan muy correlacionados: n efectivo ~ un fix cada 5 s
        dur = (self.t_last - self.t_first) if self.t_first is not None else 0.0
        n_eff = max(1.0, min(float(n), dur / 5.0 + 1.0))
        sigma = spread / math.sqrt(n_eff)
        lat0, lon0, _ = self.fixes[0]
        lat = lat0 + math.degrees(n_ / EARTH_R)
        lon = lon0 + math.degrees(e / (EARTH_R * math.cos(math.radians(lat0))))
        yaw = None
        if self.yaws:
            yaw = math.atan2(sum(math.sin(a) for a in self.yaws), sum(math.cos(a) for a in self.yaws))
        return AnchorResult(lat, lon, yaw, sigma, spread, n, dur)

    def ready(self, t) -> bool:
        if len(self.fixes) < self.min_fixes:
            return False
        el = self.elapsed(t)
        if el >= self.window_s:
            return True
        r = self.estimate()
        return el >= self.min_window_s and r is not None and r.sigma_m <= self.target_sigma


def base_yaw_imu(yaw_imu, yaw_true_deg, declination):
    """Rumbo de la base en el marco del IMU (magnetico), que es el que espera el datum de navsat (le suma la
    declinacion). Con yaw_true_deg (ENU verdadero, a mano) se descuenta la declinacion; NaN = el del IMU."""
    if yaw_true_deg is None or math.isnan(yaw_true_deg):
        return yaw_imu
    a = math.radians(yaw_true_deg) - declination
    return math.atan2(math.sin(a), math.cos(a))
