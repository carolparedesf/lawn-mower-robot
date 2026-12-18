import math
import random

from berryimu_gps.anchor_logic import EARTH_R, AnchorEstimator, base_yaw_imu

LAT0, LON0 = -25.2637, -57.5759


def offset(e, n):
    return (LAT0 + math.degrees(n / EARTH_R),
            LON0 + math.degrees(e / (EARTH_R * math.cos(math.radians(LAT0)))))


def feed(est, seconds, noise_m=5.0, sigma=6.0, still=True, t0=0.0, seed=1):
    rnd = random.Random(seed)
    for i in range(int(seconds)):
        lat, lon = offset(rnd.gauss(0, noise_m), rnd.gauss(0, noise_m))
        est.add_fix(t0 + i, lat, lon, sigma, still)
    return t0 + seconds


def dist_m(lat, lon):
    k = math.cos(math.radians(LAT0))
    return math.hypot((lon - LON0) * math.radians(1) * EARTH_R * k, (lat - LAT0) * math.radians(1) * EARTH_R)


def test_promedio_mucho_mejor_que_un_fix():
    est = AnchorEstimator(window_s=60.0)
    t = feed(est, 61, noise_m=5.0)
    assert est.ready(t)
    r = est.estimate()
    assert dist_m(r.lat, r.lon) < 2.0          # un fix solo: ~5-7 m
    assert 3.0 < r.spread_m < 10.0


def test_no_ancla_antes_de_min_window_ni_con_pocos_fixes():
    est = AnchorEstimator(window_s=60.0, min_window_s=20.0, min_fixes=10, target_sigma_m=100.0)
    t = feed(est, 9, noise_m=0.1)
    assert not est.ready(t)                     # pocos fixes
    t = feed(est, 10, noise_m=0.1, t0=t)
    assert not est.ready(t)                     # 19 s: todavia no llega a min_window
    t = feed(est, 2, noise_m=0.1, t0=t)
    assert est.ready(t)                         # >= 20 s y error chico: ancla antes de 60 s


def test_si_se_mueve_empieza_de_nuevo():
    est = AnchorEstimator()
    t = feed(est, 30)
    assert est.add_fix(t, LAT0, LON0, 5.0, still=False) is False
    assert est.estimate() is None and est.elapsed(t) == 0.0


def test_ignora_fixes_basura_y_nan():
    est = AnchorEstimator(max_fix_error_m=25.0)
    est.add_fix(0, float('nan'), LON0, 5.0, True)
    est.add_fix(1, LAT0, LON0, 80.0, True)
    assert est.estimate() is None


def test_yaw_promedio_circular():
    est = AnchorEstimator()
    for a in (math.pi - 0.1, -math.pi + 0.1):
        est.add_yaw(a, True)
    feed(est, 1)
    assert abs(abs(est.estimate().yaw) - math.pi) < 1e-6


def test_rumbo_de_la_base():
    decl = -0.27273                                   # Asuncion, oeste
    assert base_yaw_imu(0.3, float('nan'), decl) == 0.3          # sin rumbo manual: el del IMU
    # rumbo verdadero 90 (norte): el IMU (magnetico) deberia marcar 90 + 15.6
    assert abs(math.degrees(base_yaw_imu(0.0, 90.0, decl)) - (90.0 + 15.626)) < 0.01
    assert abs(base_yaw_imu(0.0, 180.0, decl) - (-math.pi + 0.27273)) < 1e-6   # envuelve a [-pi, pi]
