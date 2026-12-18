from berryimu_gps.gyro_bias import StillBiasTracker


def run(tr, t0, t1, raw, bias, dt=0.02):
    t = t0
    while t < t1:
        tr.odom(t, 0.0, 0.0)
        bias = tr.update(t, dt, raw, bias)
        t += dt
    return bias


def test_converge_quieto():
    tr = StillBiasTracker(tau_s=5.0, still_time_s=1.0)
    bias = run(tr, 0.0, 30.0, (10.0, -5.0, 760.0), [0.0, 0.0, 700.0])
    assert abs(bias[2] - 760.0) < 1.0
    assert abs(bias[0] - 10.0) < 1.0


def test_no_corrige_antes_de_still_time():
    tr = StillBiasTracker(tau_s=5.0, still_time_s=1.0)
    bias = run(tr, 0.0, 0.9, (0.0, 0.0, 760.0), [0.0, 0.0, 700.0])
    assert bias[2] == 700.0


def test_no_corrige_en_movimiento():
    tr = StillBiasTracker()
    bias = [0.0, 0.0, 700.0]
    for i in range(500):
        t = i * 0.02
        tr.odom(t, 0.3, 0.0)
        bias = tr.update(t, 0.02, (0.0, 0.0, 760.0), bias)
    assert bias[2] == 700.0


def test_no_corrige_sin_odometria():
    tr = StillBiasTracker(odom_timeout_s=0.5)
    tr.odom(0.0, 0.0, 0.0)
    tr.odom(1.5, 0.0, 0.0)
    bias = tr.update(3.0, 0.02, (0.0, 0.0, 760.0), [0.0, 0.0, 700.0])
    assert bias[2] == 700.0


def test_ignora_giro_grande():
    tr = StillBiasTracker(max_rate_lsb=230.0)
    bias = run(tr, 0.0, 10.0, (0.0, 0.0, 1200.0), [0.0, 0.0, 700.0])
    assert bias[2] == 700.0
