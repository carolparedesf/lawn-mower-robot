"""Impulso de arranque a nivel ROS (start_boost.py): de quieto a avanzar, auto_start_boost_speed por auto_start_boost_time."""
import unittest

from lawnbot_nav.start_boost import StartBoost, StartBoostParams

DT = 0.05


def run(b, seq, t0=0.0, eligible=True):
    """seq: lista de (v, segundos). Devuelve [(t, v_out)]."""
    out, n = [], 0
    for v, secs in seq:
        for _ in range(int(round(secs / DT))):
            t = round(t0 + n * DT, 9)                  # sin acumular error de punto flotante
            vo, _ = b.apply(v, 0.3, t, eligible)
            out.append((round(t, 3), vo))
            n += 1
    return out, t0 + n * DT


class StartBoostTests(unittest.TestCase):
    def on(self, **kw):
        return StartBoost(StartBoostParams(enabled=True, **kw))

    def test_apagado_por_defecto_no_cambia_nada(self):
        b = StartBoost(StartBoostParams())
        self.assertFalse(b.p.enabled)
        out, _ = run(b, [(0.0, 1.0), (0.3, 2.0)])
        self.assertTrue(all(v in (0.0, 0.3) for _, v in out))

    def test_de_quieto_a_avanzar_0_5_por_0_8_s_y_despues_la_normal(self):
        b = self.on()
        out, _ = run(b, [(0.0, 1.0), (0.3, 2.0)])
        moving = [(t, v) for t, v in out if t >= 1.0]
        boosted = [t for t, v in moving if v == 0.5]
        self.assertAlmostEqual(len(boosted) * DT, 0.8, places=6)
        self.assertEqual(boosted[0], 1.0)                                     # desde el primer ciclo de avance
        self.assertTrue(all(v == 0.3 for t, v in moving if t >= 1.8 - 1e-9))

    def test_la_angular_no_cambia_y_no_baja_una_orden_mayor(self):
        b = self.on()
        b.hold(0.0)
        self.assertEqual(b.apply(0.6, 0.4, 1.0, True), (0.6, 0.4))           # pedia mas que el impulso: queda igual
        b2 = self.on()
        b2.hold(0.0)
        self.assertEqual(b2.apply(0.2, -0.7, 1.0, True), (0.5, -0.7))

    def test_parada_corta_no_cuenta_como_arranque(self):
        b = self.on(still_s=0.3)
        out, _ = run(b, [(0.0, 1.0), (0.3, 2.0), (0.0, 0.1), (0.3, 1.0)])
        late = [v for t, v in out if t >= 3.1]
        self.assertTrue(all(v == 0.3 for v in late))                         # 0,1 s quieto < still_s

    def test_cada_arranque_desde_quieto_tiene_su_impulso(self):
        b = self.on()
        out, _ = run(b, [(0.0, 1.0), (0.3, 2.0), (0.0, 1.0), (0.3, 2.0)])
        self.assertEqual(sum(1 for _, v in out if v == 0.5), 2 * 16)

    def test_giro_en_el_lugar_o_retroceso_cuentan_como_quieto(self):
        b = self.on()
        out, _ = run(b, [(0.3, 2.0), (-0.15, 1.0), (0.3, 1.0)])
        self.assertIn(0.5, [v for t, v in out if t >= 3.0])
        self.assertNotIn(0.5, [v for t, v in out if t < 3.0])                # el primer avance no venia de quieto

    def test_fuera_de_la_fase_de_crucero_no_hay_impulso_y_se_corta(self):
        b = self.on()
        out, _ = run(b, [(0.0, 1.0), (0.1, 1.0)], eligible=False)            # p. ej. contacto del perimetral
        self.assertNotIn(0.5, [v for _, v in out])
        b2 = self.on()
        b2.hold(0.0)
        self.assertEqual(b2.apply(0.3, 0.0, 1.0, True)[0], 0.5)
        self.assertEqual(b2.apply(0.3, 0.0, 1.05, False)[0], 0.3)              # deja de ser crucero: se corta
        self.assertEqual(b2.apply(0.3, 0.0, 1.1, True)[0], 0.3)               # y no vuelve sin otro arranque

    def test_arm_al_activarse_impulsa_en_el_mismo_ciclo(self):
        b = self.on()
        b.arm(10.0)
        self.assertEqual(b.apply(0.2, 0.0, 10.0, True)[0], 0.5)
        b.arm(20.0)                                                          # arm repetido no corre el instante
        b.arm(20.05)
        self.assertEqual(b.apply(0.2, 0.0, 20.05, True)[0], 0.5)

    def test_parar_durante_el_impulso_lo_cancela(self):
        b = self.on()
        b.hold(0.0)
        self.assertEqual(b.apply(0.3, 0.0, 1.0, True)[0], 0.5)
        self.assertEqual(b.apply(0.0, 0.0, 1.1, True)[0], 0.0)                # frenar: 0, sin impulso
        self.assertFalse(b.active)


if __name__ == '__main__':
    unittest.main()


class GateBoostTests(unittest.TestCase):
    """safety_gate durante el impulso: sin rampa de sonares y tope del modo prueba; todo lo demas igual."""

    def setUp(self):
        from lawnbot_nav.safety_logic import SafetyParams, SafetyState, SonarLimiter, StartBoostWindow, apply_safety
        self.P, self.S, self.L, self.W, self.apply = SafetyParams, SafetyState, SonarLimiter, StartBoostWindow, apply_safety

    def test_ventana(self):
        w = self.W(max_time=1.0, ttl=0.3)
        self.assertFalse(w.active(0.0, 'auto_random', True))
        w.on_signal(True, 0.0)
        self.assertTrue(w.active(0.1, 'auto_random', True))
        self.assertFalse(w.active(0.1, 'manual', True))                     # manual: nunca
        self.assertFalse(w.active(0.1, 'auto_random', False))               # modo viejo: nunca
        self.assertFalse(w.active(0.5, 'auto_random', True))                # aviso viejo (ttl)
        for t in (0.2, 0.4, 0.6, 0.8, 1.0):
            w.on_signal(True, t)
        self.assertTrue(w.active(1.0, 'auto_random', True))
        w.on_signal(True, 1.1)
        self.assertFalse(w.active(1.1, 'auto_random', True))                # trabado: mas de max_time
        w.on_signal(False, 1.2)
        w.on_signal(True, 1.3)
        self.assertTrue(w.active(1.3, 'auto_random', True))                 # nuevo impulso tras un false

    def test_sin_rampa_pero_con_bloqueo_y_escalado(self):
        p = self.P(sonar_slow_distance=0.30, sonar_stop_distance=0.10)
        for boost, expected_fast in ((False, False), (True, True)):
            lim = self.L()
            self.apply(0.5, 0.0, self.S(sonar_ranges={'center': 0.05}), p, lim, 0.0, boost)   # bloqueado
            v, _, _ = self.apply(0.5, 0.0, self.S(sonar_ranges={'center': 1.5}), p, lim, 0.05, boost)
            self.assertEqual(abs(v - 0.5) < 1e-9, expected_fast, boost)
        lim = self.L()
        v, _, alert = self.apply(0.5, 0.0, self.S(sonar_ranges={'center': 0.05}), p, lim, 0.0, True)
        self.assertEqual((v, alert), (0.0, 'obstacle_stop'))
        v, _, _ = self.apply(0.5, 0.0, self.S(sonar_ranges={'center': 0.2}), p, self.L(), 0.0, True)
        self.assertAlmostEqual(v, 0.25)                                     # escalado por sonar
        for kw in (dict(front_pressed=True), dict(stale=True), dict(outside_fence_auto=True), dict(imu_lost_auto=True)):
            v, _, _ = self.apply(0.5, 0.0, self.S(sonar_ranges={'center': 1.5}, **kw), p, self.L(), 0.0, True)
            self.assertEqual(v, 0.0, kw)

    def test_tope_del_modo_prueba(self):
        from lawnbot_nav.safety_logic import speed_cap_for_test_mode as cap
        self.assertEqual(cap('test', 'auto_random', True, 0.3), 0.3)
        self.assertEqual(cap('test', 'auto_random', True, 0.3, True, 0.5), 0.5)
        self.assertIsNone(cap('test', 'manual', True, 0.3, True, 0.5))
        self.assertIsNone(cap('gps', 'auto_random', True, 0.3, True, 0.5))

    def test_notifier(self):
        from lawnbot_nav.start_boost import BoostNotifier
        sent = []
        n = BoostNotifier(sent.append)
        for a in (False, False, True, True, False, False):
            n.update(a)
        self.assertEqual(sent, [True, True, False])                         # true mientras dura y un false al final


class TurnBoostTests(unittest.TestCase):
    """Impulso de GIRO: al empezar cada giro en el lugar, 2,0 rad/s por 0,6 s y despues el giro normal."""

    def on(self, **kw):
        return StartBoost(StartBoostParams(enabled=True, turn_enabled=True, **kw))

    def turn_run(self, b, seq, t0=0.0):
        out, n = [], 0
        for v, w, secs in seq:
            for _ in range(int(round(secs / DT))):
                t = round(t0 + n * DT, 9)
                vo, wo = b.apply(v, w, t, True)
                out.append((t, vo, wo, b.turn_extra(DT)))
                n += 1
        return out

    def test_cada_giro_en_el_lugar_empieza_con_2_0_por_0_6_s(self):
        b = self.on()
        out = self.turn_run(b, [(0.3, 0.0, 1.0), (0.0, 1.5, 1.5), (0.3, 0.0, 1.0), (0.0, -1.5, 1.5)])
        first = [w for t, v, w, _ in out if 1.0 <= t < 2.5]
        second = [w for t, v, w, _ in out if 3.5 <= t < 5.0]
        self.assertEqual(sum(1 for w in first if w == 2.0), 12)               # 0,6 s a 20 Hz
        self.assertTrue(all(w == 1.5 for w in first[12:]))
        self.assertEqual(sum(1 for w in second if w == -2.0), 12)             # el siguiente giro (otro sentido) tambien
        self.assertTrue(all(w == -1.5 for w in second[12:]))

    def test_no_cambia_la_lineal_y_no_baja_un_giro_mayor(self):
        b = self.on()
        self.assertEqual(b.apply(0.0, 2.5, 0.0, True), (0.0, 2.5))
        b2 = self.on()
        v, w = b2.apply(0.0, -1.4, 0.0, True)
        self.assertEqual((v, w), (0.0, -2.0))

    def test_no_en_arco_ni_avanzando(self):
        b = self.on()
        out = self.turn_run(b, [(0.27, 1.5, 1.0), (0.2, 0.3, 1.0)])               # giro en arco y curva de crucero
        self.assertTrue(all(abs(w) <= 1.5 for _, _, w, _ in out))

    def test_cambio_de_sentido_es_otro_impulso_y_seguir_girando_no(self):
        b = self.on()
        out = self.turn_run(b, [(0.0, 1.5, 2.0)])
        self.assertEqual(sum(1 for _, _, w, _ in out if w == 2.0), 12)        # un solo impulso en 2 s de giro

    def test_apagado(self):
        b = StartBoost(StartBoostParams(enabled=True, turn_enabled=False))
        self.assertEqual(b.apply(0.0, 1.5, 0.0, True), (0.0, 1.5))
        self.assertFalse(StartBoostParams().turn_enabled)                     # el nodo solo, sin nav.launch.py

    def test_avisa_por_start_boost_y_el_extra_de_angulo(self):
        b = self.on()
        b.apply(0.0, 1.5, 0.0, True)
        self.assertTrue(b.active)
        self.assertAlmostEqual(b.turn_extra(0.05), 0.5 * 0.05)                # (2,0 - 1,5) * dt
        b.apply(0.0, 1.5, 0.7, True)
        self.assertFalse(b.active)
        self.assertEqual(b.turn_extra(0.05), 0.0)

    def test_arm_rearma_el_giro(self):
        b = self.on()
        b.apply(0.0, 1.5, 0.0, True)
        b.apply(0.0, 1.5, 0.7, True)
        b.arm(1.0)                                                            # parado (submodo reactivado)
        self.assertEqual(b.apply(0.0, 1.5, 1.0, True)[1], 2.0)


class TurnAngleCreditTests(unittest.TestCase):
    """random_walk y perimeter giran por tiempo: con el impulso de giro el angulo total ordenado no cambia."""

    def integrate(self, core, inputs_fn, b, state_turn, t_end=10.0):
        t, angle, turning = 0.0, 0.0, False
        while t < t_end:
            v, w = core.update(inputs_fn(t), t)
            v, w = b.apply(v, w, t, False)
            core.credit_turn(b.turn_extra(DT))
            if core.state in state_turn:
                angle += abs(w) * DT
                turning = True
            elif turning:
                break
            t += DT
        return angle

    def test_random_walk(self):
        from lawnbot_nav.random_walk_logic import TURN, RandomWalkCore, RandomWalkInputs, RandomWalkParams
        for boost in (False, True):
            core = RandomWalkCore(RandomWalkParams(turn_speed=1.5, max_angular=1.5, min_turn=1.4), seed=3)
            b = StartBoost(StartBoostParams(enabled=True, turn_enabled=boost))
            inp = lambda t: RandomWalkInputs(sonar_min=0.3 if 0.1 <= t < 0.2 else 1.5, sensors_ok=True,   # noqa: E731
                                             edge_distance=3.0, geofence_ok=True)
            angle = self.integrate(core, inp, b, (TURN,))
            self.assertAlmostEqual(angle, abs(core.last_turn_angle), delta=1.5 * DT + 1e-6, msg=boost)

    def test_perimetral_giro_tras_contacto(self):
        import math
        from lawnbot_nav.perimeter_logic import CONTACT_TURN, PerimeterCore, PerimeterInputs, PerimeterParams
        p = PerimeterParams(max_angular=1.5, min_turn=1.4, contact_turn_speed=1.5)
        for boost in (False, True):
            core = PerimeterCore(p, seed=1)
            b = StartBoost(StartBoostParams(enabled=True, turn_enabled=boost))
            inp = lambda t: PerimeterInputs(sensors_ok=True, center_range=1.5, side_bumper=0.1 <= t < 0.15)   # noqa: E731
            angle = self.integrate(core, inp, b, (CONTACT_TURN,))
            self.assertAlmostEqual(angle, math.radians(p.contact_turn_angle_deg), delta=2.0 * DT + 1e-6, msg=boost)


class GateTurnBoostTests(unittest.TestCase):
    def test_tope_angular_en_la_ventana(self):
        from lawnbot_nav.safety_logic import SafetyParams, SafetyState, apply_safety
        p = SafetyParams(max_angular=1.5)
        s = SafetyState(sonar_ranges={'center': 1.5})
        self.assertEqual(apply_safety(0.0, 2.0, s, p)[1], 1.5)                                   # sin impulso
        self.assertEqual(apply_safety(0.0, 2.0, s, p, boost=True, boost_max_angular=2.0)[1], 2.0)
        self.assertEqual(apply_safety(0.0, 3.0, s, p, boost=True, boost_max_angular=2.0)[1], 2.0)
        for kw in (dict(imu_lost_auto=True), dict(outside_fence_auto=True)):                    # frena igual
            st = SafetyState(sonar_ranges={'center': 1.5}, **kw)
            self.assertEqual(apply_safety(0.0, 2.0, st, p, boost=True, boost_max_angular=2.0)[1], 0.0, kw)
