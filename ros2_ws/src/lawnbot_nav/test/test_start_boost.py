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
