// Tests de la rampa de DiffDrive (codigo real: DiffDrive + Motor + PID) en la PC. Desde firmware/:
//   g++ -std=c++17 -Wall -Wextra -I test/host/arduino_stub -I lib/pid -I lib/motor -I lib/diffdrive -I lib/encoder
//       test/host/test_diffdrive.cpp lib/pid/pid.cpp lib/motor/Motor.cpp lib/diffdrive/DiffDrive.cpp -o /tmp/td
//   (es un solo comando) y despues /tmp/td
#include "DiffDrive.h"
#include "WheelPwm.h"
#include <cmath>
#include <cstdio>

static int g_fail = 0, g_count = 0;
#define CHECK(c) do { g_count++; if (!(c)) { g_fail++; \
    std::printf("FALLA %s:%d  %s\n", __FILE__, __LINE__, #c); } } while (0)

static const float R = 0.0925f, B = 0.355f;
static bool near(float a, float b) { return std::fabs(a - b) < 1e-3f; }

// Robot armado como en main_tasks.cpp; las ruedas siguen la velocidad pedida con atraso
struct Robot {
    Motor der{18, 19, 0, 1, WHEEL_PWM_MIN_DER, WHEEL_PWM_MAX, WHEEL_KP, WHEEL_KI, WHEEL_KD, 0.02f, WHEEL_PID_I_TERM_MAX};
    Motor izq{26, 27, 2, 3, WHEEL_PWM_MIN_IZQ, WHEEL_PWM_MAX, WHEEL_KP, WHEEL_KI, WHEEL_KD, 0.02f, WHEEL_PID_I_TERM_MAX};
    Encoder enc_der{25, 13, 815, false}, enc_izq{32, 33, 814, true};
    DiffDrive dd{der, izq, enc_der, enc_izq, DiffDriveConfig{R, B, 0.02f}};
    float wr = 0, wl = 0, tr = 0, tl = 0;

    Robot() {
        dd.setPwmLimit(WHEEL_PID_OUT_MAX);
        der.setFeedforward(WHEEL_KFF, WHEEL_BREAKAWAY);
        izq.setFeedforward(WHEEL_KFF, WHEEL_BREAKAWAY);
        dd.begin();
        step(0.0f, 0.0f);                       // la primera llamada solo sincroniza
    }
    void step(float v, float w, bool enabled = true) {
        g_stub_micros += 20000;
        const float want_r = (dd.getVRef() + 0.5f * B * dd.getWRef()) / R;
        const float want_l = (dd.getVRef() - 0.5f * B * dd.getWRef()) / R;
        wr += 0.15f * (want_r - wr);
        wl += 0.15f * (want_l - wl);
        tr += wr * 0.02f * 815.0f / (2.0f * PI);
        tl += wl * 0.02f * 814.0f / (2.0f * PI);
        enc_der.write((int32_t)tr);
        enc_izq.write((int32_t)tl);
        dd.setCmdVel(v, w);
        dd.update(enabled);
    }
    void run(float v, float w, float seconds) { for (int i = 0; i < (int)(seconds / 0.02f + 0.5f); i++) step(v, w); }
};

static void test_acelera_con_rampa() {
    Robot r;
    r.run(0.5f, 0.0f, 0.2f);
    CHECK(near(r.dd.getVRef(), 0.12f));          // 0,6 m/s^2
    r.run(0.5f, 0.0f, 0.8f);
    CHECK(near(r.dd.getVRef(), 0.5f));
    Robot t;
    t.run(0.0f, -1.5f, 0.2f);
    CHECK(near(t.dd.getWRef(), -0.6f));          // 3 rad/s^2, tambien en negativo
}

static void test_frenado_con_giro_es_inmediato() {
    Robot r;
    r.run(0.3f, 0.0f, 2.0f);
    CHECK(r.dd.getRightPWM() > 0 && r.dd.getLeftPWM() > 0);
    r.step(0.0f, 1.0f);                          // se anula el avance pero queda giro (bumper, sonar)
    CHECK(r.dd.getVRef() == 0.0f);               // en el mismo ciclo
    CHECK(near(r.dd.getWRef(), 0.06f));          // el giro nuevo si lleva rampa
    CHECK(r.dd.getRightPWM() >= 0);
    CHECK(r.dd.getLeftPWM() <= 0);               // la izquierda deja de empujar hacia adelante ya
    // avanzando y girando: se anula el avance y el giro sigue igual
    Robot a;
    a.run(0.3f, 1.0f, 2.0f);
    a.step(0.0f, 1.0f);
    CHECK(a.dd.getVRef() == 0.0f && near(a.dd.getWRef(), 1.0f));
    CHECK(a.dd.getRightPWM() >= 0 && a.dd.getLeftPWM() <= 0);
}

static void test_toda_reduccion_es_inmediata() {
    Robot r;
    r.run(0.5f, 1.5f, 2.0f);
    r.step(0.1f, 0.5f);                          // frenado parcial
    CHECK(near(r.dd.getVRef(), 0.1f) && near(r.dd.getWRef(), 0.5f));
    r.step(-0.2f, -1.0f);                        // cambio de sentido: a 0 ya y desde ahi rampa
    CHECK(near(r.dd.getVRef(), -0.012f) && near(r.dd.getWRef(), -0.06f));
}

static void test_orden_cero_y_deshabilitado() {
    Robot r;
    r.run(0.3f, 1.0f, 1.0f);
    r.step(0.0f, 0.0f);
    CHECK(r.dd.getRightPWM() == 0 && r.dd.getLeftPWM() == 0);
    r.run(0.3f, 0.0f, 1.0f);
    r.step(0.3f, 0.0f, false);                   // e-stop, timeout, bateria
    CHECK(r.dd.getRightPWM() == 0 && r.dd.getLeftPWM() == 0 && r.dd.getVRef() == 0.0f);
    r.step(0.3f, 0.0f);
    CHECK(near(r.dd.getVRef(), 0.012f));         // vuelve a arrancar con rampa
}

int main() {
    test_acelera_con_rampa();
    test_frenado_con_giro_es_inmediato();
    test_toda_reduccion_es_inmediata();
    test_orden_cero_y_deshabilitado();
    std::printf("%d/%d comprobaciones OK\n", g_count - g_fail, g_count);
    return g_fail ? 1 : 0;
}
