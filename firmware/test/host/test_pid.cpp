// Tests del PID de las ruedas (lib/pid) con el tope de PWM de lib/pid/WheelPwm.h, en la PC. Desde firmware/:
//   g++ -std=c++17 -Wall -Wextra -I test/host/arduino_stub -I lib/pid test/host/test_pid.cpp lib/pid/pid.cpp -o /tmp/tp && /tmp/tp
//
// Rueda simulada: w' = (GAIN * (pwm - signo * friccion) - carga - w) / TAU [rad/s]. Con la carga del "pasto" la rueda necesita
// ~240 de PWM para llegar a la referencia: con el tope viejo (salida del PID 160 + minimo 70 = 230, termino integral 80) no
// llega; con el nuevo (185 + 70 = 255, integral 185) si.
#include "WheelPwm.h"
#include "pid.h"
#include <cmath>
#include <cstdio>

static int g_fail = 0, g_count = 0;
#define CHECK(c) do { g_count++; if (!(c)) { g_fail++; \
    std::printf("FALLA %s:%d  %s\n", __FILE__, __LINE__, #c); } } while (0)

// Ganancias de main_tasks.cpp (rueda derecha)
static const float KP = 1.4f, KI = 15.0f, KD = 0.5f, DT = 0.02f;

struct Wheel {
    float w = 0.0f;           // rad/s
    float gain = 0.05f;       // rad/s por unidad de PWM en regimen
    float friction = 40.0f;   // PWM que se pierde en friccion
    float load = 0.0f;        // rad/s que resta la carga (pasto)
    float tau = 0.15f;        // s
    void step(int pwm, float dt) {
        float eff = 0.0f;
        if (pwm > friction) eff = pwm - friction;
        else if (pwm < -friction) eff = pwm + friction;
        float target = gain * eff;
        if (target > 0.0f) target = std::fmax(0.0f, target - load);
        else if (target < 0.0f) target = std::fmin(0.0f, target + load);
        w += (target - w) * dt / tau;
    }
};

struct Result { float w; int pwm_max; int pwm_last; };

// Lazo como DiffDrive::runWheel: u = PID (ya limitado a out_max), pwm = apply_deadzone(u)
static Result run(PID& pid, Wheel& wheel, float ref, float seconds, float out_max) {
    Result r{0.0f, 0, 0};
    for (int i = 0; i < (int)(seconds / DT); i++) {
        float u = pid.compute(ref, wheel.w, DT);
        u = constrain(u, -out_max, out_max);
        int pwm = pid.apply_deadzone(u);
        wheel.step(pwm, DT);
        if (std::abs(pwm) > std::abs(r.pwm_max)) r.pwm_max = pwm;
        r.pwm_last = pwm;
    }
    r.w = wheel.w;
    return r;
}

static PID make_new() {
    PID p(WHEEL_PWM_MIN, WHEEL_PWM_MAX, KP, KI, KD, DT, WHEEL_PID_I_TERM_MAX);
    p.setOutputLimit((float)WHEEL_PID_OUT_MAX);
    return p;
}

static PID make_old() {
    PID p(70, 230, KP, KI, KD, DT, 80.0f);
    p.setOutputLimit(160.0f);
    return p;
}

static void test_constantes() {
    CHECK(WHEEL_PWM_MAX == 255);
    CHECK(WHEEL_PWM_MIN == 70);
    CHECK(WHEEL_PID_OUT_MAX == 185);
    CHECK(WHEEL_PID_OUT_MAX + WHEEL_PWM_MIN == WHEEL_PWM_MAX);       // saturado, el PWM final es justo el tope
    CHECK(WHEEL_PID_I_TERM_MAX == (float)WHEEL_PID_OUT_MAX);
}

static void test_zona_muerta_y_tope() {
    PID p = make_new();
    CHECK(p.apply_deadzone(0.0f) == 0);                               // orden 0: PWM 0
    CHECK(p.apply_deadzone(0.4f) == 0);
    CHECK(p.apply_deadzone(1.0f) == 71);                              // el minimo se suma
    CHECK(p.apply_deadzone(-1.0f) == -71);
    CHECK(p.apply_deadzone((float)WHEEL_PID_OUT_MAX) == 255);         // todo el rango
    CHECK(p.apply_deadzone(-(float)WHEEL_PID_OUT_MAX) == -255);
    CHECK(p.apply_deadzone(1000.0f) == 255);                          // nunca mas que el tope
    CHECK(p.apply_deadzone(-1000.0f) == -255);
    PID o = make_old();
    CHECK(o.apply_deadzone(160.0f) == 230);                           // el tope viejo: 160 + 70
}

static void test_referencia_imposible_satura_en_255() {
    PID p = make_new();
    Wheel w;
    w.load = 20.0f;                                                   // no llega nunca
    Result r = run(p, w, 8.0f, 3.0f, (float)WHEEL_PID_OUT_MAX);
    CHECK(r.pwm_last == 255);
    CHECK(r.pwm_max == 255);
    PID n = make_new();
    Wheel wn;
    wn.load = 20.0f;
    Result rn = run(n, wn, -8.0f, 3.0f, (float)WHEEL_PID_OUT_MAX);
    CHECK(rn.pwm_last == -255);                                       // simetrico hacia atras
}

static void test_pasto_llega_a_la_referencia_solo_con_el_tope_nuevo() {
    // Referencia 0,2 m/s / 0,0925 m = 2,16 rad/s. Con carga 8 rad/s hace falta pwm ~ 40 + (2,16 + 8) / 0,05 = 243
    const float ref = 0.2f / 0.0925f;
    Wheel wo; wo.load = 8.0f;
    PID old_pid = make_old();
    Result ro = run(old_pid, wo, ref, 20.0f, 160.0f);
    Wheel wn; wn.load = 8.0f;
    PID new_pid = make_new();
    Result rn = run(new_pid, wn, ref, 20.0f, (float)WHEEL_PID_OUT_MAX);
    std::printf("  pasto (20 s): tope viejo w=%.2f rad/s (pwm %d), tope nuevo w=%.2f rad/s (pwm %d), ref %.2f\n",
                ro.w, ro.pwm_last, rn.w, rn.pwm_last, ref);
    CHECK(ro.pwm_max <= 230);
    CHECK(ro.w < 0.1f * ref);                                         // antes: quieto (integral topeada en 80 -> pwm ~153)
    CHECK(std::fabs(rn.w - ref) < 0.05f * ref);                       // ahora llega (error < 5 %)
    CHECK(rn.pwm_last > 230 && rn.pwm_last <= 255);
}

// Termino integral actual: con medida = referencia constante (error 0, derivada 0) la salida es solo Ki * integral
static float i_term(PID& p, float ref) {
    p.compute(ref, ref, DT);                                          // primera: la derivada salta por el cambio de medida
    return p.compute(ref, ref, DT);
}

static void test_anti_windup() {
    // 5 s pegado al tope con la rueda trabada: la integral no pasa del limite de salida
    PID p = make_new();
    Wheel w; w.load = 50.0f;
    Result r = run(p, w, 8.0f, 5.0f, (float)WHEEL_PID_OUT_MAX);
    CHECK(r.pwm_last == 255);
    float it = i_term(p, 8.0f);
    std::printf("  anti-windup: tras 5 s saturado, termino integral %.1f (limite %d)\n", it, WHEEL_PID_OUT_MAX);
    CHECK(it <= (float)WHEEL_PID_OUT_MAX + 1e-3f);
    CHECK(it >= (float)WHEEL_PID_OUT_MAX - KP * 8.0f - 1.0f);         // integro hasta tocar el limite, no mas
    // y se destraba: con la carga normal vuelve a la referencia. La integral grande (necesaria en el pasto) se descarga
    // despacio cuando el error es chico: a los 4 s va hasta ~10 % rapido, a los 8 s esta en la referencia
    PID q = make_new();
    Wheel w2; w2.load = 50.0f;
    run(q, w2, 3.0f, 5.0f, (float)WHEEL_PID_OUT_MAX);
    w2.load = 2.0f;
    Result r4 = run(q, w2, 3.0f, 4.0f, (float)WHEEL_PID_OUT_MAX);
    Result r8 = run(q, w2, 3.0f, 4.0f, (float)WHEEL_PID_OUT_MAX);
    std::printf("  destrabado: w=%.2f rad/s a los 4 s y %.2f a los 8 s (ref 3,00)\n", r4.w, r8.w);
    CHECK(std::fabs(r4.w - 3.0f) < 0.15f * 3.0f);
    CHECK(std::fabs(r8.w - 3.0f) < 0.05f * 3.0f);
}

static void test_reset_y_orden_cero() {
    PID p = make_new();
    Wheel w; w.load = 20.0f;
    run(p, w, 8.0f, 2.0f, (float)WHEEL_PID_OUT_MAX);
    p.reset();                                                        // lo que hace idleWheel con orden 0 / e-stop
    float u = p.compute(0.0f, 0.0f, DT);
    CHECK(std::fabs(u) < 1e-6f);                                      // sin integral vieja
    CHECK(p.apply_deadzone(u) == 0);
}

int main() {
    test_constantes();
    test_zona_muerta_y_tope();
    test_referencia_imposible_satura_en_255();
    test_pasto_llega_a_la_referencia_solo_con_el_tope_nuevo();
    test_anti_windup();
    test_reset_y_orden_cero();
    std::printf("%d/%d comprobaciones OK\n", g_count - g_fail, g_count);
    return g_fail ? 1 : 0;
}
