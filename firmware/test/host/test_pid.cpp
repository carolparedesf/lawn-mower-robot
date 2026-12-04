// Tests del PID de las ruedas (lib/pid) con el tope de PWM de lib/pid/WheelPwm.h, en la PC. Desde firmware/:
//   g++ -std=c++17 -Wall -Wextra -I test/host/arduino_stub -I lib/pid test/host/test_pid.cpp lib/pid/pid.cpp -o /tmp/tp && /tmp/tp
//
// Rueda simulada: w' = (GAIN * (pwm - signo * friccion) - carga - w) / TAU [rad/s]. Con la carga del "pasto" la rueda necesita
// ~240 de PWM para llegar a la referencia: con el tope viejo (salida del PID 160 + minimo 70 = 230, termino integral 80) no
// llega; con el nuevo (185 + 70 = 255, integral 185) si.
#include "WheelPwm.h"
#include "WheelKick.h"
#include "pid.h"
#include <cmath>
#include <algorithm>
#include <cstdio>

// Configuracion anterior del firmware, para los tests genericos del PID y del impulso (que hoy esta apagado)
static const int OLD_PWM_MAX = 255, OLD_PWM_MIN = 70, OLD_OUT_MAX = 185;
static const float OLD_I_MAX = 185.0f;

static int g_fail = 0, g_count = 0;
#define CHECK(c) do { g_count++; if (!(c)) { g_fail++; \
    std::printf("FALLA %s:%d  %s\n", __FILE__, __LINE__, #c); } } while (0)

// Ganancias anteriores (rueda derecha)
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

// Lazo como DiffDrive::runWheel: u = PID (ya limitado a out_max), pwm = apply_deadzone(u, ref, w)
static Result run(PID& pid, Wheel& wheel, float ref, float seconds, float out_max) {
    Result r{0.0f, 0, 0};
    for (int i = 0; i < (int)(seconds / DT); i++) {
        float u = pid.compute(ref, wheel.w, DT);
        u = constrain(u, -out_max, out_max);
        int pwm = pid.apply_deadzone(u, ref, wheel.w);
        wheel.step(pwm, DT);
        if (std::abs(pwm) > std::abs(r.pwm_max)) r.pwm_max = pwm;
        r.pwm_last = pwm;
    }
    r.w = wheel.w;
    return r;
}

static PID make_new() {
    PID p(OLD_PWM_MIN, OLD_PWM_MAX, KP, KI, KD, DT, OLD_I_MAX);
    p.setOutputLimit((float)OLD_OUT_MAX);
    return p;
}

static PID make_old() {
    PID p(70, 230, KP, KI, KD, DT, 80.0f);
    p.setOutputLimit(160.0f);
    return p;
}

static void test_constantes() {
    CHECK(WHEEL_KP == 12.0f && WHEEL_KI == 30.0f && WHEEL_KD == 0.0f);
    CHECK(WHEEL_PID_I_TERM_MAX == 100.0f && WHEEL_KFF == 16.0f && WHEEL_BREAKAWAY == 110);
    CHECK(WHEEL_PWM_MIN_DER == 40 && WHEEL_PWM_MIN_IZQ == 65 && WHEEL_PWM_MAX == 230);
    CHECK(WHEEL_PID_OUT_MAX == 160);
}

// PID de una rueda como lo arma main_tasks.cpp
static PID make_current(int pwm_min) {
    PID p(pwm_min, WHEEL_PWM_MAX, WHEEL_KP, WHEEL_KI, WHEEL_KD, DT, WHEEL_PID_I_TERM_MAX);
    p.setOutputLimit((float)WHEEL_PID_OUT_MAX);
    p.setFeedforward(WHEEL_KFF, WHEEL_BREAKAWAY);
    return p;
}

static void test_prealimentacion_y_breakaway() {
    PID der = make_current(WHEEL_PWM_MIN_DER), izq = make_current(WHEEL_PWM_MIN_IZQ);
    CHECK(der.apply_deadzone(0.0f, 3.0f, 3.0f) == 88);                // 40 + 16*3
    CHECK(izq.apply_deadzone(0.0f, 3.0f, 3.0f) == 113);               // 65 + 16*3
    CHECK(der.apply_deadzone(0.0f, 3.0f, 0.0f) == 110);               // quieta: breakaway
    CHECK(izq.apply_deadzone(0.0f, 3.0f, 0.0f) == 113);               // el ff ya lo supera
    CHECK(der.apply_deadzone(0.0f, -3.0f, 0.0f) == -110);
    CHECK(der.apply_deadzone(-5.0f, 3.0f, 3.2f) == 83);
    CHECK(der.apply_deadzone(-400.0f, 3.0f, 3.0f) == 0);              // el PID puede bajarlo hasta 0, no invertirlo
    CHECK(der.apply_deadzone(400.0f, 3.0f, 3.0f) == 230);
    PID off(40, 230, 12.0f, 30.0f, 0.0f, DT, 100.0f);                 // sin setFeedforward: solo el minimo
    CHECK(off.apply_deadzone(0.0f, 3.0f, 0.0f) == 40);
}

// Rueda trabada con la referencia alta: PWM en 230 y el integral no sigue cargando
static void test_tope_230_con_anti_windup() {
    PID p = make_current(WHEEL_PWM_MIN_IZQ);
    const float ref = 6.0f;                                           // ff = 65 + 96 = 161: quedan 69 hasta 230
    float u = 0.0f;
    for (int i = 0; i < 500; i++) u = p.compute(ref, 0.0f, DT);
    CHECK(u == 69.0f);
    CHECK(p.apply_deadzone(u, ref, 0.0f) == 230);
    CHECK(p.compute(ref, ref, DT) <= 0.01f);                          // P = 72 ya pasa el borde: no integro
}

static void test_llega_a_la_referencia_con_carga() {
    for (int pwm_min : {WHEEL_PWM_MIN_DER, WHEEL_PWM_MIN_IZQ}) {
        PID p = make_current(pwm_min);
        Wheel w; w.load = 3.0f;
        Result r = run(p, w, 3.0f, 8.0f, (float)WHEEL_PID_OUT_MAX);
        CHECK(std::fabs(r.w - 3.0f) < 0.15f);
        CHECK(r.pwm_max <= WHEEL_PWM_MAX);
    }
}

static void test_zona_muerta_y_tope() {
    PID p = make_new();
    CHECK(p.apply_deadzone(50.0f, 0.0f, 0.0f) == 0);                  // orden 0: PWM 0
    CHECK(p.apply_deadzone(0.0f, 2.0f, 2.0f) == 70);                  // el minimo va en el sentido de la referencia
    CHECK(p.apply_deadzone(0.0f, -2.0f, -2.0f) == -70);
    CHECK(p.apply_deadzone(1.0f, 2.0f, 0.0f) == 71);
    CHECK(p.apply_deadzone(-1.0f, -2.0f, 0.0f) == -71);
    CHECK(p.apply_deadzone((float)OLD_OUT_MAX, 2.0f, 0.0f) == 255);     // todo el rango
    CHECK(p.apply_deadzone(-(float)OLD_OUT_MAX, -2.0f, 0.0f) == -255);
    CHECK(p.apply_deadzone(1000.0f, 2.0f, 0.0f) == 255);              // nunca mas que el tope
    CHECK(p.apply_deadzone(-1000.0f, -2.0f, 0.0f) == -255);
    PID o = make_old();
    CHECK(o.apply_deadzone(160.0f, 2.0f, 0.0f) == 230);               // el tope viejo: 160 + 70
}

// Con referencia positiva el PWM nunca es negativo (y al reves), aunque el PID pida frenar
static void test_signo_sigue_a_la_referencia() {
    PID p = make_new();
    CHECK(p.apply_deadzone(-5.0f, 3.0f, 3.2f) == 65);
    CHECK(p.apply_deadzone(5.0f, -3.0f, -3.2f) == -65);
    int bad = 0;
    for (float ref = 0.05f; ref <= 12.0f; ref += 0.25f)
        for (float u = -400.0f; u <= 400.0f; u += 1.0f)
            bad += p.apply_deadzone(u, ref, 0.0f) < 0 || p.apply_deadzone(u, -ref, 0.0f) > 0;
    CHECK(bad == 0);
}

// El anti-windup satura donde satura el PWM, aunque el limite pedido a la salida sea mayor
static void test_anti_windup_en_el_tope_de_pwm() {
    PID p(70, 230, 12.0f, 30.0f, 0.0f, DT, 200.0f);
    p.setOutputLimit(200.0f);
    float u = 0.0f;
    for (int i = 0; i < 500; i++) u = p.compute(3.0f, 0.0f, DT);       // rueda trabada
    CHECK(u == 160.0f);                                               // 230 - 70
    CHECK(p.apply_deadzone(u, 3.0f, 0.0f) == 230);
    CHECK(p.compute(3.0f, 3.0f, DT) <= 160.0f - 36.0f + 1.0f);        // el integral no paso del borde (160 - P)
    // hacia el otro lado (frenar) no se recorta por el tope
    PID n(70, 230, 100.0f, 0.0f, 0.0f, DT, 0.0f);
    n.setOutputLimit(200.0f);
    CHECK(n.compute(1.0f, 4.0f, DT) == -200.0f);
}

static void test_referencia_imposible_satura_en_255() {
    PID p = make_new();
    Wheel w;
    w.load = 20.0f;                                                   // no llega nunca
    Result r = run(p, w, 8.0f, 3.0f, (float)OLD_OUT_MAX);
    CHECK(r.pwm_last == 255);
    CHECK(r.pwm_max == 255);
    PID n = make_new();
    Wheel wn;
    wn.load = 20.0f;
    Result rn = run(n, wn, -8.0f, 3.0f, (float)OLD_OUT_MAX);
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
    Result rn = run(new_pid, wn, ref, 20.0f, (float)OLD_OUT_MAX);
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
    Result r = run(p, w, 8.0f, 5.0f, (float)OLD_OUT_MAX);
    CHECK(r.pwm_last == 255);
    float it = i_term(p, 8.0f);
    std::printf("  anti-windup: tras 5 s saturado, termino integral %.1f (limite %d)\n", it, OLD_OUT_MAX);
    CHECK(it <= (float)OLD_OUT_MAX + 1e-3f);
    CHECK(it >= (float)OLD_OUT_MAX - KP * 8.0f - 1.0f);         // integro hasta tocar el limite, no mas
    // y se destraba: con la carga normal vuelve a la referencia. La integral grande (necesaria en el pasto) se descarga
    // despacio cuando el error es chico: a los 4 s va hasta ~10 % rapido, a los 8 s esta en la referencia
    PID q = make_new();
    Wheel w2; w2.load = 50.0f;
    run(q, w2, 3.0f, 5.0f, (float)OLD_OUT_MAX);
    w2.load = 2.0f;
    Result r4 = run(q, w2, 3.0f, 4.0f, (float)OLD_OUT_MAX);
    Result r8 = run(q, w2, 3.0f, 4.0f, (float)OLD_OUT_MAX);
    std::printf("  destrabado: w=%.2f rad/s a los 4 s y %.2f a los 8 s (ref 3,00)\n", r4.w, r8.w);
    CHECK(std::fabs(r4.w - 3.0f) < 0.15f * 3.0f);
    CHECK(std::fabs(r8.w - 3.0f) < 0.05f * 3.0f);
}

static void test_reset_y_orden_cero() {
    PID p = make_new();
    Wheel w; w.load = 20.0f;
    run(p, w, 8.0f, 2.0f, (float)OLD_OUT_MAX);
    p.reset();                                                        // lo que hace idleWheel con orden 0 / e-stop
    float u = p.compute(0.0f, 0.0f, DT);
    CHECK(std::fabs(u) < 1e-6f);                                      // sin integral vieja
    CHECK(p.apply_deadzone(u, 0.0f, 0.0f) == 0);
}

// ── Arranque con impulso (WheelKick.h) ───────────────────────────────────────────────────────────────────────────────
// Rueda con friccion ESTATICA: quieta, solo arranca con |pwm| >= breakaway; girando, la friccion es la de Wheel (40).
struct StickyWheel {
    Wheel wheel;
    float breakaway = 240.0f;
    bool  moving = false;
    void step(int pwm, float dt) {
        if (!moving && std::abs(pwm) < breakaway) { wheel.w = 0.0f; return; }
        moving = true;
        wheel.step(pwm, dt);
        if (std::fabs(wheel.w) < 0.05f && std::abs(pwm) < breakaway) { moving = false; wheel.w = 0.0f; }
    }
};

static WheelKickConfig kick_cfg(bool enabled = true) {                 // prendido para probarlo
    return WheelKickConfig{enabled, WHEEL_KICK_STUCK_RADS, WHEEL_KICK_STUCK_MS, WHEEL_KICK_MS,
                           WHEEL_KICK_MOVING_RADS, WHEEL_KICK_RETRY_WAIT_MS, WHEEL_KICK_I_PRELOAD_PWM};
}

static const float REF_ZERO = 0.02f;
static const uint32_t STEP_MS = 20;

struct KickLog { int first_kick_ms = -1; int first_move_ms = -1; int kick_cycles = 0; int max_kick_run_ms = 0;
                 int min_gap_ms = 1 << 30; int kicks = 0; int pwm_after_kick = 0; float w_end = 0.0f; };

static KickLog run_kick(PID& pid, WheelKick& k, StickyWheel& sw, float ref, int ms, bool enabled = true) {
    KickLog L;
    int run = 0, last_end = -1;
    bool prev_kick = false;
    for (int t = 0; t < ms; t += (int)STEP_MS) {
        int pwm = wheelStep(pid, k, enabled, ref, sw.wheel.w, DT, 1000u + (uint32_t)t, REF_ZERO,
                            (float)OLD_OUT_MAX, OLD_PWM_MAX);
        bool kicking = std::abs(pwm) == OLD_PWM_MAX && k.state() == WheelKick::KICK;
        if (kicking) {
            if (!prev_kick) {
                L.kicks++;
                if (L.first_kick_ms < 0) L.first_kick_ms = t;
                if (last_end >= 0) L.min_gap_ms = std::min(L.min_gap_ms, t - last_end);
                run = 0;
            }
            run += (int)STEP_MS;
            L.kick_cycles++;
            L.max_kick_run_ms = std::max(L.max_kick_run_ms, run);
        } else if (prev_kick) {
            last_end = t;
            if (L.pwm_after_kick == 0) L.pwm_after_kick = pwm;
        }
        prev_kick = kicking;
        sw.step(pwm, DT);
        if (sw.moving && L.first_move_ms < 0) L.first_move_ms = t;
    }
    L.w_end = sw.wheel.w;
    return L;
}

static void test_kick_trabada_impulso_y_vuelta_al_pid() {
    const float ref = 0.2f / 0.0925f;
    // sin impulso: el PID tarda en juntar los 240 de PWM que hacen falta para arrancar
    PID p0 = make_new(); WheelKick k0(kick_cfg(false)); StickyWheel s0; s0.wheel.load = 4.0f;
    KickLog L0 = run_kick(p0, k0, s0, ref, 6000);
    // con impulso
    PID p1 = make_new(); WheelKick k1(kick_cfg()); StickyWheel s1; s1.wheel.load = 4.0f;
    KickLog L1 = run_kick(p1, k1, s1, ref, 6000);
    std::printf("  impulso: arranca a los %d ms (sin impulso: %d ms), impulso de %d ms, PWM al volver al PID %d, "
                "w final %.2f (ref %.2f)\n", L1.first_move_ms, L0.first_move_ms, L1.max_kick_run_ms, L1.pwm_after_kick,
                L1.w_end, ref);
    CHECK(L0.kicks == 0);
    CHECK(L0.first_move_ms < 0 || L0.first_move_ms > 2000);
    CHECK(L1.first_kick_ms >= (int)WHEEL_KICK_STUCK_MS && L1.first_kick_ms <= (int)WHEEL_KICK_STUCK_MS + 2 * (int)STEP_MS);
    CHECK(L1.first_move_ms >= 0 && L1.first_move_ms <= L1.first_kick_ms + (int)STEP_MS);
    CHECK(L1.max_kick_run_ms <= (int)WHEEL_KICK_MS);                  // como mucho 300 ms (y nunca mas de 500)
    CHECK(L1.kicks == 1);                                             // arranco: no hay otro impulso
    // al volver, el PID arranca con el integral precargado (90), no cargado de mas
    CHECK(L1.pwm_after_kick > 0 && L1.pwm_after_kick <= OLD_PWM_MIN + (int)WHEEL_KICK_I_PRELOAD_PWM + 5);
    CHECK(std::fabs(L1.w_end - ref) < 0.05f * ref);                   // y sigue con el PID hasta la referencia
}

static void test_kick_no_se_destraba_reintenta_con_espera() {
    PID p = make_new(); WheelKick k(kick_cfg()); StickyWheel s; s.breakaway = 1000.0f;   // imposible
    KickLog L = run_kick(p, k, s, 2.0f, 3000);
    std::printf("  rueda que no se destraba: %d impulsos en 3 s, cada uno de %d ms, separados al menos %d ms\n",
                L.kicks, L.max_kick_run_ms, L.min_gap_ms);
    CHECK(L.kicks >= 3 && L.kicks <= 5);
    CHECK(L.max_kick_run_ms <= (int)WHEEL_KICK_MS);
    CHECK(L.min_gap_ms >= (int)WHEEL_KICK_RETRY_WAIT_MS);              // no se repite sin parar
    CHECK(L.kick_cycles * (int)STEP_MS < 3000 / 2);                   // menos de la mitad del tiempo a fondo
}

static void test_kick_referencia_cero_nunca() {
    PID p = make_new(); WheelKick k(kick_cfg()); StickyWheel s;
    for (float ref : {0.0f, 0.01f, -0.015f}) {                        // 0 y por debajo de DIFFDRIVE_REF_ZERO_RADS
        for (int t = 0; t < 2000; t += (int)STEP_MS) {
            int pwm = wheelStep(p, k, true, ref, 0.0f, DT, 5000u + (uint32_t)t, REF_ZERO, (float)OLD_OUT_MAX,
                                OLD_PWM_MAX);
            CHECK(pwm == 0);
            if (pwm != 0) break;
        }
    }
    CHECK(k.kicks() == 0 && k.state() == WheelKick::TRACK);
}

static void test_kick_deshabilitado_corta_en_el_acto() {
    // e-stop / levantado / timeout / bateria: enabled = false en el mismo ciclo -> 0
    PID p = make_new(); WheelKick k(kick_cfg()); StickyWheel s; s.breakaway = 1000.0f;
    uint32_t t = 0;
    int pwm = 0;
    for (; t < 1000 && k.state() != WheelKick::KICK; t += STEP_MS)
        pwm = wheelStep(p, k, true, 2.0f, 0.0f, DT, t, REF_ZERO, (float)OLD_OUT_MAX, OLD_PWM_MAX);
    CHECK(k.state() == WheelKick::KICK && pwm == OLD_PWM_MAX);
    pwm = wheelStep(p, k, false, 2.0f, 0.0f, DT, t, REF_ZERO, (float)OLD_OUT_MAX, OLD_PWM_MAX);
    CHECK(pwm == 0);                                                  // corte inmediato
    CHECK(k.state() == WheelKick::TRACK);
    // re-habilitado al ciclo siguiente: no retoma el impulso, vuelve a vigilar los 100 ms
    t += STEP_MS;
    pwm = wheelStep(p, k, true, 2.0f, 0.0f, DT, t, REF_ZERO, (float)OLD_OUT_MAX, OLD_PWM_MAX);
    CHECK(pwm != OLD_PWM_MAX && pwm < OLD_PWM_MAX);
    CHECK(std::fabs(i_term(p, 2.0f)) < 2.0f);                         // y el integral quedo en ~0 (no cargado)
}

static void test_kick_giros_y_sentidos() {
    // giro en el lugar: una rueda adelante y la otra atras; cada una con su impulso en su sentido
    PID pr = make_new(), pl = make_new();
    WheelKick kr(kick_cfg()), kl(kick_cfg());
    int seen_r = 0, seen_l = 0;
    for (uint32_t t = 0; t < 400; t += STEP_MS) {
        int a = wheelStep(pr, kr, true, 1.9f, 0.0f, DT, t, REF_ZERO, (float)OLD_OUT_MAX, OLD_PWM_MAX);
        int b = wheelStep(pl, kl, true, -1.9f, 0.0f, DT, t, REF_ZERO, (float)OLD_OUT_MAX, OLD_PWM_MAX);
        if (a == OLD_PWM_MAX) seen_r++;
        if (b == -OLD_PWM_MAX) seen_l++;
        CHECK(a >= 0 && b <= 0);                                      // nunca en contra del sentido pedido
    }
    CHECK(seen_r > 0 && seen_l > 0);
    // giro en arco: la rueda interior en ~0 (pivote) no recibe impulso; la exterior si
    PID pi = make_new(), po = make_new();
    WheelKick ki(kick_cfg()), ko(kick_cfg());
    int inner_nonzero = 0, outer_kick = 0;
    for (uint32_t t = 0; t < 400; t += STEP_MS) {
        int in = wheelStep(pi, ki, true, 0.003f, 0.0f, DT, t, REF_ZERO, (float)OLD_OUT_MAX, OLD_PWM_MAX);
        int out = wheelStep(po, ko, true, 3.7f, 0.0f, DT, t, REF_ZERO, (float)OLD_OUT_MAX, OLD_PWM_MAX);
        inner_nonzero += in != 0;
        outer_kick += out == OLD_PWM_MAX;
    }
    CHECK(inner_nonzero == 0 && outer_kick > 0);
    // arco con piso (arc_linear) y giro suave: las dos ruedas hacia adelante, las dos pueden recibir impulso
    WheelKick ka(kick_cfg());
    PID pa = make_new();
    int arc_kick = 0;
    for (uint32_t t = 0; t < 400; t += STEP_MS)
        arc_kick += wheelStep(pa, ka, true, 0.4f, 0.0f, DT, t, REF_ZERO, (float)OLD_OUT_MAX, OLD_PWM_MAX) == OLD_PWM_MAX;
    CHECK(arc_kick > 0);
}

static void test_kick_giro_en_el_lugar_rueda_arrastrada_hacia_atras() {
    // Giro a 1,5 rad/s: cada rueda pide +-1,5 * 0,1775 / 0,0925 = +-2,88 rad/s. Si la otra rueda la arrastra en contra
    // (-0,5 rad/s con referencia +2,88) no avanza en el sentido pedido: antes |w| = 0,5 >= 0,3 no contaba como trabada
    const float ref = 1.5f * 0.1775f / 0.0925f;
    PID p = make_new(); WheelKick k(kick_cfg());
    int kicked = 0;
    for (uint32_t t = 0; t < 400; t += STEP_MS) {
        int pwm = wheelStep(p, k, true, ref, -0.5f, DT, t, REF_ZERO, (float)OLD_OUT_MAX, OLD_PWM_MAX);
        kicked += pwm == OLD_PWM_MAX;
    }
    CHECK(kicked > 0);
    PID q = make_new(); WheelKick kq(kick_cfg());                     // la otra rueda, hacia atras, arrastrada adelante
    int kicked_back = 0;
    for (uint32_t t = 0; t < 400; t += STEP_MS)
        kicked_back += wheelStep(q, kq, true, -ref, 0.6f, DT, t, REF_ZERO, (float)OLD_OUT_MAX, OLD_PWM_MAX)
                       == -OLD_PWM_MAX;
    CHECK(kicked_back > 0);
    // girando bien en el sentido pedido (aunque lento respecto de la referencia): sin impulso, lo maneja el PID
    PID r = make_new(); WheelKick kr(kick_cfg());
    for (uint32_t t = 0; t < 600; t += STEP_MS)
        CHECK(wheelStep(r, kr, true, ref, 0.8f, DT, t, REF_ZERO, (float)OLD_OUT_MAX, OLD_PWM_MAX) != OLD_PWM_MAX);
    // impulso de giro de ROS (2,0 rad/s): las ruedas piden +-3,84 rad/s, el impulso por rueda igual en su sentido
    const float ref2 = 2.0f * 0.1775f / 0.0925f;
    PID a = make_new(), b = make_new(); WheelKick ka(kick_cfg()), kb(kick_cfg());
    bool both = false;
    for (uint32_t t = 0; t < 400; t += STEP_MS) {
        int pa = wheelStep(a, ka, true, ref2, 0.0f, DT, t, REF_ZERO, (float)OLD_OUT_MAX, OLD_PWM_MAX);
        int pb = wheelStep(b, kb, true, -ref2, 0.0f, DT, t, REF_ZERO, (float)OLD_OUT_MAX, OLD_PWM_MAX);
        both = both || (pa == OLD_PWM_MAX && pb == -OLD_PWM_MAX);
    }
    CHECK(both);
}

static void test_kick_sin_impulso_si_gira_o_esta_apagado() {
    PID p = make_new(); WheelKick k(kick_cfg());
    for (uint32_t t = 0; t < 1000; t += STEP_MS)                     // girando normalmente (piso)
        CHECK(wheelStep(p, k, true, 2.0f, 1.5f, DT, t, REF_ZERO, (float)OLD_OUT_MAX, OLD_PWM_MAX) != OLD_PWM_MAX);
    PID q = make_new(); WheelKick off(kick_cfg(false));
    for (uint32_t t = 0; t < 1000; t += STEP_MS)                     // flag apagado: nunca
        CHECK(wheelStep(q, off, true, 2.0f, 0.0f, DT, t, REF_ZERO, (float)OLD_OUT_MAX, OLD_PWM_MAX) != OLD_PWM_MAX);
    CHECK(k.kicks() == 0 && off.kicks() == 0);
    // cambio de sentido durante el impulso: se corta y se vuelve a vigilar en el sentido nuevo
    PID r = make_new(); WheelKick kk(kick_cfg());
    uint32_t t = 0;
    for (; t < 1000 && kk.state() != WheelKick::KICK; t += STEP_MS)
        wheelStep(r, kk, true, 2.0f, 0.0f, DT, t, REF_ZERO, (float)OLD_OUT_MAX, OLD_PWM_MAX);
    int pwm = wheelStep(r, kk, true, -2.0f, 0.0f, DT, t, REF_ZERO, (float)OLD_OUT_MAX, OLD_PWM_MAX);
    CHECK(pwm <= 0 && kk.state() == WheelKick::TRACK);
}

static void test_kick_constantes() {
    CHECK(!WHEEL_KICK_ENABLED);                                       // apagado en el firmware; el codigo se prueba igual
    CHECK(WHEEL_KICK_STUCK_MS == 100 && WHEEL_KICK_MS == 300 && WHEEL_KICK_RETRY_WAIT_MS == 300);
    CHECK(WHEEL_KICK_I_PRELOAD_PWM < WHEEL_PID_I_TERM_MAX);
}

int main() {
    test_constantes();
    test_prealimentacion_y_breakaway();
    test_tope_230_con_anti_windup();
    test_llega_a_la_referencia_con_carga();
    test_zona_muerta_y_tope();
    test_signo_sigue_a_la_referencia();
    test_anti_windup_en_el_tope_de_pwm();
    test_referencia_imposible_satura_en_255();
    test_pasto_llega_a_la_referencia_solo_con_el_tope_nuevo();
    test_anti_windup();
    test_reset_y_orden_cero();
    test_kick_constantes();
    test_kick_trabada_impulso_y_vuelta_al_pid();
    test_kick_no_se_destraba_reintenta_con_espera();
    test_kick_referencia_cero_nunca();
    test_kick_deshabilitado_corta_en_el_acto();
    test_kick_giros_y_sentidos();
    test_kick_sin_impulso_si_gira_o_esta_apagado();
    test_kick_giro_en_el_lugar_rueda_arrastrada_hacia_atras();
    std::printf("%d/%d comprobaciones OK\n", g_count - g_fail, g_count);
    return g_fail ? 1 : 0;
}
