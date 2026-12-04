// Arranque con impulso (kick) de UNA rueda y el paso de control completo de la rueda (impulso o PID). Sin Arduino:
// se testea en la PC (test/host/test_pid.cpp). Lo usa DiffDrive (env mow_tasks); constantes en WheelPwm.h.
#ifndef WHEEL_KICK_H
#define WHEEL_KICK_H

#include <math.h>
#include <stdint.h>

struct WheelKickConfig {
    bool     enabled;
    float    stuck_rads;      // avance en el sentido pedido (w * sentido) < esto = trabada
    uint32_t stuck_ms;        // trabada este tiempo -> impulso
    uint32_t kick_ms;         // duracion maxima del impulso
    float    moving_rads;     // gira a min(esto, |ref|) en el sentido pedido -> fin del impulso
    uint32_t retry_wait_ms;   // espera antes de otro intento si no se destrabo
    float    i_preload_pwm;   // termino integral al volver al PID
};

class WheelKick {
public:
    enum State : uint8_t { TRACK, KICK, WAIT };

    explicit WheelKick(const WheelKickConfig& cfg) : cfg_(cfg) {}

    void setConfig(const WheelKickConfig& cfg) { cfg_ = cfg; reset(); }
    const WheelKickConfig& config() const { return cfg_; }

    // Referencia 0, accionamiento deshabilitado o cambio de sentido: vuelve a vigilar desde cero.
    void reset() { state_ = TRACK; stuck_since_ = 0; has_stuck_ = false; dir_ = 0; ended_ = false; }

    // Un paso con la referencia (rad/s, != 0) y la medida. Devuelve el sentido del impulso (+1 / -1) o 0 (usar el PID).
    // ended() queda true en el paso en que termina un impulso (para precargar el integral).
    int update(float ref, float meas, uint32_t now_ms)
    {
        ended_ = false;
        const int dir = ref > 0.0f ? 1 : (ref < 0.0f ? -1 : 0);
        if (!cfg_.enabled || dir == 0) { reset(); return 0; }
        if (dir != dir_) { reset(); dir_ = dir; }            // otro sentido pedido: otra deteccion

        // Trabada = no avanza en el sentido pedido. En un giro en el lugar la otra rueda puede arrastrarla hacia atras
        // (|w| grande pero en contra): con |w| < umbral eso no contaba como trabada y no habia impulso.
        const bool stuck = meas * dir < cfg_.stuck_rads;
        const float exit_speed = fminf(cfg_.moving_rads, fabsf(ref));
        const bool moving = meas * dir >= exit_speed;

        switch (state_) {
        case KICK:
            if (moving || (uint32_t)(now_ms - since_) >= cfg_.kick_ms) {
                ended_ = true;
                kicks_++;
                if (moving) { state_ = TRACK; has_stuck_ = false; }
                else        { state_ = WAIT; since_ = now_ms; }
                return 0;
            }
            return dir;
        case WAIT:
            if ((uint32_t)(now_ms - since_) < cfg_.retry_wait_ms) return 0;
            state_ = TRACK;
            has_stuck_ = false;
            // y sigue vigilando en este mismo paso
            [[fallthrough]];
        case TRACK:
        default:
            if (!stuck) { has_stuck_ = false; return 0; }
            if (!has_stuck_) { has_stuck_ = true; stuck_since_ = now_ms; return 0; }
            if ((uint32_t)(now_ms - stuck_since_) >= cfg_.stuck_ms) {
                state_ = KICK;
                since_ = now_ms;
                return dir;
            }
            return 0;
        }
    }

    State state() const { return state_; }
    bool  ended() const { return ended_; }
    int   direction() const { return dir_; }
    uint32_t kicks() const { return kicks_; }      // impulsos terminados (diagnostico / tests)

private:
    WheelKickConfig cfg_;
    State    state_ = TRACK;
    uint32_t since_ = 0;          // inicio del impulso o de la espera
    uint32_t stuck_since_ = 0;
    bool     has_stuck_ = false;
    int      dir_ = 0;
    bool     ended_ = false;
    uint32_t kicks_ = 0;
};

// Paso de control de una rueda: PWM a aplicar (con signo). PidT necesita compute(ref, meas, dt), apply_deadzone(u, ref, meas),
// reset() y preloadIntegralPwm(pwm) (la clase PID de lib/pid).
//   - deshabilitado (e-stop, levantado, timeout, bateria) o |ref| < ref_zero: PWM 0, integral 0 y sin impulso. Si habia
//     un impulso en curso se corta en este mismo paso.
//   - impulso: +-pwm_max, con el PID en reset (no acumula mientras tanto).
//   - al terminar el impulso: integral precargado (en el sentido pedido) y vuelve el PID.
template <typename PidT>
int wheelStep(PidT& pid, WheelKick& kick, bool enabled, float ref, float meas, float dt, uint32_t now_ms,
              float ref_zero, float out_limit, int pwm_max)
{
    if (!enabled || fabsf(ref) < ref_zero) {
        kick.reset();
        pid.reset();
        return 0;
    }
    const int dir = kick.update(ref, meas, now_ms);
    if (dir != 0) {
        pid.reset();
        return dir * pwm_max;
    }
    if (kick.ended()) {
        pid.reset();
        pid.preloadIntegralPwm(kick.direction() * kick.config().i_preload_pwm);
    }
    float u = pid.compute(ref, meas, dt);
    if (u > out_limit) u = out_limit;
    if (u < -out_limit) u = -out_limit;
    return pid.apply_deadzone(u, ref, meas);
}

#endif
