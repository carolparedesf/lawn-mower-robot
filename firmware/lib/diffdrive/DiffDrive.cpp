#include "DiffDrive.h"

DiffDrive::DiffDrive(Motor& right, Motor& left,
                     Encoder& enc_right, Encoder& enc_left,
                     const DiffDriveConfig& cfg)
    : right_(right), left_(left),
      enc_right_(enc_right), enc_left_(enc_left),
      cfg_(cfg), cmd_v_(0), cmd_w_(0),
      wr_filt_(0), wl_filt_(0),
      pwm_r_(0), pwm_l_(0), pwm_limit_(DIFFDRIVE_PWM_LIMIT),
      kick_r_(WheelKickConfig{false, 0.3f, 100, 300, 0.5f, 300, 0.0f}),
      kick_l_(WheelKickConfig{false, 0.3f, 100, 300, 0.5f, 300, 0.0f}),
      buf_idx_(0), last_update_us_(0)
{
    odom_ = {0, 0, 0, 0, 0};
    memset(buf_r_, 0, sizeof(buf_r_));
    memset(buf_l_, 0, sizeof(buf_l_));
}

void DiffDrive::begin()
{
    right_.begin();
    left_.begin();
    // El PID satura en el mismo limite que se aplica a la salida (anti-windup)
    setPwmLimit(pwm_limit_);
}

void DiffDrive::setPwmLimit(int limit)
{
    pwm_limit_ = limit;
    right_.setOutputLimit((float)limit);
    left_.setOutputLimit((float)limit);
}

void DiffDrive::setKick(const WheelKickConfig& cfg)
{
    kick_r_.setConfig(cfg);
    kick_l_.setConfig(cfg);
}

void DiffDrive::setCmdVel(float linear_x, float angular_z)
{
    cmd_v_ = linear_x;
    cmd_w_ = angular_z;
}

void DiffDrive::stop()
{
    cmd_v_ = 0;
    cmd_w_ = 0;
    v_ramp_ = 0;
    w_ramp_ = 0;
    right_.stop();
    left_.stop();
    right_.resetPID();
    left_.resetPID();
    kick_r_.reset();
    kick_l_.reset();
    pwm_r_ = 0;
    pwm_l_ = 0;
}

void DiffDrive::update(bool drive_enabled)
{
    // ── dt real (micros) ────────────────────────────
    unsigned long now_us = micros();
    float dt_real = (now_us - last_update_us_) * 1e-6f;
    bool  first   = (last_update_us_ == 0);

    // Llamada demasiado seguida: esperar (los ticks se acumulan al siguiente)
    if (!first && dt_real < DIFFDRIVE_DT_MIN_S) return;
    last_update_us_ = now_us ? now_us : 1;

    // Primera llamada o lazo detenido: consumir los ticks acumulados y no
    // controlar este ciclo (dividirlos por un dt inventado daria un pico).
    if (first || dt_real > DIFFDRIVE_DT_MAX_S) {
        enc_right_.getRadPerSec(1.0f);
        enc_left_.getRadPerSec(1.0f);
        if (!drive_enabled) {
            v_ramp_ = 0;
            w_ramp_ = 0;
            pwm_r_ = idleWheel(right_, kick_r_);
            pwm_l_ = idleWheel(left_, kick_l_);
        }
        return;
    }
    // ── Cinemática inversa ──────────────────────────
    if (drive_enabled) {
        v_ramp_ = rampUp(v_ramp_, cmd_v_, DIFFDRIVE_ACCEL_MAX * dt_real);
        w_ramp_ = rampUp(w_ramp_, cmd_w_, DIFFDRIVE_ALPHA_MAX * dt_real);
    } else {
        v_ramp_ = 0.0f;
        w_ramp_ = 0.0f;
    }
    float vr = v_ramp_ + (cfg_.base_width * 0.5f) * w_ramp_;
    float vl = v_ramp_ - (cfg_.base_width * 0.5f) * w_ramp_;

    float wr_ref = vr / cfg_.wheel_radius;
    float wl_ref = vl / cfg_.wheel_radius;

    // ── Leer encoders via librería Encoder ──────────
    float wr_raw = enc_right_.getRadPerSec(dt_real);
    float wl_raw = enc_left_.getRadPerSec(dt_real);

    // ── Filtro media móvil ──────────────────────────
    buf_idx_++;
    wr_filt_ = movingAvg(buf_r_, wr_raw);
    wl_filt_ = movingAvg(buf_l_, wl_raw);

    // ── PID (o impulso de arranque) por rueda ───────
    // Orden 0 (o accionamiento deshabilitado: e-stop, levantado, timeout,
    // bateria baja): PWM 0, integral 0 y sin impulso, en este mismo ciclo. El
    // PWM minimo (zona muerta) solo se aplica cuando la orden no es 0.
    const uint32_t now_ms = now_us / 1000u;
    pwm_r_ = driveWheel(right_, kick_r_, drive_enabled, wr_ref, wr_filt_, dt_real, now_ms);
    pwm_l_ = driveWheel(left_, kick_l_, drive_enabled, wl_ref, wl_filt_, dt_real, now_ms);

    // ── Odometría ────────────────────────────────────
    updateOdometry(wr_filt_ * cfg_.wheel_radius,
                   wl_filt_ * cfg_.wheel_radius,
                   dt_real);
}

// Subir de a max_step; bajar en el acto. Al cambiar de sentido: a 0 ya y desde ahi con rampa.
float DiffDrive::rampUp(float current, float target, float max_step)
{
    if (current * target < 0.0f) current = 0.0f;
    if (fabsf(target) <= fabsf(current)) return target;
    return current + constrain(target - current, -max_step, max_step);
}

int DiffDrive::driveWheel(Motor& m, WheelKick& k, bool enabled, float ref, float meas, float dt, uint32_t now_ms)
{
    int pwm = wheelStep(m.pid(), k, enabled, ref, meas, dt, now_ms,
                        DIFFDRIVE_REF_ZERO_RADS, (float)pwm_limit_, m.pwmMax());
    if (pwm == 0) m.stop();
    else          m.setPWM(pwm);
    return pwm;
}

int DiffDrive::idleWheel(Motor& m, WheelKick& k)
{
    m.stop();
    m.resetPID();
    k.reset();
    return 0;
}

void DiffDrive::updateOdometry(float vr_ms, float vl_ms, float dt)
{
    float vx = (vr_ms + vl_ms) / 2.0f;
    float wz = (vr_ms - vl_ms) / cfg_.base_width;

    float dtheta = wz * dt;
    float dx     = vx * cosf(odom_.theta + dtheta / 2.0f) * dt;
    float dy     = vx * sinf(odom_.theta + dtheta / 2.0f) * dt;

    odom_.x     += dx;
    odom_.y     += dy;
    odom_.theta += dtheta;
    odom_.vx     = vx;
    odom_.wz     = wz;

    while (odom_.theta >  PI) odom_.theta -= 2.0f * PI;
    while (odom_.theta < -PI) odom_.theta += 2.0f * PI;
}

float DiffDrive::movingAvg(float* buf, float val)
{
    buf[buf_idx_ % DIFFDRIVE_FILT_N] = val;
    float sum = 0;
    for (int i = 0; i < DIFFDRIVE_FILT_N; i++) sum += buf[i];
    return sum / DIFFDRIVE_FILT_N;
}
