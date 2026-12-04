#ifndef DIFFDRIVE_H
#define DIFFDRIVE_H

#include <Arduino.h>
#include "Motor.h"
#include "encoder.h"
#include "WheelKick.h"

#define DIFFDRIVE_FILT_N    4
// Limite por defecto de la salida del PID (antes de sumar el PWM minimo). main_tasks.cpp lo cambia con setPwmLimit()
// (WheelPwm.h); main.cpp (env mow) sigue con este valor.
#define DIFFDRIVE_PWM_LIMIT 160
// Referencia de rueda por debajo de este valor (rad/s) se considera "orden 0"
#define DIFFDRIVE_REF_ZERO_RADS 0.02f
// Ventana valida para el dt real (s): por debajo se espera al siguiente ciclo,
// por encima el lazo estuvo detenido y se resincroniza sin controlar.
#define DIFFDRIVE_DT_MIN_S 0.005f
#define DIFFDRIVE_DT_MAX_S 0.25f
// Rampa de la referencia, SOLO al acelerar (valores de gonzalezf333). Frenar es inmediato, aunque quede giro.
#define DIFFDRIVE_ACCEL_MAX  0.6f   // m/s^2  (0 -> 0.5 m/s en ~0.8 s)
#define DIFFDRIVE_ALPHA_MAX  3.0f   // rad/s^2

struct DiffDriveConfig {
    float wheel_radius;  // m
    float base_width;    // m
    float dt;            // s
};

struct Odometry {
    float x;      // m
    float y;      // m
    float theta;  // rad
    float vx;     // m/s
    float wz;     // rad/s
};

class DiffDrive {
public:
    DiffDrive(Motor& right, Motor& left,
              Encoder& enc_right, Encoder& enc_left,
              const DiffDriveConfig& cfg);

    void begin();
    // Limite de la salida del PID de cada rueda (y del anti-windup). Se puede llamar antes o despues de begin().
    void setPwmLimit(int limit);
    int  pwmLimit() const { return pwm_limit_; }
    // Arranque con impulso por rueda (WheelKick.h). Apagado por defecto (main.cpp / env mow); main_tasks.cpp lo prende.
    void setKick(const WheelKickConfig& cfg);
    const WheelKick& rightKick() const { return kick_r_; }
    const WheelKick& leftKick()  const { return kick_l_; }
    void setCmdVel(float linear_x, float angular_z);
    float getVRef() const { return v_ramp_; }   // orden despues de la rampa
    float getWRef() const { return w_ramp_; }
    void stop();
    // drive_enabled = false (agente caido, e-stop, bateria baja...): PWM 0 e
    // integral 0, pero se siguen leyendo encoders y la odometria.
    void update(bool drive_enabled = true);

    Odometry getOdometry()   const { return odom_; }
    float    getRightSpeed() const { return wr_filt_; }
    float    getLeftSpeed()  const { return wl_filt_; }
    int      getRightPWM()   const { return pwm_r_; }
    int      getLeftPWM()    const { return pwm_l_; }

private:
    Motor&          right_;
    Motor&          left_;
    Encoder&        enc_right_;
    Encoder&        enc_left_;
    DiffDriveConfig cfg_;
    Odometry        odom_;

    float cmd_v_;
    float cmd_w_;
    float v_ramp_ = 0.0f;
    float w_ramp_ = 0.0f;
    float wr_filt_;
    float wl_filt_;
    int   pwm_r_;
    int   pwm_l_;
    int   pwm_limit_;
    WheelKick kick_r_;
    WheelKick kick_l_;

    float buf_r_[DIFFDRIVE_FILT_N];
    float buf_l_[DIFFDRIVE_FILT_N];
    int   buf_idx_;
    
    unsigned long last_update_us_;

    int   driveWheel(Motor& m, WheelKick& k, bool enabled, float ref, float meas, float dt, uint32_t now_ms);
    int   idleWheel(Motor& m, WheelKick& k);
    static float rampUp(float current, float target, float max_step);
    float movingAvg(float* buf, float val);
    void  updateOdometry(float vr_ms, float vl_ms, float dt);
};

#endif
