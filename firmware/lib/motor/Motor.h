#ifndef MOTOR_H
#define MOTOR_H

#include <Arduino.h>
#include "pid.h"

#define MOTOR_PWM_FREQ 25000
#define MOTOR_PWM_RES  8

class Motor {
public:
    Motor(uint8_t pwm_a, uint8_t pwm_b, uint8_t ch_a, uint8_t ch_b,
          int pwm_min, int pwm_max,
          float kp, float ki, float kd,
          float dt, float integral_max_pwm);   // tope del termino integral [PWM]

    void  begin();
    void  setPWM(int pwm);
    void  stop();
    void  resetPID();   // integral y derivada a 0
    void  setOutputLimit(float limit);   // limite de salida del PID (anti-windup)
    int   applyDeadzone(float u, float ref, float meas);
    void  setFeedforward(float kff, int breakaway);   // ver PID::setFeedforward
    float compute(float ref_rads, float meas_rads, float dt);
    void  updateGains(float kp, float ki, float kd);
    PID&  pid() { return pid_; }   // para el paso de control con impulso (WheelKick.h)
    int   pwmMax() const { return pwm_max_; }

private:
    uint8_t pwm_a_;
    uint8_t pwm_b_;
    uint8_t ch_a_;
    uint8_t ch_b_;
    int     pwm_max_;
    PID     pid_;
};

#endif
