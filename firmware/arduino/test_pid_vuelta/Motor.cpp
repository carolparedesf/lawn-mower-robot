#include "Motor.h"

// Arduino-ESP32 core 3.x: ledcWrite recibe el PIN; core 2.x recibe el CANAL
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
#define LEDC_W(pin, ch, duty) ledcWrite((pin), (duty))
#else
#define LEDC_W(pin, ch, duty) ledcWrite((ch), (duty))
#endif

Motor::Motor(uint8_t pwm_a, uint8_t pwm_b, uint8_t ch_a, uint8_t ch_b,
             int pwm_min, int pwm_max,
             float kp, float ki, float kd,
             float dt, float integral_max_pwm)
    : pwm_a_(pwm_a), pwm_b_(pwm_b), 
      ch_a_(ch_a), ch_b_(ch_b), 
      pwm_max_(pwm_max),
      pid_(pwm_min, pwm_max, kp, ki, kd, dt, integral_max_pwm)
{}

void Motor::setOutputLimit(float limit)
{
    pid_.setOutputLimit(limit);
}

void Motor::begin()
{
    /*ledcAttach(pwm_a_, MOTOR_PWM_FREQ, MOTOR_PWM_RES);
    ledcAttach(pwm_b_, MOTOR_PWM_FREQ, MOTOR_PWM_RES);*/
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttachChannel(pwm_a_, MOTOR_PWM_FREQ, MOTOR_PWM_RES, ch_a_);
    ledcAttachChannel(pwm_b_, MOTOR_PWM_FREQ, MOTOR_PWM_RES, ch_b_);
#else
    ledcSetup(ch_a_, MOTOR_PWM_FREQ, MOTOR_PWM_RES);
    ledcAttachPin(pwm_a_, ch_a_);
    ledcSetup(ch_b_, MOTOR_PWM_FREQ, MOTOR_PWM_RES);
    ledcAttachPin(pwm_b_, ch_b_);
#endif
    stop();
}

void Motor::setPWM(int pwm)
{
    pwm = constrain(pwm, -pwm_max_, pwm_max_);
    if (pwm > 0) {
        LEDC_W(pwm_a_, ch_a_, pwm);
        LEDC_W(pwm_b_, ch_b_, 0);
    } else if (pwm < 0) {
        LEDC_W(pwm_a_, ch_a_, 0);
        LEDC_W(pwm_b_, ch_b_, abs(pwm));
    } else {
        stop();
    }
}

void Motor::stop()
{
    LEDC_W(pwm_a_, ch_a_, 0);
    LEDC_W(pwm_b_, ch_b_, 0);
}

void Motor::resetPID()
{
    pid_.reset();
}

float Motor::compute(float ref_rads, float meas_rads, float dt)
{
    return pid_.compute(ref_rads, meas_rads, dt);
}

int Motor::applyDeadzone(float u, float ref, float meas)
{
    return pid_.apply_deadzone(u, ref, meas);
}

void Motor::setFeedforward(float kff, int breakaway)
{
    pid_.setFeedforward(kff, breakaway);
}

void Motor::updateGains(float kp, float ki, float kd)
{
    pid_.updateConstants(kp, ki, kd);
}
