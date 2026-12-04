// codigo .cpp
#include "Arduino.h"
#include "pid.h"

// Constructor
PID::PID(int min_pwm, int max_pwm, float kp, float ki, float kd, float dt, float integral_max_pwm):
	minPWM_(min_pwm),
	maxPWM_(max_pwm),
	kp_(kp),
	ki_(ki),
	kd_(kd),
	dt_(dt),
	integralMaxPwm_(integral_max_pwm),
	integralMax_(0.0f),
	outLimit_((float)max_pwm),
	integral_(0.0f),
	derivative_(0.0f),
	prev_measured_(0.0f),
	has_prev_(false)
{
	updateIntegralLimit();
}

// tope de la integral [rad] para que Ki*integral no supere integralMaxPwm_
void PID::updateIntegralLimit()
{
	integralMax_ = (ki_ > 0.0f) ? (integralMaxPwm_ / ki_) : 0.0f;
}

void PID::setOutputLimit(float limit)
{
	outLimit_ = limit;
}

// compute - calcula salida del PID con el dt real medido [s]
// (el llamador no lo invoca con orden 0: ahi hace PWM 0 + reset())
float PID::compute(float reference, float measured, float dt)
{
	if (dt <= 0.0f) dt = dt_;   // dt_ nominal solo como respaldo
	float error = reference - measured;

	// Acción derivativa sobre la medida (0 en la primera muestra tras reset)
	derivative_ = has_prev_ ? (measured - prev_measured_) / dt : 0.0f;
	prev_measured_ = measured;
	has_prev_ = true;

	float p = kp_ * error;
	float d = kd_ * derivative_;

	// Integral candidata, limitada para que su termino no pase de integralMaxPwm_
	float integral_new = constrain(integral_ + error * dt, -integralMax_, integralMax_);

	// Limites de la salida. En el sentido de la referencia no puede pasar de lo que
	// queda hasta maxPWM_ despues del minimo: asi el anti-windup satura donde satura
	// el actuador.
	float room = fmaxf(0.0f, maxPWM_ - feedforward(reference, measured));
	float hi = (reference > 0.0f) ? fminf(outLimit_, room) : outLimit_;
	float lo = (reference < 0.0f) ? -fminf(outLimit_, room) : -outLimit_;

	// Anti-windup (integracion condicional): si con la integral candidata la salida
	// pasa el limite y el error empuja hacia esa saturacion, se integra SOLO hasta
	// que la salida toque el limite (antes se descartaba el paso entero y la salida
	// quedaba un escalon por debajo del tope: 184 de 185 -> PWM 253 de 255).
	// Nunca se integra mas alla ni se descarga la integral por esto.
	float out_unsat = p + ki_ * integral_new + d;
	bool pushing_sat = (out_unsat > hi && error > 0.0f) || (out_unsat < lo && error < 0.0f);
	if (!pushing_sat) {
		integral_ = integral_new;
	} else if (ki_ > 0.0f) {
		float edge = ((error > 0.0f ? hi : lo) - p - d) / ki_;   // integral con salida = limite
		if (error > 0.0f)
			integral_ = fmaxf(integral_, fminf(integral_new, edge));
		else
			integral_ = fminf(integral_, fmaxf(integral_new, edge));
		integral_ = constrain(integral_, -integralMax_, integralMax_);
	}

	float out = p + ki_ * integral_ + d;
	return constrain(out, lo, hi);
}

float PID::feedforward(float ref, float meas) const
{
	float ff = minPWM_ + kff_ * fabsf(ref);
	// Golpe de arranque: con la rueda quieta (friccion estatica > dinamica)
	if (breakaway_ > 0 && fabsf(meas) < 0.3f && ff < breakaway_) ff = (float)breakaway_;
	return ff;
}

void PID::setFeedforward(float kff, int breakaway)
{
	kff_ = kff;
	breakaway_ = breakaway;
}

// Suma el minimo para vencer la friccion en el sentido de la REFERENCIA. Antes el
// signo salia de la salida del PID: con la rueda apenas por encima de la referencia
// el PWM saltaba de +min a -min (reversa). Ahora el PID solo puede bajarlo hasta 0.
int PID::apply_deadzone(float out, float ref, float meas)
{
	if (ref == 0.0f) return 0;
	float ff = feedforward(ref, meas);
	if (ref > 0.0f) return constrain((int)(out + ff), 0, maxPWM_);
	return constrain((int)(out - ff), -maxPWM_, 0);
}

// limpia estado interno del controlador
void PID::reset()
{
	integral_ = 0.0f;
	prev_measured_ = 0.0f;
	has_prev_ = false;
}

// termino integral fijo (p. ej. al volver del arranque con impulso); la derivada arranca de cero
void PID::preloadIntegralPwm(float i_term_pwm)
{
	integral_ = (ki_ > 0.0f) ? constrain(i_term_pwm / ki_, -integralMax_, integralMax_) : 0.0f;
}

// ajuste en tiempo real de ganancias
void PID::updateConstants(float kp, float ki, float kd)
{
    kp_ = kp;
    ki_ = ki;
    kd_ = kd;
	updateIntegralLimit();
	reset();
}