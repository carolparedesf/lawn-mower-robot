// codigo .h
#ifndef PID_H
#define PID_H
#include "Arduino.h"
class PID
{
	public:
		// integral_max_pwm: tope del TERMINO integral (Ki*integral) en unidades de PWM
		PID(int min_pwm, int max_pwm, float kp, float ki, float kd, float dt, float integral_max_pwm);
		float compute(float reference, float measured, float dt);   // dt real [s]
		// PWM final: salida del PID + minimo EN EL SENTIDO DE LA REFERENCIA (nunca en contra)
		int apply_deadzone(float out, float ref, float meas);
		// Prealimentacion: minimo = pwm_min + kff*|ref|. breakaway: minimo mientras la rueda esta quieta. 0, 0 = apagado
		void setFeedforward(float kff, int breakaway);
		void reset();
		// Fija el termino integral (Ki*integral) en `i_term_pwm` [PWM], acotado a su tope (arranque con impulso).
		void preloadIntegralPwm(float i_term_pwm);
		void updateConstants(float kp, float ki, float kd);
		// Limite de la salida de compute(); se usa para detectar saturacion
		void setOutputLimit(float limit);
	private:
		void updateIntegralLimit();
		// PWM que se suma a la salida del PID en el sentido de la referencia
		float feedforward(float ref, float meas) const;
		int minPWM_;
		int maxPWM_;
		float kp_;
		float ki_;
		float kd_;
		float dt_;
		float integralMaxPwm_;   // tope del termino integral [PWM]
		float integralMax_;      // tope de la integral [rad], = integralMaxPwm_/ki_
		float outLimit_;
		float integral_;
		float derivative_;
		float prev_measured_;
		bool  has_prev_;
		float kff_ = 0.0f;
		int   breakaway_ = 0;
};
#endif
