// Tope de PWM de las ruedas de traccion (env mow_tasks, src/main_tasks.cpp). Sin Arduino: lo usan los tests de host.
//
// Cadena: salida del PID u en [-WHEEL_PID_OUT_MAX, WHEEL_PID_OUT_MAX] -> PID::apply_deadzone le suma WHEEL_PWM_MIN
// (con orden != 0) y recorta a WHEEL_PWM_MAX -> Motor::setPWM recorta otra vez a WHEEL_PWM_MAX -> ledcWrite (8 bits).
// Antes: salida del PID 160 + minimo 70 = 230 de 255, y el termino integral topeado en 80.
#ifndef WHEEL_PWM_H
#define WHEEL_PWM_H

// PWM maximo que llega al driver. 8 bits de resolucion (MOTOR_PWM_RES): 255 = 100 % de duty. CAMBIAR AQUI.
constexpr int WHEEL_PWM_MAX = 255;
// PWM minimo para vencer la friccion: se suma a la salida del PID cuando la orden no es 0.
constexpr int WHEEL_PWM_MIN = 70;
// Limite de la salida del PID: con el minimo sumado llega justo a WHEEL_PWM_MAX. Es tambien el umbral de saturacion
// del anti-windup (integracion condicional en PID::compute), asi coincide con la saturacion real del actuador.
constexpr int WHEEL_PID_OUT_MAX = WHEEL_PWM_MAX - WHEEL_PWM_MIN;
// Tope del termino integral (Ki * integral) [PWM]: toda la salida del PID. En el pasto el esfuerzo de regimen lo sostiene
// la integral (el termino P tiende a 0 con el error); con el tope en 80 la rueda no pasaba de 70 + 80 + P.
constexpr float WHEEL_PID_I_TERM_MAX = (float)WHEEL_PID_OUT_MAX;

static_assert(WHEEL_PWM_MAX > 0 && WHEEL_PWM_MAX <= 255, "WHEEL_PWM_MAX: 8 bits de resolucion (0..255)");
static_assert(WHEEL_PWM_MIN >= 0 && WHEEL_PWM_MIN < WHEEL_PWM_MAX, "WHEEL_PWM_MIN debe ser menor que WHEEL_PWM_MAX");

#endif
