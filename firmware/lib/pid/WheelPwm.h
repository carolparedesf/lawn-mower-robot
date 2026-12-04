// Tope de PWM de las ruedas de traccion (env mow_tasks, src/main_tasks.cpp). Sin Arduino: lo usan los tests de host.
//
// Cadena: salida del PID u en [-WHEEL_PID_OUT_MAX, WHEEL_PID_OUT_MAX] -> PID::apply_deadzone le suma WHEEL_PWM_MIN
// (con orden != 0) y recorta a WHEEL_PWM_MAX -> Motor::setPWM recorta otra vez a WHEEL_PWM_MAX -> ledcWrite (8 bits).
// Antes: salida del PID 160 + minimo 70 = 230 de 255, y el termino integral topeado en 80.
#ifndef WHEEL_PWM_H
#define WHEEL_PWM_H

#include <stdint.h>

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

// ── Arranque con impulso (kick), por rueda: lib/pid/WheelKick.h ─────────────────────────────────────────────────────
// Arrancar cuesta mas que mantenerse andando (friccion estatica, pasto). Si una rueda tiene referencia != 0 y esta
// trabada (no avanza en el sentido pedido: w * sentido < WHEEL_KICK_STUCK_RADS; en un giro en el lugar la otra rueda
// puede arrastrarla hacia atras) por WHEEL_KICK_STUCK_MS, recibe WHEEL_PWM_MAX en el sentido pedido durante
// WHEEL_KICK_MS o hasta que gira. Despues vuelve al PID con el termino integral precargado en WHEEL_KICK_I_PRELOAD_PWM;
// si sigue trabada espera WHEEL_KICK_RETRY_WAIT_MS (con el PID) antes de otro intento. Referencia 0 o accionamiento
// deshabilitado (e-stop, levantado, timeout de /cmd_vel, bateria baja): nunca hay impulso y se corta en el acto.
constexpr bool     WHEEL_KICK_ENABLED        = false;   // apagado: el arranque lo da el breakaway (no encimar los dos)
constexpr float    WHEEL_KICK_STUCK_RADS     = 0.3f;    // avance en el sentido pedido por debajo = trabada (2,8 cm/s)
constexpr uint32_t WHEEL_KICK_STUCK_MS       = 100;     // tiempo trabada antes del impulso
constexpr uint32_t WHEEL_KICK_MS             = 300;     // duracion maxima del impulso
constexpr float    WHEEL_KICK_MOVING_RADS    = 0.5f;    // el impulso termina antes si gira a min(esto, |ref|) en el sentido pedido
constexpr uint32_t WHEEL_KICK_RETRY_WAIT_MS  = 300;     // si sigue trabada: espera (con el PID) antes de otro intento
constexpr float    WHEEL_KICK_I_PRELOAD_PWM  = 90.0f;   // termino integral al volver al PID (no "cargado de mas": < 185)

static_assert(WHEEL_KICK_MS <= 500, "el impulso dura como maximo 500 ms");
static_assert(WHEEL_KICK_I_PRELOAD_PWM >= 0.0f && WHEEL_KICK_I_PRELOAD_PWM <= WHEEL_PID_I_TERM_MAX,
              "la precarga del integral no puede pasar su tope");

static_assert(WHEEL_PWM_MAX > 0 && WHEEL_PWM_MAX <= 255, "WHEEL_PWM_MAX: 8 bits de resolucion (0..255)");
static_assert(WHEEL_PWM_MIN >= 0 && WHEEL_PWM_MIN < WHEEL_PWM_MAX, "WHEEL_PWM_MIN debe ser menor que WHEEL_PWM_MAX");

#endif
