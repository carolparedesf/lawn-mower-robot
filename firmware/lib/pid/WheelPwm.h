// Ganancias y limites del PID de las ruedas de traccion (env mow_tasks y test_pid_vuelta). Sin Arduino: lo usan los
// tests de host. Valores de gonzalezf333 (2d5dccd), probados por el en el robot.
//
// Cadena: PWM = minimo + KFF*|ref| + PID, en el sentido de la referencia y recortado a WHEEL_PWM_MAX. Con la rueda quieta
// el minimo sube a WHEEL_BREAKAWAY. La salida del PID se limita a WHEEL_PID_OUT_MAX y, en el sentido de la referencia,
// a lo que quede hasta WHEEL_PWM_MAX (anti-windup, PID::compute).
#ifndef WHEEL_PWM_H
#define WHEEL_PWM_H

#include <stdint.h>

// PWM maximo que llega al driver (8 bits: 255 = 100 % de duty)
constexpr int WHEEL_PWM_MAX = 230;
// Ordenada de la prealimentacion por rueda (no es el umbral de friccion)
constexpr int WHEEL_PWM_MIN_DER = 40;
constexpr int WHEEL_PWM_MIN_IZQ = 65;
constexpr float WHEEL_KFF = 16.0f;        // PWM por rad/s
constexpr int WHEEL_BREAKAWAY = 110;      // PWM minimo con la rueda quieta (0 = apagado)
constexpr float WHEEL_KP = 12.0f;
constexpr float WHEEL_KI = 30.0f;
constexpr float WHEEL_KD = 0.0f;
constexpr int WHEEL_PID_OUT_MAX = 160;    // limite de la salida del PID
constexpr float WHEEL_PID_I_TERM_MAX = 100.0f;   // tope del termino integral (Ki*integral) [PWM]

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
constexpr float    WHEEL_KICK_I_PRELOAD_PWM  = 90.0f;   // termino integral al volver al PID (menor que su tope)

static_assert(WHEEL_KICK_MS <= 500, "el impulso dura como maximo 500 ms");
static_assert(WHEEL_KICK_I_PRELOAD_PWM >= 0.0f && WHEEL_KICK_I_PRELOAD_PWM <= WHEEL_PID_I_TERM_MAX,
              "la precarga del integral no puede pasar su tope");

static_assert(WHEEL_PWM_MAX > 0 && WHEEL_PWM_MAX <= 255, "WHEEL_PWM_MAX: 8 bits de resolucion (0..255)");
static_assert(WHEEL_PWM_MIN_DER >= 0 && WHEEL_PWM_MIN_DER < WHEEL_PWM_MAX, "minimo derecho fuera de rango");
static_assert(WHEEL_PWM_MIN_IZQ >= 0 && WHEEL_PWM_MIN_IZQ < WHEEL_PWM_MAX, "minimo izquierdo fuera de rango");
static_assert(WHEEL_BREAKAWAY >= 0 && WHEEL_BREAKAWAY < WHEEL_PWM_MAX, "breakaway fuera de rango");

#endif
