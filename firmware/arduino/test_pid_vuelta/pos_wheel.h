// Estado de una rueda en el modo posicion de test_pid_vuelta.
// Va en un .h porque el Arduino IDE genera los prototipos de funciones
// arriba del .ino, antes de cualquier struct definido ahi.
#ifndef POS_WHEEL_H
#define POS_WHEEL_H
#include "Motor.h"
#include "encoder.h"
struct PosWheel {
    Motor& m; Encoder& e; int tpr; int32_t start; float buf[4]; int idx; bool done;
    float w; int pwm; float ref;
};
#endif
