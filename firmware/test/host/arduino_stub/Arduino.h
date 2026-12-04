// Stub minimo de Arduino.h para compilar lib/pid en la PC (tests de host). Solo lo que usa pid.cpp.
#ifndef ARDUINO_STUB_H
#define ARDUINO_STUB_H
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#define PI 3.1415926535897932f
// reloj y PWM simulados (test_diffdrive.cpp)
inline unsigned long g_stub_micros = 0;
inline unsigned long micros() { return g_stub_micros; }
inline void ledcSetup(uint8_t, int, int) {}
inline void ledcAttachPin(uint8_t, uint8_t) {}
inline void ledcWrite(uint8_t, int) {}
template <typename T, typename L, typename H>
static inline T constrain(T x, L lo, H hi) { return x < (T)lo ? (T)lo : (x > (T)hi ? (T)hi : x); }
#endif
