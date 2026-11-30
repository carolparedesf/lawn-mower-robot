// Stub minimo de Arduino.h para compilar lib/pid en la PC (tests de host). Solo lo que usa pid.cpp.
#ifndef ARDUINO_STUB_H
#define ARDUINO_STUB_H
#include <cmath>
#include <cstdlib>
template <typename T, typename L, typename H>
static inline T constrain(T x, L lo, H hi) { return x < (T)lo ? (T)lo : (x > (T)hi ? (T)hi : x); }
#endif
