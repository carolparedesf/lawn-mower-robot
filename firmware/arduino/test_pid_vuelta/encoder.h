// Version para Arduino IDE de lib/encoder/encoder.h: misma interfaz, pero con
// interrupciones propias en lugar de la libreria ESP32Encoder (no hay que
// instalar nada). Cuenta 1 flanco por ciclo del canal A, igual que
// attachSingleEdge, asi que los ticks por vuelta (815/814) siguen valiendo.
#ifndef Encoder_h_
#define Encoder_h_
#include "Arduino.h"

class Encoder
{
	private:
		int counts_per_rev_ = -1;
		uint8_t pinA_, pinB_;
		volatile int32_t count_ = 0;
		int32_t prev_ticks_ = 0;
		static void IRAM_ATTR isr(void* arg) {
			Encoder* e = static_cast<Encoder*>(arg);
			e->count_ += digitalRead(e->pinB_) ? 1 : -1;
		}
	public:
		Encoder(int pinA, int pinB, int counts_per_rev, bool invert = false)
		{
			if (invert) { int tmp = pinA; pinA = pinB; pinB = tmp; }
			pinA_ = pinA; pinB_ = pinB;
			counts_per_rev_ = counts_per_rev;
		}
		// llamar en setup() (en el constructor global todavia no hay GPIO)
		void begin()
		{
			pinMode(pinA_, INPUT_PULLUP);
			pinMode(pinB_, INPUT_PULLUP);
			attachInterruptArg(digitalPinToInterrupt(pinA_), isr, this, RISING);
			prev_ticks_ = read();
		}
		float getRadPerSec(float dt)
		{
			int32_t ticks = read();
			int32_t delta_ticks = ticks - prev_ticks_;
			prev_ticks_ = ticks;
			return (2.0f * PI * delta_ticks) / (counts_per_rev_ * dt);
		}
		inline int32_t read()
		{
			noInterrupts(); int32_t c = count_; interrupts(); return c;
		}
		inline void write(int32_t p)
		{
			noInterrupts(); count_ = p; interrupts(); prev_ticks_ = p;
		}
};
#endif
