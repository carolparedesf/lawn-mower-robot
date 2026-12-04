// ============================================================================
// test_pwm_min: calibra el PWM minimo de cada rueda, SIN micro-ROS.
//
// Para cada rueda y sentido sube el PWM de a PASO hasta que el encoder
// detecta movimiento (PWM de ARRANQUE), lo sostiene un momento y despues lo
// baja hasta que la rueda se frena (PWM de PARADA). Repite REPS veces y
// muestra el promedio. Mismos pines y canales que main_tasks.cpp.
//
// Uso: monitor serie a 115200, enviar una letra:
//   a = test completo (las dos ruedas, los dos sentidos)
//   d = solo rueda derecha     i = solo rueda izquierda
//   cualquier tecla durante el test = PARAR (o tocar un bumper)
//
// Sirve tanto para PlatformIO (env test_pwm_min) como para Arduino IDE
// (copiar este archivo como test_pwm_min.ino). No usa librerias externas.
// ============================================================================
#include <Arduino.h>

// ── Pines (iguales a main_tasks.cpp) ────────────────────────────────────────
struct Wheel {
    const char* name;
    uint8_t pwm_a, pwm_b;     // puente H
    uint8_t ch_a, ch_b;       // canales LEDC (core 2.x)
    uint8_t enc_a, enc_b;     // encoder (A = pin con interrupcion)
    volatile int32_t count;
};

// Izquierda: main_tasks usa invert=true -> se intercambian A y B
Wheel wheels[2] = {
    {"DERECHA",   18, 19, 0, 1, 25, 13, 0},
    {"IZQUIERDA", 26, 27, 2, 3, 33, 32, 0},
};

// ── Resto de conexiones de la ESP32 (main_tasks.cpp) ──────────────────────
// Se dejan en estado seguro y sin usar, salvo los bumpers que abortan el test.
#define BUZZER_PIN 2                                  // salida, en LOW
#define SONAR_TRIG 15                                 // salida, en LOW (no dispara)
const uint8_t SONAR_ECHO[3]  = {35, 34, 36};          // solo entrada
const uint8_t BUMPER_PINS[5] = {17, 16, 23, 5, 4};    // INPUT_PULLUP, LOW = apretado
const char*   BUMPER_NAMES[5] = {"FL", "FR", "L", "R", "B"};
// I2C 21/22 (INA228 + OLED): no se tocan.
// Motores de corte: los maneja la Pi (nodo cutting_motors), no la ESP32;
// con la Pi sin el launch corriendo no reciben ordenes.
#define PWM_FREQ   25000
#define PWM_RES    8

// ── Parametros del barrido ──────────────────────────────────────────────────
const int   PWM_START     = 40;    // desde donde empieza a subir
const int   PWM_LIMIT     = 230;   // nunca pasa de aca
const int   PASO          = 2;     // incremento por escalon
int         STEP_MS       = 150;   // duracion de cada escalon (cambiar con t<ms>)
// "se mueve" = mas de ~0.5 rad/s, se escala con STEP_MS (10 ticks en 150 ms)
int moveTicks() { return max(3, 10 * STEP_MS / 150); }
const int   HOLD_MS       = 800;   // tiempo girando antes de bajar
const int   REPS          = 3;     // repeticiones por rueda y sentido
const int   PAUSE_MS      = 1500;  // pausa entre corridas (que se detenga bien)

// ── Encoders por interrupcion ───────────────────────────────────────────────
void IRAM_ATTR isr_der() { wheels[0].count += digitalRead(wheels[0].enc_b) ? 1 : -1; }
void IRAM_ATTR isr_izq() { wheels[1].count += digitalRead(wheels[1].enc_b) ? 1 : -1; }

int32_t readCount(Wheel& w) {
    noInterrupts(); int32_t c = w.count; interrupts(); return c;
}

// ── PWM compatible con core 2.x y 3.x ───────────────────────────────────────
void pwmInit(uint8_t pin, uint8_t ch) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttachChannel(pin, PWM_FREQ, PWM_RES, ch);
#else
    ledcSetup(ch, PWM_FREQ, PWM_RES);
    ledcAttachPin(pin, ch);
#endif
}
void pwmWrite(uint8_t pin, uint8_t ch, int duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcWrite(pin, duty);
#else
    ledcWrite(ch, duty);
#endif
}

void setPWM(Wheel& w, int pwm) {        // igual que Motor::setPWM
    pwm = constrain(pwm, -PWM_LIMIT, PWM_LIMIT);
    if (pwm > 0)      { pwmWrite(w.pwm_a, w.ch_a, pwm);  pwmWrite(w.pwm_b, w.ch_b, 0); }
    else if (pwm < 0) { pwmWrite(w.pwm_a, w.ch_a, 0);    pwmWrite(w.pwm_b, w.ch_b, -pwm); }
    else              { pwmWrite(w.pwm_a, w.ch_a, 0);    pwmWrite(w.pwm_b, w.ch_b, 0); }
}
void stopAll() { setPWM(wheels[0], 0); setPWM(wheels[1], 0); }

// ── Abortar con cualquier tecla o con un bumper ─────────────────────────────
bool aborted = false;
bool bumper_at_start[5];   // los que ya estaban apretados (ej. sensor de levante) se ignoran
void snapshotBumpers() {
    for (int i = 0; i < 5; i++) bumper_at_start[i] = (digitalRead(BUMPER_PINS[i]) == LOW);
}
bool checkAbort() {
    if (Serial.available()) { while (Serial.available()) Serial.read(); aborted = true; }
    for (int i = 0; i < 5 && !aborted; i++) {
        if (!bumper_at_start[i] && digitalRead(BUMPER_PINS[i]) == LOW) {
            stopAll();
            Serial.printf("\n*** Bumper %s apretado ***", BUMPER_NAMES[i]);
            aborted = true;
        }
    }
    if (aborted) stopAll();
    return aborted;
}
// espera ms y devuelve los ticks contados en ese tiempo
int32_t stepTicks(Wheel& w, int ms) {
    int32_t c0 = readCount(w);
    uint32_t t0 = millis();
    while (millis() - t0 < (uint32_t)ms) { if (checkAbort()) return 0; delay(5); }
    return readCount(w) - c0;
}

// ── Una corrida: devuelve arranque y parada (o -1 si no se movio) ──────────
void sweep(Wheel& w, int sign, int& arranque, int& parada, int& signo_enc) {
    arranque = -1; parada = -1; signo_enc = 0;
    int pwm = PWM_START;
    // subida
    while (pwm <= PWM_LIMIT) {
        setPWM(w, sign * pwm);
        int32_t t = stepTicks(w, STEP_MS);
        if (aborted) return;
        if (abs(t) >= moveTicks()) { arranque = pwm; signo_enc = (t > 0) ? 1 : -1; break; }
        pwm += PASO;
    }
    if (arranque < 0) { setPWM(w, 0); return; }
    // sostener girando
    stepTicks(w, HOLD_MS);
    if (aborted) return;
    // bajada
    while (pwm > 0) {
        pwm -= PASO;
        setPWM(w, sign * pwm);
        int32_t t = stepTicks(w, STEP_MS);
        if (aborted) return;
        if (abs(t) < moveTicks()) { parada = pwm; break; }
    }
    setPWM(w, 0);
}

void testWheel(Wheel& w, int& sug) {
    sug = -1;
    for (int s = 0; s < 2 && !aborted; s++) {
        int sign = (s == 0) ? 1 : -1;
        long sumA = 0, sumP = 0; int nA = 0, nP = 0;
        Serial.printf("\n== Rueda %s, PWM %s, escalon %d ms ==\n", w.name, sign > 0 ? "+" : "-", STEP_MS);
        for (int r = 0; r < REPS && !aborted; r++) {
            int a, p, se;
            sweep(w, sign, a, p, se);
            if (aborted) break;
            if (a < 0) {
                Serial.printf("  corrida %d: NO se movio hasta PWM %d (revisar motor/encoder)\n", r + 1, PWM_LIMIT);
            } else {
                Serial.printf("  corrida %d: arranque %3d   parada %3d   encoder %s\n",
                              r + 1, a, p, se > 0 ? "+" : "-");
                sumA += a; nA++;
                if (p >= 0) { sumP += p; nP++; }
            }
            stepTicks(w, PAUSE_MS);
        }
        if (nA) {
            int mA = sumA / nA, mP = nP ? sumP / nP : -1;
            Serial.printf("  PROMEDIO: arranque %d   parada %d\n", mA, mP);
            // pwm_min sugerido: el mayor "parada" de los dos sentidos
            if (mP > sug) sug = mP;
        }
    }
}

void runTest(bool der, bool izq) {
    aborted = false;
    snapshotBumpers();
    for (int i = 0; i < 5; i++)
        if (bumper_at_start[i]) Serial.printf("Aviso: bumper %s ya apretado al iniciar, se ignora\n", BUMPER_NAMES[i]);
    int sugD = -1, sugI = -1;
    Serial.println("\nIniciando en 3 s... (cualquier tecla = PARAR)");
    stepTicks(wheels[0], 3000);
    if (der && !aborted) testWheel(wheels[0], sugD);
    if (izq && !aborted) testWheel(wheels[1], sugI);
    stopAll();
    if (aborted) { Serial.println("\n*** TEST ABORTADO, motores parados ***"); return; }
    Serial.println("\n================ RESUMEN ================");
    if (der) Serial.printf("pwm_min sugerido DERECHA:   %d\n", sugD);
    if (izq) Serial.printf("pwm_min sugerido IZQUIERDA: %d\n", sugI);
    Serial.println("(= PWM de parada mas alto de los dos sentidos; el de arranque es el techo)");
    Serial.println("=========================================");
}

void printMenu() {
    Serial.println("\n--- test_pwm_min ---");
    Serial.println("a = ambas ruedas   d = derecha   i = izquierda");
    Serial.printf("t<ms> = duracion del escalon (ahora %d ms), ej: t500\n", STEP_MS);
    Serial.println("cualquier tecla o un bumper durante el test = PARAR");
}

void setup() {
    pinMode(BUZZER_PIN, OUTPUT); digitalWrite(BUZZER_PIN, LOW);
    pinMode(SONAR_TRIG, OUTPUT); digitalWrite(SONAR_TRIG, LOW);
    for (uint8_t p : SONAR_ECHO)  pinMode(p, INPUT);
    for (uint8_t p : BUMPER_PINS) pinMode(p, INPUT_PULLUP);
    Serial.begin(115200);
    for (auto& w : wheels) {
        pwmInit(w.pwm_a, w.ch_a);
        pwmInit(w.pwm_b, w.ch_b);
        setPWM(w, 0);
        pinMode(w.enc_a, INPUT_PULLUP);
        pinMode(w.enc_b, INPUT_PULLUP);
    }
    attachInterrupt(digitalPinToInterrupt(wheels[0].enc_a), isr_der, RISING);
    attachInterrupt(digitalPinToInterrupt(wheels[1].enc_a), isr_izq, RISING);
    delay(500);
    printMenu();
}

void loop() {
    if (!Serial.available()) { delay(20); return; }
    char c = Serial.read();
    if (c == 't') {
        int ms = Serial.parseInt();
        if (ms >= 50 && ms <= 3000) { STEP_MS = ms; Serial.printf("Escalon = %d ms\n", STEP_MS); }
        else Serial.println("Valor fuera de rango (50..3000 ms)");
        while (Serial.available()) Serial.read();
        printMenu();
        return;
    }
    while (Serial.available()) Serial.read();
    if (c == 'a') runTest(true, true);
    else if (c == 'd') runTest(true, false);
    else if (c == 'i') runTest(false, true);
    else if (c == '\n' || c == '\r') return;
    printMenu();
}
