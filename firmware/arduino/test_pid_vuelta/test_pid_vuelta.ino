// ============================================================================
// test_pid_vuelta: prueba el PID de las ruedas en vacio (robot levantado),
// SIN micro-ROS. Usa las MISMAS clases del firmware (Motor, PID, Encoder y
// DiffDrive), asi que lo que ves aca es lo que hace main_tasks.cpp.
//
// Modos (monitor serie 115200):
//   v = VELOCIDAD: DiffDrive manda las dos ruedas a la misma velocidad
//       durante el tiempo justo para N vueltas y frena. Si el PID iguala las
//       ruedas, las marcas quedan alineadas y los ticks coinciden.
//   p = POSICION: cada rueda gira exactamente N vueltas (P de posicion
//       afuera, el PID de velocidad del firmware adentro) y se detiene.
//       Sirve para ver si las marcas vuelven al mismo lugar.
//   w<rad/s> = velocidad de rueda (ahora 3.0), ej: w5.4 (= 0.5 m/s)
//   n<vueltas> = vueltas (ahora 1), ej: n3
//   cualquier tecla o un bumper durante la prueba = PARAR
//
// VERSION ARDUINO IDE: abrir esta carpeta (los .h/.cpp son copias de lib/
// del firmware; encoder.h usa interrupciones propias, sin librerias extra).
// Placa: "ESP32 Dev Module". Monitor serie 115200, "Nueva linea".
//
// Durante la prueba imprime a 10 Hz:  t  ref  w_der  w_izq  pwm_der  pwm_izq
// (se puede copiar a una planilla para graficar).
// ============================================================================
#include <Arduino.h>
#include "Motor.h"
#include "encoder.h"
#include "DiffDrive.h"
#include "pos_wheel.h"

// ── Ganancias: COPIAR ACA LAS DE main_tasks.cpp ─────────────────────────────
// pwm_min aca es la ORDENADA de la prealimentacion: PWM = pwm_min + KFF*|w| + PID
const float PID_I_TERM_MAX_PWM = 100.0f;
Motor motor_der(18, 19, 0, 1, 40, 230, 12.0f, 30.0f, 0.0f, 0.02f, PID_I_TERM_MAX_PWM);
Motor motor_izq(26, 27, 2, 3, 65, 230, 12.0f, 30.0f, 0.0f, 0.02f, PID_I_TERM_MAX_PWM);
const float KFF_DER = 16.0f, KFF_IZQ = 16.0f;   // PWM por rad/s
const int   BREAKAWAY_DER = 110, BREAKAWAY_IZQ = 110;   // golpe de arranque (0 = off)

// ── Mismo hardware que main_tasks.cpp ───────────────────────────────────────
const int TICKS_DER = 815, TICKS_IZQ = 814;
Encoder enc_der(25, 13, TICKS_DER, false);
Encoder enc_izq(32, 33, TICKS_IZQ, true);
DiffDriveConfig dd_cfg = { .wheel_radius = 0.0925f, .base_width = 0.355f, .dt = 0.02f };
DiffDrive robot(motor_der, motor_izq, enc_der, enc_izq, dd_cfg);

#define BUZZER_PIN 2
#define SONAR_TRIG 15
const uint8_t SONAR_ECHO[3]   = {35, 34, 36};
const uint8_t BUMPER_PINS[5]  = {17, 16, 23, 5, 4};
const char*   BUMPER_NAMES[5] = {"FL", "FR", "L", "R", "B"};

// ── Parametros ──────────────────────────────────────────────────────────────
float W_REF   = 3.0f;    // rad/s de rueda (3.0 = 0.28 m/s; 5.4 = 0.5 m/s)
float VUELTAS = 1.0f;
const uint32_t PERIOD_MS = 20;      // 50 Hz como el firmware
const float KP_POS   = 4.0f;        // [1/s] P de posicion (modo p)
const float TOL_RAD  = 2.0f * PI / 180.0f;   // 2 grados
const uint32_t POS_TIMEOUT_MS = 10000;

// ── Abortar ─────────────────────────────────────────────────────────────────
bool aborted = false;
bool bumper_at_start[5];
void snapshotBumpers() {
    for (int i = 0; i < 5; i++) {
        bumper_at_start[i] = (digitalRead(BUMPER_PINS[i]) == LOW);
        if (bumper_at_start[i]) Serial.printf("Aviso: bumper %s ya apretado, se ignora\n", BUMPER_NAMES[i]);
    }
}
bool checkAbort() {
    if (Serial.available()) { while (Serial.available()) Serial.read(); aborted = true; }
    for (int i = 0; i < 5 && !aborted; i++)
        if (!bumper_at_start[i] && digitalRead(BUMPER_PINS[i]) == LOW) {
            Serial.printf("\n*** Bumper %s apretado ***\n", BUMPER_NAMES[i]);
            aborted = true;
        }
    if (aborted) robot.stop();
    return aborted;
}

float angDeg(int32_t ticks, int tpr) { return 360.0f * ticks / tpr; }

void waitCoast(uint32_t ms) {        // motores sueltos, sigue leyendo bumpers/teclas
    uint32_t t0 = millis();
    while (millis() - t0 < ms) { checkAbort(); delay(10); }
}

void report(int32_t d, int32_t i, const char* titulo) {
    float ad = angDeg(d, TICKS_DER), ai = angDeg(i, TICKS_IZQ);
    Serial.printf("\n=========== %s ===========\n", titulo);
    Serial.printf("objetivo:  %.2f vueltas = %.1f grados\n", VUELTAS, VUELTAS * 360.0f);
    Serial.printf("DERECHA:   %6ld ticks = %7.1f grados (%.3f vueltas)\n", (long)d, ad, ad / 360.0f);
    Serial.printf("IZQUIERDA: %6ld ticks = %7.1f grados (%.3f vueltas)\n", (long)i, ai, ai / 360.0f);
    Serial.printf("diferencia der - izq: %.1f grados\n", ad - ai);
    Serial.println("(comparalo con las marcas: si los grados no coinciden con lo que ves,");
    Serial.println(" el problema esta en el encoder, no en el PID)");
}

// ── Modo velocidad: DiffDrive tal cual el firmware ──────────────────────────
void testVelocidad() {
    const uint32_t T_MS = (uint32_t)(1000.0f * VUELTAS * 2.0f * PI / W_REF);
    Serial.printf("\nVELOCIDAD: %.2f rad/s durante %lu ms (%.2f vueltas)\n", W_REF, (unsigned long)T_MS, VUELTAS);
    Serial.println("t_ms\tref\tw_der\tw_izq\tpwm_der\tpwm_izq");
    robot.stop();
    const int32_t d0 = enc_der.read(), i0 = enc_izq.read();
    const float v = W_REF * dd_cfg.wheel_radius;
    uint32_t t0 = millis(), next = t0, last_print = 0;
    float sum_d = 0, sum_i = 0; int n = 0;
    while (millis() - t0 < T_MS) {
        if (checkAbort()) return;
        while ((int32_t)(millis() - next) < 0) delay(1);
        next += PERIOD_MS;
        robot.setCmdVel(v, 0.0f);
        robot.update(true);
        uint32_t t = millis() - t0;
        if (t > T_MS / 2) { sum_d += robot.getRightSpeed(); sum_i += robot.getLeftSpeed(); n++; }
        if (t - last_print >= 100) {
            last_print = t;
            Serial.printf("%lu\t%.2f\t%.2f\t%.2f\t%d\t%d\n", (unsigned long)t, W_REF,
                          robot.getRightSpeed(), robot.getLeftSpeed(),
                          robot.getRightPWM(), robot.getLeftPWM());
        }
    }
    robot.stop();
    waitCoast(1000);                 // dejar que terminen de girar por inercia
    if (aborted) return;
    report(enc_der.read() - d0, enc_izq.read() - i0, "RESULTADO VELOCIDAD");
    if (n) Serial.printf("velocidad media 2da mitad: der %.2f  izq %.2f rad/s (ref %.2f)\n",
                         sum_d / n, sum_i / n, W_REF);
}

// ── Modo posicion: P de posicion -> PID de velocidad del firmware ───────────
// PosWheel esta en pos_wheel.h (el Arduino IDE necesita el struct antes de sus prototipos)
void stepPos(PosWheel& pw, float dt, float target_rad) {
    float raw = pw.e.getRadPerSec(dt);
    pw.buf[pw.idx++ % 4] = raw;
    pw.w = (pw.buf[0] + pw.buf[1] + pw.buf[2] + pw.buf[3]) / 4.0f;
    float pos = 2.0f * PI * (pw.e.read() - pw.start) / pw.tpr;
    float err = target_rad - pos;
    if (fabsf(err) < TOL_RAD) {           // llego: motor suelto, PID a 0
        pw.m.stop(); pw.m.resetPID(); pw.pwm = 0; pw.ref = 0; pw.done = true; return;
    }
    pw.done = false;
    float w_ref = constrain(KP_POS * err, -W_REF, W_REF);
    pw.ref = w_ref;
    float u = constrain(pw.m.compute(w_ref, pw.w, dt), -DIFFDRIVE_PWM_LIMIT, DIFFDRIVE_PWM_LIMIT);
    pw.pwm = pw.m.applyDeadzone(u, w_ref, pw.w);
    pw.m.setPWM(pw.pwm);
}
void testPosicion() {
    const float target = VUELTAS * 2.0f * PI;
    Serial.printf("\nPOSICION: %.2f vueltas, vel max %.2f rad/s, tolerancia 2 grados\n", VUELTAS, W_REF);
    Serial.println("t_ms\tref\tw_der\tw_izq\tpwm_der\tpwm_izq");
    robot.stop();
    PosWheel D{motor_der, enc_der, TICKS_DER, enc_der.read(), {0}, 0, false, 0, 0, 0};
    PosWheel I{motor_izq, enc_izq, TICKS_IZQ, enc_izq.read(), {0}, 0, false, 0, 0, 0};
    enc_der.getRadPerSec(1.0f); enc_izq.getRadPerSec(1.0f);   // descartar ticks viejos
    uint32_t t0 = millis(), next = t0 + PERIOD_MS, last_print = 0, both_done_since = 0;
    uint32_t prev_us = micros();
    uint32_t t_llegada_d = 0, t_llegada_i = 0;
    while (true) {
        if (checkAbort()) return;
        while ((int32_t)(millis() - next) < 0) delay(1);
        next += PERIOD_MS;
        uint32_t now_us = micros();
        float dt = (now_us - prev_us) * 1e-6f; prev_us = now_us;
        stepPos(D, dt, target);
        stepPos(I, dt, target);
        uint32_t t = millis() - t0;
        if (D.done && !t_llegada_d) t_llegada_d = t;
        if (I.done && !t_llegada_i) t_llegada_i = t;
        if (t - last_print >= 100) {
            last_print = t;
            Serial.printf("%lu\t%.2f\t%.2f\t%.2f\t%d\t%d\n", (unsigned long)t, D.ref, D.w, I.w, D.pwm, I.pwm);
        }
        if (D.done && I.done) {
            if (!both_done_since) both_done_since = t;
            if (t - both_done_since > 500) break;          // quietas medio segundo
        } else both_done_since = 0;
        if (t > POS_TIMEOUT_MS) { Serial.println("TIMEOUT: alguna rueda no llego a la tolerancia"); break; }
    }
    robot.stop();
    waitCoast(500);
    if (aborted) return;
    report(enc_der.read() - D.start, enc_izq.read() - I.start, "RESULTADO POSICION");
    Serial.printf("tiempo hasta llegar: der %lu ms, izq %lu ms\n",
                  (unsigned long)t_llegada_d, (unsigned long)t_llegada_i);
}

void printMenu() {
    Serial.println("\n--- test_pid_vuelta (robot LEVANTADO) ---");
    Serial.printf("v = velocidad   p = posicion   w<rad/s> (ahora %.2f)   n<vueltas> (ahora %.2f)\n", W_REF, VUELTAS);
    Serial.println("cualquier tecla o un bumper durante la prueba = PARAR");
}

void setup() {
    pinMode(BUZZER_PIN, OUTPUT); digitalWrite(BUZZER_PIN, LOW);
    pinMode(SONAR_TRIG, OUTPUT); digitalWrite(SONAR_TRIG, LOW);
    for (uint8_t p : SONAR_ECHO)  pinMode(p, INPUT);
    for (uint8_t p : BUMPER_PINS) pinMode(p, INPUT_PULLUP);
    Serial.begin(115200);
    enc_der.begin();
    enc_izq.begin();
    robot.begin();
    motor_der.setFeedforward(KFF_DER, BREAKAWAY_DER);
    motor_izq.setFeedforward(KFF_IZQ, BREAKAWAY_IZQ);
    robot.stop();
    delay(500);
    printMenu();
}

void loop() {
    if (!Serial.available()) { delay(20); return; }
    char c = Serial.read();
    if (c == 'w' || c == 'n') {
        float x = Serial.parseFloat();
        if (c == 'w' && x >= 0.5f && x <= 12.0f) W_REF = x;
        else if (c == 'n' && x >= 0.1f && x <= 20.0f) VUELTAS = x;
        else Serial.println("Valor fuera de rango (w 0.5..12, n 0.1..20)");
    } else if (c == 'v' || c == 'p') {
        while (Serial.available()) Serial.read();
        aborted = false;
        snapshotBumpers();
        Serial.println("Arranca en 2 s...");
        waitCoast(2000);
        if (!aborted) { if (c == 'v') testVelocidad(); else testPosicion(); }
        robot.stop();
        if (aborted) Serial.println("\n*** PRUEBA ABORTADA, motores parados ***");
    } else if (c == '\n' || c == '\r') {
        return;
    }
    while (Serial.available()) Serial.read();
    printMenu();
}
