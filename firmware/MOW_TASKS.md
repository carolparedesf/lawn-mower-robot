# Firmware en tareas (entorno `mow_tasks`)

`mow` (src/main.cpp) es el respaldo y no cambia. `mow_tasks` (src/main_tasks.cpp)
usa las mismas librerias, topics, tipos, QoS, nodo, dominio 42 y 921600.

| Tarea    | Nucleo | Prio | Frecuencia | Hace |
|----------|--------|------|------------|------|
| control  | 1      | 5    | 50 Hz (vTaskDelayUntil) | encoders, PID, PWM, odometria |
| microros | 0      | 3    | continuo   | unica que llama a rcl/rclc; publica, recibe, reconexion |
| sensors  | 1      | 2    | 20 Hz      | sonares, bumpers, levantado, INA228 (500 ms), OLED (1 Hz), buzzer |

Datos compartidos en `lib/shared_state` (un escritor por dato, copias en bloque
con portMUX). Logica pura en `lib/task_logic`, testeada en la PC:

    g++ -std=c++17 -Wall -Wextra -I lib/task_logic test/host/test_task_logic.cpp -o /tmp/t && /tmp/t

El PID de las ruedas (ganancias y limites de `lib/pid/WheelPwm.h`, con una rueda simulada con carga de pasto y un stub de `Arduino.h`:

    g++ -std=c++17 -Wall -Wextra -I test/host/arduino_stub -I lib/pid test/host/test_pid.cpp lib/pid/pid.cpp -o /tmp/tp && /tmp/tp

## PID de las ruedas (`lib/pid/WheelPwm.h`)

Valores de gonzalezf333, probados por el en el robot: Kp 12, Ki 30, Kd 0, tope integral 100, salida del PID 160,
KFF 16, breakaway 110, minimo 40 (derecha) / 65 (izquierda), PWM maximo 230.

- PWM = minimo + KFF*|ref| + PID, en el sentido de la referencia: nunca sale en contra.
- Breakaway: con la rueda quieta (< 0,3 rad/s) el minimo sube a 110.
- Anti-windup: el integral satura donde satura el PWM (230).
- Rampa de la orden SOLO al acelerar (0,6 m/s^2 y 3 rad/s^2, `DiffDrive.h`). Toda reduccion es inmediata, aunque quede
  giro. Tests: `test/host/test_diffdrive.cpp` (el comando para compilarlo esta en su encabezado).
- Protecciones sin cambios: e-stop, levantado, timeout de `/cmd_vel` (500 ms) y bateria baja ponen PWM 0 e integral 0.
- `main.cpp` (env `mow`, respaldo) conserva sus ganancias, pero usa las mismas librerias.

## Arranque con impulso por rueda (`lib/pid/WheelKick.h`, constantes en `WheelPwm.h`)

Arrancar cuesta mas que mantenerse andando (friccion estatica, pasto). Por rueda, en `DiffDrive` (solo env `mow_tasks`):

- Referencia != 0 y la rueda no avanza en el sentido pedido (w medida · sentido < `WHEEL_KICK_STUCK_RADS`, 0,3 rad/s; en un
  giro en el lugar la otra rueda puede arrastrarla hacia atras y con |w| eso no contaba) durante `WHEEL_KICK_STUCK_MS` (100 ms): PWM
  `WHEEL_PWM_MAX` en el sentido pedido durante `WHEEL_KICK_MS` (300 ms, maximo 500) o hasta que gira a
  min(`WHEEL_KICK_MOVING_RADS` 0,5, |ref|) en ese sentido.
- Al terminar: PID con el termino integral precargado en `WHEEL_KICK_I_PRELOAD_PWM` (90 de 185). Si sigue trabada espera
  `WHEEL_KICK_RETRY_WAIT_MS` (300 ms, con el PID) antes de otro intento: nunca queda a fondo sin parar.
- Giro en el lugar: cada rueda en su sentido. Giro en arco: la rueda interior (ref ~0) no recibe impulso.
- Referencia 0 o accionamiento deshabilitado (e-stop, levantado, timeout de `/cmd_vel`, bateria baja): nunca hay impulso
  y uno en curso se corta en el mismo ciclo (PWM 0, integral 0).
- **Apagado** (`WHEEL_KICK_ENABLED = false`) para no encimarlo con el breakaway; el codigo queda y `true` lo vuelve a prender. Tests: `test/host/test_pid.cpp` (rueda simulada con friccion estatica).

## Pruebas de ruedas sin micro-ROS (de gonzalezf333)

Con el robot **levantado**; cualquier tecla o un bumper frena. Monitor serie a 115200.

    pio run -e test_pwm_min -t upload && pio device monitor -e test_pwm_min        # PWM de arranque y parada por rueda
    pio run -e test_pid_vuelta -t upload && pio device monitor -e test_pid_vuelta  # PID: N vueltas por velocidad o posicion

Despues, volver a cargar `mow_tasks`.

## Cargar

    pio run -e mow_tasks -t upload     # tareas
    pio run -e mow -t upload           # volver al respaldo

La primera compilacion de `mow_tasks` reconstruye micro-ROS (~2 min) porque usa
`colcon_tasks.meta` (14 publishers / 6 suscripciones; `mow` sigue con 10 / 5).

## Topics nuevos (solo mow_tasks)

- `robot/events` (std_msgs/String, entrada): lifted, cutting_started,
  navigation_started, perimeter_started, low_battery. Un sonido corto por evento;
  el mismo evento no se repite en menos de 2 s (tampoco si el ESP32 ya lo
  detecto). Textos de mas de 31 caracteres se descartan.
- `esp32/control_period_ms` y `esp32/control_period_max_ms` (std_msgs/Float32,
  1 Hz): periodo real medio y maximo de la tarea de control en el ultimo segundo.

Cambio de frecuencia: `battery/state` pasa de 2 Hz a 1 Hz.

## Seguridad

- PWM 0 e integral 0 si: orden de mas de 0.5 s, sin agente, `estop_external`
  (/estop true), `estop_lifted` (levantado, enganchado) o bateria baja MEDIDA
  (< 15 V, vuelve en 16 V). Sin dato del INA228 los motores funcionan.
- `/estop false` limpia los dos e-stop; si los bumpers de levantado siguen
  apretados, se vuelve a enganchar. Al caer el agente se limpia solo
  `estop_external`.
- Desconexion tras 3 pings fallidos seguidos (cada 200 ms, timeout 100 ms).
