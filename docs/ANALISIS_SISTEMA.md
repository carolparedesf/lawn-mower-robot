# Análisis de integración del sistema

Fecha: 3/12/2026, sobre el commit `d3eb2ec` (rama `feat/nav-autonoma`). Solo diagnóstico: no se cambió código.

## Resumen

Cada parte anda sola, pero juntas quedan en estados que nadie corrige. Los patrones que se repiten:

1. **Estados sin salida.** El robot se frena bien ante un problema, pero cuando el problema pasa no vuelve: seguidor en
   `PAUSED` o `ERROR`, IMU apagado por un solo error, robot fuera del cerco, e-stop del ESP32 que no se ve desde la Pi.
2. **La app no muestra lo que pasa.** El e-stop del ESP32, el estado del cerco y el estado del seguidor no llegan a `robot/status`.
3. **La cuchilla depende del modo, no del movimiento.** Gira con el robot parado y vuelve a girar sola después de levantarlo.
4. **No hay margen de CPU.** Se estiman 3,3 a 4,2 núcleos de 4 con un modo automático y visión. La pose llega tarde y, con giros
   de 1,5 a 2,0 rad/s, eso alcanza para que el seguidor oscile.

Cuatro de estos problemas los introdujeron o agravaron cambios de esta semana: S2 y S3 (corte automático), B3 (hardware
dentro de `nav.launch.py`) y B9 (impulso de giro).

## Cómo se verificó

| Marca | Qué significa |
|---|---|
| **Integrado** | Reproducido en la laptop con los nodos reales, `robot_localization`, `twist_mux`, mosquitto y `bridge.py`, en una red aislada, con un robot simulado que publica a las frecuencias reales |
| **Nodo** | Reproducido con los nodos o la lógica reales, sin ROS (como `tools/node_scenarios.py`) |
| **Código** | Deducido de leer el código; falta probarlo |

**La Pi no estuvo accesible durante el análisis** (ni `mow.local` ni las IP conocidas respondieron). No se leyeron `~/.ros/log`
ni `journalctl`, y la carga de CPU es una estimación. Al final están los comandos de solo lectura para completar eso.

La simulación no tiene pasto: no modela patinaje ni la fuerza que hace falta para girar.

## Tabla de problemas

| ID | Problema | Gravedad | Evidencia |
|---|---|---|---|
| **S1** | Al relanzar `nav.launch` el robot arranca solo, con la cuchilla girando | Peligro | Integrado |
| **S2** | Después de levantarlo, la cuchilla vuelve a girar sola a los 3 s | Peligro | Nodo |
| **S3** | La cuchilla sigue girando con el robot parado en un modo automático | Peligro | Integrado |
| **S4** | Un mensaje MQTT mal formado deja sordo al bridge: STOP deja de funcionar | Peligro | Integrado |
| **S5** | Si muere de golpe `cutting_motors`, el PWM puede quedar encendido | Peligro | Código |
| **B1** | Volver a tocar "Autónomo" congela el modo paralelo | Bloquea | Integrado |
| **B2** | El ESP32 queda en e-stop y ni la Pi ni la app se enteran | Bloquea | Integrado |
| **B3** | `nav.launch` falla a mitad y deja 13 nodos sueltos, sin `safety_gate` | Bloquea | Integrado |
| **B4** | Fuera del cerco, `safety_gate` anula la maniobra para volver a entrar | Bloquea | Nodo |
| **B5** | Más de 3 s sin pose dejan al seguidor en `ERROR` para siempre | Bloquea | Integrado |
| **B6** | Si `nav.launch` arranca con el paralelo ya pedido, no genera la ruta | Bloquea | Integrado |
| **B7** | Un solo error de I2C apaga el IMU hasta relanzar | Bloquea | Nodo |
| **B8** | Si la hora de la Pi salta, la odometría del EKF se va | Bloquea | Integrado |
| **B9** | Con la pose atrasada, el giro rápido hace oscilar al seguidor | Bloquea | Nodo |
| **B10** | La CPU de la Pi no tiene margen | Bloquea | Estimado |
| **F1** | El cerco borrado vuelve: lo reenvía el bridge | A veces | Integrado |
| **F2** | La app no recibe el estado del cerco y dice "fuera del cerco" cuando falta GPS | A veces | Integrado |
| **F3** | La cuchilla se apaga por "demasiadas pasadas" | A veces | Nodo |
| **F4** | El GPS no tiene precisión para líneas a 0,27 m | A veces | Integrado |
| **F5** | Se pierde el GPS y el cerco sigue en `OK` | A veces | Integrado |
| **F6** | El ESP32 corta la sesión con 0,6 s sin respuesta del agente | A veces | Código |
| **F7** | Muere `cutting_motors` y la app dice "Corriendo: sí" | A veces | Integrado |
| **F8** | La app muestra datos viejos y pierde comandos sin avisar | A veces | Código |
| **F9** | El dato de pasto tiene poco margen frente a su timeout | A veces | Código |
| **M1** | El rectángulo de prueba no se puede volver a ubicar | Mejora | Código |
| **M2** | Ningún nodo se relanza si se cae | Mejora | Código |
| **M3** | La ventana del impulso (1,0 s) es más corta que dos impulsos seguidos (1,4 s) | Mejora | Código |
| **M4** | Trabajo que no usa nadie: `tfmini/range`, `imu/mag` | Mejora | Código |

Rutas abreviadas: `nav/` = `ros2_ws/src/lawnbot_nav/lawnbot_nav/`, `config/` = `ros2_ws/src/lawnbot_nav/config/`.

---

## Peligro: movimiento o cuchilla que nadie pidió

### S1. Al relanzar `nav.launch` el robot arranca solo
- **Síntoma:** se cierra `nav.launch` en un modo automático, se vuelve a lanzar y el robot sale andando con la cuchilla encendida.
- **Causa:** el bridge sigue vivo y conserva el modo pedido. `robot_mode` queda guardado para quien llegue después
  (`mode_manager.py:49`) y se repite cada segundo (`bridge.py:155`). `mode_manager` lo toma como un pedido nuevo.
- **Reproducir:** robot levantado. Elegir Aleatorio, Ctrl+C a `nav.launch`, relanzarlo sin tocar la app. En la prueba volvió a
  `auto_random`, pidió 0,5 m/s y 2,0 rad/s, y quedó `cutter=ON duty=0.90`.
- **Corrección:** al arrancar, `mode_manager` ignora los modos automáticos y queda en `stop` hasta recibir un modo distinto del que
  encontró (la misma idea que ya usa el cambio de modo global).

### S2. La cuchilla vuelve a girar sola después de levantar el robot
- **Síntoma:** se levanta el robot, se apoya y a los 3 s la cuchilla gira. Las ruedas siguen frenadas.
- **Causa:** el ESP32 engancha su e-stop hasta que alguien lo libere (`main_tasks.cpp:224`). `blade_controller` solo espera
  `lift_hold_s` = 3 s (`blade_logic.py:112`). Nadie publica `/estop` en `true`: el bridge solo publica `false`
  (`bridge.py:298`) y recuerda el levantado para él (`estop_latch.py`).
- **Reproducir:** con las cuchillas **desconectadas**, en Aleatorio con "Cortar en automático", mirar `ros2 topic echo /cutter/cmd`,
  apretar B3 + B4 un segundo y soltar.
- **Corrección:** quien detecta el levantado publica `/estop true`, y la cuchilla queda apagada hasta la liberación desde la app.

### S3. La cuchilla gira con el robot parado
- **Síntoma:** el paralelo termina y la cuchilla sigue girando en el lugar.
- **Causa:** el pedido automático mira solo el modo (`blade_logic.py:149`). Al terminar, el modo sigue siendo `auto_parallel`.
  Pasa lo mismo si el seguidor está pausado o bloqueado, o si el robot está fuera de una ruta.
- **Reproducir:** modo Prueba, Paralelo, esperar `follower/state = DONE`. En la prueba, 12 s después seguía `cutter=ON duty=0.90`.
  Con el robot quieto en una celda sin cortar quedó encendida el 100 % de 10 minutos.
- **Corrección:** pedir el corte solo si hay movimiento ordenado reciente (`/cmd_vel` distinto de cero en los últimos 2 a 3 s), y que el
  modo pase a `stop` al terminar la ruta.

### S4. Un mensaje MQTT mal formado deja sordo al bridge
- **Síntoma:** la app figura conectada y muestra el estado, pero ningún botón hace nada, tampoco STOP.
- **Causa:** `on_message` supone que el JSON es un objeto (`bridge.py:219`). Con una lista, `payload.get` falla, el error sube y muere el
  hilo de MQTT (`bridge.py:185`). El resto del bridge sigue vivo y repite el último modo cada segundo.
- **Reproducir:** `mosquitto_pub -t robot/cmd/mode -m '[1]'` y después cambiar de modo desde la app. En la prueba no se atendió ningún
  comando más, con el proceso vivo.
- **Corrección:** rechazar lo que no sea un objeto y atrapar los errores en `on_message`. Si el hilo de MQTT muere, pasar a `stop` y salir
  para que `systemd` lo relance.

### S5. `cutting_motors` muere de golpe y el PWM puede quedar encendido
- **Síntoma posible:** la cuchilla sigue girando sin ningún nodo que la controle.
- **Causa:** el corte por falta de órdenes (`WATCHDOG_S`, `cutting_motors_node.py:16`) vive dentro del proceso. El PWM lo genera
  `pigpiod`, que lo mantiene aunque su cliente desaparezca. Con `kill -9` o falta de memoria no se ejecuta `shutdown()`
  (`cutting_motors_node.py:78`). `ros2 launch` usa SIGKILL si un nodo no cierra a tiempo, algo más probable con la Pi cargada.
- **Reproducir:** sin probar. Con los motores **desconectados** y un multímetro o LED en la salida: publicar `/cutter/cmd`, hacer
  `kill -9` al proceso y medir.
- **Corrección:** un vigilante independiente del proceso. Lo más seguro es que la habilitación (EN) de los drivers la maneje hardware
  que se apague solo. Como mínimo, un servicio aparte que ponga el PWM en 0 si el nodo no está.

---

## Bloquea el robot

### B1. Volver a tocar "Autónomo" congela el paralelo
- **Síntoma:** el robot se queda quieto, la app muestra Autónomo y no hay alerta. En la app es fácil que pase: la tarjeta "Líneas
  paralelas" ya inicia el modo, y después el botón "Autónomo" lo manda otra vez.
- **Causa:** con cada `robot/cmd/mode` el bridge manda un cero por `/cmd_vel_manual` (`bridge.py:221`). El seguidor toma cualquier
  mensaje manual como "el operador tomó el control" y pasa a `PAUSED` (`waypoint_follower.py:282`). Como el modo no cambió, el
  auto-inicio no se vuelve a armar (`auto_start.py`, `on_mode`).
- **Reproducir:** Paralelo andando y tocar "Autónomo". En la prueba: `RUNNING` → `PAUSED`, `/cmd_vel` en cero, alerta `none`.
- **Corrección:** que el bridge no mande el cero si el modo pedido ya es el vigente, y que el seguidor solo se pause con mensajes
  manuales cuando el modo es `manual`. Publicar el estado del seguidor en `robot/status`.

### B2. El ESP32 queda en e-stop y nadie se entera
- **Síntoma:** en cualquier modo, `/cmd_vel` tiene órdenes y las ruedas no se mueven. La app no muestra e-stop ni el botón para
  liberarlo.
- **Causa:** el ESP32 mira los bumpers a 20 Hz y engancha el e-stop (`main_tasks.cpp:224`), pero no publica ese estado. La Pi lo
  deduce de los bumpers, que llegan a 5 Hz (`robot_events.py:70`): un toque de menos de 200 ms se pierde. También queda
  invisible si se reinicia el bridge, porque `EstopLatch` arranca en falso, o si se libera con los bumpers todavía apretados.
- **Reproducir:** robot levantado, en Manual, apretar B3 + B4 muy rápido y probar el joystick. En la prueba: `/cmd_vel` activo el 100 %
  del tiempo, robot en 0 m/s, `estop: false`, `blade_running: true`. Se destraba con
  `ros2 topic pub --once /estop std_msgs/msg/Bool "{data: false}"`.
- **Corrección:** que el ESP32 publique su e-stop y el motivo (levantado, externo, batería baja) a 1 Hz y al cambiar, y que el bridge
  use ese dato. No toca el control de ruedas, pero es firmware: coordinarlo. Mientras tanto, mostrar siempre en la app la opción de
  liberar.

### B3. `nav.launch` falla a mitad y deja nodos sueltos
- **Síntoma:** copias de nodos que siguen corriendo después de un error del launch.
- **Causa:** `nav.launch.py` incluye `lawnbot_hardware` casi al final (`nav.launch.py:151`) y `safety_gate` va último
  (`nav.launch.py:156`). Si el paquete no está compilado, el launch aborta con 13 nodos ya lanzados y no los cierra.
- **Reproducir:** lanzar sin `lawnbot_hardware` en el entorno. En la prueba, a los 25 s: proceso `ros2 launch` muerto, 13 nodos vivos
  y ningún `safety_gate`. También quedan todos los nodos (14 de 14) si se mata `ros2 launch` con `kill -9`.
- **No es la causa:** cortar la terminal o el SSH. Cerrando la terminal murieron los 14.
- **Efecto:** cada copia suma CPU (unos 1,5 núcleos de Pi estimados). Con dos copias completas `/cmd_vel` pasó a 40 mensajes por segundo.
  En 70 s de Aleatorio hubo 6 saltos bruscos de orden contra 4 sin copia: no se vio una pelea clara entre ellas.
- **Corrección:** resolver todos los paquetes antes de lanzar el primer nodo, poner `safety_gate` primero, y que el launch se niegue a
  arrancar si ya hay un `safety_gate`. A futuro, un servicio de `systemd`, que mata todo el grupo al detenerse.

### B4. Fuera del cerco, dos nodos se contradicen
- **Síntoma:** el robot se pasa unos centímetros y queda quieto con `outside_fence`.
- **Causa:** `random_walk` tiene una maniobra para volver a entrar hasta 1 m (`random_walk_logic.py:200`), pero `safety_gate` pone en
  cero toda orden automática fuera del cerco (`safety_logic.py:179`). La maniobra nunca llega a las ruedas.
- **Reproducir:** robot a 0,10 m afuera, en Aleatorio. En 90 s `random_walk` pidió movimiento en 1201 ciclos y `/cmd_vel` fue cero en todos.
  Con el GPS real esto pasa solo, porque la posición se corre más que eso.
- **Corrección:** que `safety_gate` deje pasar a velocidad baja las órdenes que acercan al robot al cerco, con un tope de distancia y
  de tiempo. Es una regla de seguridad: hay que decidirla en grupo. La cuchilla sigue apagada.

### B5. Más de 3 s sin pose dejan al seguidor en `ERROR`
- **Síntoma:** un corte corto del agente, del IMU o del EKF, y el paralelo no vuelve. La alerta queda en `tf_lost`.
- **Causa:** pasados `tf_abort_s` = 3 s el seguidor va a `ERROR` (`pure_pursuit.py:185`) y solo sale cambiando de modo. Con la Pi
  saturada, 3 s sin pose vigente es posible: cada dato vale 0,5 s (`waypoint_follower_map.yaml:41`).
- **Reproducir:** Paralelo andando y desconectar el ESP32 y el IMU 6 s. En la prueba, 15 s después de volver: cerco `OK`, seguidor en
  `ERROR`, `/cmd_vel` en cero. Por código, `random_walk` y `perimeter` sí retoman solos.
- **Corrección:** si vuelve la pose y el modo sigue vigente, retomar desde el punto actual de la ruta. Dejar `ERROR` para lo que
  de verdad necesita a una persona.

### B6. `nav.launch` con el paralelo ya pedido no genera la ruta
- **Síntoma:** se relanza `nav.launch` en Paralelo y no pasa nada.
- **Causa:** `coverage_parallel` toma el primer modo que recibe solo como referencia (`coverage_parallel.py:132`).
- **Reproducir:** en la prueba, a los 45 s: modo `auto_parallel`, seguidor `IDLE`, cobertura `IDLE`, alerta `none`. Es lo opuesto de lo que
  hace Aleatorio en S1.
- **Corrección:** se resuelve con S1, si todos arrancan en `stop`.

### B7. Un solo error de I2C apaga el IMU
- **Síntoma:** los modos automáticos se frenan con `imu_lost` hasta relanzar el driver.
- **Causa:** un error de lectura marca el sensor como ausente (`imu_node.py:200`) y `publish_all` no vuelve a leerlo
  (`imu_node.py:288`). Si falla al arrancar, tampoco reintenta. En el ciclo del error además publica un dato inventado con
  ceros. Si falla el magnetómetro, el rumbo queda sin corrección para siempre.
- **Reproducir:** simulando **un** error con el bus sano después: 0 mensajes en los 10 s siguientes. En la Pi, buscar `I2C error` en el log.
- **Corrección:** no publicar la muestra fallida, reintentar en el ciclo siguiente y reinicializar el sensor después de varios errores
  seguidos.

### B8. Si la hora de la Pi salta, la odometría se va
- **Síntoma:** la Pi arranca sin internet con la hora atrasada, después se sincroniza y el robot "se mueve" en el mapa estando quieto.
- **Causa:** el ESP32 sincroniza la hora una sola vez, al conectarse al agente (`main_tasks.cpp:481`). Si después la hora de la Pi salta
  hacia adelante, `/odom/unfiltered` queda en el pasado y el IMU en el presente, y `ekf_local` los mezcla mal. El efecto está medido;
  el mecanismo exacto dentro de `robot_localization` no.
- **Reproducir:** en la prueba, 3 tramos de 1 m con pausas:

  | Atraso del ESP32 | Distancia real | Distancia de `/odometry/local` | Avance con el robot quieto (3 s) |
  |---|---|---|---|
  | 0 s | 3,09 m | 3,08 m | 0,05 m |
  | 5 s | 3,06 m | 3,12 m | 0,04 a 0,24 m |
  | 30 s | 3,04 m | 4,86 m | 0,6 a 1,7 m |
  | 1 h | 3,07 m | 15,11 m | 2,4 a 3,5 m |

  En la Pi: comparar `date` con el `stamp` de `ros2 topic echo /odom/unfiltered --once`.
- **Corrección:** primero, esperar a que la hora esté bien antes de lanzar el agente, o reiniciar el agente después de que cambie. Para el campo
  sin internet, tomar la hora del GPS con `chrony`. Después, que el ESP32 resincronice cada minuto (firmware, coordinar).

### B9. Con la pose atrasada, el giro rápido hace oscilar al seguidor
- **Síntoma:** el paralelo gira para un lado y para el otro sin avanzar, y termina en `no_progress`.
- **Causa:** el seguidor deja de girar cuando ve el rumbo a menos de 0,35 rad (`pure_pursuit.py:44`). A 2,0 rad/s
  (`start_boost.py:106`), con 0,35 s de atraso ya giró 0,7 rad de más: se pasa, corrige para el otro lado, y cada corrección
  vuelve a disparar el impulso.
- **Reproducir:** simulación de 6 líneas de 5 m a 0,27 m, con la respuesta de las ruedas en 0,25 s:

  | Atraso de la pose | Giro a 1,0 sin impulso | Giro a 1,5 con impulso de 2,0 |
  |---|---|---|
  | 0,05 s | 118 s, 4 cambios de sentido | 105 s, 4 cambios |
  | 0,20 s | 121 s, 4 | 120 s, 26 |
  | 0,35 s | 124 s, 4 | 177 s, 84 |
  | 0,50 s | 131 s, 6 | 303 s, 142 |
  | 0,70 s | 318 s, 114 | no termina en 400 s |

  En la Pi, medir el atraso con `ros2 topic delay /odometry/global`.
- **Corrección:** cortar el impulso según el ángulo que falta, no disparar otro al corregir, y bajar ω cerca del rumbo. Si en el pasto no
  gira por debajo de 1,4 rad/s, girar por pulsos cortos. Conviene hacerlo junto con B10, que reduce el atraso.

### B10. La CPU no tiene margen
Ver [Carga de la Pi](#5-carga-de-la-pi). Explica "Failed to meet update rate" y que la visión pase de 260 a 450 ms, y hace más probables
B5, B9, F6 y F9.

---

## Falla a veces

### F1. El cerco borrado vuelve
- **Causa:** `geofence_raw` queda guardado en el bridge (`bridge.py:103`). Cualquier `geofence_node` nuevo lo recibe y lo vuelve a escribir en
  disco (`geofence_node.py:222`). No es la app: solo lo manda al tocar "Enviar". La app tampoco puede borrar el cerco ni ver cuál
  tiene el robot.
- **Reproducir:** borrar `~/.ros/lawnbot_geofence.json` con `nav.launch` cerrado y relanzar. En la prueba volvió a `OK` y el archivo reapareció.
  Para limpiarlo hoy: borrar el archivo **y** reiniciar `bridge.service`.
- **Corrección:** un solo dueño del cerco (`geofence_node`), un comando para borrarlo, y que el robot mande su cerco a la app.

### F2. La app no sabe qué pasa con el cerco
- **Causa:** la app está lista para mostrar `WAITING_CONVERSION` y `NO_POSE` (`geofence_notices.dart:52`), pero el bridge nunca manda la clave
  `geofence` (`publish_status`, `bridge.py:393`). Además, con el cerco en espera `safety_gate` frena con la alerta `outside_fence`
  (`safety_logic.py:226`), que tapa a `geofence_not_ready`. La app dice "fuera del cerco" cuando lo que falta es GPS.
- **Reproducir:** arrancar sin GPS, enviar un cerco y elegir Aleatorio. En la prueba: cerco `WAITING_CONVERSION`, alerta `outside_fence`.
- **Corrección:** agregar `geofence` a `robot/status`, y usar `outside_fence` solo cuando se sabe que está afuera.

### F3. La cuchilla se apaga por "demasiadas pasadas"
- **Causa:** no se corta en una celda de 0,5 m con 2 pasadas (`blade_controller.yaml:24`, `coverage_map.yaml:5`). En Aleatorio las celdas se
  agotan. En Paralelo caben casi 2 líneas por celda y cualquier ruido de posición suma otra pasada.
- **Reproducir (simulado), tiempo con la cuchilla apagada por este motivo:**

  | Caso | Resultado |
  |---|---|
  | Aleatorio, modo Prueba 4 × 4 m | 58 % en los primeros 5 min, más de 90 % después |
  | Aleatorio, cerco 10 × 10 m | 14 % en los primeros 5 min, 82 % a los 30 min |
  | Paralelo, posición perfecta | 0 % |
  | Paralelo, ruido de 0,1 m / 0,5 m | 9 a 15 % / 25 a 28 % |

- **Corrección:** decidir para qué sirve el límite. Si es para no gastar batería, aplicarlo solo en Paralelo y con 3 o 4 pasadas. Para no
  cortar parado, usar S3.

### F4. El GPS no alcanza para líneas a 0,27 m
- **Causa:** en modo GPS la ruta vive en `map`, que se corrige con cada fix. El filtro acepta fixes de hasta 8 m de error
  (`gps.yaml`, `max_eph_m`).
- **Reproducir:** en la prueba, error de `/odometry/global` contra el robot real:

  | GPS simulado | Mediana | 95 % |
  |---|---|---|
  | sigma 0,1 m | 0,09 m | 0,23 m |
  | sigma 1,5 m, con deriva lenta | 1,30 m | 2,50 m |

  Con 1,3 m de error, líneas a 0,27 m dejan franjas sin cortar y repiten otras. El seguidor siguió en `RUNNING`: no lo bloquea.
- **Corrección:** usar el GPS para el cerco y seguir las líneas en `odom`, anclando la ruta al arrancar como ya hace el modo Prueba.
  `max_eph_m` no se toca hasta tener las mediciones al aire libre.

### F5. Se pierde el GPS y nada lo dice
- **Causa:** `geofence_node` mira si llega la pose de `ekf_global`, no si el GPS la corrige (`geofence_node.py:320`). Sin GPS el EKF sigue a
  estima y el error crece.
- **Reproducir:** 60 s sin fixes en Aleatorio. En la prueba: cerco `OK` y `position_source: fused`.
- **Corrección:** medir la edad del último `/odometry/gps`. Avisar a los 10 s, y pasado un límite (por ejemplo 60 s) frenar los
  automáticos en modo GPS con una alerta propia.

### F6. El ESP32 corta la sesión con 0,6 s sin respuesta
- **Causa:** 3 pings fallidos, uno cada 200 ms, destruyen y recrean todas las entidades (`main_tasks.cpp:617`). Con la Pi saturada el agente
  puede no contestar a tiempo. Además, al desconectarse se borra el e-stop externo (`main_tasks.cpp:625`).
- **Reproducir:** contar las sesiones nuevas en la salida del agente con todo corriendo. El buzzer toca 3 largos y 2 cortos.
- **Corrección:** correr el agente con más prioridad (`nice`), aflojar a unos 2 s y conservar el e-stop externo (firmware, coordinar). El
  corte de las ruedas no depende de esto: lo hace el timeout de `/cmd_vel`, de 0,5 s.

### F7. La app dice que la cuchilla corre y no corre
- **Causa:** `blade_running` mira la orden `/cutter/cmd`, no el motor (`bridge.py:351`). Si `pigpiod` no corre, `cutting_motors` termina al
  arrancar (`cutting_motors_node.py:31`) y nadie lo relanza.
- **Reproducir:** lanzar con `pigpiod` detenido. En la laptop, sin pigpio ni TF-Mini, murieron los dos nodos y el resto siguió.
- **Corrección:** que `cutting_motors` publique su estado a 1 Hz y que el bridge lo use. Que reintente conectarse en vez de morir. Igual para
  `tfmini_node`.

### F8. La app muestra datos viejos y pierde comandos
- **Causa:** si no hay conexión, `publish` no hace nada y no avisa (`mqtt_service.dart:120`). El corte tarda varios segundos en
  detectarse, y en ese tiempo un STOP se pierde. El último estado queda en pantalla sin vencer (`robot_state_provider.dart:41`):
  con el broker vivo y el bridge caído, parece todo normal. El robot sigue en automático sin la app.
- **Reproducir:** en Aleatorio con el robot levantado, apagar el WiFi del celular y tocar STOP. Aparte, detener `bridge.service`
  y mirar la app.
- **Corrección:** marcar "sin datos del robot" pasados 3 s sin `robot/status`, confirmar cada comando contra el estado que vuelve y
  reintentar STOP. Decidir en grupo si el robot se frena al perder la app por más de X segundos.

### F9. Poco margen en el dato de pasto
- **Causa:** `vision_node` publica `grass_present` cada 0,5 s y `blade_controller` lo vence a 1,0 s (`blade_controller.yaml:4`): alcanza
  con perder dos. Una inferencia de 450 ms en otro hilo del mismo proceso puede demorar esa publicación.
- **Reproducir:** `ros2 topic hz /vision/grass_present` con todo corriendo, y buscar `pasto_sin_dato` intermitente en `/blade/status`.
- **Corrección:** un timeout propio de 2,5 s para el pasto, sin tocar el de los demás datos.

---

## Mejoras

- **M1.** El rectángulo de prueba se ancla al entrar al modo (`geofence_node.py:161`). Si se mueve el robot a mano, hay que pasar a GPS y volver a
  Prueba. Propuesta: volver a ubicarlo si se pide Prueba estando en Prueba.
- **M2.** Ningún nodo tiene `respawn`. Propuesta: activarlo en los que no mueven el robot, y avisar en la app si falta alguno.
- **M3.** `start_boost_max_time` es 1,0 s, y un giro corto seguido de un avance suma hasta 1,4 s de aviso continuo. En modo Prueba se recorta
  el final del impulso. Propuesta: 1,5 s.
- **M4.** Nadie en el repo se suscribe a `tfmini/range` ni a `imu/mag`. Propuesta: no lanzar `tfmini_node` hasta usarlo y publicar `imu/mag` a pedido.

---

## Respuestas a las siete preguntas

### 1. Cadena de mando
Las prioridades de `twist_mux` son correctas, y en cada modo automático publica un solo algoritmo. `/cmd_vel` tiene un solo publicador, salvo con
copias sueltas (B3). Los impulsos de arranque y de giro llegan enteros.
- **Se pisan:** el cero manual del bridge con el seguidor (B1), y `safety_gate` con la recuperación de `random_walk` (B4).
- **Órdenes que se pierden sin aviso:** las que llegan al ESP32 en e-stop (B2).

### 2. Transiciones

| Transición | ¿Queda coherente? |
|---|---|
| Cambio de submodo | Sí, salvo repetir el mismo (B1) |
| GPS ↔ Prueba | Sí. Pasa a `stop` y todos cambian de frame. Sin GPS desde el arranque, el Paralelo en Prueba completó la ruta en 152 s |
| E-stop y liberación | No: la cuchilla y la app no siguen al ESP32 (S2, B2) |
| Pérdida de GPS | No se detecta (F5) |
| Pérdida y vuelta de cámara | Sí, por código: sin pasto ni obstáculos, y reconecta sola |
| Pérdida y vuelta del agente | `random_walk` y `perimeter` sí (por código); el seguidor no (B5) |
| Reinicio de la localización | Sí: el cerco volvió a `OK` en 14 s |
| Reinicio de `nav.launch` | No (S1, B6) |
| Reinicio del bridge | El modo vuelve a `idle`, pero olvida el e-stop (B2) |

### 3. Tiempos

| Dato | Período real | Timeout más corto | Margen |
|---|---|---|---|
| IMU, 25 Hz | 40 ms | 0,15 s (`ekf_local`), 0,5 s (`imu_watchdog`) | Bien |
| Odometría, ~45 Hz | 22 ms | 0,15 s (`ekf_local`) | Bien |
| Sonares y bumpers, 5 Hz | 200 ms | 1,0 s | Bien (5 períodos) |
| `/odometry/global`, 10 Hz | 100 ms | 0,5 s | Justo con la Pi cargada (B5) |
| `/cutter/cmd`, 10 Hz | 100 ms | 0,5 s (`cutting_motors`) | Bien; si se corta, repite la rampa |
| `grass_present`, 2 Hz | 500 ms | 1,0 s | **Poco** (F9) |
| `/vision/obstacles`, 1 Hz | 1,0 s | 2,0 s | Justo: 2 períodos |
| Modo, 1 Hz | 1,0 s | 3,0 s | Bien |
| Ping del agente | 200 ms | 0,6 s | **Poco** con la Pi cargada (F6) |

Ningún timeout es más corto que el período de su dato.

### 4. QoS y frames
- **QoS:** se revisaron todos los pares publicador-suscriptor de `nav.launch`, la localización y el bridge corriendo juntos. **No hay
  incompatibles.** No incluye `imu_node`, `gps_node`, `vision_node`, `hardware` ni el agente en vivo; leyendo su código, tampoco se ven.
- **Frames:** en Prueba todos pasan a `odom` siguiendo el frame del cerco. Dos detalles menores: la posición en la app sale siempre de `map`,
  y el mapa de pasadas de Prueba no se puede dibujar sobre el mapa real.

### 5. Carga de la Pi
Método: mensajes por segundo que recibe cada nodo (medidos en la corrida integrada) por el costo medido en la Pi el 27/11: unos 3 ms por mensaje más 0,13 ms
por cada suscripción extra. Es una **estimación**. 100 % = un núcleo.

| Nodo | Mensajes/s en Aleatorio | Quieto | Aleatorio + campo potencial |
|---|---|---|---|
| `safety_gate` | 78 | 30 % | 43 % |
| `random_walk` | 77 | 1 % | 41 % |
| `blade_controller` | 74 | 40 % | 40 % |
| `potential_field` | 61 | 0 % | 29 % |
| `robot_events` | 47 | 22 % | 22 % |
| `bridge` | 36 | 19 % | 19 % |
| `coverage_map` | 40 | 17 % | 17 % |
| `geofence_node` | 26 | 11 % | 11 % |
| `imu_watchdog` | 25 | 10 % | 10 % |
| Los demás de `nav.launch` | | 8 % | 8 % |
| **Subtotal nav + bridge** | | **~160 %** | **~240 %** |
| `vision_node` (1 imagen/s de 260 a 450 ms, más la cámara) | | 30 a 50 % | 30 a 50 % |
| 2 EKF, `navsat_transform`, `robot_state_publisher` | | 40 a 60 % | 40 a 60 % |
| Agente micro-ROS | | 15 a 25 % | 15 a 25 % |
| `imu_node` y `gps_node` | | 12 a 18 % | 12 a 18 % |
| `cutting_motors` (lazo de 50 Hz) | | 10 a 15 % | 10 a 15 % |
| `tfmini_node` | | 1 a 2 % | 1 a 2 % |
| `pigpiod`, mosquitto, sistema | | 10 a 15 % | 10 a 15 % |
| **Total** | | **280 a 345 %** | **360 a 425 %** |

Las filas debajo del subtotal son supuestos sin medir. Sin campo potencial el total baja unos 30 puntos. Los 4 núcleos dan 400 %: **no entra con
margen**. El objetivo razonable es no pasar de 280 %. Los nodos nuevos de hardware cuestan poco; lo caro es que muchos nodos Python reciban los mismos datos.

Dónde ahorrar, de mayor a menor:
1. Los bumpers (25 mensajes/s) los reciben por separado `safety_gate`, `blade_controller`, `robot_events` y el algoritmo activo. Juntar los tres
   primeros en un solo proceso que reciba cada dato una vez ahorra unos 35 puntos.
2. El bridge manda 4 temas a 4 Hz solo para los pedidos de corte (16 mensajes/s). Un solo mensaje a 2 Hz ahorra unos 7 puntos.
3. Publicar los bumpers al cambiar y a 1 Hz, en vez de siempre a 5 Hz (firmware, coordinar; hay que ajustar los timeouts).
4. `blade_controller` y `robot_events` inactivos fuera de los modos que los usan.

### 6. Arranque
- El orden de los nodos dentro de `nav.launch` no importa: lo que tiene que llegar tarde queda guardado.
- Importan dos cosas externas: la hora correcta antes del agente (B8), y el robot quieto unos 3 s mientras el IMU calibra el giroscopio.
- `nav.launch` sí deja procesos sueltos al fallar (B3).
- Si mosquitto no está listo, el bridge termina al arrancar (`bridge.py:152`). `bridge.service` no está en el repo: confirmar que tenga `Restart=`.

### 7. Bridge y app
Distinto de la realidad: e-stop (B2), estado del cerco (F2), "Corriendo: sí" (F7), posición "fusionada" sin GPS (F5), modo Autónomo con el seguidor
pausado, en error o terminado (B1, B5, S3). Al reconectar, los comandos tocados durante el corte se pierden (F8).

---

## Para el compañero del firmware (no se tocó nada)
- Publicar el e-stop y su motivo (B2), resincronizar la hora (B8), y aflojar el corte de sesión sin borrar el e-stop externo (F6). Nada de eso es control
  de ruedas.
- Sobre el control, solo para tener en cuenta: después de que una rueda se traba, la integral grande (tope 185) la hace ir hasta un 10 % más rápido unos 4 s (simulado en
  `test/host/test_pid.cpp`). Si cambia el PID, conviene revisar B9: la oscilación depende de cuánto tarda la rueda en frenar.

## Mediciones pendientes en la Pi (solo lectura)
Con todo corriendo y el robot levantado:

```bash
# Copias sueltas: cada nodo tiene que salir una sola vez
ps -eo args | grep -o '__node:=[a-z_]*' | sort | uniq -c | sort -rn
# CPU por proceso (30 s) y cuanto queda libre
top -b -d 30 -n 2 | tail -n +1 | head -120
# Hora: comparar con el stamp del ESP32
date +%s; ros2 topic echo /odom/unfiltered --field header.stamp --once; timedatectl | grep -i synchron
# Atraso de la pose (B9) y ritmo del pasto (F9)
ros2 topic delay /odometry/global
ros2 topic hz /vision/grass_present
# Errores ya registrados
grep -rhoE "I2C error.*|Failed to meet update rate|process has died.*|Caught exception.*|PAUSED.*|tf_lost|no_progress" ~/.ros/log | cut -c1-90 | sort | uniq -c | sort -rn | head -30
journalctl -u bridge.service --no-pager | grep -E "Traceback|Error|MQTT conectado" | tail -20
```

## Plan propuesto

Cada paso se puede probar solo. Primero lo que puede lastimar, después lo que traba al robot con cambios chicos.

| Paso | Qué | Resuelve | Tamaño |
|---|---|---|---|
| 1 | Arrancar siempre en `stop`; cuchilla ligada al movimiento y al e-stop; bridge que no quede sordo | S1, S2, S3, S4, B6 | Chico |
| 2 | Repetir el modo no pausa; el seguidor retoma cuando vuelve la pose; IMU que reintenta | B1, B5, B7 | Chico |
| 3 | Launch que no deja copias: paquetes primero, `safety_gate` primero, negarse si ya hay uno | B3 | Chico |
| 4 | `robot/status` con el estado real: cerco, seguidor, motores de corte; alerta correcta sin GPS; "sin datos" en la app | F2, F7, F8 | Medio |
| 5 | Hora correcta antes del agente | B8 | Chico (en la Pi) |
| 6 | Medir en la Pi con los comandos de arriba y bajar la CPU | B10 | Medio |
| 7 | Giro del seguidor que tolere el atraso, probado en el pasto | B9 | Medio |
| 8 | Volver al cerco a velocidad baja (después de decidir los límites) | B4 | Medio |
| 9 | Cerco con un solo dueño y borrado desde la app; timeout del pasto; límite de pasadas | F1, F3, F9 | Medio |
| 10 | Aviso de GPS perdido y líneas en `odom` | F4, F5 | Grande |
| 11 | Firmware, con el compañero: e-stop publicado, hora periódica, sesión más tolerante | B2, B8, F6 | Chico |
| 12 | Apagado independiente de la cuchilla | S5 | Hardware |

El paso 11 conviene pedirlo ya, porque B2 bloquea el robot y depende de otra persona. Hasta tener S5 resuelto: no trabajar cerca de la cuchilla sin
cortar la batería, aunque los nodos estén cerrados.

**Decisiones del grupo:** cuánto puede moverse solo el robot para volver al cerco (B4), si se frena al perder la app (F8), y para qué sirve el límite de
pasadas (F3).
