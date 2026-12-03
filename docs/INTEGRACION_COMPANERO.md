# Integración del trabajo del compañero

Fecha: 3/12/2026. Solo análisis: **no se hizo merge ni se cambió código**. Falta el OK para ejecutar el plan.

- Suyo: remoto `companero`, rama `companero/integracion` (`54376f3`). Sus otras ramas están contenidas en ella.
- Nuestro: `feat/nav-autonoma` (`7462336`). "F6", "F4", "B3", etc. son los IDs de [ANALISIS_SISTEMA.md](ANALISIS_SISTEMA.md).

## Resumen

- Partió de nuestro `e75b3dd` (27/11). Le faltan nuestros **21 commits** posteriores.
- **No tocó el PID ni el control de ruedas.** En el firmware solo cambió la comunicación micro-ROS.
- Traer: **micro-ROS** (lo más valioso), el launch del agente y, corregidos, las ruedas en RViz y el frame del TF-Mini.
- Reescribir: `lawnbot_bringup` y las líneas en `odom`.
- No traer: velocidades y corte al 100 %, freno del cerco y filtros de GPS.
- **No usar su `robot.launch.py` ni `lawnbot.service` con nuestro código:** lanzaría dos veces los motores de corte y el seguidor.

## 1. Base de su copia

| Commit nuestro | Archivos distintos de `c360697` | Diferencia de contenido |
|---|---|---|
| **`e75b3dd`** (27/11 12:52) | 322 | solo `.vscode/settings.json` (3 líneas, nuevo) |
| `da80084` (el anterior) | 322 | además `node_utils.py` y `fake_ros.py` |
| `92e1a4c` (el siguiente) | 327 | además GPS, cerco y bridge |

De los 322 archivos de `e75b3dd`, 321 difieren **solo en el permiso** (`100644` → `100755`, probablemente por la forma de copiar) y uno es el
nuevo. El contenido es idéntico.

## 2. Commit por commit

"Cherry-pick" es el resultado de aplicarlo solo sobre nuestra rama, en un clon descartable.

| Commit | Qué cambia | Clase | Cherry-pick |
|---|---|---|---|
| `03d7f00` | Crucero 0,5 m/s, cuchilla 1,0 | CHOCA | 4 conflictos |
| `2a15726` | Freno al salir del cerco en paralelo; sonar a 0,60 / 0,25 m | DUPLICADO y CHOCA | 5 conflictos |
| `9b1f553` | Líneas en `odom`, ancladas en los giros | NUEVO | 2 conflictos |
| `f2d4abd` | Filtro de fixes y rechazo de atípicos | DUPLICADO | 2 conflictos |
| `a8273b9` | micro-ROS y `agent.launch.py` | NUEVO | limpio |
| `4f517ed` | `lawnbot_bringup` | NUEVO, pero CHOCA | limpio (el problema es de comportamiento) |
| `0b45b61` | Merge de sus ramas | sin cambios propios que traer | |
| `9041461` | RViz y frame del TF-Mini | NUEVO (frame) / DUPLICADO (RViz) | depende de `4f517ed`; juntos, limpio |
| `54376f3` | `/joint_states` de las ruedas | NUEVO | limpio, **pero no arrancaría** |

### `a8273b9`: micro-ROS (F6)

| Cambio | Antes | Suyo |
|---|---|---|
| Odometría | 50 Hz | 25 Hz |
| Ping / espera | 200 / 100 ms | 1000 / 200 ms |
| Corte por agente caído (3 fallos) | ~0,6 s | ~2 a 3 s |
| Reintento sin agente | 200 ms | 200 ms (constante aparte) |
| `cmd_vel`, sonares, bumpers, batería | RELIABLE | BEST_EFFORT |
| Odometry, `estop`, `robot/events` | RELIABLE | igual |

- **Resuelve la parte principal de F6** (sesión más tolerante) y baja el tráfico serie y la CPU. No tenemos nada equivalente.
- **Falta de F6:** al desconectarse todavía se borra `estop_external`, y el agente no corre con más prioridad.
- **QoS:** revisadas nuestras suscripciones a sonares, bumpers y batería (incluido `bridge.py`): todas usan `qos_profile_sensor_data`.
  Son compatibles. Un nodo nuevo que se suscriba con QoS por defecto no recibiría nada.
- El frenado de las ruedas no cambia: sigue el timeout de `cmd_vel` de 500 ms.
- `ODOM_PUB_HZ` 25 deja margen frente al `sensor_timeout` del EKF (40 ms contra 150 ms).
- Los motivos que da el commit (puerto saturado, caídas falsas) no los medimos nosotros.
- `agent.launch.py` (puerto `/dev/esp32`, 921600, `respawn`) también es nuevo: hoy el agente se lanza a mano.

### `9b1f553`: líneas en `odom` (F4)

Convierte la ruta de `map` a `odom` al recibirla y al iniciar, y la vuelve a anclar en cada waypoint si la corrección está entre
0,15 y 1,5 m. Es la dirección que proponía F4 y no la tenemos (solo en modo Prueba). La idea sirve; la implementación no alcanza:

1. **El re-anclaje devuelve el error del GPS a las pasadas.** 0,15 a 1,5 m es el rango del ruido normal (mediana de 1,3 m en la
   simulación con sigma 1,5 m), y las líneas están a 0,27 m. Cada giro puede mover la pasada siguiente más que la separación.
2. **El primer anclaje usa una sola muestra** de `map → odom`: todo el recorrido queda corrido por el error de ese instante.
3. **Pasado 1,5 m deja de corregir:** compara contra el último anclaje, así que una deriva acumulada se toma como "salto" mientras dure.
4. **No encaja con nuestro seguidor:** usa la TF (`TransformListener`), que sacamos por CPU. El nuestro lee `/odometry/global` y cambia a
   `/odometry/local` en modo Prueba.

Los puntos 1 a 3 salen de leer el código; no los simulamos. Sus tests cubren las funciones puras, no el nodo.

**Propuesta:** reescribir. Anclar una vez al iniciar (promediando unos segundos), sin re-anclaje por defecto, y calcular `map → odom`
con las dos odometrías. El cerco sigue en `map`. Queda por medir en el pasto cuánto deriva `odom` en un recorrido completo.

### `4f517ed`: `lawnbot_bringup` (B3)

Un launch para todo, `test.launch.py` para teleop y un servicio de `systemd`. No tenemos nada así y conviene tenerlo, pero **tal como está
choca**:

| Problema con nuestro código | Efecto |
|---|---|
| Incluye `hardware.launch.py`, y nuestro `nav.launch.py` ya lo incluye (`hardware:=true`) | **Dos `cutting_motors` peleando por el PWM**, dos `tfmini_node` |
| Incluye `waypoint_follower.launch.py`, y nuestro `nav.launch.py` ya lanza el seguidor | Dos seguidores publicando |
| El servicio carga solo `/opt/ros/humble` y `~/mow_v2/ros2_ws` | El agente está en `~/microros_ws`: no se encontraría |
| Rutas `~/mow_v2` | Las nuestras son otras (`~/lawn-mower-robot`) |
| Arranque al encender | Con S1 abierto, si el bridge conserva un modo automático el robot puede salir andando solo |

Sobre B3: **ayuda en parte**. `include()` resuelve los paquetes antes de lanzar nada, así que un paquete sin compilar aborta sin dejar
nodos; y `systemd` mata todo el grupo al detenerse. Pero `nav.launch.py` sigue igual (`safety_gate` último, sin control de duplicados) y un
ejecutable faltante todavía puede cortar a mitad.

`test.launch.py` es útil casi sin cambios (no lanza modos automáticos ni cerco).

### `9041461` y `54376f3`: RViz

- **TF-Mini en `Lidar_Link`: NUEVO y correcto.** Nuestro `tf_mini_link` no existe en el URDF.
- **`robot.rviz`: DUPLICADO. Es mejor lo nuestro** (`robot_real.rviz` + `rviz_remoto.launch.py`, con tests). El suyo agrega la vista
  de `/tfmini/range`: se puede copiar solo eso.
- **`/joint_states`: NUEVO**, con dos problemas:
  - En nuestro repo `joint_state_from_odom.py` no tiene permiso de ejecución (`100644`; en el suyo `100755`). `ros2 launch` no encontraría
    el ejecutable y fallaría `localization.launch.py`.
  - Es otro nodo Python que recibe la odometría a 25-50 Hz. Con ~3 ms por mensaje son unos 8 a 15 % de un núcleo (B10), solo para ver
    girar las ruedas. Conviene un argumento apagado por defecto, o publicar a menor ritmo.

### `f2d4abd`: GPS. Es mejor lo nuestro

| | Nuestro | Suyo |
|---|---|---|
| Fixes malos | 2D, `eph` > 8 m, HDOP > 2,5, saltos imposibles, con tests | error (95 %) > 3 m |
| `odom1_pose_rejection_threshold` | 3,0 | 5,0 |

No traer. Su límite de 3 m es mucho más estricto: con los valores que vimos el 27/11 (18 a 60 m) y sin medición al aire libre, podría dejar
al robot sin GPS. El límite se decide con esas mediciones.

### `2a15726`: cerco. Es mejor lo nuestro, con un choque de nombres

- Nosotros frenamos **todos** los automáticos con `/geofence/inside` en false (`outside_fence`). Él frena solo `auto_parallel`, y recién a más
  de 1 m por fuera.
- **Choque:** `geofence_breach` en nuestro código es un aviso suave cerca del borde que **no frena**; en el suyo es la alerta que frena.
- Su tolerancia hacia afuera puede servir de dato para B4, que sigue pendiente de decisión.
- Sonares a 0,60 / 0,25 m (nosotros 0,30 / 0,10): pensados para 0,5 m/s. No traer con el resto; si en el pasto frena tarde a 0,3 m/s o
  durante el impulso, ajustarlo aparte.

### `03d7f00`: velocidades y corte. CHOCA

| | Nuestro | Suyo |
|---|---|---|
| Avance automático | impulso 0,5 por 0,8 s, crucero 0,3 (perimetral 0,15) | 0,5 constante |
| Cuchilla y bordeadora | 0,90 con rampa de 1,5 s | 1,0 sin rampa |
| Seguidor: lookahead / frenado | 0,5 / 0,6 m | 1,0 / 1,0 m |
| Retroceso de `random_walk` | 0,50 m | 0,70 m |

Son dos respuestas al mismo problema (en el pasto no arranca). **Recomendación: mantener lo nuestro.** A 0,5 m/s constante el atraso de la
pose pesa más (B9), y un lookahead de 1,0 m con líneas a 0,27 m puede cortar las vueltas (sin probar). El commit dice que el 100 % está
"probado": conviene preguntarle con qué batería y carga.

## 3. PID y control de ruedas

**No los tocó.** El único archivo de firmware que cambió es `firmware/src/main_tasks.cpp`, y solo en frecuencia de publicación, ping y QoS.

Pero **su firmware es el del 27/11**: no tiene nuestro PWM hasta 255, el cambio de PID ni el impulso por rueda. Si se grabó su versión en el
ESP32, esas mejoras no están en el robot. Hay que confirmar qué firmware y qué workspace (`mow_v2`) se están usando.

## 4. Plan

Un commit propio por paso, sobre `feat/nav-autonoma`, sin merge. Cuando se usa cherry-pick es con `-n` y mensaje nuevo ("Basado en
`<hash>` de gonzalezf333"), porque sus commits llevan `Co-Authored-By`.

| Paso | Qué | Cómo | Tests |
|---|---|---|---|
| 1 | micro-ROS (`a8273b9`, firmware) | cherry-pick | `pio run -e mow_tasks`; tests de `test/host`; test nuevo de que las suscripciones a sonares, bumpers y batería son BEST_EFFORT. En el robot: `ros2 topic hz` y contar sesiones del agente |
| 2 | `agent.launch.py` | cherry-pick | test de puerto, baudios y `respawn` |
| 3 | Frame del TF-Mini | reescribir (1 línea, más el default de `tfmini_node.py`) | test de que el frame existe en el URDF |
| 4 | `/joint_states` | reescribir: permiso de ejecución y argumento apagado por defecto | test del permiso y del launch |
| 5 | `lawnbot_bringup` | reescribir sobre `4f517ed`: sin hardware ni seguidor repetidos, rutas y entornos nuestros, `test.launch.py` | test que expande el launch y exige cada nodo una sola vez |
| 6 | Líneas en `odom` (F4) | reescribir | tests con salto y deriva de GPS; escenario en `tools/node_scenarios.py`; prueba en el pasto |

- Los pasos 1 y 2 son independientes del resto. El 1 requiere grabar el ESP32 **con nuestro firmware actual**.
- El servicio del paso 5 se agrega pero **no se habilita** hasta resolver S1 y la hora (B8).
- Los problemas de seguridad del análisis (S1 a S4) siguen abiertos y su repo no los resuelve; conviene hacerlos antes del paso 5.
- En la Pi no se toca nada sin avisar.

## 5. Decisiones pendientes

1. ¿Se aprueba el plan, o solo algunos pasos?
2. ¿Se mantiene impulso 0,5 → crucero 0,3 y cuchilla 0,9? (recomendado: sí)
3. ¿Qué firmware y qué workspace tiene hoy el robot?
4. ¿Se completa F6 en el paso 1 (conservar el e-stop externo al desconectarse)?

## Cómo se verificó

| Tests (laptop, sin ROS en vivo) | Su `54376f3` | Nuestro `7462336` |
|---|---|---|
| `lawnbot_nav` | 444 pasan, 8 omitidos | 555 pasan, 19 omitidos |
| `lawnbot_localization` | 7 pasan | 8 pasan |
| `berryimu_gps` (sin los 3 de estilo) | no tiene | 22 pasan, 4 omitidos |

Los 3 tests de estilo de `berryimu_gps` fallan al cargarse en la laptop, en las dos versiones. No se compiló el firmware, no se corrieron sus
launch y no se probó nada en la Pi ni en el robot.
