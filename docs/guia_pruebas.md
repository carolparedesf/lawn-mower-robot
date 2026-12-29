# Guía de pruebas y procedimientos (versión final)

Desde actualizar el repo en la Pi hasta probar cada modo, con lo que cambió en el lanzamiento.
Rama de trabajo: `integracion`. Usuario de la Pi: `mow`, workspace en `~/mow_v2`.

Regla de oro: **cada paso nuevo primero con el robot levantado y las cuchillas desconectadas**. Recién
cuando todo responde bien se baja al suelo, a velocidad baja y con el e-stop a mano.

---

## 0. Qué cambió en el lanzamiento

| Cambio | Qué significa en la práctica |
|---|---|
| Modelo de visión en `~/mow_v2/vision/models/ncnn_320` | Antes apuntaba a `~/lawn-mower-robot`. Si el modelo no está en esa carpeta, `vision_node` no arranca |
| La visión sigue **apagada por defecto** (`vision:=false`) | Sin visión no hay `/vision/grass_present` y la cuchilla **nunca** arranca en los modos automáticos (`require_grass: true`). Para cortar: `vision:=true` |
| Lidar TF-Mini a **10 Hz** (antes 5 Hz) | `ros2 topic hz /tfmini/range` debe dar ~10 Hz |
| Perimetral con lidar **apagado por defecto** (`use_lidar: false`) | `auto_perimeter` sigue el borde con bumpers y sonares, como antes. El lidar se enciende a mano (sección 6) |
| Rodeo de obstáculos (`obstacle_bypass`) nuevo, **apagado** | Solo actúa en `auto_parallel` y solo si se lo habilita (sección 7). Distancia al obstáculo 0,25 m |
| Paralelo: alternar avanzar y girar ya no cuenta como progreso | Si el robot se queda "bailando" en el lugar, el seguidor pasa a `ERROR no_progress` a los 20 s. Siempre activo |

---

## 1. Actualizar el repo en la Pi

```bash
ssh mow@mow.local
cd ~/mow_v2
git status                       # si hay cambios locales sin guardar, ver abajo
git fetch origin
git checkout integracion
git pull --ff-only origin integracion
git log --oneline -3             # arriba debe estar "TF-Mini: lidar del perimetral apagado por defecto..."
```

Si `git status` muestra archivos modificados en la Pi (por ejemplo un YAML ajustado en el patio):

```bash
git stash push -m "ajustes-pi-$(date +%F)"   # los guarda aparte
git pull --ff-only origin integracion
git stash list                               # para recuperarlos después: git stash pop
```

Para volver atrás si algo sale mal, anotá antes el commit en que estabas (`git log --oneline -1`) y después
`git checkout <ese-commit>` y recompilá.

## 2. Compilar

```bash
sudo apt install ros-humble-twist-mux ros-humble-robot-localization   # solo la primera vez
cd ~/mow_v2/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

Debe terminar sin `Failed`. Con `--symlink-install` los cambios en los `.py` y `.yaml` de `src/` se ven sin
recompilar; si agregás un archivo nuevo o un nodo nuevo, sí hay que recompilar.

Pruebas rápidas sin el robot (opcional, en la Pi o en la compu):

```bash
cd ~/mow_v2/ros2_ws/src/lawnbot_nav && python3 -m pytest -q test      # ~461 pasan
cd ~/mow_v2/bridge && python3 -m pytest -q                            # 46 pasan
```

## 3. Firmware del ESP32 (solo si cambió)

```bash
cd ~/mow_v2/firmware
pio run -e mow_tasks -t upload
```

Antes de subir, parar el robot (`sudo systemctl stop lawnbot`) para liberar `/dev/esp32`.

## 4. Antes de lanzar

```bash
sudo systemctl start pigpiod                 # motores de corte y TF-Mini
ls -l /dev/esp32 /dev/tfmini                 # deben existir los dos
ls -l /dev/camera                            # la Brio 100 (regla udev, docs/setup_usb.md); solo si vas a usar visión
export ROS_DOMAIN_ID=42                      # en CADA terminal donde uses ros2
sudo systemctl status mosquitto              # la app habla con el robot por MQTT
```

Revisar también la batería y que la cámara esté conectada si vas a usar visión.

## 5. Lanzar

### 5.1 Como servicio (arranque normal)

```bash
sudo systemctl restart lawnbot               # robot.launch.py con las opciones por defecto
journalctl -u lawnbot -f                     # ver la salida
```

El bridge de la app corre aparte. Si en la Pi existe `bridge.service`, reiniciarlo también:
`sudo systemctl restart bridge`. Si no existe, lanzar a mano con `app:=true` (5.2).

**Un solo bridge a la vez.** `bridge.service` y `app:=true` usan el mismo cliente MQTT (`robot_pi`): si corren
los dos, Mosquitto desconecta a uno cada vez que entra el otro y cada uno republica su modo cada 1 s, así que el
robot salta entre manual y automático. Con el servicio activo, no usar `app:=true`.

### 5.2 A mano (para pruebas, con las opciones que hagan falta)

```bash
sudo systemctl stop lawnbot                  # que no corran dos a la vez
sudo systemctl stop bridge                   # con app:=true: si no, hay dos bridges y el modo salta (5.1)
systemctl is-active bridge                   # debe decir inactive (o que no existe)
ros2 launch lawnbot_bringup robot.launch.py vision:=true app:=true
```

Sin `app:=true` (bridge como servicio) no hace falta parar `bridge`. Al terminar las pruebas, volver al servicio con
`sudo systemctl start bridge`.

Opciones útiles:

| Opción | Valores | Para qué |
|---|---|---|
| `vision` | `false` / `true` | Cámara + modelo. **`true` para que corte en automático** |
| `app` | `false` / `true` | Lanza `bridge.py` si no corre como servicio |
| `gps_mode` | `anchor` / `base` / `full` | `anchor`: promedia el GPS al arrancar (robot quieto hasta que `/gps_anchor/status` diga `ANCHORED`). `base`: arranca en el punto marcado, sin esperar al GPS. `full`: fusiona cada fix |
| `use_sonar_filter` | `true` / `false` | Filtro de sonares (dejar en `true`) |
| `hardware` | `true` / `false` | TF-Mini y motores de corte (necesita `pigpiod`) |

Para dejar la visión encendida siempre con el servicio, editar `/etc/systemd/system/lawnbot.service`, agregar
` vision:=true` al final de la línea `ExecStart` (dentro de las comillas) y hacer
`sudo systemctl daemon-reload && sudo systemctl restart lawnbot`.

### 5.3 Prueba mínima en el piso (sin modos automáticos)

```bash
ros2 launch lawnbot_bringup test.launch.py
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/cmd_vel_manual   # otra terminal
```

Sirve para revisar odometría, sonares, bumpers y RViz antes del lanzamiento completo.

### 5.4 Comprobaciones después de lanzar

```bash
ros2 node list                                # mode_manager, twist_mux, safety_gate, perimeter, obstacle_bypass...
ros2 topic info /cmd_vel -v                   # UN solo publicador: safety_gate
ros2 topic echo /nav/active_mode --qos-durability transient_local --qos-reliability reliable
ros2 topic hz /tfmini/range                   # ~10 Hz
ros2 topic echo /tfmini/range --field range   # caja a 25 cm del costado derecho: ~0,25
ros2 topic echo /gps_anchor/status            # con gps_mode anchor, esperar ANCHORED
ros2 topic echo /vision/grass_present         # solo con vision:=true
ros2 topic echo /blade/status                 # por qué la cuchilla corre o no
```

---

## 6. Probar cada modo desde la app

Orden recomendado: manual → aleatorio → perimetral → líneas paralelas. En cada uno: primero levantado, después
en el suelo. Para cortar cualquier modo: **Stop** en la app. Si el robot pierde la app (heartbeat del bridge)
por 3 s, pasa solo a `idle` y se detiene.

### Seguridad, antes de cada modo (robot levantado)
- Un bumper delantero por vez: el avance se corta (`bumper_front`), el giro y el retroceso siguen.
- Mano frente al sonar central: frena a 0,30 m y se para a 0,10 m.
- **No apretar dos bumpers a la vez** (B3+B4, B1+B5 o B2+B5): el firmware entra en e-stop enganchado.
  Para liberarlo: botón de la app o `ros2 topic pub --once /estop std_msgs/msg/Bool "{data: false}"`.

### 6.1 Manual
App → Manual → joystick. Esperado: las ruedas siguen el joystick; al soltar, se paran en ~0,5 s.
La cuchilla se puede pedir desde la app en manual (pasa igual por `blade_controller`).

### 6.2 Aleatorio (`auto_random`)
Avanza hasta encontrar obstáculo y gira al azar. Esperado: frena antes de la pared y cambia de rumbo.

### 6.3 Perimetral (`auto_perimeter`)
**Sin lidar (por defecto):** sigue el borde tocándolo con el bumper derecho (B4), como antes.

**Con lidar (para las pruebas perimetrales):** el nodo lee `use_lidar` solo al arrancar, así que:

```bash
nano ~/mow_v2/ros2_ws/src/lawnbot_nav/config/perimeter.yaml     # use_lidar: true
cd ~/mow_v2/ros2_ws && colcon build --symlink-install --packages-select lawnbot_nav
sudo systemctl restart lawnbot          # o volver a lanzar a mano
```

Esperado: sigue la pared a ~0,25 m del costado derecho (`lidar_target_distance: 0.25`), a 0,15 m/s.
Los sonares laterales se ignoran en este modo; el central y los bumpers siguen protegiendo.
Al terminar las pruebas, volver `use_lidar: false` si no quedó bien, o dejarlo en `true` si se aprueba.

### 6.4 Líneas paralelas (`auto_parallel`)
Necesita un **cerco dibujado en la app** y la localización lista (`ANCHORED` con `gps_mode:=anchor`, o el
punto base con `gps_mode:=base`). Sin cerco el seguidor no arranca solo (`require_geofence_for_auto_start`).

```bash
ros2 topic echo /coverage/status      # OK lineas=... o ERROR:<causa> (un cerco en L da "poligono no convexo")
ros2 topic echo /follower/state       # IDLE | RUNNING | PAUSED | DONE | ERROR
```

Esperado: recorre las líneas dentro del cerco y frena del todo si sale del cerco (`geofence_breach`).
Si se queda girando y avanzando en el lugar, ahora termina en `ERROR no_progress` (20 s sin acercarse al punto) en lugar de seguir.

## 7. Rodeo de obstáculos (solo en paralelo)

Apagado por defecto. Para probarlo, con el robot en `auto_parallel`:

```bash
ros2 topic pub --once /bypass/enable std_msgs/msg/Bool "{data: true}"    # encender
ros2 topic pub --once /bypass/enable std_msgs/msg/Bool "{data: false}"   # apagar
```

Esperado: con un obstáculo en la ruta (a ~0,45 m del sonar central), gira a la izquierda, lo bordea con el
lidar a 0,25 m y vuelve a la línea del otro lado. Si no puede (más de 15 m o 120 s, o cerca del borde del
cerco), se rinde y el paralelo sigue normal.

## 8. Corte de pasto

La cuchilla solo arranca con todo esto a la vez: modo manual o automático vigente, pedido de cuchilla desde la
app, **visión encendida y viendo pasto** (`/vision/grass_present` en `true`) y ninguna condición de seguridad
(levantado, volcado, fuera del cerco, e-stop). El motivo se ve en `/blade/status`.

Para probar la cuchilla sin pasto (robot levantado y **sin la hoja puesta**):

```bash
ros2 topic pub -r 4 /blade/force_cut std_msgs/msg/Bool "{data: true}"    # se salta solo la condición de pasto
```

## 9. Qué guardar de cada prueba

- El CSV de la corrida en `~/mow_tests/` (lo genera `path_recorder`).
- Rastros en RViz (`rviz/robot.rviz`, Fixed Frame `map`): `/path/local`, `/path/gps`, `/path/global`.
- Una nota con: modo, opciones de lanzamiento, hora, si cortó, y qué alerta apareció en la app.
- Video del robot en el suelo para cada modo (todavía falta el de paralelo en el robot real).

## 10. Si algo falla

| Síntoma | Qué revisar |
|---|---|
| Las ruedas no se mueven | `ros2 topic info /cmd_vel -v` (un solo publicador), `/nav/safety_alert`, agente micro-ROS conectado |
| Avance bloqueado con `sensor_timeout` | Un sonar o bumper sin datos por más de 1 s |
| La app no cambia de modo | `mosquitto` activo, bridge corriendo, celular en la misma red |
| El modo salta entre manual y automático cada ~1 s, y el log repite `MQTT conectado` | Dos bridges a la vez: `systemctl status bridge`; si está activo y se lanzó con `app:=true`, `sudo systemctl stop bridge` |
| La app queda en "conectando" | La IP del broker en la app (⚙) debe ser la de la Pi (`hostname -I`); la app no la guarda y vuelve a la de fábrica al abrirla |
| `/tfmini/range` sin datos | `pigpiod` activo, `/dev/tfmini` existe |
| La cuchilla no arranca | `/blade/status`; casi siempre es la visión apagada o `grass_present` en `false` |
| `vision_node` no arranca | El modelo debe estar en `~/mow_v2/vision/models/ncnn_320` |
| `/vision/status` en `sin_camara` | `ls -l /dev/camera`: si no existe, la cámara está desconectada o falta instalar la regla udev (`docs/setup_usb.md`). El log dice `no existe /dev/camera` |
| Paralelo no arranca | Falta el cerco en la app o la localización no está lista |

Volver a lo anterior: `git checkout <commit-anotado>`, `colcon build --symlink-install`, reiniciar `lawnbot`.

## 11. Pruebas hechas

### 27/12/2026, rama `camara-puerto-fijo` (adentro, sin GPS)

| Prueba | Resultado |
|---|---|
| Regla udev: `/dev/esp32`, `/dev/tfmini`, `/dev/camera` | OK, los tres existen |
| Cámara sola (`vision.launch.py`) | OK: `/dev/camera -> /dev/video0`, 640x480 MJPG 15 fps, ~1 inferencia/s de ~250 ms |
| Cámara desenchufada y vuelta a enchufar | OK: `/vision/status` pasa a `sin_camara` y vuelve a `ok` solo |
| Visión con el modelo (video en el navegador) | OK: adentro marca `barrera`, `otro` y `caminero`, pasto 0 % |
| TF-Mini (`hardware.launch.py`) | OK: `/tfmini/range` a 10,0 Hz |
| App conectada al broker de la Pi | OK, cargando a mano la IP de la Pi en ⚙ |
| Perimetral (`auto_perimeter`) con bumpers | Probado. El log del nodo decía `lidar si`: revisar `use_lidar` en `perimeter.yaml` de la Pi |
| Lanzamiento completo con `app:=true` | Falló: el modo saltaba por dos bridges a la vez (ver 5.1 y 5.2) |

Pendiente: teleop (5.3), perimetral con lidar, aleatorio y paralelo (afuera, con `/gps_anchor/status` en
`ANCHORED`: adentro sin GPS el cerco da `geofence_breach` y el paralelo arma una ruta vacía), rodeo de obstáculos
y corte con pasto.
