# Ver el robot real en RViz desde la laptop

Con esto se ve en la laptop, en vivo, lo que está pasando en el robot: el modelo del robot moviéndose, las dos odometrías,
el GPS, el cerco con su margen, la ruta del modo paralelo y los sonares. Todo viaja por WiFi con ROS 2 (DDS): **en la Pi no se
agrega ningún nodo**. En la laptop solo se abre RViz.

**Es para diagnosticar, no para dejarlo abierto todo el tiempo.** La Pi está justa de CPU: cada topic que la laptop mira
es trabajo extra para la Pi (tiene que mandar cada mensaje también por WiFi). Abrirlo, mirar lo que hace falta y cerrarlo.
**Nunca suscribir la cámara por WiFi** (ni agregar un display de imagen en RViz): son varios MB por segundo y satura la red
y la Pi. La config no la incluye a propósito.

## Qué se ve

Config: `ros2_ws/src/lawnbot_nav/config/robot_real.rviz` (vista desde arriba, Fixed Frame `map`).

| En RViz | Topic | Qué es |
|---|---|---|
| Robot | `/robot_description` + TF | el modelo 3D del robot (mallas de `mow_simplified`) |
| TF | `/tf`, `/tf_static` | los ejes de cada pieza del robot y `map` → `odom` → `base_footprint` |
| Odometría local (azul) | `/odometry/local` | ekf_local: ruedas + IMU, suave pero se desvía con el tiempo |
| Odometría global (naranja) | `/odometry/global` | ekf_global: lo anterior + GPS (la posición que usa todo) |
| GPS (violeta, con su círculo de error) | `/odometry/gps` | cada fix que navsat_transform le pasa al filtro |
| Cerco (verde) | `/geofence/polygon` | el cerco que mandó la app, ya en `map` |
| Margen (ámbar) | `/geofence/margin` | la franja de `inner_margin_m` (0,5 m) donde aparece el aviso "Cerca del borde" |
| Modo paralelo | `/coverage/markers` | la región de trabajo (cerco menos 1 m), la ruta y los puntos |
| Ruta del seguidor (blanco) | `/follower/path` | la ruta que está siguiendo el seguidor |
| Sonares (amarillo) | `/sonar_filtered/left`, `center`, `right` | el cono de cada sonar con la distancia medida |
| Obstáculos de la cámara (rojo) | `/vision/obstacles` | solo las posiciones que detecta la visión (no la imagen) |

No hay marcadores de alertas en el sistema: las alertas se ven en la app (o con `ros2 topic echo /nav/safety_alert`).
El margen (`/geofence/margin`) aparece cuando la Pi tiene la versión de `lawnbot_nav` que lo publica (`subirpi` y compilar).

**Fixed Frame `map` o `odom`.** Por defecto es `map`: se ve todo donde está de verdad (cerco, ruta, GPS). Conviene
cambiarlo a `odom` (arriba a la izquierda, *Global Options → Fixed Frame*):
- para ver solo cómo se mueve el robot según las ruedas y el IMU, sin los saltos que mete el GPS (por ejemplo, para revisar
  si un giro o un avance de 1 m da lo que tiene que dar);
- si ekf_global no está corriendo o todavía no publica `map` → `odom` (RViz dice *"Frame [map] does not exist"*);
- con el robot levantado en el banco, sin GPS.
En `odom` el cerco y la ruta quedan corridos o no se ven (están en `map`).

## Preparar la laptop (una sola vez, o cuando cambie el código)

Desde la carpeta del repo, con el código al día (`git pull`):

```bash
cd ~/lawn-mower-robot/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select lawnbot_nav mow_simplified   # mow_simplified trae las mallas del robot
```

## Abrirlo

En una terminal nueva:

```bash
verrobot                                              # export ROS_DOMAIN_ID=42; export ROS_LOCALHOST_ONLY=0
source /opt/ros/humble/setup.bash
source ~/lawn-mower-robot/ros2_ws/install/setup.bash
ros2 launch lawnbot_nav rviz_remoto.launch.py
```

- `verrobot` es un alias que ya está en el `~/.bashrc` de la laptop. **No poner `export ROS_DOMAIN_ID=42` fijo en el
  `.bashrc`**: así cada terminal arranca en otro dominio y la simulación de la laptop no se mezcla con el robot real. Solo
  la terminal donde se corrió `verrobot` ve el robot.
- El launch revisa el entorno antes de abrir RViz y avisa (abre igual) si `ROS_DOMAIN_ID` no es 42, si
  `ROS_LOCALHOST_ONLY=1`, o si falta `mow_simplified` (el robot se vería sin mallas).
- Abre **solo** `rviz2`: nada de `display.launch`, `robot_state_publisher` ni `joint_state_publisher`, porque los TF y
  `/robot_description` ya los publica la Pi. Si se lanzaran también en la laptop habría dos fuentes de TF.
- Desde la terminal de VS Code (instalado como snap) rviz2 se caía al abrir (*"Settings schema ... does not contain a key
  named 'antialiasing'"*). El launch ya lo arregla solo (le pasa a rviz2 el entorno sin las variables del snap); si se abre
  `rviz2` a mano, hacerlo desde una terminal común.

## Comprobar que la laptop ve el robot

En la misma terminal (después de `verrobot` y los `source`):

```bash
ros2 daemon stop          # por si quedó el daemon de otro dominio
ros2 topic list           # tienen que aparecer /tf, /odometry/global, /geofence/polygon, /cmd_vel, ...
ros2 topic hz /tf         # ~25 Hz con todo corriendo (ekf_local 15 + ekf_global 10)
ros2 topic echo --once /odometry/global
```

Si `ros2 topic list` muestra los topics y `ros2 topic hz /tf` da un número, RViz va a andar.

## Si no se ve nada

1. **¿Mismo dominio y misma red?** `echo $ROS_DOMAIN_ID` tiene que dar 42 en la laptop (en la Pi ya es 42), y las dos
   tienen que estar en la misma red WiFi (`ip a` en la laptop, `ssh mow hostname -I` en la Pi: mismo rango).
2. **La red de la facultad bloquea el multicast.** ROS 2 descubre los otros equipos con multicast y muchas redes
   institucionales lo bloquean, o aíslan a los clientes entre sí. Si `ssh mow` anda pero `ros2 topic list` no muestra nada
   de la Pi, probar con el **hotspot del celular**: conectar la laptop y la Pi al celular y volver a probar.
3. **Firewall de la laptop (ufw).** `sudo ufw status`. Si está activo, dejar pasar lo que llega desde la Pi:
   `sudo ufw allow from <IP de la Pi>` (y `sudo ufw delete allow from <IP de la Pi>` para sacarlo después). Con el dominio
   42, DDS usa puertos UDP desde el 17900 en adelante.
4. **Hora desincronizada.** Si los topics llegan pero RViz dice cosas como *"Message Filter dropping message"*,
   *"extrapolation into the future"* o el robot no aparece, comparar la hora: `date` en la laptop y `ssh mow date`. Si
   difieren en más de un segundo, activar la hora por red en las dos: `sudo timedatectl set-ntp true` (o instalar
   `chrony`). La Pi no tiene reloj propio: sin internet arranca con la hora vieja, y en la red de la facultad puede no
   llegar al servidor de hora; con el hotspot del celular (que tiene internet) se corrige sola.
5. **Plan B: Foxglove.** Si el multicast no hay forma de que pase, `foxglove_bridge` manda los topics por una sola
   conexión TCP (websocket, puerto 8765), que casi ninguna red bloquea. Ojo: este sí es un nodo en la Pi (consulta antes
   de instalarlo): `sudo apt install ros-humble-foxglove-bridge` y `ros2 launch foxglove_bridge foxglove_bridge_launch.xml`
   en la Pi; en la laptop, la app Foxglove → *Open connection* → `ws://<IP de la Pi>:8765`. Mirar pocos topics, por la CPU.

## Probarlo sin el robot (con la simulación)

Para revisar la config sin la Pi, en **otro dominio** (no el 42, para no meterse con el robot):

```bash
export ROS_DOMAIN_ID=85
ros2 launch lawnbot_nav nav.launch.py hardware:=false geofence_conversion_mode:=datum datum_lat:=-25.3 datum_lng:=-57.6
ros2 launch lawnbot_nav sim_world.launch.py world:=room
ros2 run robot_state_publisher robot_state_publisher ~/lawn-mower-robot/ros2_ws/install/mow_simplified/share/mow_simplified/urdf/mow_simplified.urdf
ros2 launch lawnbot_nav rviz_remoto.launch.py dominio_robot:=85     # dominio_robot: el que se espera (si no, avisa)
```

En la simulación no hay `/odometry/local`, `/odometry/gps` ni visión (esos displays quedan "sin mensajes"); el resto se
ve igual que con el robot.
