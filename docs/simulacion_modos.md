# Simular los modos de navegación y grabar videos

Dos formas de ver los modos automáticos (`auto_parallel`, `auto_random`, `auto_perimeter`, con o sin `potential_field`)
sin el robot. Las dos usan los mismos escenarios (`lawnbot_nav/sim_scenarios.py`) y el mismo robot simulado
(`fake_robot`: sonares, bumpers, lidar del costado (`/tfmini/range`) e IMU en un mundo con paredes y obstáculos, `config/sim_room.yaml` y `sim_field.yaml`).

| Escenario | Mundo | Modo | potential_field | Qué muestra |
|---|---|---|---|---|
| `parallel` | campo 30×30 | auto_parallel | sí | barrido en líneas + pure pursuit; un obstáculo queda dentro del cerco |
| `parallel_bypass` | campo 30×30 | auto_parallel | no (rodeo con lidar) | lo bordea con el lidar a 25 cm y retoma la línea del otro lado |
| `parallel_no_pf` | campo 30×30 | auto_parallel | no | lo mismo sin evasión: el gate frena y el seguidor termina en `ERROR no_progress` |
| `random` | cuarto 10×8 | auto_random | no | rebote aleatorio dentro del cerco |
| `random_pf` | cuarto 10×8 | auto_random | sí | rebote con evasión por campo de potencial |
| `perimeter` | cuarto 10×8 | auto_perimeter | no | seguimiento de borde a 25 cm con el lidar (sin tocar la pared) |
| `field_random` | campo 30×30 | auto_random | sí | cerco grande con la pared recta y la barrera en L |

## 1. Sin ROS: `tools/sim_modes.py` (video estilo RViz)

Corre **los nodos reales** de `lawnbot_nav` (mode_manager, geofence_node, coverage_parallel, waypoint_follower, random_walk,
perimeter, potential_field, coverage_map, sonar_filter, imu_watchdog, safety_gate) sobre la capa de ROS falsa de
`tools/fake_ros.py`, con un reloj simulado (va mucho más rápido que el tiempo real). Solo `twist_mux` está reimplementado,
con las prioridades de `config/twist_mux.yaml`. Una "app simulada" manda el cerco por `/geofence_raw` y el heartbeat de
`/robot_mode`, como el bridge.

```bash
pip install matplotlib numpy pyyaml          # y ffmpeg (sudo apt install ffmpeg)
cd ros2_ws/src/lawnbot_nav
python3 tools/sim_modes.py --list
python3 tools/sim_modes.py parallel --gif    # -> sim_videos/parallel.mp4, parallel.gif, parallel.csv, resumen.json
python3 tools/sim_modes.py all --gif         # los seis escenarios (unos 4 min cada uno, casi todo es dibujar)
```

Opciones útiles:

- `--pose-error 0.5`: los nodos ven la pose con un error lento tipo GPS/EKF (0,5 m); se dibuja el rastro real (amarillo) y
  el estimado (rosa). Sirve para ver cómo se comporta el barrido con la localización del patio.
- `--noise`: sonares con ruido (σ 3 cm, 6 % de picos hacia abajo, 8 % de ecos perdidos), lo que pasa por `sonar_filter`.
- `--seconds 600 --speed 20`: duración simulada y aceleración del video.
- `--no-video`: solo la simulación, el CSV de la trayectoria y el resumen (cobertura del cerco, distancia mínima a
  obstáculos, contactos de bumper, estado final del seguidor, alertas, si quedó atascado).

En el video: verde = cerco, gris = paredes, naranja = obstáculos, celeste = ruta planificada (`/follower/path`), amarillo =
rastro, rojo fino = haz del lidar del costado derecho, verde claro = celdas de `/coverage/map` (más claro = más pasadas), conos = sonares (rojo < 0,3 m), bumper presionado
en rojo. A la derecha: modo activo, qué entrada gana en `twist_mux`, `/cmd_vel`, estado del seguidor o del algoritmo,
`potential_field/status` y la alerta del `safety_gate`. Si el robot no se mueve 0,3 m en 90 s la corrida se corta y lo marca
como **ATASCADO**.

No reemplaza la prueba con ROS: no hay DDS, QoS real ni tiempos de CPU de la Pi.

## 2. Con ROS: `sim_demo.launch.py` + grabar el RViz de verdad

En la PC con ROS 2 (no en la Pi, y no junto al robot real):

```bash
cd ~/mow_v2/ros2_ws && colcon build --symlink-install --packages-select lawnbot_nav && source install/setup.bash
export ROS_DOMAIN_ID=77
ros2 launch lawnbot_nav sim_demo.launch.py scenario:=parallel         # abre RViz centrado en el cerco
ros2 launch lawnbot_nav sim_demo.launch.py scenario:=random_pf
ros2 launch lawnbot_nav sim_demo.launch.py scenario:=perimeter fence:="0.2,0.2,9.8,0.2,9.8,7.8,0.2,7.8"
```

Lanza `fake_robot` (publica `odom → base_footprint`, más `map → odom` fijo), `nav.launch.py` con el cerco en modo `datum`
(sin GPS, y sin guardar el cerco en `~/.ros`: no pisa el de la app) y `sim_app`, que hace de app: manda el cerco, pide el
modo a los 3 s con heartbeat y enciende `potential_field` si el escenario lo pide. Argumentos: `scenario`, `mode`, `fence`,
`potential_field`, `rviz`, `record`.

**Grabar el RViz a MP4** (RViz en una pantalla virtual, no ocupa la tuya; anda con Wayland o X11):

```bash
sudo apt install xvfb ffmpeg
bash src/lawnbot_nav/tools/grabar_rviz.sh parallel                  # -> ~/mow_videos/parallel_rviz.mp4 (acelerado x12)
SPEED=1 bash src/lawnbot_nav/tools/grabar_rviz.sh perimeter 120     # 120 s, sin acelerar
BAG=1 GIF=1 bash src/lawnbot_nav/tools/grabar_rviz.sh random_pf     # además un rosbag y un GIF
for s in parallel random random_pf perimeter; do bash src/lawnbot_nav/tools/grabar_rviz.sh $s; done
```

La grabación es en tiempo real (el escenario `parallel` son ~15 min de simulación; se puede acortar con el segundo argumento).
Con `BAG=1` queda un rosbag que se puede volver a ver con `ros2 bag play <carpeta>` y `rviz2 -d .../config/sim.rviz`.
`VISIBLE=1` muestra RViz en tu pantalla y graba esa ventana (solo sesiones X11).
