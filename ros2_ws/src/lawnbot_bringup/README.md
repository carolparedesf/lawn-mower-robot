# lawnbot_bringup

Un solo comando para todo el robot (ver los argumentos en `launch/robot.launch.py`):

```bash
cd ~/mow_v2/ros2_ws && colcon build --symlink-install && source install/setup.bash
ros2 launch lawnbot_bringup robot.launch.py              # robot completo
ros2 launch lawnbot_bringup test.launch.py               # prueba minima con teleop
ros2 launch lawnbot_bringup robot.launch.py hardware:=false follower:=false   # apagar partes
```

- `ROS_DOMAIN_ID` queda en 42 dentro del launch (el firmware lo tiene fijo). Las terminales donde
  corras `ros2 topic`, teleop o RViz tambien necesitan `export ROS_DOMAIN_ID=42`.
- El agente necesita `micro_ros_agent` compilado en el workspace (ver la guia de micro-ROS para Humble).
- `hardware:=true` necesita `sudo systemctl start pigpiod`.
- GPS: `gps_mode:=anchor` (por defecto) promedia el GPS con el robot quieto al arrancar (hasta 60 s; mirar
  `ros2 topic echo /gps_anchor/status` hasta que diga `ANCHORED`), fija el mapa una vez y navega con ruedas + IMU.
  `gps_mode:=full` vuelve a fusionar cada fix (para comparar). El ancla queda en `~/.ros/lawnbot_anchor.json`.
  `gps_mode:=base`: el robot arranca siempre en un punto marcado del patio, mirando hacia una marca, y usa la
  posicion guardada sin esperar al GPS. La base se mide una vez (5 min, robot quieto en el punto, con
  `test.launch.py` corriendo): `ros2 run berryimu_gps gps_anchor --ros-args -r __node:=gps_survey -p mode:=survey`
  (opcional `-p base_yaw_true_deg:=<rumbo ENU>`); queda en `~/.ros/lawnbot_base.json`.
- Rastros: `path_recorder` (`paths:=true` por defecto) publica `/path/local`, `/path/raw`, `/path/gps` y `/path/global` para RViz (`rviz/robot.rviz`) y guarda un CSV por corrida en `~/mow_tests/`. Para ver si el EKF sigue al GPS, Fixed Frame `map` y comparar verde con rojo.
- Arranque automatico: `systemd/lawnbot.service` (instrucciones dentro del archivo).
