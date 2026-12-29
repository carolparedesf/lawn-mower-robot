# Lawn Mower Robot 🌿

Robot móvil cortacésped autónomo — Trabajo Práctico Final Robótica II  
Ing. Mecatrónica · FIUNA · 2025S2

## Stack tecnológico

| Capa | Tecnología |
|---|---|
| Navegación / Control | ROS2 (Raspberry Pi 4) |
| Visión artificial | YOLOv8n-seg + NCNN (inferencia CPU) |
| Hardware embebido | ESP32 + L298N |
| App móvil | Flutter 3 + MQTT (Mosquitto) |
| Comunicación | Serial UART RPi → ESP32, WiFi app → RPi |

## Estructura del repositorio

```
lawn-mower-robot/
├── firmware/                     # ESP32 (PlatformIO, micro-ROS)
│   ├── src/                      # main.cpp, main_tasks.cpp, microros_min.cpp y test_sketches/
│   ├── lib/                      # battery, bumper, buzzer, diffdrive, display, encoder, motor, pid, shared_state, sonar, task_logic
│   ├── arduino/test_pid_vuelta/  # prueba del PID de rueda para Arduino IDE
│   ├── test/host/                # pruebas del PID y de task_logic en el PC, sin ESP32
│   └── MOW_TASKS.md              # notas de las tareas del firmware
├── ros2_ws/src/                  # Workspace ROS 2 (Raspberry Pi 4)
│   ├── lawnbot_bringup/          # robot.launch.py y test.launch.py: lanza todo el robot; RViz y servicio systemd
│   ├── lawnbot_hardware/         # agente micro-ROS, TF-Mini Plus y motores de corte (cutting_motors)
│   ├── berryimu_gps/             # BerryIMU y GPS (gpsd); gps_anchor fija el origen del mapa
│   ├── lawnbot_localization/     # EKF local y global, navsat_transform y path_recorder
│   ├── lawnbot_nav/              # modos, twist_mux, safety_gate, cerco virtual, seguidor, cuchilla, mapa de cobertura y simulador
│   ├── lawnbot_vision/           # nodo de visión: /vision/grass_present y /vision/obstacles
│   └── mow_simplified/           # URDF y mallas del robot (enlace a mow_simplified/ de la raíz)
├── bridge/                       # bridge.py: MQTT <-> ROS 2 y sus módulos auxiliares, con tests
├── mobile_app/lawnbot_app/       # app Flutter (MQTT)
├── vision/
│   ├── models/                   # pesos NCNN (ncnn_320 y ncnn_640)
│   └── pi_scripts/               # inferencia y calibración en la Pi (pi_infer, pi_stream, vision_core, potential_field)
├── mow_simplified/               # modelo del robot: URDF, mallas y configuración
├── docs/                         # guia_pruebas (probar el robot paso a paso), simulacion_modos, ANALISIS_SISTEMA, MAPA_ARCHIVOS, guías de setup (mapa, navegación, SSH, USB, WiFi) y hardware/
└── pi_setup/                     # control del ventilador de la Pi (fan_control.py y su servicio systemd)
```

## Setup rápido

```bash
# Clonar
git clone git@github.com:carolparedesf/lawn-mower-robot.git
cd lawn-mower-robot

# Build ROS2
cd ros2_ws
colcon build
source install/setup.bash

# Lanzar robot completo
ros2 launch lawnbot_bringup robot.launch.py

# Bridge app ↔ robot
python3 bridge/bridge.py
```

## Clases de segmentación (visión)

`grass · tree · plant · ground · path · obstacle`  
Modelo: YOLOv8n-seg exportado a NCNN — Mask mAP50 = 0.486 (V1)

## Autores

- Carol Paredes — [@carolparedesf](https://github.com/carolparedesf)
- Lourdes Lopez — [@ilululf](https://github.com/ilululf)
- Francisco González — [@gonzalezf333](https://github.com/gonzalezf333)

FIUNA · Universidad Nacional de Asunción

## Limitaciones conocidas

- **E-stop:** no llega a ROS y no corta la cuchilla al instante.
- **STOP de la app:** apaga la cuchilla con rampa de bajada (~1 s), no de inmediato.
- **S1–S5 siguen abiertos** (ver [`docs/ANALISIS_SISTEMA.md`](docs/ANALISIS_SISTEMA.md)): por ejemplo, el robot arranca solo al relanzar `nav.launch` y la cuchilla puede volver a girar sola tras levantarlo.
- **`gps_anchor`** acepta fixes de hasta 25 m de error al promediar.
