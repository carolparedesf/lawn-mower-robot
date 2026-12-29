#!/usr/bin/env bash
# Graba el RViz REAL de un escenario de simulacion (launch/sim_demo.launch.py) a MP4, sin tocar tu pantalla.
#
# RViz corre en una pantalla virtual (Xvfb) y ffmpeg la graba: funciona igual con Wayland o X11, y se puede seguir
# usando la PC mientras graba. Al final acelera el video (x$SPEED) para que una corrida de 10 min dure ~1 min.
#
# Requisitos (una vez):  sudo apt install xvfb ffmpeg
# Uso (con el workspace compilado y `source install/setup.bash`):
#   bash src/lawnbot_nav/tools/grabar_rviz.sh parallel                 # -> ~/mow_videos/parallel_rviz.mp4
#   bash src/lawnbot_nav/tools/grabar_rviz.sh random 300               # 300 s de simulacion
#   SPEED=1 bash src/lawnbot_nav/tools/grabar_rviz.sh perimeter 120    # sin acelerar
#   BAG=1 bash src/lawnbot_nav/tools/grabar_rviz.sh parallel           # ademas un rosbag para reproducir despues
#   VISIBLE=1 bash ...                                                 # RViz en tu pantalla (solo sesiones X11)
#   for s in parallel random perimeter random_pf; do bash src/lawnbot_nav/tools/grabar_rviz.sh $s; done
#
# Escenarios: parallel, parallel_no_pf, random, random_pf, perimeter, field_random (ver lawnbot_nav/sim_scenarios.py).
# Usa ROS_DOMAIN_ID=77 por defecto para no mezclarse con el robot real.
set -euo pipefail

SCEN=${1:-parallel}
OUT_DIR=${OUT_DIR:-$HOME/mow_videos}
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-77}
W=1280; H=720; FPS=${FPS:-15}

read -r DEF_SECONDS DEF_SPEED < <(python3 -c "
from lawnbot_nav.sim_scenarios import SCENARIOS
s = SCENARIOS['$SCEN']; print(int(s['seconds']), s['speed'])" 2>/dev/null) || {
  echo "escenario '$SCEN' desconocido o lawnbot_nav sin compilar (source install/setup.bash)"; exit 1; }
SECONDS_SIM=${2:-$DEF_SECONDS}
SPEED=${SPEED:-$DEF_SPEED}
mkdir -p "$OUT_DIR"
RAW="$OUT_DIR/${SCEN}_rviz_raw.mp4"
OUT=${3:-$OUT_DIR/${SCEN}_rviz.mp4}

for cmd in ffmpeg ros2; do command -v $cmd >/dev/null || { echo "falta $cmd"; exit 1; }; done
PIDS=()
cleanup() {
  for p in "${PIDS[@]}"; do kill -INT -- -"$p" 2>/dev/null || kill -INT "$p" 2>/dev/null || true; done
  sleep 2
  for p in "${PIDS[@]}"; do kill -KILL -- -"$p" 2>/dev/null || true; done
}
trap cleanup EXIT

if [[ "${VISIBLE:-0}" == "1" ]]; then
  [[ -n "${DISPLAY:-}" ]] || { echo "VISIBLE=1 necesita una sesion grafica X11"; exit 1; }
  GRAB_DISPLAY=$DISPLAY
else
  command -v Xvfb >/dev/null || { echo "falta Xvfb: sudo apt install xvfb"; exit 1; }
  N=99; while [[ -e /tmp/.X11-unix/X$N ]]; do N=$((N + 1)); done
  setsid Xvfb :$N -screen 0 ${W}x${H}x24 -nolisten tcp >/dev/null 2>&1 &
  PIDS+=($!)
  sleep 1
  export DISPLAY=:$N
  export LIBGL_ALWAYS_SOFTWARE=1          # RViz con render por software (sin GPU en la pantalla virtual)
  GRAB_DISPLAY=:$N
fi

echo "== $SCEN: ${SECONDS_SIM} s de simulacion en DISPLAY=$DISPLAY (ROS_DOMAIN_ID=$ROS_DOMAIN_ID)"
setsid ros2 launch lawnbot_nav sim_demo.launch.py scenario:="$SCEN" record:=true > "$OUT_DIR/${SCEN}_launch.log" 2>&1 &
PIDS+=($!)

if [[ "${BAG:-0}" == "1" ]]; then
  setsid ros2 bag record -o "$OUT_DIR/${SCEN}_bag_$(date +%H%M%S)" /tf /tf_static /sim/markers /sim/path \
    /geofence/polygon /coverage/markers /follower/path /cmd_vel /nav/active_mode /nav/safety_alert \
    /potential_field/status /sonar/left /sonar/center /sonar/right > /dev/null 2>&1 &
  PIDS+=($!)
fi

sleep 6                                    # que arranquen los nodos y se abra RViz (el modo se pide a los 3 s)
echo "   grabando ${SECONDS_SIM} s de pantalla..."
ffmpeg -loglevel error -y -f x11grab -video_size ${W}x${H} -framerate "$FPS" -i "$GRAB_DISPLAY" -t "$SECONDS_SIM" \
  -c:v libx264 -preset veryfast -crf 23 -pix_fmt yuv420p "$RAW"

if [[ "$SPEED" != "1" ]]; then
  ffmpeg -loglevel error -y -i "$RAW" -vf "setpts=PTS/$SPEED" -r 30 -c:v libx264 -crf 23 -pix_fmt yuv420p "$OUT"
  rm -f "$RAW"
else
  mv "$RAW" "$OUT"
fi
echo "   listo: $OUT  (log: $OUT_DIR/${SCEN}_launch.log)"
[[ "${GIF:-0}" == "1" ]] && ffmpeg -loglevel error -y -i "$OUT" -vf "fps=8,scale=720:-1:flags=lanczos" "${OUT%.mp4}.gif" \
  && echo "   gif: ${OUT%.mp4}.gif"
exit 0
