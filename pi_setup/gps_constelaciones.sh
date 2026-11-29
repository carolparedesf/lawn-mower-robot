#!/usr/bin/env bash
# Constelaciones GNSS del BerryGPS (u-blox M8, CAM-M8C) con ubxtool (viene con gpsd: paquete gpsd-clients).
#
#   ./gps_constelaciones.sh                  estado: que constelaciones estan activas (solo lee, no cambia nada)
#   ./gps_constelaciones.sh activar          activa Galileo y GLONASS si faltan y lo GUARDA en el receptor
#   ./gps_constelaciones.sh revertir         apaga SOLO las que activo este script y lo guarda
#   opciones: --si (no pregunta), --simular (muestra los comandos que cambian algo, sin enviarlos)
#
# Corre en la Pi, con gpsd andando (ubxtool habla con el receptor a traves de gpsd). Al cambiar las constelaciones
# el receptor reinicia el GNSS: el fix se pierde unos 30-60 s (los modos automaticos frenan por el cerco/pose).
# Lo que se activo queda anotado en ~/.gps_constelaciones/activadas.txt (y una copia del CFG-GNSS de antes) para
# poder revertir.
set -u

STATE_DIR="${HOME}/.gps_constelaciones"
STATE_FILE="${STATE_DIR}/activadas.txt"
UBXTOOL="${UBXTOOL:-ubxtool}"
WANTED=(GALILEO GLONASS)
# gnssId de UBX-CFG-GNSS
declare -A GNSS_ID=([GPS]=0 [SBAS]=1 [GALILEO]=2 [BEIDOU]=3 [QZSS]=5 [GLONASS]=6)

ASSUME_YES=0
SIMULATE=0
PROTVER=""

die() { echo "ERROR: $*" >&2; exit 1; }

# Version de protocolo del receptor (MON-VER: "PROTVER=18.00" en un M8). ubxtool la necesita con -P.
detect_protver() {
    local out
    out="$("$UBXTOOL" -p MON-VER 2>&1)" || die "ubxtool no responde (esta corriendo gpsd? sudo systemctl status gpsd)"
    PROTVER="$(grep -o 'PROTVER=[0-9]*' <<<"$out" | head -1 | cut -d= -f2)"
    [ -n "$PROTVER" ] || PROTVER=18
    FWVER="$(grep -o 'FWVER=[^ ]* [0-9.]*' <<<"$out" | head -1)"
}

ubx() { "$UBXTOOL" -P "$PROTVER" "$@"; }

# Salida de "ubxtool -p CFG-GNSS" -> lineas "NOMBRE gnssId 0|1" (1 = habilitada: bit 0 de flags)
parse_cfg_gnss() {
    awk '
        BEGIN { split("GPS SBAS GALILEO BEIDOU IMES QZSS GLONASS", n, " ") }
        {
            id = ""; fl = ""
            for (i = 1; i <= NF; i++) {
                if ($i == "gnssId") id = $(i + 1)
                if (tolower($i) == "flags") fl = $(i + 1)
            }
            if (id != "" && fl != "") {
                sub(/^0?[xX]/, "", fl)
                last = substr(fl, length(fl), 1)
                bit = index("13579bBdDfF", last) > 0 ? 1 : 0
                print n[id + 1], id, bit
            }
        }'
}

read_cfg() {
    CFG_RAW="$(ubx -p CFG-GNSS 2>&1)" || die "no se pudo leer CFG-GNSS"
    CFG="$(parse_cfg_gnss <<<"$CFG_RAW")"
    [ -n "$CFG" ] || die "no entendi la salida de CFG-GNSS; mirala a mano con: $UBXTOOL -P $PROTVER -p CFG-GNSS"
}

enabled() { awk -v n="$1" '$1 == n { print $3 }' <<<"$CFG"; }

show_state() {
    echo "Receptor: protocolo ${PROTVER}${FWVER:+, $FWVER}"
    echo "Constelaciones (UBX-CFG-GNSS):"
    while read -r name id bit; do
        printf '  %-8s %s\n' "$name" "$([ "$bit" = 1 ] && echo activa || echo apagada)"
    done <<<"$CFG"
    if [ -s "$STATE_FILE" ]; then
        echo "Activadas por este script (se pueden revertir): $(tr '\n' ' ' <"$STATE_FILE")"
    fi
}

confirm() {
    [ "$ASSUME_YES" = 1 ] && return 0
    read -r -p "$1 [s/N] " answer
    [ "$answer" = s ] || [ "$answer" = S ]
}

run_change() {
    if [ "$SIMULATE" = 1 ]; then
        echo "  (simulado) $UBXTOOL -P $PROTVER $*"
    else
        ubx "$@" || die "fallo: $UBXTOOL -P $PROTVER $*"
    fi
}

activate() {
    local missing=() item
    for item in "${WANTED[@]}"; do
        [ "$(enabled "$item")" = 1 ] || missing+=("$item")
    done
    if [ ${#missing[@]} -eq 0 ]; then
        echo "Galileo y GLONASS ya estan activas: no hay nada que cambiar."
        return 0
    fi
    # Un M8 rastrea hasta 3 sistemas mayores a la vez (GPS + 2 de GLONASS / Galileo / BeiDou)
    if [ "$(enabled BEIDOU)" = 1 ]; then
        die "BeiDou esta activa: un M8 no puede tener GPS + GLONASS + Galileo + BeiDou. Apagarla primero con: $UBXTOOL -P $PROTVER -d BEIDOU"
    fi
    if [ -n "${FWVER:-}" ] && [[ "$FWVER" =~ [[:space:]]([12])\. ]]; then
        echo "AVISO: firmware $FWVER: Galileo necesita SPG 3.01 o mas nuevo; puede que el receptor lo rechace."
    fi
    echo "Se van a activar: ${missing[*]} y guardar la configuracion en el receptor (UBX-CFG-CFG save)."
    echo "El receptor reinicia el GNSS: el fix se pierde 30-60 s."
    confirm "Seguir?" || { echo "Cancelado."; return 1; }
    if [ "$SIMULATE" = 0 ]; then
        mkdir -p "$STATE_DIR"
        printf '%s\n' "$CFG_RAW" >"${STATE_DIR}/cfg_gnss_antes_$(date +%Y%m%d_%H%M%S).txt"
    fi
    for item in "${missing[@]}"; do
        run_change -e "$item"
        [ "$SIMULATE" = 1 ] || echo "$item" >>"$STATE_FILE"
    done
    run_change -p SAVE
    echo "Listo. Revisa en 1-2 minutos con: $0  (y gpsmon / cgps para ver los satelites por sistema)."
}

revert() {
    [ -s "$STATE_FILE" ] || { echo "No hay nada para revertir (este script no activo ninguna constelacion)."; return 0; }
    local items
    mapfile -t items < <(sort -u "$STATE_FILE")
    echo "Se van a apagar: ${items[*]} (las que activo este script) y guardar en el receptor."
    confirm "Seguir?" || { echo "Cancelado."; return 1; }
    local item
    for item in "${items[@]}"; do
        run_change -d "$item"
    done
    run_change -p SAVE
    [ "$SIMULATE" = 1 ] || mv "$STATE_FILE" "${STATE_FILE}.revertido_$(date +%Y%m%d_%H%M%S)"
    echo "Revertido."
}

main() {
    local action=estado arg
    for arg in "$@"; do
        case "$arg" in
            estado|activar|revertir) action="$arg" ;;
            --si) ASSUME_YES=1 ;;
            --simular) SIMULATE=1 ;;
            -h|--help) sed -n '2,13p' "$0"; return 0 ;;
            *) die "opcion desconocida: $arg (usar estado | activar | revertir, --si, --simular)" ;;
        esac
    done
    command -v "$UBXTOOL" >/dev/null || die "no esta ubxtool: sudo apt install gpsd-clients"
    detect_protver
    read_cfg
    case "$action" in
        estado) show_state ;;
        activar) show_state; echo; activate ;;
        revertir) revert ;;
    esac
}

if [ "${BASH_SOURCE[0]}" = "$0" ]; then
    main "$@"
fi
