#!/usr/bin/env bash
set -euo pipefail
umask 077
cd "$(dirname "$0")"
site=$(realpath "${SITE_DIR:-private}")
logs=$(realpath -m "${AUDIT_DIR:-audit}")
mkdir -p "$logs"
args=(--rm --network=host --read-only --tmpfs /tmp:rw,nosuid,nodev --cap-drop=ALL
      --security-opt=no-new-privileges --user "$(id -u):$(id -g)"
      -v "$logs:/data:rw")
image=rua-g1:lab
if [[ ${1:-} == ticks ]]; then
    [[ $# == 2 && -d /sys/class/net/$2 ]]
    exec docker run "${args[@]}" --entrypoint /opt/rua/.venv-orin/bin/python "$image" \
        orin/tongyuan_g1_site/ticks.py --interface "$2" --out "/data/ticks-$(date +%s).jsonl"
fi
if [[ ! -f $site/site.yaml ]]; then
    mkdir -p "$site"
    cp -n orin/g1_site_template.yaml "$site/site.yaml"
fi
# Optional offline overlay. Keep all USB/video mappings from this launcher.
if [[ ${RUA_USE_LOCAL_CONTROL:-0} == 1 ]]; then
    [[ -f "$PWD/orin/g1_control.py" && -f "$PWD/orin/g1_lab.py" ]]
    args+=(-v "$PWD/orin/g1_lab.py:/opt/rua/orin/g1_lab.py:ro")
    args+=(-v "$PWD/orin/g1_control.py:/opt/rua/orin/g1_control.py:ro")
fi
live=0
for arg in "$@"; do
    case "$arg" in
      --enable-arm|--enable-hand|--enable-loco) live=1 ;;
      --dry-run) ;;
      *) echo "Unsupported option: $arg" >&2; exit 2 ;;
    esac
done
if (( live )); then
    : "${RUA_STEP_TOKEN:?missing step credential}"
    args+=(-e RUA_LOCK_FILE=/data/g1-latched.json -e RUA_STEP_TOKEN -e RUA_START_LOCKED -e RUA_PRIOR_ERROR)
fi
: "${RUA_READ_TOKEN:?missing readonly credential}"
if [[ -d /dev/bus/usb ]]; then args+=(--device=/dev/bus/usb); fi
args+=(--name rua-g1-lab -v "$site:/site:ro" -e RUA_READ_TOKEN
       -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" --group-add "$(getent group video | cut -d: -f3)")
for dev in /dev/video* /dev/hidraw* ${HAND_SERIAL:-} ${HAND_CAN_DEVICE:-}; do
    [[ -c $dev ]] || continue
    perm=r
    if [[ $dev == /dev/video* || $dev == /dev/hidraw* ]]; then perm=rw; fi
    args+=(--device="$dev:$dev:$perm" --group-add "$(stat -c %g "$dev")")
done
# SocketCAN devices are network interfaces, exposed by the host network namespace.
if [[ -n ${HAND_CAN_IF:-} ]]; then
    [[ -d /sys/class/net/$HAND_CAN_IF ]] || exit 2
    args+=(-e HAND_CAN_IF="$HAND_CAN_IF")
fi
exec docker run "${args[@]}" "$image" "$@"
