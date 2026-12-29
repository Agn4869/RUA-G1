#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")"
repo="$(realpath "$PWD/../..")"
mode="$1"
args=(--read-only --tmpfs /tmp:rw,nosuid,nodev --cap-drop=ALL --security-opt=no-new-privileges
      --user "$(id -u):$(id -g)" --init -e HOME=/tmp -e ROS_LOG_DIR=/tmp/log -e PYTHONDONTWRITEBYTECODE=1
      -v "$PWD:/bridge:ro"
      --entrypoint /bin/bash)
for dep in revo_live_device.py revo_pair.py hand_motion.py revo2_left.urdf revo2_right.urdf; do
    [[ -f "$PWD/$dep" ]] && continue
    src="$repo/client/$dep"
    if [[ $dep == *.urdf ]]; then src="$repo/assets/office/deps/brain/revo2_system/urdf/$dep"; fi
    [[ -f "$src" ]] || { echo "Missing $src" >&2; exit 1; }
    args+=(-v "$src:/bridge/$dep:ro")
done
case "$mode" in
 mock)
    args+=(--network none --name rua-revo2-mock -e ROS_DOMAIN_ID=83)
    ;;
 read-only|control)
    sdk="$HOME/g1_revo2_official_brainco/20260720_152819/source/lib/aarch64"
    test -r "$sdk/libbc_stark_sdk.so"
    args+=(-e FASTRTPS_DEFAULT_PROFILES_FILE=/bridge/udp.xml --network host --name rua-revo2 -e ROS_DOMAIN_ID=0 -e ROS_LOCALHOST_ONLY=1
           --group-add "$(getent group dialout | cut -d: -f3)" -v "$sdk:/bridge/lib/aarch64:ro")
    mapped=0
    ports=""
    for link in /dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTC0RA9T-if{03,02,00,01}-port0; do
        [[ -e "$link" ]] || continue
        port=$(realpath -e "$link")
        [[ "$port" =~ ^/dev/ttyUSB[0-9]+$ && -c "$port" ]] || continue
        if fuser -s "$port"; then
            echo "$port busy, skipping" >&2
            continue
        else
            [[ $? == 1 ]] || exit 1
        fi
        ports="$ports $port"
        args+=(--device="$port:$port:rw")
        mapped=$((mapped + 1))
    done
    args+=(-e "REVO_PORTS=$ports")
    if [[ $mapped -eq 0 ]]; then
        echo "No free FTDI serial port found for Revo 2" >&2
        exit 1
    fi
    ;;
 *) exit 2;;
esac
docker run -d "${args[@]}" rua-g1:lab -c "source /opt/ros/humble/setup.bash && cd /bridge && exec python3 -Bu node.py $mode"
