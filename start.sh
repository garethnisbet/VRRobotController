#!/usr/bin/env bash
# Easy launcher for the VR Robot Controller.
#
#   ./start.sh            Pick a mode from a menu
#   ./start.sh sim        Simulated robot
#   ./start.sh robot      Real Meca500 at 192.168.1.71
#   ./start.sh vr         Real robot, HTTPS/WSS for a VR headset
#   ./start.sh vr-sim     Simulated robot, HTTPS/WSS for a VR headset
#
# Anything after the mode is passed on to start.py, e.g.
#   ./start.sh robot --robot-ip 10.0.0.5 --vel-scale 0.25

set -e
cd "$(dirname "$(readlink -f "$0")")"

PY="${PYTHON:-python3}"
command -v "$PY" >/dev/null || { echo "python3 not found"; exit 1; }

# Install any missing Python packages (module:pip-name).
missing=()
for dep in aiohttp:aiohttp websockets:websockets mecademicpy:mecademicpy; do
    "$PY" -c "import ${dep%%:*}" 2>/dev/null || missing+=("${dep##*:}")
done
if [ ${#missing[@]} -gt 0 ]; then
    echo "Installing missing packages: ${missing[*]}"
    "$PY" -m pip install --user "${missing[@]}" \
        || "$PY" -m pip install --user --break-system-packages "${missing[@]}"
fi

mode="$1"
if [ -z "$mode" ]; then
    echo "VR Robot Controller"
    echo "  1) Simulated robot"
    echo "  2) Real robot (192.168.1.71)"
    echo "  3) VR headset + real robot (HTTPS)"
    echo "  4) VR headset + simulated robot (HTTPS)"
    read -rp "Choose [1-4, default 1]: " choice
    case "$choice" in
        2) mode=robot ;;
        3) mode=vr ;;
        4) mode=vr-sim ;;
        *) mode=sim ;;
    esac
else
    shift
fi

case "$mode" in
    sim)    args=(--sim) ;;
    robot)  args=() ;;
    vr)     args=(--ssl --port 8443) ;;
    vr-sim) args=(--ssl --port 8443 --sim) ;;
    *)      echo "Unknown mode '$mode' (use sim, robot, vr or vr-sim)"; exit 1 ;;
esac

if [[ "$mode" == vr* ]]; then
    ip=$(hostname -I 2>/dev/null | awk '{print $1}')
    [ -n "$ip" ] && echo "On the headset, open https://$ip:8443 and accept the certificate."
fi

exec "$PY" start.py "${args[@]}" "$@"
