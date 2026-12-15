#!/usr/bin/env bash
# Beside a hil/flight.sh run: when the Nth line "hil> <word>" has appeared in the run's hil.txt, wait <delay> s, then set one parameter
# with marv-cli on the board's first USB port (RAM only in a HIL image), as the pilot would from the ground station while disarmed.
# Usage: hil/set-after.sh <hil.txt> <word> <n> <delay_s> <marv-cli> "<NAME VALUE>"   e.g. hil/set-after.sh out/b/hil.txt disarm 1 3 marv-cli "EXC_WAVE 1"
set -u
f=$1; word=$2; n=$3; delay=$4; cli=$5; nv=$6
if0="${IF0:-/dev/serial/by-id/usb-MARV_MARV_V2_firmware_marv-v2-fw-if00}"
until [ "$(grep -c "^hil> $word\$" "$f" 2>/dev/null)" -ge "$n" ]; do sleep 0.2; done
sleep "$delay"
read -ra a <<< "$nv"
echo "$(date +%T) param set $nv"
"$cli" --connect "serial:$if0" param set "${a[@]}" 2>&1 | tail -2
