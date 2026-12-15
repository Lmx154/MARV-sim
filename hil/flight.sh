#!/usr/bin/env bash
# One scripted HIL flight: tools/run.sh of the firmware (the only user of the probe: its gates, lock and flash) runs in the
# background for the whole flight and its own log file under the firmware's logs/ is the defmt log; wait until the board's SD log
# runs (the SD pre-arm check needs it), fly a marv-hil script in the same boot, then fetch the board's flight log. Battery off. Analyse the log with tools/flight_log.py.
set -u
usage() {
    cat <<'USAGE'
Usage: hil/flight.sh [--dry-run] [--features F] [--script FILE] [--firmware DIR] [--cli FILE] [--hil FILE] [--defmt-s S]
                     [--param "NAME VALUE"]... [--point KF,INERTIA,LAG] <out-dir> <name>
  <out-dir>/<name>/ gets run.txt (run.sh's output) setup.txt defmt.txt (a copy of run.sh's log under the firmware's logs/) hil.txt and log.BIN (the board's flight log); <out-dir> must be outside this repository.
  --features   cargo features of the firmware build (default hil; hil,ctl-lqr or hil,est-eskf1 pick a controller or estimator)
  --script     marv-hil script (default hil/flight.txt; hil/est.txt is the step-timing hover)
  --firmware   the firmware checkout (default ../MARV-V2-firmware)
  --cli        marv-cli of MARV-GCS (default ../MARV-GCS/target/release/marv-cli)
  --hil        marv-hil (default target/release/marv-hil, build it with cargo build --release -p marv-sim --bin marv-hil)
  --defmt-s    seconds run.sh keeps the board running after its build (default 112 plus 60 s, the length of hil/flight.txt plus the boot)
  --param      a parameter set with marv-cli after HOV_LEARN 0, before the script (RAM only: a HIL image writes no flash); repeatable
  --point      the plant of marv-hil's --point <kf_scale>,<inertia_scale>,<lag_s or -> (default: the card's plant)
  --dry-run    print the steps and check the arguments; touch nothing and open no port
Ports: IF0 and IF2 in the environment override the by-id paths of the board's two USB serial ports.
The probe is used only through run.sh (its lock included). The board keeps the HIL image afterwards (message at the end).
USAGE
}
root="$(cd "$(dirname "$0")/.." && pwd)"
features=hil; script="$root/hil/flight.txt"; fw="$root/../MARV-V2-firmware"; cli="$root/../MARV-GCS/target/release/marv-cli"
hil="$root/target/release/marv-hil"; defmt_s=112; dry=0; params=(); point=""
while [ $# -gt 0 ]; do
    case "$1" in
        --dry-run) dry=1 ;;
        --features) features="${2:?--features needs a value}"; shift ;;
        --script) script="${2:?--script needs a value}"; shift ;;
        --firmware) fw="${2:?--firmware needs a value}"; shift ;;
        --cli) cli="${2:?--cli needs a value}"; shift ;;
        --hil) hil="${2:?--hil needs a value}"; shift ;;
        --defmt-s) defmt_s="${2:?--defmt-s needs a value}"; shift ;;
        --param) params+=("${2:?--param needs a value}"); shift ;;
        --point) point="${2:?--point needs a value}"; shift ;;
        -h|--help) usage; exit 0 ;;
        -*) usage >&2; exit 2 ;;
        *) break ;;
    esac
    shift
done
[ $# -eq 2 ] || { usage >&2; exit 2; }
out="$(realpath -m "$1")/$2"; name=$2
case "$out/" in "$root"/*) echo "hil/flight.sh: <out-dir> must be outside the repository" >&2; exit 2 ;; esac
fw="$(cd "$fw" 2>/dev/null && pwd)" || { echo "hil/flight.sh: no firmware checkout at $fw" >&2; exit 2; }
[ -f "$fw/tools/run.sh" ] || { echo "hil/flight.sh: $fw/tools/run.sh not found" >&2; exit 2; }
[ -f "$script" ] || { echo "hil/flight.sh: no script $script" >&2; exit 2; }
if_cli="${IF0:-/dev/serial/by-id/usb-MARV_MARV_V2_firmware_marv-v2-fw-if00}"
if_hil="${IF2:-/dev/serial/by-id/usb-MARV_MARV_V2_firmware_marv-v2-fw-if02}"
if [ "$dry" -eq 1 ]; then
    cat <<DRY
dry run, nothing is touched:
  1. (cd $fw && FEATURES=$features tools/run.sh $((defmt_s + 60))) > $out/run.txt   in the background; its new log under $fw/logs/ is the defmt log
  2. wait for that log to show the HIL image, then for $if_cli and $if_hil, then poll '$cli --connect serial:$if_cli devices' until SD is OK (restart SD up to 3 times), then until GNSS is OK (position mode needs it)
  3. $cli --connect serial:$if_cli param set HOV_LEARN 0$(for p in "${params[@]}"; do printf ', then param set %s' "$p"; done)
  4. $hil --port $if_hil --no-gz --rc virtual --no-reset${point:+ --point $point} --script $script > $out/hil.txt
  5. wait for run.sh (exit 124 is its normal end), copy its log to $out/defmt.txt
  6. $cli --connect serial:$if_cli logs get <last> -o $out/log.BIN
afterwards the board still has the HIL image: restore the default one with: (cd $fw && tools/run.sh 20)
DRY
    exit 0
fi
[ -x "$cli" ] || { echo "hil/flight.sh: no marv-cli at $cli (--cli)" >&2; exit 2; }
[ -x "$hil" ] || { echo "hil/flight.sh: no marv-hil at $hil (--hil)" >&2; exit 2; }
mkdir -p "$out" || exit 2
echo "== $name ($features) $(date +%T)"
before=$(ls "$fw/logs" 2>/dev/null | wc -l)
(cd "$fw" && FEATURES=$features tools/run.sh $((defmt_s + 60))) > "$out/run.txt" 2>&1 & rp=$!
flashed() {
    echo "NOTE: the board still has the HIL image ($features). Restore the default firmware with: (cd $fw && tools/run.sh 20)"
}
trap flashed EXIT
log=""
for _ in $(seq 1 300); do
    l=$(ls -t "$fw"/logs/marv-v2-firmware-*.log 2>/dev/null | head -1)
    if [ "$(ls "$fw/logs" | wc -l)" -gt "$before" ] && grep -qa "HIL build: sensor values" "$l"; then log=$l; break; fi
    kill -0 "$rp" 2>/dev/null || break
    sleep 1
done
[ -n "$log" ] || { tail -4 "$out/run.txt" | cut -c1-300; echo "ABORT $name: run.sh did not boot the HIL image (see $out/run.txt)"; exit 1; }
for _ in $(seq 1 40); do [ -e "$if_hil" ] && [ -e "$if_cli" ] && break; sleep 0.5; done
[ -e "$if_hil" ] || { echo "ABORT $name: no HIL port"; exit 1; }
sd=""; restarted=0
for i in $(seq 1 120); do
    sd=$("$cli" --connect "serial:$if_cli" devices 2>/dev/null | awk '$1=="SD"{print $2}')
    [ "$sd" = "OK" ] && break
    if [ "$sd" = "FAILED" ] && [ "$restarted" -lt 3 ]; then
        "$cli" --connect "serial:$if_cli" device restart SD > /dev/null 2>&1
        restarted=$((restarted + 1))
    fi
    sleep 3
done
echo "SD $sd after $i polls, restarts $restarted"
[ "$sd" = "OK" ] || { echo "ABORT $name: SD not OK"; exit 1; }
gn=""
for i in $(seq 1 60); do
    gn=$("$cli" --connect "serial:$if_cli" devices 2>/dev/null | awk '$1=="GNSS"{print $2}')
    [ "$gn" = "OK" ] && break
    sleep 3
done
echo "GNSS $gn after $i polls (position mode needs it OK; the board's receiver configures between 10 and 70 s after boot)"
[ "$gn" = "OK" ] || { echo "ABORT $name: GNSS not OK"; exit 1; }
"$cli" --connect "serial:$if_cli" param set HOV_LEARN 0 > "$out/setup.txt" 2>&1
for p in "${params[@]}"; do
    read -ra nv <<< "$p"
    "$cli" --connect "serial:$if_cli" param set "${nv[@]}" >> "$out/setup.txt" 2>&1
    echo "param $p: $(tail -1 "$out/setup.txt" | cut -c1-120)"
done
grep -h "estimator" "$out/setup.txt" | head -1
(cd "$root" && "$hil" --port "$if_hil" --no-gz --rc virtual --no-reset ${point:+--point "$point"} --script "$script") > "$out/hil.txt" 2>&1
echo "hil exit $? | $(grep 'summary' "$out/hil.txt" | cut -c1-200)"
wait "$rp"; echo "run.sh exit $? (124 is its normal end)"
cp "$log" "$out/defmt.txt"
sleep 2
last=$("$cli" --connect "serial:$if_cli" logs list 2>/dev/null | awk '$1=="last"{print $2}')
"$cli" --connect "serial:$if_cli" logs get "$last" -o "$out/log.BIN" --force 2>&1 | tail -1 | cut -c1-160
echo "STEP lines $(grep -c 'STAT\] STEP' "$out/defmt.txt")"
echo "analyse: python3 -I $root/tools/flight_log.py $out/log.BIN --defmt $out/defmt.txt"
