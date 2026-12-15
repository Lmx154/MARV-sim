#!/usr/bin/env bash
# One scripted HIL flight: flash the firmware's HIL build through its own tools/run.sh (its gates decide), wait until the
# board's SD log runs (the SD pre-arm check needs it), fly a marv-hil script in the same boot while the defmt log is read over
# the probe, then fetch the board's flight log. Battery off. Analyse the log with tools/flight_log.py.
set -u
usage() {
    cat <<'USAGE'
Usage: hil/flight.sh [--dry-run] [--features F] [--script FILE] [--firmware DIR] [--cli FILE] [--hil FILE] [--defmt-s S]
                     <out-dir> <name>
  <out-dir>/<name>/ gets flash.txt setup.txt defmt.txt hil.txt and log.BIN (the board's flight log); <out-dir> must be outside this repository.
  --features   cargo features of the firmware build (default hil; hil,ctl-lqr or hil,est-eskf1 pick a controller or estimator)
  --script     marv-hil script (default hil/flight.txt; hil/est.txt is the step-timing hover)
  --firmware   the firmware checkout (default ../MARV-V2-firmware)
  --cli        marv-cli of MARV-GCS (default ../MARV-GCS/target/release/marv-cli)
  --hil        marv-hil (default target/release/marv-hil, build it with cargo build --release -p marv-sim --bin marv-hil)
  --defmt-s    seconds the defmt log is read (default 112, the length of hil/flight.txt plus the boot)
  --dry-run    print the steps and check the arguments; touch nothing and open no port
Ports: IF0 and IF2 in the environment override the by-id paths of the board's two USB serial ports.
The probe lock is the firmware's ($XDG_RUNTIME_DIR/marv-v2-probe.lock). The board keeps the HIL image afterwards (message at the end).
USAGE
}
root="$(cd "$(dirname "$0")/.." && pwd)"
features=hil; script="$root/hil/flight.txt"; fw="$root/../MARV-V2-firmware"; cli="$root/../MARV-GCS/target/release/marv-cli"
hil="$root/target/release/marv-hil"; defmt_s=112; dry=0
while [ $# -gt 0 ]; do
    case "$1" in
        --dry-run) dry=1 ;;
        --features) features="${2:?--features needs a value}"; shift ;;
        --script) script="${2:?--script needs a value}"; shift ;;
        --firmware) fw="${2:?--firmware needs a value}"; shift ;;
        --cli) cli="${2:?--cli needs a value}"; shift ;;
        --hil) hil="${2:?--hil needs a value}"; shift ;;
        --defmt-s) defmt_s="${2:?--defmt-s needs a value}"; shift ;;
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
lock="${XDG_RUNTIME_DIR:-/tmp}/marv-v2-probe.lock"
if [ "$dry" -eq 1 ]; then
    cat <<DRY
dry run, nothing is touched:
  1. (cd $fw && FEATURES=$features tools/run.sh 60) > $out/flash.txt   (exit 124 is its normal end)
  2. wait for $if_cli and $if_hil, then poll '$cli --connect serial:$if_cli devices' until SD is OK (restart SD up to 3 times)
  3. $cli --connect serial:$if_cli param set HOV_LEARN 0
  4. flock $lock timeout $defmt_s probe-rs attach --chip RP235x <the firmware ELF> > $out/defmt.txt   (in the background)
  5. $hil --port $if_hil --no-gz --rc virtual --no-reset --script $script > $out/hil.txt
  6. $cli --connect serial:$if_cli logs get <last> -o $out/log.BIN
afterwards the board still has the HIL image: restore the default one with: (cd $fw && tools/run.sh 20)
DRY
    exit 0
fi
[ -x "$cli" ] || { echo "hil/flight.sh: no marv-cli at $cli (--cli)" >&2; exit 2; }
[ -x "$hil" ] || { echo "hil/flight.sh: no marv-hil at $hil (--hil)" >&2; exit 2; }
mkdir -p "$out" || exit 2
echo "== $name ($features) $(date +%T)"
(cd "$fw" && FEATURES=$features tools/run.sh 60) > "$out/flash.txt" 2>&1; st=$?
[ "$st" -eq 124 ] || { tail -4 "$out/flash.txt" | cut -c1-300; echo "ABORT $name: flash/gates exit $st (see $out/flash.txt)"; exit 1; }
flashed() {
    echo "NOTE: the board still has the HIL image ($features). Restore the default firmware with: (cd $fw && tools/run.sh 20)"
}
trap flashed EXIT
target="$(cd "$fw" && cargo metadata --format-version 1 --no-deps | sed -n 's/.*"target_directory":"\([^"]*\)".*/\1/p')"
elf="${target:?cargo metadata gave no target directory}/thumbv8m.main-none-eabihf/release/marv-v2-firmware"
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
"$cli" --connect "serial:$if_cli" param set HOV_LEARN 0 > "$out/setup.txt" 2>&1
grep -h "estimator" "$out/setup.txt" | head -1
(flock "$lock" timeout "$defmt_s" probe-rs attach --chip RP235x "$elf" > "$out/defmt.txt" 2>&1) &
(cd "$root" && "$hil" --port "$if_hil" --no-gz --rc virtual --no-reset --script "$script") > "$out/hil.txt" 2>&1
echo "hil exit $? | $(grep 'summary' "$out/hil.txt" | cut -c1-200)"
wait
sleep 2
last=$("$cli" --connect "serial:$if_cli" logs list 2>/dev/null | awk '$1=="last"{print $2}')
"$cli" --connect "serial:$if_cli" logs get "$last" -o "$out/log.BIN" --force 2>&1 | tail -1 | cut -c1-160
echo "STEP lines $(grep -c 'STAT\] STEP' "$out/defmt.txt")"
echo "analyse: python3 -I $root/tools/flight_log.py $out/log.BIN --defmt $out/defmt.txt"
