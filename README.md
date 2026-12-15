# MARV-sim

Simulator for the MARV V2 quadcopter. It runs the firmware's real flight code (`fw-core` and `fw-flight`, the crates the
board runs on core 1) against a vehicle model, so a change to the flight code can be flown, judged and compared without
hardware. Scenario files script the runs, checks judge them, and logs are written in the board's own `.BIN` format.

The firmware ([MARV-FC](https://github.com/Lmx154/MARV-FC)) must be checked out next to this repository as
`MARV-V2-firmware`: `marv-sim` takes its crates by path and records its commit in every log, and the workspace patches the
firmware's git pin of `marv-card` to the local `marv-card/` folder.

## Run

```
cargo run -q --release -p marv-sim --bin marv-run -- --card marv-card/marv.toml --env env/default.toml \
    --scenario scenarios/hover.toml --seed 1 --out logs/hover-seed1.BIN
```

One `CHECK` line per check, then `RESULT: PASS` or `RESULT: FAIL`; exit 0 every check passed, 3 a check failed, 1 a load
or run error, 2 a usage error.

Live SITL with the ground station (stdin is the pilot's transmitter: `arm`, `mode angle|alt|pos`, `thr <0..1>`, `stick`,
`center`, `mission on|off`, `status`, `quit`; `--script <file>` takes the same lines plus `sleep <s>`):

```
cargo run -q --release -p marv-sim --bin marv-sitl              # MAVLink 2 on tcp:127.0.0.1:5760, pose to UDP 14660
marv-gcs --connect tcp:127.0.0.1:5760
GZ_SIM_RESOURCE_PATH=$PWD/gz gz sim -r --force-version 8.15.0 gz/world.sdf && python3 gz/pose_bridge.py   # optional 3D view
```

Hardware in the loop: flash the firmware's HIL build first, battery off (`FEATURES=hil tools/run.sh 120`, the firmware's own script, in the firmware
repository), then the board flies this plant over USB:

```
cargo run -q --release -p marv-sim --bin marv-hil -- --script hil/hop.txt --no-gz
```

Tuning tools (outputs go to a directory you name, outside the repo): `python3 -I tools/matrix.py --out-dir <dir>` runs estimator x
controller x scenario x plant x seed through marv-run (`--params <file>`); `hil/flight.sh <dir> <name>` flashes the HIL build with the
firmware's `tools/run.sh`, flies `hil/flight.txt`, fetches the log and says how to restore the default image; `tools/flight_log.py` analyses it.

## Check

```
tools/check.sh fast
tools/check.sh --negative
tools/check.sh --help
git config core.hooksPath tools/hooks
```

## MARV project

| Repository | Role |
|---|---|
| [MARV-FC](https://github.com/Lmx154/MARV-FC) | Flight-controller firmware for the MARV V2 board (RP2350B) |
| [MARV-GCS](https://github.com/Lmx154/MARV-GCS) | Ground station (`marv-gcs`) and command line (`marv-cli`) |
| **MARV-sim** (this repo) | Simulator that runs the firmware's flight code |

## Licence

MIT (see `license` in the crate manifests).
