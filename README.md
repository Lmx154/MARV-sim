# MARV-sim

Simulator for the MARV V2 quadcopter. It runs the firmware's real flight code (`fw-core` and `fw-flight`, the same
crates the board runs on core 1) against a vehicle model, so a change to the flight code can be flown, judged and
compared without hardware. Runs are scripted by scenario files, judged by checks, and logged in the board's own `.BIN`
format.

```mermaid
flowchart LR
  scn["scenario + env + card"] --> run["marv-run"]
  subgraph loop["125 us tick"]
    pilot["stick script / sim pilot"] --> flight["fw-flight<br/>real flight code"]
    flight -- "DShot levels, 1 kHz" --> plant["plant: levels to wrench"]
    plant --> backend["backend: RK4, ground"]
    backend --> sens["IMU, baro, compass, GNSS models"]
    sens -- "800 Hz step" --> flight
  end
  run --> loop
  loop --> log[".BIN log"]
  loop --> verdict["checks: PASS / FAIL"]
  log --> replay["marv-replay"]
```

## Needs the firmware next to it

`marv-sim/Cargo.toml` takes the firmware by path, so the firmware repository
([MARV-FC](https://github.com/Lmx154/MARV-FC)) must be checked out as a sibling directory named `MARV-V2-firmware`:

```toml
fw-flight = { path = "../../MARV-V2-firmware/crates/fw-flight", features = ["sim-fault", "sim"] }
fw-core   = { path = "../../MARV-V2-firmware/crates/fw-core" }
```

An edit to the flight code runs in the sim at once. `marv-sim/build.rs` reads the same checkout's git state and
records its commit (with `-dirty` if there are uncommitted changes) in every log. The firmware in turn pins `marv-card`
from this repo by git revision; the workspace `Cargo.toml` patches that pin to the local `marv-card/` folder so a build
holds one copy of the card crate.

## Quick start

```
cargo run -q --release -p marv-sim --bin marv-run -- --card marv-card/marv.toml --env env/default.toml \
    --scenario scenarios/hover.toml --seed 1 --out logs/hover-seed1.BIN
```

It prints a summary, one `CHECK` line per check, and a last line `RESULT: PASS` or `RESULT: FAIL`. Exit status 0 means
every check passed, 3 a check failed, 1 a load or run error, 2 a usage error. Tests: `cargo test --workspace`.

## Live SITL with the ground station

```
cargo run -q --release -p marv-sim --bin marv-sitl              # MAVLink 2 on tcp:127.0.0.1:5760, pose to UDP 14660
marv-gcs --connect tcp:127.0.0.1:5760                           # or: marv-cli --connect tcp:127.0.0.1:5760 status
GZ_SIM_RESOURCE_PATH=$PWD/gz gz sim -r --force-version 8.15.0 gz/world.sdf   # optional 3D view
python3 gz/pose_bridge.py
```

`marv-sitl` runs the firmware's flight step with the board's estimator, mission service and MAVLink device layer against
the plant in real time, after 20 s of sim time settling on the ground (`--settle`). The firmware takes arming, the mode and
the mission switch from the radio only, so stdin is the pilot's transmitter (the board's MAVLink receiver source):
`arm`, `disarm`, `mode angle|alt|pos`, `mission on|off`, `thr <0..1>`, `stick <roll> <pitch> <yaw>`, `center`
(throttle 0.5 holds height in alt and pos), `status`, `quit`; `--script <file>` takes the same lines plus `sleep <s>`.
COMMAND_LONG 400 sets the arm switch (SITL only). One TCP client at a time; a second connects when the first leaves.

A mission: `arm`, `thr 0.8` until a few metres up, `center`, upload with `marv-cli mission upload <file.waypoints>` (heights
at least GDN_ALT_MIN, 5 m) or the map tab, `mission on` (HOLD), then Start (`marv-cli mission start` or the button). Keep
the ground station connected while it flies: without its heartbeat the vehicle pauses, then returns. `mission off` gives
the sticks back.

## Hardware in the loop with the board

`marv-hil` runs the plant on the PC against the real board: the board sends its motor words, the tool steps the plant and
answers with sensors (and, optionally, a virtual transmitter). Flash the HIL build in the firmware repository first, with
the battery off (never under 60 s): `FEATURES=hil tools/run.sh 120`. Then:

```
cargo run -q --release -p marv-sim --bin marv-hil -- --script hil/hop.txt --no-gz
```

- `--rc virtual|none` (default `virtual`): `none` refuses the console RC commands (`hil: rc none: <line> refused`) and never
  sends an Rc frame, for flying with a real transmitter; `status`, `mute` and `quit` still work.
- `--settle <s>` (default 12): after the board (re)starts, RC commands wait until the board clock has run that long
  (`hil: settling <s> s before RC`, then `hil: ready`). Script commands block until ready, so scripts need no leading sleep;
  `sleep` lines count wall time from then on.
- `--script <file>` takes the console commands plus `sleep <s>`: `hil/hop.txt` (one hop), `hil/demo.txt` (stick figures),
  `hil/benchmark.txt` (three hops back to back). Without a script, lines come from stdin (a terminal or a parent process's pipe);
  EOF on stdin quits. `--no-reset` skips the board reset, `--no-gz` skips the pose stream to 127.0.0.1:14660.
- Once a second: `hil: motors N/s | rtt X us | plant NED n e d m | levels [a, b, c, d] | armed-looking bool | bad bytes N`.
  At exit (quit, end of script, EOF, SIGINT, SIGTERM): `hil: summary | duration S s | motors mean N/s min N/s | rtt p50 X us p95 X us max X us | bad bytes N | max height H m | armed time S s`.

## Index

| Page | In one line |
|---|---|
| [architecture](docs/architecture.md) | The loop, its rates and what runs where |
| [vehicle-model](docs/vehicle-model.md) | The vehicle card, the environment, the plant, the ground and the drag |
| [sensors](docs/sensors.md) | IMU, barometer, compass and GNSS models |
| [scenarios](docs/scenarios.md) | Scenario file, stick scripts, phases and the sim pilot, verdict checks |
| [campaigns](docs/campaigns.md) | Parameter spread, run matrix, fault, hands-off and mission scenario sets |
| [estimators](docs/estimators.md) | `--estimator`, `--shadow`, `--preroll` |
| [tools](docs/tools.md) | `marv-run`, `marv-replay`, `card-check`, the log, tests |
| [gazebo](docs/gazebo.md) | The Gazebo model and world generated from the card |

| Folder | Contents |
|---|---|
| [marv-sim](marv-sim/README.md) | The simulator crate: library, `marv-run`, `marv-replay`, tests |
| [marv-card](marv-card/README.md) | The vehicle card, its checker and the compiled constants for the firmware |
| [env](env/README.md) | The environment file |
| [scenarios](scenarios/README.md) | Scenario and spread files |
| [gz](gz/README.md) | Gazebo model, world and generator |

## Status

Works: the card and its checker, the plant and ground contact, the IMU, barometer, compass and GNSS models, the
scenario runner with pilot, spread and matrix runs, the `.BIN` log, log replay through the estimators, shadow and
steering estimators, the hands-off and mission scenario sets. Tested on the host (`cargo test --workspace`); the
simulator is not flight hardware. Not built: wind gusts, logging of the slow-sensor samples. The Gazebo
model is generated and viewable; `marv-sitl` drives it through `gz/pose_bridge.py`.

## MARV project

| Repository | Role |
|---|---|
| [MARV-FC](https://github.com/Lmx154/MARV-FC) | Flight-controller firmware for the MARV V2 board (RP2350B) |
| [MARV-GCS](https://github.com/Lmx154/MARV-GCS) | Ground station (`marv-gcs`) and command line (`marv-cli`) |
| **MARV-sim** | Simulator that runs the firmware's flight code |
| Sensors | [icm45686](https://github.com/Lmx154/icm45686-rs) · [lsm6dsk320x](https://github.com/Lmx154/lsm6dsk320x-rs) · [bmp581](https://github.com/Lmx154/bmp581-rs) · [bmm350](https://github.com/Lmx154/bmm350-rs) · [sam-m10q](https://github.com/Lmx154/sam-m10q) · [adc-battery](https://github.com/Lmx154/adc-battery) |
| Board I/O | [pio-sdmmc](https://github.com/Lmx154/pio-sdmmc-rs) · [qmi-psram](https://github.com/Lmx154/qmi-psram-rs) · [ws2812c](https://github.com/Lmx154/ws2812c-rs) · [usb-cdc](https://github.com/Lmx154/usb-cdc) · [pio-uart](https://github.com/Lmx154/pio-uart) |
| Motors and links | [dshot](https://github.com/Lmx154/dshot-rs) · [esc-passthrough](https://github.com/Lmx154/esc-passthrough) · [rc-port](https://github.com/Lmx154/rc-port) · [crsf-codec](https://github.com/Lmx154/crsf-codec) · [mavlink-device](https://github.com/Lmx154/mavlink-device) · [marv-dialect](https://github.com/Lmx154/marv-dialect) |
| Other drivers | [lc76g](https://github.com/Lmx154/lc76g-rs) (Quectel LC76G GNSS) |

## Licence

MIT (see `license` in the crate manifests).
