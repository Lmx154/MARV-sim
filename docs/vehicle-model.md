# Vehicle model

Part of [MARV-sim](../README.md)

The vehicle's physical numbers live in one file, the card (`marv-card/marv.toml`); the world's numbers live in the environment
(`env/default.toml`). The plant turns motor levels into a force and torque, the backend integrates them, and an optional ground
plane holds the vehicle until it lifts.

```mermaid
flowchart LR
  card["marv.toml<br/>marv-card"] --> plant
  card -- "build.rs: const data" --> fw["firmware: mixer, allocator"]
  env["env/default.toml"] --> plant
  lv["motor levels"] --> plant["plant<br/>wrench + weight + drag"] --> be["backend<br/>RK4 + ground"] --> truth["Truth"]
```

## The card

Every number is a record with a value, a unit, a tag (`measured`, `datasheet`, `cad`, `derived`, `placeholder`, `proposed`) and a
`src`. A `placeholder` needs a range or `range = "ask"`. The `marv-card` build compiles the card into `const` data for the firmware
(`no_std` without feature `std`): rotor positions and spins, mixer matrix, coefficients, levels, mass and the card's sha256.
`marv-run` refuses a card whose sha256 differs from the compiled one. An `"ask"` in a number the firmware needs fails the build;
placeholders show as cargo warnings.

Check it: `cargo run -q -p marv-card --bin card-check -- marv-card/marv.toml env/default.toml` prints `PASS` and exits 0 when every
number has a tag and the card is consistent, then lists open items (placeholders, `"ask"`, `proposed`). Any error exits 1.

Changing it: the block between `# >>> BEGIN GENERATED` and `# <<< END GENERATED` comes from the CAD export (do not edit; the
check notices). Everything else is edited by hand with a tag and a `src` for each number.

## The environment

`env/default.toml`: gravity, ISA atmosphere (sea-level pressure, temperature, lapse rate), origin, magnetic field and wind. The
default origin is a public reference point (Royal Observatory, Greenwich, 51.47783 N, 0.00139 W, 68 m) with the WMM2025 field
there (19.561, 0.434, 45.067 uT NED; declination 1.271 deg, inclination 66.532 deg). The wind defaults to zero.

`--home <file>` runs at a different origin: the file must be the one named by the env's `home_override` (`env/home.local.toml`,
git-ignored), and each record in it replaces the same record of `--env`. A record still `"ask"` that a model needs (today
`origin.altitude`) refuses the run.

## Plant, ground and drag

| Part | Behaviour |
|---|---|
| Plant | Weight, quadratic body drag (`drag.body`), and one linear rotor drag `F_xy = -drag.rotor_linear * va_xy` in body x and y, none in z (`va` = air-relative velocity, body FRD). The card holds rotor drag at 0 (off); range [0, 0.41] N/(m/s) |
| Backend | RK4 integration of the wrench; `NativeBackend::new` has no ground |
| Ground plane | Optional, at down = 0 for the centre of mass (`Start` in `backend.rs`) |
| In GROUND | Position and attitude held, velocity, rates and accelerations 0, so the IMU reads gravity only |
| Lift-off | At the start of a tick when the applied force in NED (weight included) points up; that tick integrates normally |
| Touchdown | At the end of a tick with down >= 0: velocity, tilt and rates from before the hold go to `NativeBackend::touchdown()`, then down, velocity and rates are set to 0, attitude kept for that tick |
| Settle | With `[initial] settle_s` (`with_settle`; 0.08 s in `takeoff-land`) the vehicle then turns at a constant body rate, shown in truth, from the touchdown attitude to the ground plane's roll and pitch, yaw kept; a lift-off during the settle ends it |
| Truth | Carries `on_ground` and `reaction` (normal force, horizontal force, roll/pitch torque: minus the applied wrench) |

No friction, spring or pivot. `[initial] contact = "ground"` starts a scenario held on the ground.

## Motor top end and pack (M2, perf-learn design)

`marv-run` uses the top-end motor curve and a sagging pack unless `--linear-motor` (the old linear level-to-speed line, constant
volts: the battery monitor sees the scenario's `battery.volts` as before). `Plant::new` still starts with the linear model;
`Plant::set_motor_model(MotorModel::TopEnd(..))` turns the new one on and puts a full pack under it.

**Curve** (`plant.rs`, `TopEnd::default()`): w(L, V) = f(L) (V / 15.4 V)^0.826. `f` is the card line up to level 615; above, with
d = L - 615: `w_knee + 0.9927 d - 1.209e-4 d^2` (rad/s), `w_knee` = the card line at 615 = 835.5. The card line was measured at
15.2-15.6 V, so 15.4 V is the reference. The exponent and the two curve numbers are a least-squares fit to about 4.1 M steady
rows (command steady within 20 levels over +-30 ms, eRPM within 0.5-1.5 x the card line, armed) of logs 314, 344, 349, 316, 281
and 286 (MOT.C, ESC eRPM / 7 * 2 pi / 60, BAT volts), pinned by the vendor point 2126 rad/s at level 2000 and 16.8 V. Fit rms 2.3 %
over levels 400-950 (a free piecewise-linear curve: 1.9 %). Above level ~950 nothing is logged: the curve there is the vendor point
and a smooth slope (0.99 rad/s per level at the knee, 0.92 at 908, 0.66 at 2000); UNKNOWN whether the vendor figure is loaded.

**Pack** (`pack.rs`): open-circuit volts by state of charge (per cell 4.15 V at full, 4.094 at 0.9, 3.865 at 0.6, 3.82 at 0.5,
3.796 at 0.4, 3.766 at 0.3, 3.733 at 0.2, 3.672 at 0.1, 3.395 at 0.05, 3.30 at 0), 4 cells (full pack rests at 16.6 V as logged),
effective capacity 2.106 A.h (the logged current integrates to 1.2-1.7 A.h per flight), ohmic R0 = 23.0 mOhm, one slow pair
R1 = 17.9 mOhm with tau = 49.4 s (total DC 41 mOhm). Fitted to the BAT volts and amps of logs 314, 316, 344, 349, 281 and 355
(rms 0.03-0.05 V; `fit_motor_pack.py pack`, on 1 Hz block means). Log 355 was flown to the end of the pack (1.442 A.h, rest 13.72 V
after landing); it starts at the table's inverse of its first rest volts, so the knots 0.05-0.9 and the capacity are fitted to it
together with the others. That fixes the earlier table, which was too high below SOC 0.2: replaying 355's current, LOW (14.32 V)
crosses 2.1 s early and CRITICAL (13.55 V) 0.2 s late (1 s mean; before: 3 s early and 11.6 s late), checked in `realism.rs`.
Current = (38 W + 9.57e-8 W/(rad/s)^3 * sum w^3) / V, a fit of V*I against
the ESC speeds (rms 1.3 A of 14 A mean). The current of one tick sets the next tick's volts. The scenario's `battery.volts` is the
pack's **rest** voltage (default 16.0 V); the plant and the battery monitor see it minus the sag.

Fit scripts and fixtures: `tools/fit/`, `marv-sim/tests/data/`; validation: `marv-sim/tests/realism.rs`.

## Code

`marv-card/src/schema.rs` (loader, checks), `marv-card/build.rs` (constants), `marv-sim/src/plant.rs`, `backend.rs`.

## Related

[sensors](sensors.md), [scenarios](scenarios.md), [gazebo](gazebo.md) (the model is generated from the card), [marv-card](../marv-card/README.md), [env](../env/README.md)
