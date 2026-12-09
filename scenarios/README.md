# scenarios

Part of [MARV-sim](../README.md)

Scenario files (what the vehicle and the pilot do, and how the run is judged) and spread files (grids of scenarios, plant points
and seeds). Format: [scenarios](../docs/scenarios.md); how grids run: [campaigns](../docs/campaigns.md).

| Path | Contents |
|---|---|
| `hover.toml`, `steps.toml`, `stick-sign.toml`, `rc-loss.toml`, `alt-hold.toml`, `takeoff-land.toml` | The basic scenarios |
| `pos-hold*.toml` | Position-hold variants with wind |
| `spread.toml` | The basic scenarios at five plant points |
| `adapt-light.toml`, `adapt-heavy-seeded.toml`, `adapt-heavy-seeded-close.toml`, `adapt-props.toml` | Adaptive thrust: two arms, the hover reference learned in arm 1 and flown in arm 2 (`--estimator eskf2`) |
| `heavy-rig.toml`, `heavy-rig-992.toml`, `heavy-rig-sagged.toml` | Heavy-rig gate (`check = "heavy_rig"`): the 1518 g rig and the flying 992 g rig as its control, seeded hover reference, roll and pitch doublets, a pack sag to 14.0 V and a full-stick climb; `heavy-rig-sagged` flies the 1518 g rig at 14.0 V on the 22.4 N reference (top-end headroom); `negative/heavy-rig-com-offset.toml` and `negative/heavy-rig-992-com-offset.toml` (check (c) alone) must FAIL |
| `takeoff-land-matrix.toml` | `takeoff-land` over 5 points x 2 maps x 3 air x 3 ground x 3 seeds = 270 cells |
| `fault/` | Diagnostic runs with injected GNSS, compass, latency and yaw faults |
| `headmon/` | Heading-monitor runs with an injected filter yaw error |
| `handsoff/`, `handsoff-n/`, `handsoff-n2/` | Hands-off behaviour after stick loss |
| `mission/`, `mission-p3/`, `mission-r/` | Waypoint missions: AUTO, RETURN, battery and heartbeat conditions |
| `negative/` | Negative controls that must FAIL |
| `ms-smoke/` | [Mission-switch smoke scenarios](ms-smoke/README.md) |

A campaign run writes its per-cell figures (`summary.txt`, `results*.txt`) into its folder; they are not committed.

```
cargo run -q --release -p marv-sim --bin marv-run -- --card marv-card/marv.toml --env env/default.toml \
    --spread scenarios/spread.toml --seed 1 --out-dir logs/spread
```
