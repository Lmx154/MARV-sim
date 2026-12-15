use fw_core::dflog;
use fw_flight::excite::{ExcLog, WAVE_CHIRP, WAVE_DOUBLET};
use marv_sim::Reaction;
use marv_sim::log::Log;
use marv_sim::scenario::{Scenario, Verdict};
use marv_sim::verdict::{ExcStep, Sample, Trace, judge};

const STEP_US: u64 = 1250;
const HOVER: [u16; 4] = [540; 4];

fn scenario() -> Scenario {
    Scenario::load("../scenarios/excite.toml").expect("scenarios/excite.toml")
}

fn text() -> String {
    std::fs::read_to_string("../scenarios/excite.toml").expect("scenarios/excite.toml")
}

fn sample(t_us: u64, tilt_deg: f64) -> Sample {
    let half = tilt_deg.to_radians() / 2.0;
    Sample {
        t_us,
        truth_quat: [half.cos(), half.sin(), 0.0, 0.0],
        truth_rates_rads: [0.0; 3],
        truth_accel_mps2: [0.0; 3],
        nav_quat: [1.0, 0.0, 0.0, 0.0],
        sp_quat: [1.0, 0.0, 0.0, 0.0],
        sp_heading_rate_rads: 0.0,
        armed: true,
        flags: Some(0),
        truth_pos_m: [0.0, 0.0, -1.5],
        truth_vel_mps: [0.0; 3],
        on_ground: false,
        settling: false,
        reaction: Reaction::default(),
        selected: 1,
        mode: 1,
        vel_d_valid: true,
        pos_d_valid: true,
        nav_d_m: -1.5,
        target_d_m: -1.5,
        thrust_n: 8.96,
        finite: true,
        baro_drift_m: 0.0,
        nav_ne_m: [0.0; 2],
        pos_target_ne_m: [f64::NAN; 2],
        position_covered: false,
        attitude_sp_quat: [0.0; 4],
        rate_sp_rads: [0.0; 3],
        rate_i_nm: [0.0; 3],
    }
}

struct Run {
    ax: u8,
    end: u8,
    levels: [u16; 4],
    tilt_deg: f64,
}

fn run(ax: u8) -> Run {
    Run { ax, end: 2, levels: HOVER, tilt_deg: 3.0 }
}

fn trace(runs: &[Run], refusal: Option<u8>) -> Trace {
    let mut t = Trace::default();
    let mut exc = Vec::new();
    for (i, r) in runs.iter().enumerate() {
        let start_us = 3_000_000 + i as u64 * 3_000_000;
        for k in 0..100u64 {
            exc.push(ExcStep { t_us: start_us + k * STEP_US, ax: r.ax, st: 1, val_any: 0.1, levels: r.levels });
        }
        exc.push(ExcStep { t_us: start_us + 100 * STEP_US, ax: r.ax, st: r.end, val_any: 0.0, levels: HOVER });
    }
    if let Some(st) = refusal {
        exc.push(ExcStep { t_us: 1_000_000, ax: 1, st, val_any: 0.0, levels: HOVER });
        exc.sort_by_key(|e| e.t_us);
    }
    t.steps = (0..=16_000_000 / STEP_US)
        .map(|k| {
            let t_us = k * STEP_US;
            let inside = runs.iter().enumerate().find(|(i, _)| {
                let from = 3_000_000 + *i as u64 * 3_000_000;
                t_us >= from && t_us <= from + 100 * STEP_US
            });
            sample(t_us, inside.map_or(0.5, |(_, r)| r.tilt_deg))
        })
        .collect();
    t.exc = exc;
    t
}

fn four() -> Vec<Run> {
    (1..=4).map(run).collect()
}

fn failing(t: &Trace) -> Vec<String> {
    let s = scenario();
    let (checks, _) = judge(&s.verdict, t);
    checks.into_iter().filter(|c| !c.pass).map(|c| c.name).collect()
}

#[test]
fn the_scenarios_load_with_their_excitation() {
    let s = scenario();
    let e = s.excite.expect("[excite]");
    assert_eq!((e.axis, e.wave, e.scale_frac), (5, WAVE_DOUBLET, 1.0));
    let Verdict::Excite { axes, .. } = &s.verdict else { panic!("not an excite verdict") };
    assert_eq!(axes, &[1, 2, 3, 4]);
    let c = Scenario::load("../scenarios/excite-chirp.toml").expect("scenarios/excite-chirp.toml");
    assert_eq!(c.excite.map(|e| (e.axis, e.wave)), Some((5, WAVE_CHIRP)));
    let n = Scenario::load("../scenarios/negative/excite-switch-high.toml").expect("negative scenario");
    assert!(n.rc_script.iter().all(|r| r.excite), "the negative control holds the switch high in every row");
}

#[test]
fn a_scenario_without_the_table_has_no_excitation() {
    let s = Scenario::load("../scenarios/hover.toml").expect("scenarios/hover.toml");
    assert_eq!(s.excite, None);
}

#[test]
fn the_excite_table_is_checked_against_the_firmware_range_and_its_own_keys() {
    let bad = |from: &str, to: &str| Scenario::parse(&text().replace(from, to)).expect_err(to);
    assert!(bad("scale = 1.0", "scale = 1.01").contains("excite"));
    assert!(bad("scale = 1.0", "scale = 0.24").contains("excite"));
    assert!(bad("scale = 1.0", "scale = 1.0\nspeed = 2").contains("excite.speed: unknown key"));
    assert!(bad("axis = \"next\"", "axis = \"left\"").contains("excite.axis"));
    assert!(bad("wave = \"doublet\"", "wave = \"sine\"").contains("excite.wave"));
    assert!(bad("axes = [\"roll\", \"pitch\", \"yaw\", \"thrust\"]", "axes = [\"roll\", \"next\"]").contains("verdict.axes"));
    assert!(bad("max_peak_tilt_deg = 10.0", "max_peak_tilt_deg = 10.0\nmax_foo = 1").contains("verdict.max_foo: unknown key"));
}

#[test]
fn four_clean_runs_in_order_pass() {
    assert_eq!(failing(&trace(&four(), None)), Vec::<String>::new());
}

#[test]
fn a_missing_run_fails_the_count_and_the_order() {
    assert_eq!(failing(&trace(&four()[..3], None)), ["runs", "run_order"]);
}

#[test]
fn runs_in_another_order_fail_only_the_order() {
    let mut r = four();
    r.swap(0, 1);
    assert_eq!(failing(&trace(&r, None)), ["run_order"]);
}

#[test]
fn an_aborted_run_fails_its_end_code() {
    let mut r = four();
    r[2].end = 4;
    assert_eq!(failing(&trace(&r, None)), ["run_end_codes"]);
}

#[test]
fn a_refusal_fails_even_when_the_four_runs_complete() {
    assert_eq!(failing(&trace(&four(), Some(21))), ["refusals"]);
}

#[test]
fn a_tilt_over_the_limit_fails() {
    let mut r = four();
    r[1].tilt_deg = 10.5;
    assert_eq!(failing(&trace(&r, None)), ["peak_truth_tilt_deg"]);
}

#[test]
fn a_motor_at_its_floor_or_its_maximum_fails() {
    let mut r = four();
    r[0].levels = [111, 540, 540, 540];
    assert_eq!(failing(&trace(&r, None)), ["motor_level_min"]);
    let mut r = four();
    r[3].levels = [540, 540, 2000, 540];
    assert_eq!(failing(&trace(&r, None)), ["motor_level_max"]);
}

#[test]
fn no_run_fails_every_run_check() {
    let f = failing(&trace(&[], None));
    for name in ["runs", "run_order", "run_end_codes", "motor_level_min", "motor_level_max"] {
        assert!(f.contains(&name.to_string()), "{name} must fail with no run, failed: {f:?}");
    }
}

#[test]
fn the_exc_record_in_the_log_is_the_boards_bytes() {
    let mut log = Log::with_header();
    log.exc(1_234_567, &ExcLog { ax: 3, st: 1, val_any: 0.031 });
    let dir = std::env::temp_dir().join(format!("marv-excite-test-{}", std::process::id()));
    let path = dir.join("log.BIN");
    log.write(&path).expect("write");
    let bytes = std::fs::read(&path).expect("read");
    std::fs::remove_dir_all(&dir).expect("remove");
    let mut board = [0u8; 32];
    let n = dflog::encode_exc(&mut board, 1_234_567, 3, 1, 0.031);
    assert_eq!(n, 17);
    assert_eq!(bytes.windows(n).filter(|w| *w == &board[..n]).count(), 1);
    assert!(bytes[..dflog::HEADER_SEQUENCE_LEN].windows(3).any(|w| w == b"EXC"), "the header declares EXC");
    assert_eq!(log.counts.exc, 1);
}
