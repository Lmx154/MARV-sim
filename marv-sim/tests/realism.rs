//! M2 validation: the top-end motor curve and the sagging pack against the flight logs.
//! Fixtures in tests/data come from tools/fit/fit_motor_pack.py (logs 314, 316, 344, 349, 281, 286, 355).

use marv_card::{Card, Env};
use marv_sim::pack::{Pack, PackParams, open_circuit_volts};
use marv_sim::{Backend, MotorModel, NativeBackend, Plant, Reaction, Truth, TopEnd};

const TICK_US: u64 = 125;

fn load() -> (Card, Env) {
    let root = env!("CARGO_MANIFEST_DIR");
    (
        Card::load(format!("{root}/../marv-card/marv.toml")).expect("card"),
        Env::load(format!("{root}/../env/default.toml")).expect("env"),
    )
}

fn csv(name: &str) -> Vec<Vec<f64>> {
    let path = format!("{}/tests/data/{name}", env!("CARGO_MANIFEST_DIR"));
    std::fs::read_to_string(&path)
        .unwrap_or_else(|e| panic!("{path}: {e}"))
        .lines()
        .filter(|l| !l.starts_with('#') && !l.is_empty())
        .map(|l| l.split(',').map(|v| v.parse::<f64>().unwrap()).collect())
        .collect()
}

fn top_end_plant() -> Plant {
    let (card, env) = load();
    let mut plant = Plant::new(&card, &env).unwrap();
    plant.set_motor_model(MotorModel::TopEnd(TopEnd::default()));
    plant
}

fn at_rest() -> Truth {
    Truth {
        t_us: 0,
        position_m: [0.0; 3],
        velocity_ms: [0.0; 3],
        attitude: [1.0, 0.0, 0.0, 0.0],
        rates_rads: [0.0; 3],
        accel_ms2: [0.0; 3],
        ang_accel_rads2: [0.0; 3],
        on_ground: false,
        settling: false,
        reaction: Reaction::default(),
    }
}

/// Log 314: command level ~908 gave ~1066 rad/s at 14-15 V (design M2). The curve alone, at the pack volts of that stretch.
#[test]
fn log314_level_908_gives_1066_rad_s() {
    let plant = top_end_plant();
    for volts in [14.0, 14.5, 15.0] {
        let w = plant.speed_for(908, Some(volts));
        println!("level 908 at {volts} V: {w:.0} rad/s");
        assert!((w / 1066.0 - 1.0).abs() <= 0.05, "{w} at {volts} V is not 1066 +-5 %");
    }
    // The logged rows themselves: model against measured over level 880..940 in log 314.
    let rows = csv("log314_top.csv");
    let (mut meas, mut model) = (0.0, 0.0);
    for r in &rows {
        meas += r[1];
        model += plant.speed_for(r[0].round() as u16, Some(r[2]));
    }
    let n = rows.len() as f64;
    println!("log 314 rows: n {} measured {:.0} model {:.0} rad/s", rows.len(), meas / n, model / n);
    assert!(rows.len() >= 30);
    assert!((model / meas - 1.0).abs() <= 0.05);
}

/// The same point through the plant: rotors held at level 908 with the pack under them, closed loop (the sag feeds the speed).
#[test]
fn plant_at_level_908_closed_loop() {
    let mut plant = top_end_plant();
    plant.set_rest_voltage(Some(15.0));
    let truth = at_rest();
    for _ in 0..(3_000_000 / TICK_US) {
        plant.step([908; 4], &truth, [0.0; 3], TICK_US);
    }
    let (w, v, a) = (plant.rotor_speeds()[0], plant.pack_volts().unwrap(), plant.pack_current_a().unwrap());
    println!("closed loop, level 908, rest 15.0 V: {w:.0} rad/s, {v:.2} V, {a:.1} A");
    assert!((w / 1066.0 - 1.0).abs() <= 0.05, "{w} rad/s");
    assert!((14.0..=15.0).contains(&v), "{v} V");
}

/// The curve against every 50-level bin of the pooled steady rows (levels 450..950), at the bin's median pack volts.
#[test]
fn curve_follows_the_logged_bins() {
    let plant = top_end_plant();
    let mut worst: f64 = 0.0;
    for r in csv("curve_bins.csv") {
        let w = plant.speed_for((r[0] + 25.0) as u16, Some(r[3]));
        let err = w / r[2] - 1.0;
        println!("level {}-{}: n {} measured {:.0} model {:.0} ({:+.1} %)", r[0], r[0] + 50.0, r[1], r[2], w, err * 100.0);
        worst = worst.max(err.abs());
    }
    assert!(worst <= 0.05, "worst bin error {worst}");
}

/// The vendor point and the old line below the knee.
#[test]
fn vendor_point_and_card_line() {
    let plant = top_end_plant();
    let w = plant.speed_for(2000, Some(16.8));
    assert!((w - 2126.0).abs() < 5.0, "{w}");
    let card_line = 93.6 + 1.2064 * 600.0;
    assert!((plant.speed_for(600, Some(15.4)) / card_line - 1.0).abs() < 0.01);
    // monotone in level, and scales with the pack voltage
    let mut prev = 0.0;
    for l in (100..=2000u16).step_by(25) {
        let w = plant.speed_for(l, Some(16.0));
        assert!(w > prev, "level {l}");
        prev = w;
    }
    assert!(plant.speed_for(900, Some(16.0)) > plant.speed_for(900, Some(14.0)));
    assert_eq!(plant.speed_for(0, Some(16.0)), 0.0);
}

/// The old model is still the default and ignores the voltage.
#[test]
fn linear_model_is_the_default() {
    let (card, env) = load();
    let plant = Plant::new(&card, &env).unwrap();
    assert_eq!(plant.speed_for(908, Some(12.0)), plant.speed_for(908, None));
    assert!((plant.speed_for(908, None) - (94.8 + (908.0 - 1.0) / 1999.0 * (2506.4 - 94.8))).abs() < 1e-9);
    assert!(plant.pack_volts().is_none());
}

/// A full pack rests near 16.6 V.
#[test]
fn full_pack_rests_at_16_6() {
    let p = PackParams::default();
    let v = open_circuit_volts(&p, 1.0);
    assert!((v - 16.6).abs() < 0.05, "{v}");
    assert!((Pack::new(p, 1.0).volts() - v).abs() < 1e-12);
}

/// Log 344: the logged current replayed through the pack from a full pack. Minimum 14.15 V (design: at about 44 A, the
/// peak current of the log, 44.2 A at 15.37 V).
#[test]
fn log344_minimum_volts_and_peak_current() {
    let rows = csv("log344_bat.csv");
    let mut pack = Pack::new(PackParams::default(), 1.0);
    let mut prev_t = rows[0][0];
    let (mut vmin_model, mut vmin_log, mut imax, mut v_at_imax_model, mut v_at_imax_log) = (99.0f64, 99.0f64, 0.0f64, 0.0, 0.0);
    let mut sq = 0.0;
    let mut count = 0.0;
    for r in &rows {
        let v = pack.step_current(r[2], r[0] - prev_t, None);
        prev_t = r[0];
        if r[1] > 10.0 {
            vmin_model = vmin_model.min(v);
            vmin_log = vmin_log.min(r[1]);
            sq += (v - r[1]).powi(2);
            count += 1.0;
            if r[2] > imax {
                (imax, v_at_imax_model, v_at_imax_log) = (r[2], v, r[1]);
            }
        }
    }
    println!(
        "log 344: min V log {vmin_log:.2} model {vmin_model:.2}; peak {imax:.1} A: log {v_at_imax_log:.2} V model {v_at_imax_model:.2} V; rms {:.3} V",
        (sq / count).sqrt()
    );
    assert!((vmin_log - 14.15).abs() < 0.01);
    assert!((vmin_model - 14.15).abs() <= 0.2, "model min {vmin_model}");
    assert!((v_at_imax_model - v_at_imax_log).abs() <= 0.2, "at the peak current: {v_at_imax_model} vs {v_at_imax_log}");
}

/// First time the 1 s mean (centred, 10 samples) of `v` is below `thr` after `t_min`.
fn first_below(t: &[f64], v: &[f64], thr: f64, t_min: f64) -> f64 {
    for k in 0..t.len() {
        let (a, b) = (k.saturating_sub(5), (k + 5).min(t.len()));
        let mean = v[a..b].iter().sum::<f64>() / (b - a) as f64;
        if t[k] > t_min && mean < thr {
            return t[k];
        }
    }
    f64::NAN
}

/// Log 355 (flown to the end of the pack): the logged current replayed from the rest voltage at the start. LOW (14.32 V) and
/// CRITICAL (13.55 V) cross within 3 s of the log, on a 1 s mean; the pack rests near the logged 13.72 V afterwards.
#[test]
fn log355_low_and_critical_crossings() {
    let rows = csv("log355_bat.csv");
    let (t, vlog): (Vec<f64>, Vec<f64>) = rows.iter().map(|r| (r[0], r[1])).unzip();
    let p = PackParams::default();
    // Initial state of charge from the first rest volts, as the log's start has ~0.7 A on the pack.
    let v0 = vlog[..10].iter().sum::<f64>() / 10.0 + p.r0 * rows[..10].iter().map(|r| r[2]).sum::<f64>() / 10.0;
    let (mut lo, mut hi) = (0.0, 1.0);
    for _ in 0..50 {
        let m = 0.5 * (lo + hi);
        if open_circuit_volts(&p, m) < v0 { lo = m } else { hi = m }
    }
    let mut pack = Pack::new(p, 0.5 * (lo + hi));
    let mut prev_t = t[0] - 0.1;
    let vm: Vec<f64> = rows
        .iter()
        .map(|r| {
            let v = pack.step_current(r[2], r[0] - prev_t, None);
            prev_t = r[0];
            v
        })
        .collect();
    let (low_log, low_model) = (first_below(&t, &vlog, 14.32, 400.0), first_below(&t, &vm, 14.32, 400.0));
    let (crit_log, crit_model) = (first_below(&t, &vlog, 13.55, 400.0), first_below(&t, &vm, 13.55, 400.0));
    println!("log 355: LOW log {low_log:.1} s model {low_model:.1} s; CRITICAL log {crit_log:.1} s model {crit_model:.1} s");
    assert!((low_model - low_log).abs() <= 3.0, "LOW {low_model} vs {low_log}");
    assert!((crit_model - crit_log).abs() <= 3.0, "CRITICAL {crit_model} vs {crit_log}");
}

/// What 44 A does to a pack at the state of charge where log 344 reached its minimum (soc 0.38): the instantaneous drop is
/// R0 alone, a sustained draw adds the slow pair.
#[test]
fn forty_four_amps_near_the_end_of_a_flight() {
    let mut pack = Pack::new(PackParams::default(), 0.38);
    let v_first = pack.step_current(44.0, 1e-3, None);
    let mut v = v_first;
    for _ in 0..600 {
        v = pack.step_current(44.0, 0.1, None); // 60 s
    }
    println!("44 A from soc 0.38: {v_first:.2} V at once, {v:.2} V after 60 s");
    assert!(v_first > 13.5 && v < v_first);
}

/// The plant and the backend together stay finite when the rotors are driven to level 2000 from rest (the pack collapses
/// the speed; nothing divides by zero).
#[test]
fn full_level_is_finite() {
    let (card, env) = load();
    let mut plant = top_end_plant();
    let mut backend = NativeBackend::new(&card, at_rest()).unwrap();
    for _ in 0..(2_000_000 / TICK_US) {
        let wrench = plant.step([2000; 4], backend.truth(), [0.0; 3], TICK_US);
        backend.step(&wrench, TICK_US);
    }
    let _ = env;
    let (v, a) = (plant.pack_volts().unwrap(), plant.pack_current_a().unwrap());
    println!("level 2000 for 2 s: {:.0} rad/s, {v:.2} V, {a:.0} A", plant.rotor_speeds()[0]);
    assert!(v.is_finite() && a.is_finite() && v > 0.0);
}
