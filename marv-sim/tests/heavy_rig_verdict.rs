//! The heavy-rig verdict's math on synthetic traces: the lag search, the phase-margin proxy, the thrust-to-weight, the
//! motor fraction, and each gate failing on its own when its quantity crosses the verdict's const.

use fw_flight::tuning::Tuning;
use marv_sim::pilot::{Ending, PhaseRun};
use marv_sim::scenario::Verdict;
use marv_sim::verdict::{
    CLIMB_TW_RESERVE, MAX_INTEGRATOR_FRACTION, MAX_MOTOR_FRACTION, MIN_PHASE_MARGIN_DEG, Sample, Trace, heavy_rig,
    motor_fraction, phase_margin_proxy_deg, thrust_to_weight, tracking_lag,
};
use marv_sim::{Reaction, Touchdown};

const STEP_US: u64 = 1250;
const G: f64 = 9.80665;

#[test]
fn tracking_lag_finds_a_known_delay_and_refuses_a_flat_signal() {
    let target: Vec<f64> = (0..2000).map(|i| (i as f64 * 0.01).sin() * (i as f64 * 0.003).cos()).collect();
    for delay in [0usize, 7, 40, 120] {
        let measured: Vec<f64> = (0..2000).map(|i| if i >= delay { 0.8 * target[i - delay] } else { 0.0 }).collect();
        assert_eq!(tracking_lag(&target, &measured, 400), Some(delay));
    }
    assert_eq!(tracking_lag(&target, &vec![0.0; 2000], 400), None);
}

#[test]
fn phase_margin_proxy_is_90_less_the_lag_phase_at_crossover() {
    assert!((phase_margin_proxy_deg(0.0, 4.5) - 90.0).abs() < 1e-12);
    let lag_45 = std::f64::consts::FRAC_PI_4 / 4.5;
    assert!((phase_margin_proxy_deg(lag_45, 4.5) - 45.0).abs() < 1e-9);
    assert!(phase_margin_proxy_deg(f64::NAN, 4.5).is_nan());
}

#[test]
fn thrust_to_weight_from_the_specific_force_along_body_up() {
    let level = [1.0, 0.0, 0.0, 0.0];
    assert!((thrust_to_weight(level, [0.0; 3], G) - 1.0).abs() < 1e-12);
    assert!((thrust_to_weight(level, [0.0, 0.0, -0.3 * G], G) - 1.3).abs() < 1e-12);
    // Rolled 30 deg right holding height: the thrust is g / cos 30 per unit mass, the acceleration g tan 30 east.
    let phi = 30f64.to_radians();
    let q = [(phi / 2.0).cos(), (phi / 2.0).sin(), 0.0, 0.0];
    assert!((thrust_to_weight(q, [0.0, G * phi.tan(), 0.0], G) - 1.0 / phi.cos()).abs() < 1e-12);
}

#[test]
fn motor_fraction_spans_level_min_to_level_max() {
    assert_eq!(motor_fraction(0), 0.0);
    assert_eq!(motor_fraction(marv_card::LEVEL_MIN), 0.0);
    assert_eq!(motor_fraction(marv_card::LEVEL_MAX), 1.0);
}

/// Knobs of the synthetic run.
#[derive(Clone, Copy)]
struct Rig {
    /// Truth rate = the rate target this many steps late.
    lag_steps: usize,
    /// Extra attitude past the return's setpoint, deg, over 0.1 s from 0.6 s after it (truth and estimate, or truth only).
    overshoot_deg: f64,
    overshoot_truth_only: bool,
    /// Truth tilted this much further than the estimate while a step is held (an estimator bias), deg.
    truth_bias_deg: f64,
    /// The battery profile's last row, s.
    battery_end_s: f64,
    /// Roll rate-loop integrator in the hover, as a fraction of its limit.
    integrator_fraction: f64,
    /// Motor level in the climb.
    climb_level: u16,
    /// Allocator bits in the climb.
    climb_flags: u8,
    /// Climb acceleration up, g.
    climb_up_g: f64,
    touchdown_in_flight: bool,
}

const GOOD: Rig = Rig {
    lag_steps: 40,
    overshoot_deg: 0.0,
    overshoot_truth_only: false,
    truth_bias_deg: 0.0,
    battery_end_s: 5.0,
    integrator_fraction: 0.2,
    climb_level: 1100,
    climb_flags: 0,
    climb_up_g: 0.4,
    touchdown_in_flight: false,
};

/// Phases, s: hover [0, 10), roll a/b/c, pitch a/b/c (0.8, 0.8, 3 s), full [19.2, 21.7).
const PHASES: [(&str, f64, f64); 8] = [
    ("hover", 0.0, 10.0),
    ("roll_a", 10.0, 10.8),
    ("roll_b", 10.8, 11.6),
    ("roll_c", 11.6, 14.6),
    ("pitch_a", 14.6, 15.4),
    ("pitch_b", 15.4, 16.2),
    ("pitch_c", 16.2, 19.2),
    ("full", 19.2, 21.7),
];

fn us(s: f64) -> u64 {
    (s * 1e6).round() as u64
}

fn trace(r: Rig) -> Trace {
    let imax = Tuning::DEFAULT.atc_rat_imax_nm.map(f64::from);
    let kp = f64::from(Tuning::DEFAULT.atc_ang_rp_p_per_s);
    let n = (us(21.7) / STEP_US) as usize;
    let mut angle = [0.0f64; 2];
    let mut target_hist: Vec<[f64; 2]> = Vec::with_capacity(n);
    let mut steps = Vec::with_capacity(n);
    let tau = 0.1;
    for k in 0..n {
        let t_us = k as u64 * STEP_US;
        let t = t_us as f64 * 1e-6;
        let phase = PHASES.iter().find(|p| t >= p.1 && t < p.2).map_or("", |p| p.0);
        let sp = [
            match phase { "roll_a" => 15.0, "roll_b" => -15.0, _ => 0.0 },
            match phase { "pitch_a" => 15.0, "pitch_b" => -15.0, _ => 0.0 },
        ];
        let dt = STEP_US as f64 * 1e-6;
        let rate_sp = [0, 1].map(|i| kp * (sp[i] - angle[i]).to_radians());
        target_hist.push(rate_sp);
        let late = target_hist[k.saturating_sub(r.lag_steps)];
        for i in 0..2 {
            angle[i] += (sp[i] - angle[i]) * dt / tau;
        }
        let (mut shown, mut truth) = (angle, angle);
        for (i, c0) in [(0, 11.6), (1, 16.2)] {
            if t >= c0 + 0.6 && t < c0 + 0.7 {
                truth[i] += r.overshoot_deg;
                if !r.overshoot_truth_only {
                    shown[i] += r.overshoot_deg;
                }
            }
            truth[i] += r.truth_bias_deg * sp[i] / 15.0;
        }
        // Z-Y-X with yaw 0: q = q_pitch * q_roll.
        let quat = |e: [f64; 2]| {
            let (a, b) = (e[0].to_radians() / 2.0, e[1].to_radians() / 2.0);
            [a.cos() * b.cos(), a.sin() * b.cos(), a.cos() * b.sin(), -a.sin() * b.sin()]
        };
        let (q, q_truth) = (quat(shown), quat(truth));
        let sp_q = {
            let (a, b) = (sp[0].to_radians() / 2.0, sp[1].to_radians() / 2.0);
            [a.cos() * b.cos(), a.sin() * b.cos(), a.cos() * b.sin(), -a.sin() * b.sin()]
        };
        let climbing = phase == "full";
        steps.push(Sample {
            t_us,
            truth_q: q_truth,
            truth_rates: [late[0], late[1], 0.0],
            truth_accel: [0.0, 0.0, if climbing { -r.climb_up_g * G } else { 0.0 }],
            nav_q: q,
            sp_q,
            sp_heading_rate: 0.0,
            armed: true,
            flags: Some(if climbing { r.climb_flags } else { 0 }),
            truth_pos: [0.0, 0.0, -4.0],
            truth_vel: [0.0; 3],
            on_ground: false,
            settling: false,
            reaction: Reaction::default(),
            selected: 1,
            mode: 1,
            vel_d_valid: true,
            pos_d_valid: true,
            nav_d: -4.0,
            target_d: f64::NAN,
            thrust_n: 16.0,
            finite: true,
            baro_drift_m: 0.0,
            nav_ne: [0.0; 2],
            pos_target_ne: [f64::NAN; 2],
            position_covered: false,
            attitude_sp: [0.0; 4],
            rate_sp: [rate_sp[0], rate_sp[1], 0.0],
            rate_i_nm: [-r.integrator_fraction * imax[0], 0.1 * imax[1], 0.0],
        });
    }
    let esc = (0..us(21.7) / 1000)
        .map(|i| {
            let t = i * 1000;
            (t, if t >= us(19.2) { [r.climb_level; 4] } else { [700; 4] })
        })
        .collect();
    let phases = PHASES
        .iter()
        .map(|&(name, a, b)| PhaseRun { name: name.into(), start_us: us(a), end: Some((us(b), Ending::Time)) })
        .collect();
    let touchdowns = if r.touchdown_in_flight {
        vec![Touchdown { t_us: us(5.0), velocity_ms: [0.0, 0.0, 1.0], tilt_rad: 0.0, rates_rads: [0.0; 3] }]
    } else {
        Vec::new()
    };
    Trace {
        steps,
        esc,
        phases,
        touchdowns,
        liftoffs: vec![0],
        rate_imax_nm: imax,
        angle_p_per_s: kp,
        angle_max_rad: f64::from(Tuning::DEFAULT.angle_max_rad),
        battery_end_us: us(r.battery_end_s),
        ..Trace::default()
    }
}

fn verdict() -> Verdict {
    Verdict::HeavyRig { settle_window_s: 4.0, step_angle_deg: 15.0, climb_skip_s: 0.5, climb_window_s: 1.0 }
}

fn failing(r: Rig) -> Vec<String> {
    let (checks, _) = heavy_rig(&verdict(), &trace(r));
    assert_eq!(checks.len(), 23, "{:?}", checks.iter().map(|c| &c.name).collect::<Vec<_>>());
    checks.into_iter().filter(|c| !c.pass).map(|c| format!("{} {}", c.name, c.measured)).collect()
}

fn names(r: Rig) -> Vec<String> {
    failing(r).into_iter().map(|s| s.split(' ').next().unwrap().to_string()).collect()
}

#[test]
fn the_good_rig_passes_every_check() {
    assert_eq!(failing(GOOD), Vec::<String>::new());
}

#[test]
fn a_lag_past_the_margin_fails_only_the_phase_margins() {
    // 45 deg at 4.5 1/s is 0.1745 s = 139.6 steps; 150 steps leaves less than 45 deg.
    let lag = (std::f64::consts::FRAC_PI_4 / 4.5 * 1e6 / STEP_US as f64).ceil() as usize + 10;
    assert!(phase_margin_proxy_deg(lag as f64 * 1.25e-3, 4.5) < MIN_PHASE_MARGIN_DEG);
    assert_eq!(names(Rig { lag_steps: lag, ..GOOD }), ["roll_phase_margin_deg", "pitch_phase_margin_deg"]);
}

#[test]
fn an_overshoot_past_10_pct_fails_only_the_overshoots() {
    assert_eq!(failing(Rig { overshoot_deg: 1.4, ..GOOD }), Vec::<String>::new(), "9.1 % passes");
    assert_eq!(names(Rig { overshoot_deg: 1.6, ..GOOD }), ["roll_return_overshoot_pct", "pitch_return_overshoot_pct"]);
    // Judged on the worse of truth and estimate: a truth-only overshoot fails the same checks.
    assert_eq!(names(Rig { overshoot_deg: 1.6, overshoot_truth_only: true, ..GOOD }),
        ["roll_return_overshoot_pct", "pitch_return_overshoot_pct"]);
}

#[test]
fn a_steady_truth_bias_under_a_held_tilt_is_not_overshoot() {
    assert_eq!(failing(Rig { truth_bias_deg: 3.5, ..GOOD }), Vec::<String>::new());
}

#[test]
fn the_hover_window_must_start_after_the_battery_profile_ends() {
    assert_eq!(failing(Rig { battery_end_s: 6.0, ..GOOD }), Vec::<String>::new(), "the window is [6, 10)");
    assert_eq!(names(Rig { battery_end_s: 6.1, ..GOOD }), ["hover_window_after_sag_s"]);
}

#[test]
fn the_integrator_above_half_its_limit_fails_only_the_integrator() {
    assert_eq!(failing(Rig { integrator_fraction: MAX_INTEGRATOR_FRACTION - 0.01, ..GOOD }), Vec::<String>::new());
    assert_eq!(names(Rig { integrator_fraction: MAX_INTEGRATOR_FRACTION + 0.01, ..GOOD }), ["hover_roll_integrator_fraction"]);
}

#[test]
fn climb_headroom_fails_on_motor_level_saturation_and_thrust_to_weight() {
    let level = |f: f64| (f64::from(marv_card::LEVEL_MIN) + f * f64::from(marv_card::LEVEL_MAX - marv_card::LEVEL_MIN)).round() as u16;
    assert_eq!(names(Rig { climb_level: level(MAX_MOTOR_FRACTION + 0.02), ..GOOD }), ["climb_max_motor_fraction"]);
    assert_eq!(names(Rig { climb_flags: 1 | 16, ..GOOD }), ["climb_rp_saturated_fraction"]);
    assert_eq!(failing(Rig { climb_flags: 16, ..GOOD }), Vec::<String>::new(), "thrust high alone keeps attitude authority");
    let floor = CLIMB_TW_RESERVE / f64::from(Tuning::DEFAULT.angle_max_rad).cos();
    assert_eq!(names(Rig { climb_up_g: floor - 1.0 - 0.01, ..GOOD }), ["climb_thrust_to_weight"]);
    assert_eq!(failing(Rig { climb_up_g: floor - 1.0 + 0.01, ..GOOD }), Vec::<String>::new());
}

#[test]
fn a_touchdown_in_flight_or_a_missing_phase_fails() {
    assert_eq!(names(Rig { touchdown_in_flight: true, ..GOOD }), ["touchdowns_after_liftoff"]);
    let mut t = trace(GOOD);
    t.phases.retain(|p| p.name != "full");
    let (checks, _) = heavy_rig(&verdict(), &t);
    let bad: Vec<&str> = checks.iter().filter(|c| !c.pass).map(|c| c.name.as_str()).collect();
    assert_eq!(bad, ["climb_max_motor_fraction", "climb_rp_saturated_fraction", "climb_thrust_to_weight"]);
}
