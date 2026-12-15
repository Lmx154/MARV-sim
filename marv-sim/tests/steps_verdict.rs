use fw_flight::tuning::Tuning;
use marv_sim::Reaction;
use marv_sim::scenario::{Scenario, Verdict};
use marv_sim::verdict::{Sample, Trace, judge};
use std::path::Path;

const STEP_US: u64 = 1250;
const HALF_STICK: f64 = 0.5;

fn about_axis(axis: usize, angle_deg: f64) -> [f64; 4] {
    let half_rad = angle_deg.to_radians() / 2.0;
    let mut q = [half_rad.cos(), 0.0, 0.0, 0.0];
    q[1 + axis] = half_rad.sin();
    q
}

fn steps_scenario() -> Scenario {
    Scenario::load("../scenarios/steps.toml").expect("scenarios/steps.toml")
}

fn trace(scenario: &Scenario, truth_scale: f64, nav_scale: f64) -> Trace {
    let Verdict::Steps { roll_at_s, pitch_at_s, yaw_at_s, hold_s, step_angle_deg, step_yaw_rate_deg_per_s, .. } = scenario.verdict
    else {
        panic!("not a steps verdict");
    };
    let within = |t_s: f64, at_s: f64| t_s >= at_s && t_s < at_s + hold_s;
    let steps = (0..=12_000_000 / STEP_US)
        .map(|k| {
            let t_us = k * STEP_US;
            let t_s = t_us as f64 * 1e-6;
            let angle_deg = |at_s: f64, scale: f64| if within(t_s, at_s) { step_angle_deg * scale } else { 0.0 };
            let quat = |scale: f64| {
                let roll = about_axis(0, angle_deg(roll_at_s, scale));
                let pitch = about_axis(1, angle_deg(pitch_at_s, scale));
                if within(t_s, roll_at_s) { roll } else { pitch }
            };
            let yaw_rate_dps = if within(t_s, yaw_at_s) { step_yaw_rate_deg_per_s } else { 0.0 };
            Sample {
                t_us,
                truth_quat: quat(truth_scale),
                truth_rates_rads: [0.0, 0.0, yaw_rate_dps.to_radians()],
                truth_accel_mps2: [0.0; 3],
                nav_quat: quat(nav_scale),
                sp_quat: quat(1.0),
                sp_heading_rate_rads: yaw_rate_dps.to_radians(),
                armed: true,
                flags: Some(0),
                truth_pos_m: [0.0, 0.0, 1.5],
                truth_vel_mps: [0.0; 3],
                on_ground: false,
                settling: false,
                reaction: Reaction::default(),
                selected: 1,
                mode: 0,
                vel_d_valid: true,
                pos_d_valid: true,
                nav_d_m: 1.5,
                target_d_m: 1.5,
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
        })
        .collect();
    Trace { steps, weight_n: 8.96, ..Trace::default() }
}

fn failing(scenario: &Scenario, t: &Trace) -> Vec<String> {
    let (checks, _) = judge(&scenario.verdict, t);
    checks.into_iter().filter(|c| !c.pass).map(|c| c.name).collect()
}

#[test]
fn a_truth_that_follows_the_setpoint_passes_whatever_the_estimate_says() {
    let s = steps_scenario();
    assert_eq!(failing(&s, &trace(&s, 1.0, 1.0)), Vec::<String>::new());
    assert_eq!(failing(&s, &trace(&s, 1.0, 0.0)), Vec::<String>::new());
    assert_eq!(failing(&s, &trace(&s, 1.0, 1.3)), Vec::<String>::new());
}

#[test]
fn roll_and_pitch_are_judged_on_truth_not_on_the_estimate() {
    let s = steps_scenario();
    let f = failing(&s, &trace(&s, 0.8, 1.0));
    for name in ["roll_step_rise_s", "pitch_step_rise_s"] {
        assert!(f.contains(&name.to_string()), "{name} in {f:?}");
    }
}

#[test]
fn every_steps_scenario_expects_the_yaw_rate_the_firmware_shapes_from_half_stick() {
    let dz = f64::from(Tuning::DEFAULT.pilot_y_dz_frac);
    let full_dps = f64::from(Tuning::DEFAULT.pilot_y_rate_rads).to_degrees();
    let expected_dps = (HALF_STICK - dz) / (1.0 - dz) * full_dps;
    let mut seen = 0;
    for dir in ["../scenarios", "../scenarios/fault"] {
        for entry in std::fs::read_dir(Path::new(dir)).expect(dir) {
            let path = entry.expect("entry").path();
            if path.extension().is_none_or(|e| e != "toml") {
                continue;
            }
            let Ok(s) = Scenario::load(&path) else { continue };
            let Verdict::Steps { step_yaw_rate_deg_per_s, .. } = s.verdict else { continue };
            let top = s.rc_script.iter().map(|r| f64::from(r.yaw_norm)).fold(0.0, f64::max);
            assert_eq!(top, HALF_STICK, "{}: the yaw stick of the step", path.display());
            assert!((step_yaw_rate_deg_per_s - expected_dps).abs() < 0.001,
                "{}: {step_yaw_rate_deg_per_s} deg/s against the firmware's {expected_dps}", path.display());
            seen += 1;
        }
    }
    assert!(seen >= 17, "{seen} steps scenarios");
}
