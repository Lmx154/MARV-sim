//! The verdict: the scenario's checks, computed from what the run recorded (decision-first-pair 8 and 13; wiring B11).
//! Angles are Euler Z-Y-X (conventions 7c) from the quaternions, in degrees. A window `[from, to)` holds the flight
//! steps (800 Hz) or ESC ticks (1 kHz) at or after `from` and before `to`. An empty window or a crossing that never
//! happens gives NaN, and NaN fails every check.

use crate::backend::{Reaction, Touchdown};
use crate::pilot::{Ending, PhaseRun, Report};
use crate::scenario::{Pulse, Verdict};

/// One flight step as the checks see it. Quaternions are body to world `[w, x, y, z]`.
pub struct Sample {
    pub t_us: u64,
    pub truth_q: [f64; 4],
    /// Truth body rates, rad/s.
    pub truth_rates: [f64; 3],
    /// Truth NED acceleration of the centre of mass, m/s^2.
    pub truth_accel: [f64; 3],
    pub nav_q: [f64; 4],
    /// `StepOut.setpoint`: its attitude and heading rate (rad/s); identity and 0 for any other kind.
    pub sp_q: [f64; 4],
    pub sp_heading_rate: f64,
    /// `StepOut.armed`.
    pub armed: bool,
    /// The allocator's saturation bits as the MOT/DMD log has them (roll 1, pitch 2, yaw 4, thrust low 8, thrust high
    /// 16); `None` when there was no allocation (the demand was refused).
    pub flags: Option<u8>,
    /// Truth NED position, m, and velocity, m/s.
    pub truth_pos: [f64; 3],
    pub truth_vel: [f64; 3],
    pub on_ground: bool,
    pub settling: bool,
    pub reaction: Reaction,
    /// `StepOut.selected` and `StepOut.mode` as the MODE record codes them (1 Angle, 2 Altitude, 3 Position).
    pub selected: u8,
    pub mode: u8,
    /// `StepOut.nav.valid.velocity_d` and `position_d`.
    pub vel_d_valid: bool,
    pub pos_d_valid: bool,
    /// The estimate's down position, m.
    pub nav_d: f64,
    /// `Setpoint::Altitude.down_m` (SPN.PD), m; NaN when the setpoint is not Altitude.
    pub target_d: f64,
    /// The demanded collective thrust, N (0 when the demand was refused).
    pub thrust_n: f64,
    /// Every logged number of the step (estimate, setpoint, demand) is finite.
    pub finite: bool,
    /// The barometer model's drift state at this step, m.
    pub baro_drift_m: f64,
    /// The estimate's north and east position, m (its own origin).
    pub nav_ne: [f64; 2],
    /// `Setpoint::Position.position_m` north and east (the held target, or this step's position while unlocked); NaN
    /// when the setpoint is not Position.
    pub pos_target_ne: [f64; 2],
    /// `nav.valid` covers what `Setpoint::Position` needs (`Setpoint::requires`).
    pub position_covered: bool,
    /// The attitude setpoint the controller made from a Position setpoint (`StepOut.attitude_sp`); zeros otherwise.
    pub attitude_sp: [f64; 4],
    /// The rate loop's target (`StepOut.rate.target_rads`), rad/s, and its integrator terms (`rate.i_nm`), N.m.
    pub rate_sp: [f64; 3],
    pub rate_i_nm: [f64; 3],
}

/// A value read from one flight step (degrees or degrees per second).
type Signal = fn(&Sample) -> f64;

/// What a run recorded for the verdict.
#[derive(Default)]
pub struct Trace {
    pub steps: Vec<Sample>,
    /// The levels the plant was given at each ESC tick (0 = Stop), with the tick time.
    pub esc: Vec<(u64, [u16; 4])>,
    /// The times of the RC samples given to the flight step.
    pub rc_us: Vec<u64>,
    /// Phase form only: every pilot report, the phases as they ran, every touchdown (the state before its hold), the
    /// time of every lift-off (the end of the first tick off the ground), the weight m g (N) and whether the plant
    /// runs the card as it is (no spread point, or the nominal one).
    pub pilot: Vec<Report>,
    pub phases: Vec<PhaseRun>,
    pub touchdowns: Vec<Touchdown>,
    pub liftoffs: Vec<u64>,
    pub weight_n: f64,
    pub nominal: bool,
    /// The barometer model's drift when the flight code was given its first barometer sample, m (the filter's height
    /// is referenced to that sample; the altitude-hold check takes the drift since then out of the height error).
    pub baro_drift0_m: f64,
    /// Every hover-reference adoption the flight code made at a disarm: (time us, old N, new N).
    pub adoptions: Vec<(u64, f64, f64)>,
    /// The plant's thrust per newton the flight code commands through the card's k_F: the spread point's kf_scale times a
    /// constant `[scenario] thrust_gain` (NaN when the gain changes over the run).
    pub thrust_scale: f64,
    /// The flight code's tuning in force (`Tuning::DEFAULT` with `--params` gains): `atc_rat_imax_nm`, N.m,
    /// `atc_ang_rp_p_per_s`, 1/s, and `angle_max_rad`.
    pub rate_imax_nm: [f64; 3],
    pub angle_p_per_s: f64,
    pub angle_max_rad: f64,
    /// The time of the scenario's last `battery.volts` row, us: the rest voltage is constant from there on.
    pub battery_end_us: u64,
}

/// One `CHECK` line. `limit` carries its comparison, for example `<=1.5000`.
pub struct Check {
    pub name: String,
    pub measured: String,
    pub limit: String,
    pub pass: bool,
}

fn at_most(name: &str, value: f64, limit: f64) -> Check {
    Check { name: name.into(), measured: format!("{value:.4}"), limit: format!("<={limit:.4}"), pass: value <= limit }
}

fn at_least(name: &str, value: f64, limit: f64) -> Check {
    Check { name: name.into(), measured: format!("{value:.4}"), limit: format!(">={limit:.4}"), pass: value >= limit }
}

fn above(name: &str, value: f64, limit: f64) -> Check {
    Check { name: name.into(), measured: format!("{value:.4}"), limit: format!(">{limit:.4}"), pass: value > limit }
}

fn us(s: f64) -> u64 {
    (s * 1e6).round() as u64
}

fn secs(t_us: u64) -> f64 {
    t_us as f64 * 1e-6
}

/// Roll, pitch, yaw in degrees, Z-Y-X.
fn euler_deg(q: [f64; 4]) -> [f64; 3] {
    let [w, x, y, z] = q;
    let roll = (2.0 * (w * x + y * z)).atan2(1.0 - 2.0 * (x * x + y * y));
    let pitch = (2.0 * (w * y - z * x)).clamp(-1.0, 1.0).asin();
    let yaw = (2.0 * (w * z + x * y)).atan2(1.0 - 2.0 * (y * y + z * z));
    [roll, pitch, yaw].map(f64::to_degrees)
}

/// The angle between body z and world down, degrees.
fn tilt_deg(q: [f64; 4]) -> f64 {
    let [_, x, y, _] = q;
    (1.0 - 2.0 * (x * x + y * y)).clamp(-1.0, 1.0).acos().to_degrees()
}

fn wrap_deg(a: f64) -> f64 {
    (a + 180.0).rem_euclid(360.0) - 180.0
}

fn window(trace: &Trace, from_s: f64, to_s: f64) -> impl Iterator<Item = &Sample> {
    let (from, to) = (us(from_s), us(to_s));
    trace.steps.iter().filter(move |s| s.t_us >= from && s.t_us < to)
}

/// The largest value; NaN when there is none, and NaN when any value is NaN, so that one bad sample fails the check
/// instead of being skipped.
fn largest(values: impl Iterator<Item = f64>) -> f64 {
    let mut out = f64::NAN;
    for v in values {
        if v.is_nan() {
            return f64::NAN;
        }
        out = if out.is_nan() { v } else { out.max(v) };
    }
    out
}

/// How far a commanded step may differ from the size the scenario expects, deg or deg/s: float rounding only.
const SETPOINT_TOLERANCE: f64 = 0.01;

fn mean(values: impl Iterator<Item = f64>) -> f64 {
    let (sum, n) = values.fold((0.0, 0), |(s, n), v| (s + v, n + 1));
    sum / n as f64
}

/// The first flight step at or after `s`.
fn sample_at(trace: &Trace, s: f64) -> Option<&Sample> {
    trace.steps.iter().find(|x| x.t_us >= us(s))
}

/// Runs the scenario's check. Returns the CHECK lines and notes that are printed but not judged.
pub fn judge(verdict: &Verdict, trace: &Trace) -> (Vec<Check>, Vec<String>) {
    match *verdict {
        Verdict::Hover { from_s, disturbance_s, settle_from_s, max_tilt_deg, max_nav_gap_deg, max_heading_change_deg,
            max_peak_tilt_deg } => {
            let end = f64::INFINITY;
            let tilt = |from, to| largest(window(trace, from, to).map(|s| tilt_deg(s.truth_q)));
            let gap = largest(window(trace, from_s, end).map(|s| (tilt_deg(s.nav_q) - tilt_deg(s.truth_q)).abs()));
            let checks = vec![
                at_most("tilt_before_disturbance_deg", tilt(from_s, disturbance_s), max_tilt_deg),
                at_most("nav_tilt_gap_deg", gap, max_nav_gap_deg),
                at_most("heading_change_deg", heading_change(trace, from_s), max_heading_change_deg),
                at_most("peak_tilt_disturbed_deg", tilt(disturbance_s, end), max_peak_tilt_deg),
                at_most("tilt_settled_deg", tilt(settle_from_s, end), max_tilt_deg),
            ];
            (checks, Vec::new())
        }
        Verdict::Steps { roll_at_s, pitch_at_s, yaw_at_s, hold_s, step_angle_deg, step_yaw_rate_dps, max_rise_s,
            max_overshoot_rp_pct, max_overshoot_yaw_pct } => {
            let mut checks = Vec::new();
            // (axis, step instant, signal, target, expected step size, overshoot limit)
            let axes: [(&str, f64, Signal, Signal, f64, f64); 3] = [
                ("roll", roll_at_s, |s| euler_deg(s.nav_q)[0], |s| euler_deg(s.sp_q)[0], step_angle_deg,
                    max_overshoot_rp_pct),
                ("pitch", pitch_at_s, |s| euler_deg(s.nav_q)[1], |s| euler_deg(s.sp_q)[1], step_angle_deg,
                    max_overshoot_rp_pct),
                ("yaw", yaw_at_s, |s| s.truth_rates[2].to_degrees(), |s| s.sp_heading_rate.to_degrees(),
                    step_yaw_rate_dps, max_overshoot_yaw_pct),
            ];
            for (axis, at_s, signal, target, size, max_overshoot) in axes {
                for (part, start) in [("step", at_s), ("return", at_s + hold_s)] {
                    let (rise, overshoot, amplitude) = step_response(trace, start, hold_s, signal, target);
                    // The flight code's own setpoint must be the step the scenario asked for: a wrong stick scale
                    // would otherwise be followed faithfully and pass.
                    checks.push(at_most(&format!("{axis}_{part}_size_error"), (amplitude.abs() - size).abs(),
                        SETPOINT_TOLERANCE));
                    checks.push(at_most(&format!("{axis}_{part}_rise_s"), rise, max_rise_s));
                    checks.push(at_most(&format!("{axis}_{part}_overshoot_pct"), overshoot, max_overshoot));
                }
            }
            let during = |i: usize| {
                largest(window(trace, roll_at_s, yaw_at_s + 2.0 * hold_s)
                    .map(|s| (euler_deg(s.truth_q)[i] - euler_deg(s.nav_q)[i]).abs()))
            };
            let note = format!("INFO largest truth-nav gap during the steps: roll {:.3} deg, pitch {:.3} deg (not judged, 8b)",
                during(0), during(1));
            (checks, vec![note])
        }
        Verdict::StickSign { ref pulses, min_move_deg, max_off_axis_ratio, throttle_from_s, throttle_to_s,
            min_accel_rise_ms2 } => {
            let mut checks = Vec::new();
            for p in pulses {
                checks.extend(pulse_checks(trace, p, min_move_deg, max_off_axis_ratio));
            }
            checks.push(at_least("throttle_accel_rise_ms2",
                accel_rise(trace, throttle_from_s, throttle_to_s), min_accel_rise_ms2));
            (checks, Vec::new())
        }
        Verdict::RcLoss { on_high_s, low_s, arm_s, throttle_s, lost_at_s, rc_fs_timeout_s, stop_bound_s, resume_s,
            rearm_s, off_s, off_bound_s } => {
            let idle = [marv_card::IDLE_LEVEL; 4];
            let at_arm = levels_before(trace, throttle_s);
            let at_rearm = levels_before(trace, off_s);
            let t_last = trace.rc_us.iter().copied().filter(|&t| t < us(lost_at_s)).max();
            let loss = t_last.map_or(f64::NAN, |t| first_stop(trace, t).map_or(f64::NAN, |z| secs(z - t)));
            let off = first_stop(trace, us(off_s).saturating_sub(1)).map_or(f64::NAN, |z| secs(z) - off_s);
            let checks = vec![
                stop_check("stop_throttle_high", trace, on_high_s, low_s),
                stop_check("stop_until_cycled", trace, low_s, arm_s),
                levels_check("arm_at_idle_level", at_arm, |l| l == idle, &format!("={idle:?}")),
                above("spin_until_timeout_s", loss, rc_fs_timeout_s),
                at_most("all_zero_by_s", loss, rc_fs_timeout_s + stop_bound_s),
                stop_check("stop_after_resume", trace, resume_s, rearm_s),
                levels_check("rearm_spinning", at_rearm, |l| l.iter().all(|&x| x > 0), "all>0"),
                at_most("stop_after_switch_off_s", off, off_bound_s),
            ];
            (checks, Vec::new())
        }
        Verdict::AltHold { .. } => alt_hold(verdict, trace),
        Verdict::PosHold { .. } => pos_hold(verdict, trace),
        Verdict::TakeoffLand { .. } => takeoff_land(verdict, trace),
        Verdict::Adapt { .. } => adapt(verdict, trace),
        Verdict::HeavyRig { .. } => heavy_rig(verdict, trace),
    }
}

/// The phases the takeoff_land checks name (decision-sim-takeoff-landing, section 3 table).
const IDLE_PHASE: &str = "idle";
const HOVER_PHASE: &str = "hover";
const BAND_PHASES: [&str; 4] = ["hover", "settle", "yaw", "steady"];
const SPEED_PHASES: [&str; 5] = ["hover", "yaw", "steady", "descend", "land"];

/// The index and `[start, end)` of the named phase; an unended phase runs to the end of the trace.
fn phase(trace: &Trace, name: &str) -> Option<(usize, u64, u64)> {
    let i = trace.phases.iter().position(|p| p.name == name)?;
    let p = &trace.phases[i];
    Some((i, p.start_us, p.end.map_or(u64::MAX, |(t, _)| t)))
}

/// Flight steps in `[from_us, to_us)`.
fn between(trace: &Trace, from_us: u64, to_us: u64) -> impl Iterator<Item = &Sample> {
    trace.steps.iter().filter(move |s| s.t_us >= from_us && s.t_us < to_us)
}

/// Flight steps in any of the named phases; `None` when one of them did not run.
fn in_phases<'a>(trace: &'a Trace, names: &[&str]) -> Option<Vec<&'a Sample>> {
    let mut out = Vec::new();
    for n in names {
        let (_, from, to) = phase(trace, n)?;
        out.extend(between(trace, from, to));
    }
    Some(out)
}

/// The angle between the estimate's and the truth's down, degrees.
fn down_gap_deg(a: [f64; 4], b: [f64; 4]) -> f64 {
    let down = |[w, x, y, z]: [f64; 4]| [2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)];
    let (u, v) = (down(a), down(b));
    (u[0] * v[0] + u[1] * v[1] + u[2] * v[2]).clamp(-1.0, 1.0).acos().to_degrees()
}

fn count_check(name: &str, bad: Option<usize>) -> Check {
    Check {
        name: name.into(),
        measured: bad.map_or("NaN".into(), |n| n.to_string()),
        limit: "=0".into(),
        pass: bad == Some(0),
    }
}

/// The step time, us (800 Hz flight steps).
const STEP_US: f64 = 1250.0;
const MODE_ALTITUDE: u8 = 2;

/// A check on a number that must lie in `[lo, hi]`.
fn within(name: &str, value: f64, lo: f64, hi: f64) -> Check {
    Check {
        name: name.into(),
        measured: format!("{value:.4}"),
        limit: format!("[{lo:.4},{hi:.4}]"),
        pass: value >= lo && value <= hi,
    }
}

/// decision-nav-eskf-20261120, Amendment F, F9 (the thresholds are the scenario file's): over the windows the truth
/// height against the target (SPN.PD), the estimate against the truth with the barometer model's drift taken out (the
/// owner's ruling on a2; the raw figure is reported, not judged); I6 (never Altitude without velocity_d and position_d)
/// and the mode sequence Angle, Altitude, Angle (within a step of the flags dropping), Altitude (within a step of
/// their return); every logged number finite and the vehicle armed at the end.
pub fn alt_hold(verdict: &Verdict, trace: &Trace) -> (Vec<Check>, Vec<String>) {
    let Verdict::AltHold { ref windows, max_height_error_m, max_nav_gap_m, climb_from_s, climb_to_s, descent_from_s,
        descent_to_s, enter_s, enter_bound_s, baro_lost_from_s, baro_lost_to_s } = *verdict else { unreachable!() };
    let judged = || trace.steps.iter().filter(|s| windows.iter().any(|&(a, b)| s.t_us >= us(a) && s.t_us < us(b)));
    let covered = |s: &Sample| s.vel_d_valid && s.pos_d_valid;
    let t_first = |from: u64, f: &dyn Fn(&Sample) -> bool| trace.steps.iter().find(|s| s.t_us >= from && f(s)).map(|s| s.t_us);
    let nodrift = |s: &Sample| s.nav_d - s.truth_pos[2] + (s.baro_drift_m - trace.baro_drift0_m);
    let steps_late = |t: Option<u64>, reference: Option<u64>| match (t, reference) {
        (Some(t), Some(r)) => (t as f64 - r as f64) / STEP_US,
        _ => f64::NAN,
    };

    // The mode sequence: the first Altitude step, the first step out of Altitude after it, the first Altitude step after
    // that; the flags' drop (the first step from the start of the barometer loss with velocity_d or position_d false)
    // and their return (the first step from the end of the loss with both true).
    let t_enter = t_first(0, &|s| s.mode == MODE_ALTITUDE);
    let t_exit = t_enter.and_then(|t| t_first(t, &|s| s.mode != MODE_ALTITUDE));
    let t_back = t_exit.and_then(|t| t_first(t, &|s| s.mode == MODE_ALTITUDE));
    let t_drop = t_first(us(baro_lost_from_s), &|s| !covered(s));
    let t_fusion = t_first(us(baro_lost_to_s), &covered);
    let changes = trace.steps.windows(2).filter(|w| w[0].mode != w[1].mode).count();
    let above_coverage = trace.steps.iter().filter(|s| s.mode == MODE_ALTITUDE && !covered(s)).count();

    let mut checks = vec![
        at_most("alt_height_error_m", largest(judged().map(|s| (s.truth_pos[2] - s.target_d).abs())), max_height_error_m),
        at_most("alt_nav_gap_nodrift_m", largest(judged().map(|s| nodrift(s).abs())), max_nav_gap_m),
        count_check("alt_i6_altitude_without_coverage_steps", Some(above_coverage)),
        at_most("alt_enter_delay_s", t_enter.map_or(f64::NAN, |t| (secs(t) - enter_s).abs()), enter_bound_s),
        within("alt_exit_steps_after_flags_drop", steps_late(t_exit, t_drop), 0.0, 1.0),
        within("alt_return_steps_after_flags_back", steps_late(t_back, t_fusion), 0.0, 1.0),
        Check { name: "alt_mode_changes".into(), measured: changes.to_string(), limit: "=3".into(), pass: changes == 3 },
        count_check("alt_non_finite_steps", Some(trace.steps.iter().filter(|s| !s.finite).count())),
    ];
    let armed = trace.steps.last().is_some_and(|s| s.armed);
    checks.push(Check { name: "alt_armed_at_end".into(), measured: armed.to_string(), limit: "=true".into(), pass: armed });

    let at = |t: Option<u64>| t.map_or(f64::NAN, secs);
    let by_window: Vec<String> = windows
        .iter()
        .map(|&(a, b)| format!("[{a}, {b}] {:.4}", largest(window(trace, a, b).map(|s| (s.truth_pos[2] - s.target_d).abs()))))
        .collect();
    let peak_first_5s = t_enter.map_or(f64::NAN, |e| {
        largest(trace.steps.iter().filter(|s| s.t_us >= e && s.t_us < e + 5_000_000).map(|s| (s.truth_pos[2] - s.target_d).abs()))
    });
    let above_mark = trace.steps.iter().filter(|s| s.mode == MODE_ALTITUDE && (s.truth_pos[2] - s.target_d).abs() > max_height_error_m);
    let last_above = above_mark.filter(|s| windows.first().is_some_and(|w| s.t_us < us(w.1))).map(|s| s.t_us).max();
    let target_at = |s: f64| sample_at(trace, s).map_or(f64::NAN, |x| x.target_d);
    let truth_at = |s: f64| sample_at(trace, s).map_or(f64::NAN, |x| x.truth_pos[2]);
    let mut notes = vec![
        format!("INFO alt raw |nav D - truth D| over the windows {:.4} m (not judged; barometer drift taken out above)",
            largest(judged().map(|s| (s.nav_d - s.truth_pos[2]).abs()))),
        format!("INFO alt |truth D - target D| by window: {} m; last step in Altitude above the mark before the first window's end: {:.4} s",
            by_window.join(", "), last_above.map_or(f64::NAN, secs)),
        format!("INFO alt peak |truth D - target D| in the first 5 s after entry {peak_first_5s:.4} m (not judged)"),
        format!("INFO alt barometer-model drift: at the first barometer sample {:.4} m, largest since then over the windows {:.4} m",
            trace.baro_drift0_m, largest(judged().map(|s| (s.baro_drift_m - trace.baro_drift0_m).abs()))),
        format!("INFO alt climb: target rose {:.4} m over {climb_from_s}..{climb_to_s} s, truth rose {:.4} m (not judged)",
            target_at(climb_from_s) - target_at(climb_to_s), truth_at(climb_from_s) - truth_at(climb_to_s)),
        format!("INFO alt descent: target fell {:.4} m over {descent_from_s}..{descent_to_s} s, truth fell {:.4} m (not judged)",
            target_at(descent_to_s) - target_at(descent_from_s), truth_at(descent_to_s) - truth_at(descent_from_s)),
        format!("INFO alt mode: Altitude from {:.4} s, Angle from {:.4} s, Altitude again from {:.4} s; flags dropped at {:.4} s ({:.4} s after the loss began), back at {:.4} s ({:.4} s after it ended)",
            at(t_enter), at(t_exit), at(t_back), at(t_drop), at(t_drop) - baro_lost_from_s, at(t_fusion),
            at(t_fusion) - baro_lost_to_s),
    ];
    if let (Some(a), Some(b)) = (t_exit, t_back) {
        let h0 = trace.steps.iter().find(|s| s.t_us >= a).map_or(f64::NAN, |s| s.truth_pos[2]);
        let band = trace.steps.iter().filter(|s| s.t_us >= a && s.t_us <= b).map(|s| s.truth_pos[2] - h0);
        let (lo, hi) = band.fold((0.0f64, 0.0f64), |(lo, hi), d| (lo.min(d), hi.max(d)));
        notes.push(format!("INFO alt Angle fallback {:.4}..{:.4} s: truth height moved {:.4} m up and {:.4} m down from its value at the fallback (not judged)", secs(a), secs(b), -lo, hi));
    }
    // The collective thrust over weight, 50 ms before and after each mode change (the step it makes).
    let mean_ratio = |from: u64, to: u64| mean(trace.steps.iter().filter(|s| s.t_us >= from && s.t_us < to).map(|s| s.thrust_n / trace.weight_n));
    for (what, t) in [("enter", t_enter), ("exit", t_exit), ("return", t_back)] {
        if let Some(t) = t {
            notes.push(format!("INFO alt thrust/weight at {what} ({:.4} s): 50 ms before {:.4}, 50 ms after {:.4}",
                secs(t), mean_ratio(t.saturating_sub(50_000), t), mean_ratio(t, t + 50_000)));
        }
    }
    // A short table of the flight, every 2 s (heights up positive; target nan while the mode is Angle).
    notes.push("TABLE alt t_s truth_h_m target_h_m nav_h_m mode thrust_over_weight".to_string());
    let end = trace.steps.last().map_or(0.0, |s| secs(s.t_us));
    for k in 0..=(end / 2.0).floor() as u64 {
        if let Some(s) = sample_at(trace, 2.0 * k as f64) {
            notes.push(format!("TABLE alt {:>5.1} {:>8.3} {:>8.3} {:>8.3} {} {:.3}", secs(s.t_us), -s.truth_pos[2], -s.target_d,
                -s.nav_d, if s.mode == MODE_ALTITUDE { "Altitude" } else { "Angle" }, s.thrust_n / trace.weight_n));
        }
    }
    (checks, notes)
}

/// decision-sim-takeoff-landing, section 3: one check per row of its table. Lift-off is the end of the first tick off
/// the ground (backend); touchdown is the first backend contact after the first rise through airborne_m (Amendment B7;
/// a contact between lift-off and that rise is a lift-off recontact); switch-on and switch-off are the first pilot
/// reports with the switch on, then off again.
fn takeoff_land(verdict: &Verdict, trace: &Trace) -> (Vec<Check>, Vec<String>) {
    let Verdict::TakeoffLand { airborne_m, arm_bound_s, r_stance_m, stance_floor_weight, max_stance_ratio,
        max_light_after_td_s, max_peak_height_m, max_peak_climb_ms, liftoff_window_s, max_liftoff_tilt_deg, height_band_m,
        max_tilt_deg, max_speed_h_ms, max_nav_gap_deg, max_td_vz_ms, max_td_vh_ms, max_td_tilt_deg, max_td_rate_dps, idle_after_s, stop_bound_s,
        hover_trim_tolerance } = *verdict else { unreachable!() };
    let idle = [marv_card::IDLE_LEVEL; 4];
    let t_on = trace.pilot.iter().find(|r| r.row.arm).map(|r| r.row.t_us);
    let t_off = t_on.and_then(|on| trace.pilot.iter().find(|r| r.row.t_us > on && !r.row.arm).map(|r| r.row.t_us));
    let t_lo = trace.liftoffs.first().copied();
    let height = |s: &Sample| -s.truth_pos[2];
    let rising = |w: &&[Sample]| height(&w[0]) < airborne_m && height(&w[1]) >= airborne_m;
    let t_rise = trace.steps.windows(2).find(rising).map(|w| w[1].t_us);
    let t_td = t_rise.and_then(|r| trace.touchdowns.iter().find(|d| d.t_us > r)).map(|d| d.t_us);
    let mut checks = Vec::new();

    // stop_disarmed, armed_on_ground, idle_exact.
    checks.push(count_check("stop_disarmed", t_on.and_then(|on| {
        let ticks: Vec<_> = trace.esc.iter().filter(|(t, _)| *t < on).collect();
        (!ticks.is_empty()).then(|| ticks.iter().filter(|(_, l)| *l != [0; 4]).count())
    })));
    let t_spin = t_on.and_then(|on| trace.esc.iter().find(|(t, l)| *t >= on && *l != [0; 4]).map(|(t, _)| *t));
    let armed_delay = match (t_on, t_spin) {
        (Some(on), Some(spin)) => secs(spin - on),
        _ => f64::NAN,
    };
    checks.push(at_most("armed_on_ground_s", armed_delay, arm_bound_s));
    checks.push(count_check("idle_exact", match (t_on, t_spin, phase(trace, IDLE_PHASE)) {
        (Some(on), Some(spin), Some((_, _, end))) if spin < end => {
            let lines = trace.esc.iter().filter(|(t, l)| *t >= spin && *t < end && *l != idle).count();
            Some(lines + between(trace, on, end).filter(|s| !s.on_ground).count())
        }
        _ => None,
    }));

    // stance_margin: armed, in contact, N >= the floor.
    let floor = stance_floor_weight * trace.weight_n;
    let ratio = |s: &Sample| {
        let [tx, ty] = s.reaction.torque_xy_nm;
        (tx * tx + ty * ty).sqrt() / (s.reaction.normal_n * r_stance_m)
    };
    let loaded = |s: &&Sample| s.armed && s.on_ground && s.reaction.normal_n >= floor;
    let stance = largest(trace.steps.iter().filter(loaded).filter(|s| !s.settling).map(ratio));
    let in_settle = largest(trace.steps.iter().filter(loaded).filter(|s| s.settling).map(ratio));
    checks.push(at_most("stance_margin", stance, max_stance_ratio));

    // liftoff_tilt over [lift-off, + window).
    let lift_tilt = t_lo.map_or(f64::NAN, |lo| {
        largest(between(trace, lo, lo + us(liftoff_window_s)).map(|s| tilt_deg(s.truth_q)))
    });
    checks.push(at_most("liftoff_tilt_deg", lift_tilt, max_liftoff_tilt_deg));

    // liftoff_recontacts (Amendment B7): backend contacts between lift-off and the first rise through airborne_m.
    checks.push(count_check("liftoff_recontacts", t_lo.map(|lo| {
        trace.touchdowns.iter().filter(|d| d.t_us >= lo && t_rise.is_none_or(|r| d.t_us < r)).count()
    })));

    // single_flight (Amendment A3(b)): one rise through airborne_m, never above airborne_m after the touchdown; no
    // touchdown at all fails. Backend touchdowns (hops below airborne_m included) are printed only.
    let rises = trace.steps.windows(2).filter(rising).count();
    let above = t_td.map(|td| trace.steps.iter().filter(|s| s.t_us >= td && height(s) > airborne_m).count());
    checks.push(Check {
        name: "single_flight".into(),
        measured: format!("{rises}/{}", above.map_or("none".into(), |n| n.to_string())),
        limit: "=1/0".into(),
        pass: rises == 1 && above == Some(0),
    });

    // Climb (Amendment B4): the largest height and climb speed from lift-off to touchdown.
    let flight: Vec<&Sample> = t_lo.map_or(Vec::new(), |lo| between(trace, lo, t_td.unwrap_or(u64::MAX)).collect());
    let peak = |f: fn(&Sample) -> f64| if flight.is_empty() { f64::NAN } else { largest(flight.iter().map(|s| f(s))) };
    checks.push(at_most("peak_height_m", peak(|s| -s.truth_pos[2]), max_peak_height_m));
    checks.push(at_most("peak_climb_ms", peak(|s| -s.truth_vel[2]), max_peak_climb_ms));

    // light_after_td_s (Amendment A3(b)): from the touchdown until N >= the floor for good, hops included.
    let light = t_td.map_or(f64::NAN, |td| {
        let after: Vec<&Sample> = trace.steps.iter().filter(|s| s.t_us >= td).collect();
        let last_light = after.iter().rposition(|s| !(s.on_ground && s.reaction.normal_n >= floor));
        match last_light {
            None => 0.0,
            Some(i) => after.get(i + 1).map_or(f64::NAN, |s| secs(s.t_us - td)),
        }
    });
    checks.push(at_most("light_after_td_s", light, max_light_after_td_s));

    // no_timeout: no phase timed out, and the table ran to its end.
    let timeouts = trace.phases.iter().filter(|p| !matches!(p.end, Some((_, Ending::Time | Ending::Event)))).count();
    checks.push(count_check("no_timeout", (!trace.phases.is_empty()).then_some(timeouts)));

    // height_band: abs(h - h_ref) in the named phases, h_ref from the pilot's own reference in that phase.
    let band = largest(BAND_PHASES.iter().flat_map(|n| {
        let found = phase(trace, n);
        let h_ref = found.and_then(|(i, _, _)| trace.pilot.iter().find(|r| r.phase == i && r.mode == 2))
            .map_or(f64::NAN, |r| r.reference);
        let samples: Vec<f64> = found.map_or(vec![f64::NAN], |(_, from, to)| {
            between(trace, from, to).map(|s| (height(s) - h_ref).abs()).collect()
        });
        samples
    }));
    checks.push(at_most("height_band_m", band, height_band_m));

    checks.push(at_most("tilt_max_deg", largest(trace.steps.iter().filter(|s| !s.on_ground).map(|s| tilt_deg(s.truth_q))),
        max_tilt_deg));
    let speed = in_phases(trace, &SPEED_PHASES).map_or(f64::NAN, |v| {
        largest(v.into_iter().map(|s| s.truth_vel[0].hypot(s.truth_vel[1])))
    });
    checks.push(at_most("speed_h_ms", speed, max_speed_h_ms));
    checks.push(at_most("nav_gap_deg", largest(trace.steps.iter().filter(|s| s.armed).map(|s| down_gap_deg(s.nav_q, s.truth_q))),
        max_nav_gap_deg));

    // no_saturation from lift-off to touchdown; a refused demand counts as a flag.
    checks.push(count_check("no_saturation", match (t_lo, t_td) {
        (Some(lo), Some(td)) => Some(between(trace, lo, td).filter(|s| s.flags != Some(0)).count()),
        _ => None,
    }));

    // Touchdown: the worst over every contact (lift-off recontacts included), the state before the hold.
    let td = |f: fn(&Touchdown) -> f64| {
        if trace.touchdowns.is_empty() { f64::NAN } else { largest(trace.touchdowns.iter().map(f)) }
    };
    checks.push(at_most("td_vz_ms", td(|d| d.velocity_ms[2].abs()), max_td_vz_ms));
    checks.push(at_most("td_vh_ms", td(|d| d.velocity_ms[0].hypot(d.velocity_ms[1])), max_td_vh_ms));
    checks.push(at_most("td_tilt_deg", td(|d| d.tilt_rad.to_degrees()), max_td_tilt_deg));
    checks.push(at_most("td_rate_dps", td(|d| {
        let [p, q, r] = d.rates_rads;
        (p * p + q * q + r * r).sqrt().to_degrees()
    }), max_td_rate_dps));

    // idle_after: from the first throttle-0 report after touchdown, + idle_after_s, to switch-off.
    let t_zero = t_td.and_then(|td| trace.pilot.iter().find(|r| r.row.t_us >= td && r.row.throttle == 0.0)).map(|r| r.row.t_us);
    checks.push(count_check("idle_after", match (t_zero, t_off) {
        (Some(z), Some(off)) => {
            let ticks: Vec<_> = trace.esc.iter().filter(|(t, _)| *t >= z + us(idle_after_s) && *t < off).collect();
            (!ticks.is_empty()).then(|| ticks.iter().filter(|(_, l)| *l != idle).count())
        }
        _ => None,
    }));

    // stop_after: the first ESC tick from which every line stays 0 to the end, after switch-off.
    let stop = t_off.map_or(f64::NAN, |off| {
        let last_spin = trace.esc.iter().rposition(|(_, l)| *l != [0; 4]);
        let from = last_spin.map_or(0, |i| i + 1);
        trace.esc[from..].iter().find(|(t, _)| *t >= off).map_or(f64::NAN, |(t, _)| secs(*t - off))
    });
    checks.push(at_most("stop_after_s", stop, stop_bound_s));

    // hover_trim: the pilot's mean thrust ratio in hover, judged at the nominal cell only.
    let trim = phase(trace, HOVER_PHASE).map_or(f64::NAN, |(i, _, _)| {
        mean(trace.pilot.iter().filter(|r| r.phase == i).map(|r| r.ratio))
    });
    let mut notes = Vec::new();
    if trace.nominal {
        checks.push(Check {
            name: "hover_trim".into(),
            measured: format!("{trim:.4}"),
            limit: format!("1+/-{hover_trim_tolerance:.4}"),
            pass: (trim - 1.0).abs() <= hover_trim_tolerance,
        });
    } else {
        notes.push(format!("INFO hover_trim {trim:.4} (judged at the nominal cell only)"));
    }
    let held: Vec<&Report> = trace.pilot.iter().filter(|r| r.xy != [0.0; 2]).collect();
    let xy = |r: &&Report| r.xy[0].hypot(r.xy[1]);
    notes.push(format!("INFO pilot xy correction: largest {:.4}, mean {:.4} of stick (cap at 0.25 = 7.5 deg)",
        largest(held.iter().map(xy)), mean(held.iter().map(xy))));
    notes.push(format!("INFO pilot xy integral term: largest {:.4} of stick (before the cap)",
        largest(trace.pilot.iter().map(|r| r.xy_trim[0].hypot(r.xy_trim[1])))));
    notes.push(format!("INFO stance_in_settle {in_settle:.4} (largest stance ratio skipped while the ground settle runs)"));
    notes.push(format!("INFO lift-off {:.4} s, touchdown {:.4} s, backend touchdowns {}",
        t_lo.map_or(f64::NAN, secs), t_td.map_or(f64::NAN, secs), trace.touchdowns.len()));
    // Amendment P, P7 PS5: with the switch ever at Position, c2 (Position in effect only when covered and not grounded)
    // is judged too. No such check exists in a run that never selects Position.
    if trace.steps.iter().any(|s| s.selected == MODE_POSITION) {
        let expected = pos_expected(trace);
        let bad = trace.steps.iter().zip(&expected).filter(|(s, e)| s.mode == MODE_POSITION && !**e).count();
        checks.push(count_check("pos_c2_position_uncovered_or_grounded_steps", Some(bad)));
        let (_, longest_low) = airborne_latch(trace);
        notes.push(format!("INFO pos longest in-air thrust_low interval {longest_low:.4} s"));
        // Touchdown to the effective mode leaving Position, and the worst stance ratio over that interval.
        if let Some(td) = t_td {
            let first_pos_after = trace.steps.iter().find(|s| s.t_us >= td && s.mode != MODE_POSITION);
            match first_pos_after {
                Some(e) => {
                    let w = trace.steps.iter().filter(|s| s.t_us >= td && s.t_us <= e.t_us).filter(loaded).map(ratio);
                    let stance = w.fold(0.0, f64::max);
                    notes.push(format!("INFO pos touchdown {:.4} s to Eff {} at {:.4} s: {:.4} s",
                        secs(td), e.mode, secs(e.t_us), secs(e.t_us) - secs(td)));
                    checks.push(at_most("pos_stance_margin_td_to_eff2", stance, max_stance_ratio));
                }
                None => {
                    notes.push(format!("INFO pos touchdown {:.4} s: Position still in effect at the end", secs(td)));
                    checks.push(at_most("pos_stance_margin_td_to_eff2", f64::NAN, max_stance_ratio));
                }
            }
        } else {
            checks.push(at_most("pos_stance_margin_td_to_eff2", f64::NAN, max_stance_ratio));
        }
    }
    (checks, notes)
}

const MODE_POSITION: u8 = 3;

/// The airborne latch as the firmware keeps it (step.rs, Amendment P, P3 second revision), recomputed from the logged armed
/// state, the demanded thrust and the allocator's saturation bits (DMD Sat bit 3 = `thrust_low`, the collective on the idle
/// floor): after each step, low = the demand was refused or `thrust_low`. Disarmed clears the latch and zeroes `low_us`; low
/// adds the step's dt (capped at `DT_MAX_US`) to `low_us`, and `low_us >= land_detect_us` clears it; not low zeroes `low_us`
/// and sets the latch if the thrust is at least `ground_thrust_g x m g`. Returns, per step, the latch as step i sees it (the
/// value left by step i-1; false at the first step), and the longest `low_us` reached while the latch was still set (the
/// in-air thrust_low interval).
fn airborne_latch(trace: &Trace) -> (Vec<bool>, f64) {
    let tuning = fw_flight::tuning::Tuning::DEFAULT;
    let threshold = tuning.ground_thrust_g as f64 * trace.weight_n;
    let st = &trace.steps;
    let (mut airborne, mut low_us, mut longest) = (false, 0u64, 0u64);
    let mut seen = Vec::with_capacity(st.len());
    for i in 0..st.len() {
        seen.push(airborne);
        let dt = if i == 0 { 0 } else { (st[i].t_us - st[i - 1].t_us).min(fw_flight::mahony::DT_MAX_US) };
        let low = st[i].flags.is_none_or(|f| f & 8 != 0);
        if !st[i].armed {
            airborne = false;
            low_us = 0;
        } else if !low {
            if st[i].thrust_n >= threshold {
                airborne = true;
            }
            low_us = 0;
        } else {
            low_us += dt;
            if airborne {
                longest = longest.max(low_us);
            }
            if low_us >= tuning.land_detect_us {
                airborne = false;
            }
        }
    }
    (seen, longest as f64 * 1e-6)
}

/// Per flight step: whether the firmware's rule (P3 replaced) gives Position: selected, `nav.valid` covers
/// `Setpoint::Position`, and the airborne latch is set.
fn pos_expected(trace: &Trace) -> Vec<bool> {
    let (airborne, _) = airborne_latch(trace);
    trace.steps.iter().zip(airborne).map(|(s, a)| s.selected == MODE_POSITION && s.position_covered && a).collect()
}

/// The steps where the position target is locked (Position in effect two steps running with the same target N, E:
/// unlocked, the target is this step's position and changes every step), and for each its capture point, the truth N, E
/// at the step before the lock run began (the step that set the target).
fn pos_locks(trace: &Trace) -> Vec<Option<[f64; 2]>> {
    let st = &trace.steps;
    let mut out: Vec<Option<[f64; 2]>> = vec![None; st.len()];
    for i in 1..st.len() {
        let locked = st[i].mode == MODE_POSITION && st[i - 1].mode == MODE_POSITION
            && st[i].pos_target_ne == st[i - 1].pos_target_ne;
        if locked {
            out[i] = out[i - 1].or(Some([st[i - 1].truth_pos[0], st[i - 1].truth_pos[1]]));
        }
    }
    out
}

fn speed_h(s: &Sample) -> f64 {
    s.truth_vel[0].hypot(s.truth_vel[1])
}

fn compress(codes: impl Iterator<Item = u8>) -> Vec<u8> {
    let mut out: Vec<u8> = Vec::new();
    for c in codes {
        if out.last() != Some(&c) {
            out.push(c);
        }
    }
    out
}

fn codes_text(c: &[u8]) -> String {
    c.iter().map(u8::to_string).collect::<Vec<_>>().join(">")
}

/// Amendment P, P7 (PS1) with Addendum P-1: over the hold windows c1 (Eff 2 -> 3 within `max_arm_to_position_s` of
/// arming), c2 (Eff 3 only when covered and not grounded), c3 (Eff follows the flags within one step), c4 (truth N, E
/// within `max_hold_error_m` of the truth at the capture, and locked throughout), c5 (estimate against truth N, E with the
/// constant origin offset, the mean gap over all the hold windows, removed), c7 (tilt setpoint within the flight
/// code's angle limit, every number finite, armed from the first arming on, exactly the scripted mode changes). c6 (truth
/// D against the target D) is reported, not judged (P-1). The brake figures after each release and the wind offset in each
/// window's last 5 s are reported.
fn pos_hold(verdict: &Verdict, trace: &Trace) -> (Vec<Check>, Vec<String>) {
    let Verdict::PosHold { ref windows, max_arm_to_position_s, max_hold_error_m, max_nav_gap_m, max_height_error_m,
        ref releases_s, ref modes, ref selected } = *verdict else { unreachable!() };
    let st = &trace.steps;
    let tuning = fw_flight::tuning::Tuning::DEFAULT;
    let expected = pos_expected(trace);
    let locks = pos_locks(trace);
    let in_windows = |s: &Sample| windows.iter().any(|&(a, b)| s.t_us >= us(a) && s.t_us < us(b));
    let judged: Vec<usize> = (0..st.len()).filter(|&i| in_windows(&st[i])).collect();

    // c1: the first Position step that follows an Altitude step, from the first armed step.
    let t_arm = st.iter().find(|s| s.armed).map(|s| s.t_us);
    let t_pos = (1..st.len()).find(|&i| st[i].mode == MODE_POSITION && st[i - 1].mode == 2).map(|i| st[i].t_us);
    let c1 = match (t_arm, t_pos) {
        (Some(a), Some(p)) => secs(p) - secs(a),
        _ => f64::NAN,
    };
    let (_, longest_low) = airborne_latch(trace);
    // c2 and c3.
    let c2 = st.iter().zip(&expected).filter(|(s, e)| s.mode == MODE_POSITION && !**e).count();
    let c3 = (1..st.len())
        .filter(|&i| (st[i].mode == MODE_POSITION) != expected[i] && expected[i] == expected[i - 1])
        .count();
    // c4: over the judged steps where the target is locked, the truth within the bound of the truth at the capture. A step
    // without a lock (Position not in effect) is not measured here (c2, c3 and c7 judge the mode); a window with no locked
    // step at all is NaN and fails.
    let held_err = |i: usize| locks[i].map(|c| (st[i].truth_pos[0] - c[0]).hypot(st[i].truth_pos[1] - c[1]));
    let c4 = windows
        .iter()
        .map(|&(a, b)| {
            let errs: Vec<f64> = (0..st.len()).filter(|&i| st[i].t_us >= us(a) && st[i].t_us < us(b)).filter_map(held_err).collect();
            if errs.is_empty() { f64::NAN } else { largest(errs.into_iter()) }
        })
        .fold(0.0, |acc: f64, w| if acc.is_nan() || w.is_nan() { f64::NAN } else { acc.max(w) });
    // c5: the estimate's N, E against the truth's, the constant origin offset removed: the mean gap over all the judged steps.
    let gap = |s: &Sample| [s.nav_ne[0] - s.truth_pos[0], s.nav_ne[1] - s.truth_pos[1]];
    let mean_gap = |idx: &mut dyn Iterator<Item = [f64; 2]>| {
        let (sum, n) = idx.fold(([0.0, 0.0], 0.0), |(s, n), g| ([s[0] + g[0], s[1] + g[1]], n + 1.0));
        [sum[0] / n, sum[1] / n]
    };
    let offset = mean_gap(&mut judged.iter().map(|&i| gap(&st[i])));
    let c5 = largest(judged.iter().map(|&i| {
        let g = gap(&st[i]);
        (g[0] - offset[0]).hypot(g[1] - offset[1])
    }));
    // c7.
    let angle_max_deg = f64::from(tuning.angle_max_rad).to_degrees();
    let tilt_sp = largest(st.iter().filter(|s| s.mode == MODE_POSITION).map(|s| tilt_deg(s.attitude_sp)));
    let disarmed_after = t_arm.map_or(usize::MAX, |a| st.iter().filter(|s| s.t_us >= a && !s.armed).count());
    let non_finite = st.iter().filter(|s| !s.finite).count();
    let seq_mode = compress(st.iter().map(|s| s.mode));
    let seq_selected = compress(st.iter().map(|s| s.selected));
    let seq_ok = seq_mode == *modes && seq_selected == *selected;

    let checks = vec![
        at_most("pos_c1_arm_to_position_s", c1, max_arm_to_position_s),
        count_check("pos_c2_position_uncovered_or_grounded_steps", Some(c2)),
        count_check("pos_c3_mode_not_following_flags_steps", Some(c3)),
        at_most("pos_c4_hold_error_m", c4, max_hold_error_m),
        at_most("pos_c5_nav_gap_m", c5, max_nav_gap_m),
        at_most("pos_c7_tilt_setpoint_deg", tilt_sp, angle_max_deg + SETPOINT_TOLERANCE),
        count_check("pos_c7_non_finite_steps", Some(non_finite)),
        count_check("pos_c7_disarmed_steps", Some(disarmed_after).filter(|&n| n != usize::MAX)),
        Check {
            name: "pos_c7_mode_changes".into(),
            measured: format!("effective {} selected {}", codes_text(&seq_mode), codes_text(&seq_selected)),
            limit: format!("=effective {} selected {}", codes_text(modes), codes_text(selected)),
            pass: seq_ok,
        },
    ];

    // Reported, not judged.
    let mut notes = Vec::new();
    notes.push(format!("INFO pos longest in-air thrust_low interval {longest_low:.4} s (margin to land_detect_us {:.4} s: {:.4} s)",
        tuning.land_detect_us as f64 * 1e-6, tuning.land_detect_us as f64 * 1e-6 - longest_low));
    notes.push(format!("INFO pos c1 arm {:.4} s, first Position after Altitude {:.4} s", t_arm.map_or(f64::NAN, secs),
        t_pos.map_or(f64::NAN, secs)));
    notes.push(format!("INFO pos c5 origin offset removed (mean nav - truth N, E over all the hold windows): [{:.4}, {:.4}] m", offset[0], offset[1]));
    let c6 = |a: f64, b: f64| largest(window(trace, a, b).map(|s| (s.truth_pos[2] - s.target_d).abs()));
    let by_window: Vec<String> = windows
        .iter()
        .map(|&(a, b)| {
            let idx: Vec<usize> = (0..st.len()).filter(|&i| st[i].t_us >= us(a) && st[i].t_us < us(b)).collect();
            let h = largest(idx.iter().filter_map(|&i| held_err(i)));
            let unlocked = idx.iter().filter(|&&i| locks[i].is_none()).count();
            format!("[{a}, {b}] {h:.4} ({unlocked} of {} steps not locked)", idx.len())
        })
        .collect();
    notes.push(format!("INFO pos c4 hold error by window: {} m", by_window.join(", ")));
    let c5_by: Vec<String> = windows
        .iter()
        .map(|&(a, b)| {
            let m = largest(window(trace, a, b).map(|s| {
                let g = gap(s);
                (g[0] - offset[0]).hypot(g[1] - offset[1])
            }));
            format!("[{a}, {b}] {m:.4}")
        })
        .collect();
    notes.push(format!("INFO pos c5 nav gap by window: {} m", c5_by.join(", ")));
    if let Some(&(a, b)) = windows.first() {
        let first = mean_gap(&mut window(trace, a, b).map(gap));
        notes.push(format!("INFO pos c5 with the offset taken as the mean over the first hold window [{a}, {b}] instead: offset [{:.4}, {:.4}] m, largest gap {:.4} m (not judged)",
            first[0], first[1], largest(judged.iter().map(|&i| { let g = gap(&st[i]); (g[0] - first[0]).hypot(g[1] - first[1]) }))));
    }
    let changes: Vec<String> = (1..st.len())
        .filter(|&i| st[i].mode != st[i - 1].mode)
        .map(|i| format!("{:.4} s {}>{} (previous collective {:.3} m g, ground threshold {:.3} m g, covered {})", secs(st[i].t_us),
            st[i - 1].mode, st[i].mode, st[i - 1].thrust_n / trace.weight_n, tuning.ground_thrust_g, st[i].position_covered))
        .collect();
    notes.push(format!("INFO pos effective mode changes: {}", changes.join(", ")));
    let c6_by: Vec<String> = windows.iter().map(|&(a, b)| format!("[{a}, {b}] {:.4}", c6(a, b))).collect();
    notes.push(format!("INFO pos c6 |truth D - target D| by window: {} m; mark {max_height_error_m} m, REPORTED NOT JUDGED (Addendum P-1)",
        c6_by.join(", ")));
    notes.push(format!("INFO pos c6 over all windows {:.4} m", largest(judged.iter().map(|&i| (st[i].truth_pos[2] - st[i].target_d).abs()))));
    // The wind offset in each window's last 5 s: the mean of truth N, E minus the capture's, over locked steps.
    for &(a, b) in windows {
        let last: Vec<[f64; 2]> = (0..st.len())
            .filter(|&i| st[i].t_us >= us(b - 5.0) && st[i].t_us < us(b))
            .filter_map(|i| locks[i].map(|c| [st[i].truth_pos[0] - c[0], st[i].truth_pos[1] - c[1]]))
            .collect();
        let m = last.len() as f64;
        let (mn, me) = (last.iter().map(|d| d[0]).sum::<f64>() / m, last.iter().map(|d| d[1]).sum::<f64>() / m);
        notes.push(format!("INFO pos wind offset [{a}, {b}] last 5 s: mean truth - capture N {mn:.4} E {me:.4} |.| {:.4} m ({} locked steps)",
            mn.hypot(me), last.len()));
    }
    // The brake after each release: the first lock after it, the distance travelled, the overshoot past the capture along
    // the release velocity, the peak tilt, the height dip.
    for &r in releases_s {
        let Some(i0) = st.iter().position(|s| s.t_us >= us(r)) else { continue };
        let peak_speed = largest_or_zero(st.iter().filter(|s| s.t_us >= us(r - 5.0) && s.t_us < us(r + 2.0)).map(speed_h));
        let v0 = [st[i0].truth_vel[0], st[i0].truth_vel[1]];
        let vn = v0[0].hypot(v0[1]).max(1e-9);
        let u = [v0[0] / vn, v0[1] / vn];
        let p0 = [st[i0].truth_pos[0], st[i0].truth_pos[1]];
        let ilock = (i0..st.len()).find(|&i| locks[i].is_some());
        let stop = (i0..st.len()).find(|&i| speed_h(&st[i]) < f64::from(tuning.pilot_hold_speed_mps));
        let end = us(r + 10.0);
        let tilt_truth = st[i0..].iter().take_while(|s| s.t_us < end).map(|s| tilt_deg(s.truth_q)).fold(0.0, f64::max);
        let tilt_cmd = st[i0..].iter().take_while(|s| s.t_us < end).filter(|s| s.mode == MODE_POSITION)
            .map(|s| tilt_deg(s.attitude_sp)).fold(0.0, f64::max);
        let dip = st[i0..].iter().take_while(|s| s.t_us < end).map(|s| s.truth_pos[2] - s.target_d).fold(f64::NEG_INFINITY, f64::max);
        let rise = st[i0..].iter().take_while(|s| s.t_us < end).map(|s| s.truth_pos[2] - s.target_d).fold(f64::INFINITY, f64::min);
        let line = match ilock {
            Some(il) => {
                let cap = locks[il].unwrap();
                let over = st[il..].iter().take_while(|s| s.t_us < us(secs(st[il].t_us) + 10.0))
                    .map(|s| (s.truth_pos[0] - cap[0]) * u[0] + (s.truth_pos[1] - cap[1]) * u[1]).fold(0.0, f64::max);
                format!("lock {:.3} s after release, capture {:.3} m from the release point, overshoot past the capture {:.3} m (10 s)",
                    secs(st[il].t_us) - r, (cap[0] - p0[0]).hypot(cap[1] - p0[1]), over)
            }
            None => "no lock".to_string(),
        };
        notes.push(format!("INFO pos brake release {r} s: speed reached {peak_speed:.3} m/s, speed at release {:.3} m/s; {line}; coasting to speed < {:.1} m/s {:.3} s, {:.3} m; peak tilt truth {tilt_truth:.2} deg setpoint {tilt_cmd:.2} deg, height dip {dip:.3} m below the target (rise {:.3} m) within 10 s",
            vn, tuning.pilot_hold_speed_mps,
            stop.map_or(f64::NAN, |i| secs(st[i].t_us) - r),
            stop.map_or(f64::NAN, |i| (st[i].truth_pos[0] - p0[0]).hypot(st[i].truth_pos[1] - p0[1])), -rise));
    }
    (checks, notes)
}

/// The largest value, 0 when there is none.
fn largest_or_zero(values: impl Iterator<Item = f64>) -> f64 {
    values.fold(0.0, f64::max)
}

/// Hover: the largest change of truth heading from its value at the first step at or after `from_s`, to the end.
fn heading_change(trace: &Trace, from_s: f64) -> f64 {
    let Some(first) = sample_at(trace, from_s) else { return f64::NAN };
    let y0 = euler_deg(first.truth_q)[2];
    largest(window(trace, from_s, f64::INFINITY).map(|s| wrap_deg(euler_deg(s.truth_q)[2] - y0).abs()))
}

/// Rise time (s), overshoot (%) and the commanded amplitude of one step of `signal` toward `target`, over the hold
/// window `[at, at + hold)`.
/// Amplitude: the target at the window's last step minus the target at the last step before `at`.
/// Rise time: the time between the first crossing of 10 % and the first crossing of 90 % of the amplitude (measured
/// from the target before the step), both searched from the step instant.
/// Overshoot: the largest excursion of `signal` beyond the target (in the step's direction) within the window, as a
/// percentage of the amplitude; 0 if it never passes the target.
fn step_response(trace: &Trace, at_s: f64, hold_s: f64, signal: Signal, target: Signal) -> (f64, f64, f64) {
    let before = trace.steps.iter().rfind(|s| s.t_us < us(at_s));
    let held: Vec<&Sample> = window(trace, at_s, at_s + hold_s).collect();
    let (Some(before), Some(last)) = (before, held.last()) else { return (f64::NAN, f64::NAN, f64::NAN) };
    let (base, goal) = (target(before), target(last));
    let amplitude = goal - base;
    let dir = amplitude.signum();
    let crossing = |fraction: f64| {
        let level = base + fraction * amplitude;
        held.iter().find(|s| (signal(s) - level) * dir >= 0.0).map_or(f64::NAN, |s| secs(s.t_us))
    };
    let rise = crossing(0.9) - crossing(0.1);
    // `f64::max` would turn a NaN into 0 here, so the NaN case is kept apart.
    let beyond = largest(held.iter().map(|s| (signal(s) - goal) * dir));
    let overshoot = if beyond.is_nan() { f64::NAN } else { 100.0 * beyond.max(0.0) / amplitude.abs() };
    (rise, overshoot, amplitude)
}

/// Stick sign: the change of truth roll, pitch and yaw from the pulse's start to its end. The primary axis must
/// move by at least `min_move_deg` in the pulse's sense; each other axis by at most `ratio` of the primary's move.
fn pulse_checks(trace: &Trace, p: &Pulse, min_move_deg: f64, ratio: f64) -> [Check; 2] {
    let name = format!("{}{}", ["roll", "pitch", "yaw"][p.axis], if p.sense > 0.0 { "+" } else { "-" });
    let change = match (sample_at(trace, p.from_s), sample_at(trace, p.to_s)) {
        (Some(a), Some(b)) => {
            let (ea, eb) = (euler_deg(a.truth_q), euler_deg(b.truth_q));
            [0, 1, 2].map(|i| wrap_deg(eb[i] - ea[i]))
        }
        _ => [f64::NAN; 3],
    };
    let primary = change[p.axis];
    let off_axis = largest((0..3).filter(|&i| i != p.axis).map(|i| change[i].abs()));
    [
        at_least(&format!("{name}_move_deg"), primary * p.sense, min_move_deg),
        at_most(&format!("{name}_off_axis_deg"), off_axis, ratio * primary.abs()),
    ]
}

/// Throttle pulse: the mean upward truth acceleration (-accel down) over `[from, to)` minus its mean over the same
/// length just before `from`.
fn accel_rise(trace: &Trace, from_s: f64, to_s: f64) -> f64 {
    let up = |a: f64, b: f64| mean(window(trace, a, b).map(|s| -s.truth_accel[2]));
    up(from_s, to_s) - up(from_s - (to_s - from_s), from_s)
}

/// RC loss: the number of ESC ticks in `[from, to]` at which the plant was given any level other than 0.
fn stop_check(name: &str, trace: &Trace, from_s: f64, to_s: f64) -> Check {
    let n = trace.esc.iter().filter(|(t, l)| *t >= us(from_s) && *t <= us(to_s) && l.iter().any(|&x| x > 0)).count();
    let any = trace.esc.iter().any(|(t, _)| *t >= us(from_s) && *t <= us(to_s));
    Check { name: name.into(), measured: n.to_string(), limit: "=0".into(), pass: any && n == 0 }
}

/// The levels the plant was given at the last ESC tick before `s`.
fn levels_before(trace: &Trace, s: f64) -> Option<[u16; 4]> {
    trace.esc.iter().rfind(|(t, _)| *t < us(s)).map(|(_, l)| *l)
}

fn levels_check(name: &str, levels: Option<[u16; 4]>, ok: impl Fn([u16; 4]) -> bool, limit: &str) -> Check {
    Check {
        name: name.into(),
        measured: levels.map_or("none".into(), |l| format!("{l:?}").replace(' ', "")),
        limit: limit.replace(' ', ""),
        pass: levels.is_some_and(ok),
    }
}

/// The first ESC tick after `after_us` at which all four plant levels are 0.
fn first_stop(trace: &Trace, after_us: u64) -> Option<u64> {
    trace.esc.iter().find(|(t, l)| *t > after_us && *l == [0; 4]).map(|(t, _)| *t)
}

/// The steady part of arm 2's hold that gives the plant's hover command: |truth vD| below this, m/s.
const HOVER_CMD_VD_MAX_MS: f64 = 0.3;

/// The armed spans of a trace: (first armed step, first disarmed step after it, or `None` when the run ends armed).
fn armed_spans(trace: &Trace) -> Vec<(u64, Option<u64>)> {
    let mut spans: Vec<(u64, Option<u64>)> = Vec::new();
    let mut was = false;
    for s in &trace.steps {
        if s.armed && !was {
            spans.push((s.t_us, None));
        } else if !s.armed && was
            && let Some(last) = spans.last_mut()
        {
            last.1 = Some(s.t_us);
        }
        was = s.armed;
    }
    spans
}

/// Adaptive thrust over a two-arm flight: the hover reference the flight code learns in arm 1 is adopted at its disarm
/// and flies arm 2. The adopted reference is judged against the plant's hover command: the mean demanded collective in
/// arm 2's Altitude hold after the entry window, over steps with |truth vD| < 0.3 m/s and no saturation bit (a window
/// apart from arm 1's learning; m g over the k_F scale is reported, not judged). With no adoption expected, the adoption
/// time and reference are not judged. The entry excursion of an arm is the largest move of truth height, either way, from its value at the arm's
/// first Altitude step, over `entry_window_s` (a reference below the weight sinks, above it climbs). The holds are the
/// Altitude steps of each arm after its entry window, judged on truth D - target D less its value at the entry step: the
/// target is in the estimate's frame, which the barometer model's drift has moved from the truth by then (reported raw,
/// not judged). Airborne is armed and off the ground.
pub fn adapt(verdict: &Verdict, trace: &Trace) -> (Vec<Check>, Vec<String>) {
    let Verdict::Adapt { adoptions, entry_compare, adopt_bound_s, max_ref_error_pct, entry_window_s, max_saturated_pct,
        max_height_error_m } = *verdict else { unreachable!() };
    let spans = armed_spans(trace);
    let true_n = trace.weight_n / trace.thrust_scale;
    let first = trace.adoptions.first().copied();
    let t_disarm1 = spans.first().and_then(|s| s.1);
    let adopt_delay = match (first, t_disarm1) {
        (Some((t, _, _)), Some(d)) => (t as f64 - d as f64) * 1e-6,
        _ => f64::NAN,
    };
    let window_us = us(entry_window_s);

    // Per arm: its first Altitude step, the excursion (drop, rise) over the entry window, the hold error after it.
    #[derive(Clone, Copy)]
    struct Arm {
        entry_us: Option<u64>,
        drop_m: f64,
        rise_m: f64,
        hold_error_m: f64,
        hold_raw_m: f64,
        hold_s: f64,
    }
    let none = Arm { entry_us: None, drop_m: f64::NAN, rise_m: f64::NAN, hold_error_m: f64::NAN, hold_raw_m: f64::NAN, hold_s: 0.0 };
    let arm = |span: Option<&(u64, Option<u64>)>| -> Arm {
        let Some(&(a, b)) = span else { return none };
        let inside = move |s: &&Sample| s.t_us >= a && b.is_none_or(|b| s.t_us < b);
        let entry = trace.steps.iter().filter(inside).find(|s| s.mode == MODE_ALTITUDE);
        let Some(e) = entry else { return none };
        let (t0, d0, gap0) = (e.t_us, e.truth_pos[2], e.truth_pos[2] - e.target_d);
        let win = || trace.steps.iter().filter(inside).filter(move |s| s.t_us >= t0 && s.t_us < t0 + window_us);
        let held = || trace.steps.iter().filter(inside).filter(move |s| s.t_us >= t0 + window_us && s.mode == MODE_ALTITUDE);
        Arm {
            entry_us: Some(t0),
            drop_m: largest(win().map(|s| s.truth_pos[2] - d0)),
            rise_m: largest(win().map(|s| d0 - s.truth_pos[2])),
            hold_error_m: largest(held().map(|s| (s.truth_pos[2] - s.target_d - gap0).abs())),
            hold_raw_m: largest(held().map(|s| (s.truth_pos[2] - s.target_d).abs())),
            hold_s: held().count() as f64 * STEP_US * 1e-6,
        }
    };
    let (arm1, arm2) = (arm(spans.first()), arm(spans.get(1)));
    let excursion = |a: &Arm| largest([a.drop_m, a.rise_m].into_iter());
    let (x1, x2) = (excursion(&arm1), excursion(&arm2));
    // The plant's hover command: arm 2's steady, unsaturated Altitude hold after its entry window.
    let hover_cmd = match (arm2.entry_us, spans.get(1)) {
        (Some(t0), Some(&(_, b))) => mean(trace.steps.iter()
            .filter(|s| s.t_us >= t0 + window_us && b.is_none_or(|b| s.t_us < b) && s.mode == MODE_ALTITUDE)
            .filter(|s| s.truth_vel[2].abs() < HOVER_CMD_VD_MAX_MS && s.flags == Some(0))
            .map(|s| s.thrust_n)),
        _ => f64::NAN,
    };
    let error_pct = first.map_or(f64::NAN, |(_, _, new)| 100.0 * (new - hover_cmd).abs() / hover_cmd);

    let airborne: Vec<&Sample> = trace.steps.iter().filter(|s| s.armed && !s.on_ground).collect();
    let share = |bits: u8| {
        100.0 * airborne.iter().filter(|s| s.flags.is_some_and(|f| f & bits != 0)).count() as f64 / airborne.len() as f64
    };
    let saturated_pct = share(0x1f);

    let mut checks = vec![Check {
        name: "adapt_adoptions".into(),
        measured: trace.adoptions.len().to_string(),
        limit: format!("={adoptions}"),
        pass: trace.adoptions.len() == adoptions,
    }];
    if adoptions > 0 {
        checks.push(at_most("adapt_adoption_from_first_disarm_s", adopt_delay.abs(), adopt_bound_s));
        checks.push(at_most("adapt_ref_error_pct", error_pct, max_ref_error_pct));
    }
    if entry_compare {
        checks.push(Check {
            name: "adapt_entry_excursion_arm2_m".into(),
            measured: format!("{x2:.4}"),
            limit: format!("<{x1:.4}"),
            pass: x2 < x1,
        });
    }
    checks.push(at_most("adapt_saturated_pct", saturated_pct, max_saturated_pct));
    checks.push(at_most("adapt_hold_height_error_m", largest([arm1.hold_error_m, arm2.hold_error_m].into_iter()),
        max_height_error_m));

    let at = |t: Option<u64>| t.map_or(f64::NAN, secs);
    let mut notes = vec![format!(
        "INFO adapt hover command (arm 2 hold) {hover_cmd:.4} N; true weight in command N {true_n:.4} (plant m g {:.4} N / thrust scale {:.4}, not judged); arms: {}",
        trace.weight_n,
        trace.thrust_scale,
        spans.iter().map(|(a, b)| format!("{:.3}..{:.3} s", secs(*a), at(*b))).collect::<Vec<_>>().join(", ")
    )];
    for &(t, old, new) in &trace.adoptions {
        notes.push(format!(
            "INFO adapt adoption at {:.4} s: {old:.4} -> {new:.4} N ({:+.2} % of the hover command, {:+.2} % of m g / k_F scale, {:+.2} % step)",
            secs(t), 100.0 * (new / hover_cmd - 1.0), 100.0 * (new / true_n - 1.0), 100.0 * (new / old - 1.0)));
    }
    for (k, a) in [&arm1, &arm2].into_iter().enumerate() {
        notes.push(format!(
            "INFO adapt arm {}: Altitude from {:.4} s; over {entry_window_s} s drop {:.4} m, rise {:.4} m; hold {:.1} s after the window, |truth D - target D - its entry value| up to {:.4} m, raw |truth D - target D| up to {:.4} m (not judged)",
            k + 1, at(a.entry_us), a.drop_m, a.rise_m, a.hold_s, a.hold_error_m, a.hold_raw_m));
        // The demanded collective over the true weight in the hold (what the learner averages, gated).
        if let Some(t0) = a.entry_us {
            let span = spans[k];
            let ratio = mean(trace.steps.iter()
                .filter(|s| s.t_us >= t0 + window_us && span.1.is_none_or(|b| s.t_us < b) && s.mode == MODE_ALTITUDE)
                .map(|s| s.thrust_n / true_n));
            notes.push(format!("INFO adapt arm {} mean demanded thrust over true weight in the hold {ratio:.4} (not judged)", k + 1));
        }
    }
    notes.push(format!(
        "INFO adapt airborne {:.1} s; saturated share by bit: roll {:.3} %, pitch {:.3} %, yaw {:.3} %, thrust low {:.3} %, thrust high {:.3} %",
        airborne.len() as f64 * STEP_US * 1e-6, share(1), share(2), share(4), share(8), share(16)));
    (checks, notes)
}

/// Heavy-rig gate phases (`[rc] phase` names): the settled hover, the roll and pitch doublets (+step, -step, centre) and
/// the full-stick climb.
pub const HEAVY_HOVER_PHASE: &str = "hover";
pub const HEAVY_DOUBLETS: [(&str, usize, [&str; 3]); 2] =
    [("roll", 0, ["roll_a", "roll_b", "roll_c"]), ("pitch", 1, ["pitch_a", "pitch_b", "pitch_c"])];
pub const HEAVY_CLIMB_PHASE: &str = "full";
/// (a) Phase margin the rate loop's lag leaves the attitude loop, `90 - ATC_ANG_RP_P x lag`: 45 deg, the usual floor.
pub const MIN_PHASE_MARGIN_DEG: f64 = 45.0;
/// (a) Attitude overshoot in each doublet segment, % of its move: decision-first-pair 8b's roll and pitch step limit.
pub const MAX_DOUBLET_OVERSHOOT_PCT: f64 = 10.0;
/// (a) Settled value for the overshoot, s: the mean of each segment's last 0.25 s (its truth is flat by then).
pub const OVERSHOOT_FINAL_S: f64 = 0.25;
/// (a) Settle band, fraction of the move: the 10 % band of 8b's 10-90 % rise.
pub const SETTLE_BAND: f64 = 0.10;
/// (a) Settle allowance: twice the ideal attitude loop's 10 % settle `ln 10 / ATC_ANG_RP_P`, for the rate loop and rotor lag.
pub const SETTLE_ALLOWANCE: f64 = 2.0;
/// (a) Largest rate lag the correlation searches, s: past it the margin is negative at any ATC_ANG_RP_P above 3 1/s.
pub const MAX_LAG_SEARCH_S: f64 = 0.5;
/// (b) Largest motor command in the climb, fraction of LEVEL_MIN..LEVEL_MAX: a tenth of the span left for roll/pitch.
pub const MAX_MOTOR_FRACTION: f64 = 0.90;
/// (b) Share of climb steps with the allocator's roll or pitch bit (attitude authority cut): 1 %, adapt's saturation limit.
pub const MAX_RP_SATURATED_FRACTION: f64 = 0.01;
/// (b) Climb thrust-to-weight over `1 / cos ANGLE_MAX` (height held at the largest tilt the firmware commands): 10 % reserve.
pub const CLIMB_TW_RESERVE: f64 = 1.10;
/// (c) Steady hover rate-loop integrator against ATC_RAT_IMAX, roll and pitch: half, the rest kept for gusts and manoeuvres.
pub const MAX_INTEGRATOR_FRACTION: f64 = 0.5;

/// The lag, in samples, at which `measured` best follows `target` (largest normalised cross-correlation over lags
/// `0..=max_lag`); `None` when no lag correlates positively.
pub fn tracking_lag(target: &[f64], measured: &[f64], max_lag: usize) -> Option<usize> {
    let n = target.len().min(measured.len());
    let mut best: Option<(usize, f64)> = None;
    for k in 0..=max_lag.min(n.saturating_sub(2)) {
        let (mut tm, mut tt, mut mm) = (0.0, 0.0, 0.0);
        for i in 0..n - k {
            let (t, m) = (target[i], measured[i + k]);
            tm += t * m;
            tt += t * t;
            mm += m * m;
        }
        let r = tm / (tt * mm).sqrt();
        if r > 0.0 && best.is_none_or(|(_, b)| r > b) {
            best = Some((k, r));
        }
    }
    best.map(|(k, _)| k)
}

/// The attitude loop's phase margin with the rate loop taken as a pure delay: `90 - crossover x lag`, degrees.
pub fn phase_margin_proxy_deg(lag_s: f64, crossover_rad_s: f64) -> f64 {
    90.0 - (crossover_rad_s * lag_s).to_degrees()
}

/// Thrust over weight from the specific force along body up: `-(R^T (a - g))_z / g`.
pub fn thrust_to_weight(q: [f64; 4], accel_ned: [f64; 3], g: f64) -> f64 {
    let [w, x, y, z] = q;
    // Third column of the body-to-world rotation: body z in world.
    let bz = [2.0 * (x * z + w * y), 2.0 * (y * z - w * x), 1.0 - 2.0 * (x * x + y * y)];
    let f = [accel_ned[0], accel_ned[1], accel_ned[2] - g];
    -(bz[0] * f[0] + bz[1] * f[1] + bz[2] * f[2]) / g
}

/// A motor level as a fraction of LEVEL_MIN..LEVEL_MAX; Stop (0) is 0.
pub fn motor_fraction(level: u16) -> f64 {
    if level == 0 {
        return 0.0;
    }
    (f64::from(level) - f64::from(marv_card::LEVEL_MIN)) / (f64::from(marv_card::LEVEL_MAX) - f64::from(marv_card::LEVEL_MIN))
}

/// The heavy-rig gate. (a) per doublet axis: the setpoint size, the rate lag (truth body rate against the rate loop's
/// target) as a phase-margin proxy, the attitude (estimate) overshoot and settle after the return; (b) in the climb:
/// the largest motor command, the roll/pitch-saturated share and the thrust-to-weight; (c) at the end of the hover
/// (after the battery profile's last row): the mean roll and pitch rate-loop integrator against its limit.
pub fn heavy_rig(verdict: &Verdict, trace: &Trace) -> (Vec<Check>, Vec<String>) {
    let Verdict::HeavyRig { settle_window_s, step_angle_deg, climb_skip_s, climb_window_s } = *verdict
    else { unreachable!() };
    let mut checks = Vec::new();
    let mut notes = Vec::new();
    let span = |name: &str| phase(trace, name).map(|(_, a, b)| (a, b));
    let max_lag = (MAX_LAG_SEARCH_S * 1e6 / STEP_US) as usize;
    let settle_max_s = SETTLE_ALLOWANCE * 10f64.ln() / trace.angle_p_per_s;

    // (a) The doublets.
    for (axis, k, [pa, pb, pc]) in HEAVY_DOUBLETS {
        let (Some((a0, a1)), Some((b0, b1)), Some((c0, c1))) = (span(pa), span(pb), span(pc)) else {
            for m in ["size_error_deg", "phase_margin_deg", "step_overshoot_pct", "step_settle_s", "reversal_overshoot_pct",
                "reversal_settle_s", "return_overshoot_pct", "return_settle_s"] {
                checks.push(at_most(&format!("{axis}_{m}"), f64::NAN, 0.0));
            }
            continue;
        };
        let angle = |s: &Sample| euler_deg(s.nav_q)[k];
        let sp = |s: &Sample| euler_deg(s.sp_q)[k];
        let size = largest(between(trace, a0, a1).map(|s| sp(s).abs()));
        let size_b = largest(between(trace, b0, b1).map(|s| sp(s).abs()));
        checks.push(at_most(&format!("{axis}_size_error_deg"), (size - step_angle_deg).abs().max((size_b - step_angle_deg).abs()),
            SETPOINT_TOLERANCE));
        let win: Vec<&Sample> = between(trace, a0, c0 + 1_000_000).collect();
        let target: Vec<f64> = win.iter().map(|s| s.rate_sp[k]).collect();
        let measured: Vec<f64> = win.iter().map(|s| s.truth_rates[k]).collect();
        let lag_s = tracking_lag(&target, &measured, max_lag).map_or(f64::NAN, |n| n as f64 * STEP_US * 1e-6);
        checks.push(at_least(&format!("{axis}_phase_margin_deg"), phase_margin_proxy_deg(lag_s, trace.angle_p_per_s),
            MIN_PHASE_MARGIN_DEG));
        // Each segment (the step to +step in a, the reversal to -step in b, the return to the centre in c) is judged from
        // the first step whose setpoint is the segment's own (the pilot's sticks follow the phases after its delay):
        // overshoot on the worse of truth and estimate, % of the move; settle on the estimate against the setpoint, band a
        // tenth of the move.
        let mut worst_truth = 0.0f64;
        for (seg, p0, p1) in [("step", a0, a1), ("reversal", b0, b1), ("return", c0, c1)] {
            let sp_end = between(trace, p0, p1).last().map_or(f64::NAN, |s| sp(s));
            let sp_start = trace.steps.iter().take_while(|s| s.t_us < p0).last().map_or(f64::NAN, |s| sp(s));
            let move_deg = sp_end - sp_start;
            let dir = if move_deg.abs() > SETPOINT_TOLERANCE { move_deg.signum() } else { f64::NAN };
            let t_on = between(trace, p0, p1).find(|s| (sp(s) - sp_end).abs() <= SETPOINT_TOLERANCE).map_or(p1, |s| s.t_us);
            // Overshoot: the peak past the signal's own settled value (its mean over the segment's last
            // OVERSHOOT_FINAL_S), so the estimate's steady tilt bias under a held tilt is not counted as overshoot.
            let final_of = |a: fn(&Sample, usize) -> f64| mean(between(trace, p1.saturating_sub(us(OVERSHOOT_FINAL_S)), p1).map(|s| a(s, k)));
            let past = |a: fn(&Sample, usize) -> f64| {
                let f = final_of(a);
                largest(between(trace, t_on, p1).map(|s| ((a(s, k) - f) * dir).max(0.0))) / move_deg.abs() * 100.0
            };
            let (nav_q, truth_q): (fn(&Sample, usize) -> f64, fn(&Sample, usize) -> f64) =
                (|s, k| euler_deg(s.nav_q)[k], |s, k| euler_deg(s.truth_q)[k]);
            let (nav_os, truth_os) = (past(nav_q), past(truth_q));
            let truth_offset = final_of(truth_q) - sp_end;
            worst_truth = worst_truth.max(truth_os);
            checks.push(at_most(&format!("{axis}_{seg}_overshoot_pct"), largest([nav_os, truth_os].into_iter()),
                MAX_DOUBLET_OVERSHOOT_PCT));
            let band = SETTLE_BAND * move_deg.abs();
            let held: Vec<&Sample> = between(trace, t_on, p1).collect();
            let settle = match held.iter().rposition(|s| (angle(s) - sp(s)).abs() > band) {
                None if !held.is_empty() => 0.0,
                Some(i) if i + 1 < held.len() => secs(held[i + 1].t_us - t_on),
                _ => f64::NAN,
            };
            checks.push(at_most(&format!("{axis}_{seg}_settle_s"), settle, settle_max_s));
            notes.push(format!(
                "INFO heavy {axis} {seg}: move {move_deg:.2} deg, overshoot estimate {nav_os:.2} % truth {truth_os:.2} %; truth settled {truth_offset:.2} deg off the setpoint (estimator, not judged)"));
        }
        let peak_rate = largest(win.iter().map(|s| s.truth_rates[k].abs())).to_degrees();
        let peak_target = largest(win.iter().map(|s| s.rate_sp[k].abs())).to_degrees();
        notes.push(format!(
            "INFO heavy {axis}: rate lag {:.4} s (crossover {:.2} 1/s), peak rate {peak_rate:.1} deg/s against target {peak_target:.1} deg/s; worst truth overshoot {worst_truth:.2} %",
            lag_s, trace.angle_p_per_s));
    }

    // (b) The climb.
    match span(HEAVY_CLIMB_PHASE) {
        Some((c0, c1)) => {
            let fraction = largest(trace.esc.iter().filter(|(t, _)| *t >= c0 && *t < c1)
                .flat_map(|(_, l)| l.iter().map(|&x| motor_fraction(x))));
            checks.push(at_most("climb_max_motor_fraction", fraction, MAX_MOTOR_FRACTION));
            let steps: Vec<&Sample> = between(trace, c0, c1).collect();
            let share = |bits: u8| steps.iter().filter(|s| s.flags.is_none_or(|f| f & bits != 0)).count() as f64 / steps.len() as f64;
            checks.push(at_most("climb_rp_saturated_fraction", share(1 | 2), MAX_RP_SATURATED_FRACTION));
            let (w0, w1) = (c0 + us(climb_skip_s), (c0 + us(climb_skip_s + climb_window_s)).min(c1));
            let tw = mean(between(trace, w0, w1).map(|s| thrust_to_weight(s.truth_q, s.truth_accel, fw_core::calib::GRAVITY_MPS2 as f64)));
            checks.push(at_least("climb_thrust_to_weight", tw, CLIMB_TW_RESERVE / trace.angle_max_rad.cos()));
            notes.push(format!(
                "INFO heavy climb: {:.2} s; saturated share by bit: yaw {:.3}, thrust high {:.3}, any {:.3}; mean demand {:.2} N",
                secs(c1.min(trace.steps.last().map_or(c0, |s| s.t_us)) - c0), share(4), share(16), share(31),
                mean(steps.iter().map(|s| s.thrust_n))));
        }
        None => {
            for m in ["climb_max_motor_fraction", "climb_rp_saturated_fraction", "climb_thrust_to_weight"] {
                checks.push(at_most(m, f64::NAN, 0.0));
            }
        }
    }

    // The manoeuvres are flown, not landed: no touchdown after the first lift-off.
    let landed = trace.liftoffs.first().map(|&t0| trace.touchdowns.iter().filter(|d| d.t_us > t0).count());
    checks.push(count_check("touchdowns_after_liftoff", landed));

    // (c) The hover after the sag.
    let (h0, h1) = span(HEAVY_HOVER_PHASE).unwrap_or((u64::MAX, u64::MAX));
    let w0 = h1.saturating_sub(us(settle_window_s));
    let window_ok = h1 != u64::MAX && w0 >= h0;
    checks.push(at_least("hover_window_after_sag_s", if window_ok { secs(w0) - secs(trace.battery_end_us) } else { f64::NAN }, 0.0));
    for (k, axis) in ["roll", "pitch"].into_iter().enumerate() {
        let i = mean(between(trace, w0, h1).map(|s| s.rate_i_nm[k]));
        checks.push(at_most(&format!("hover_{axis}_integrator_fraction"), i.abs() / trace.rate_imax_nm[k], MAX_INTEGRATOR_FRACTION));
        notes.push(format!("INFO heavy hover {axis} integrator {i:.4} N.m (limit {:.4} N.m)", trace.rate_imax_nm[k]));
    }
    let level = mean(trace.esc.iter().filter(|(t, _)| *t >= w0 && *t < h1).flat_map(|(_, l)| l.iter().map(|&x| motor_fraction(x))));
    notes.push(format!(
        "INFO heavy hover demand: first {settle_window_s} s {:.3} N, last {settle_window_s} s {:.3} N; last window mean motor fraction {level:.4}",
        mean(between(trace, h0, h0.saturating_add(us(settle_window_s))).map(|s| s.thrust_n)),
        mean(between(trace, w0, h1).map(|s| s.thrust_n))));
    (checks, notes)
}
