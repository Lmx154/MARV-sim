
use crate::backend::Start;
use crate::math::{Quat, quat_mul_quat};
use crate::payload::Payload;
use fw_core::rc::Switch3;
use marv_card::{Card, Env, Range};
use std::path::{Path, PathBuf};
use toml::{Table, Value};

#[derive(Debug, Clone, PartialEq)]
pub struct Mission {
    pub at_us: u64,
    pub radius_m: f64,
    pub return_h_m: f64,
    pub waypoints_m: Vec<[f64; 3]>,
    pub alt_min_m: f32,
    pub alt_max_m: f32,
    pub upload_alt_min_m: f32,
    pub upload_alt_max_m: f32,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Rotors {
    Hover,
    Stopped,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Scenario {
    pub name: String,
    pub duration_s: f64,
    pub gnss_rate_hz: u32,
    pub mag_expected: bool,
    pub gnss_velocity: bool,
    pub baro_motion: bool,
    pub position_ned_m: [f64; 3],
    pub velocity_ned_mps: [f64; 3],
    pub attitude_quat: Quat,
    pub rates_rads: [f64; 3],
    pub rotors: Rotors,
    pub start: Start,
    pub settle_s: f64,
    pub rc_script: Vec<RcRow>,
    pub phases: Vec<Phase>,
    pub pilot: Option<PilotParams>,
    pub rc_lost: Vec<(u64, u64)>,
    pub receiver: bool,
    pub baro_lost: Vec<(u64, u64)>,
    pub gnss_lost: Vec<(u64, u64)>,
    pub gnss_hold: Vec<(u64, u64)>,
    pub mag_fault: Option<MagFault>,
    pub yaw_inject: Option<YawInject>,
    pub yaw_hold: Option<YawInject>,
    pub gnss_jump: Option<GnssJump>,
    pub motor_thrust: Option<MotorThrust>,
    pub push: Option<Push>,
    pub thrust_gain: Option<ThrustGain>,
    pub mission: Vec<Mission>,
    pub commands: Vec<(u64, String, bool, bool)>,
    pub resume: Option<(u8, u64)>,
    pub battery: Battery,
    pub station_hb: Option<(u64, u64)>,
    pub gnss_latency_s: Option<f64>,
    pub wind_steps: Vec<WindStep>,
    pub disturbances: Vec<Disturbance>,
    pub payload: Payload,
    pub hover_ref_n: Option<f64>,
    pub excite: Option<fw_flight::excite::Settings>,
    pub verdict: Verdict,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GnssJump {
    pub at_us: u64,
    pub north_east_m: [f64; 2],
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MotorThrust {
    pub at_us: u64,
    pub line: usize,
    pub scale_frac: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Push {
    pub from_us: u64,
    pub to_us: u64,
    pub north_east_n: [f64; 2],
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ThrustGain {
    pub from_us: u64,
    pub to_us: u64,
    pub from_ratio: f64,
    pub to_ratio: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PackVolts {
    pub t_us: u64,
    pub volts_v: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Battery {
    pub volts: Vec<PackVolts>,
    pub config_any: [f64; 5],
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WindStep {
    pub t_us: u64,
    pub delta_ned_mps: [f64; 3],
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Window {
    pub from_s: f64,
    pub to_s: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MagFault {
    pub from_us: i64,
    pub kind: MagFaultKind,
    pub deg_rad: f64,
    pub below_m: Option<f64>,
    pub axis: usize,
    pub rate_rad_s: Option<f64>,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct YawInject {
    pub at_us: u64,
    pub yaw_rad: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MagFaultKind {
    Rotate,
    Stuck,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RcRow {
    pub t_us: u64,
    pub roll_norm: f32,
    pub pitch_norm: f32,
    pub yaw_norm: f32,
    pub throttle_norm: f32,
    pub arm: bool,
    pub mode: Switch3,
    pub mission: bool,
    pub excite: bool,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PilotParams {
    pub delay_s: f64,
    pub stick_rate_per_s: f64,
    pub ramp_stick_per_s: f64,
    pub airborne_m: f64,
    pub k_h_per_s: f64,
    pub k_v: f64,
    pub k_i_per_s: f64,
    pub accel_max_g: f64,
    pub v_up_mps: f64,
    pub v_dn_mps: f64,
    pub xy_k: f64,
    pub xy_stick_max_norm: f64,
    pub xy_ki_per_s: f64,
    pub stick_thrust_max_g: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum PhaseEnd {
    After { us: u64 },
    Airborne { timeout_us: u64 },
    Below { below_m: f64, timeout_us: u64 },
    Landed { timeout_us: u64 },
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Throttle {
    Zero,
    Ramp,
    Height { height_m: f64 },
    Descend { descend_mps: f64 },
    Fixed { throttle_norm: f64 },
}

#[derive(Debug, Clone, PartialEq)]
pub struct Phase {
    pub name: String,
    pub end: PhaseEnd,
    pub arm: Option<bool>,
    pub throttle: Throttle,
    pub roll_norm: f32,
    pub pitch_norm: f32,
    pub yaw_norm: f32,
    pub xy_hold: bool,
    pub mode: Option<Switch3>,
    pub mission: Option<bool>,
    pub lost: bool,
    pub baro_lost: bool,
    pub gnss_lost: bool,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Disturbance {
    pub from_us: u64,
    pub to_us: u64,
    pub torque_nm: [f64; 3],
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Pulse {
    pub from_s: f64,
    pub to_s: f64,
    pub axis: usize,
    pub sense_norm: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub enum Verdict {
    Hover {
        from_s: f64,
        disturbance_s: f64,
        settle_from_s: f64,
        max_tilt_deg: f64,
        max_nav_gap_deg: f64,
        max_heading_change_deg: f64,
        max_peak_tilt_deg: f64,
    },
    Steps {
        roll_at_s: f64,
        pitch_at_s: f64,
        yaw_at_s: f64,
        hold_s: f64,
        step_angle_deg: f64,
        step_yaw_rate_deg_per_s: f64,
        max_rise_s: f64,
        max_overshoot_rp_pct: f64,
        max_overshoot_yaw_pct: f64,
    },
    StickSign {
        pulses: Vec<Pulse>,
        min_move_deg: f64,
        max_off_axis_ratio: f64,
        throttle_from_s: f64,
        throttle_to_s: f64,
        min_accel_rise_mps2: f64,
    },
    RcLoss {
        on_high_s: f64,
        low_s: f64,
        arm_s: f64,
        throttle_s: f64,
        lost_at_s: f64,
        rc_fs_timeout_s: f64,
        stop_bound_s: f64,
        resume_s: f64,
        rearm_s: f64,
        off_s: f64,
        off_bound_s: f64,
    },
    AltHold {
        windows: Vec<Window>,
        max_height_error_m: f64,
        max_nav_gap_m: f64,
        climb_from_s: f64,
        climb_to_s: f64,
        descent_from_s: f64,
        descent_to_s: f64,
        enter_s: f64,
        enter_bound_s: f64,
        baro_lost_from_s: f64,
        baro_lost_to_s: f64,
    },
    PosHold {
        windows: Vec<Window>,
        max_arm_to_position_s: f64,
        max_hold_error_m: f64,
        max_nav_gap_m: f64,
        max_height_error_m: f64,
        releases_s: Vec<f64>,
        modes: Vec<u8>,
        selected: Vec<u8>,
    },
    TakeoffLand {
        airborne_m: f64,
        arm_bound_s: f64,
        r_stance_m: f64,
        stance_floor_weight_ratio: f64,
        max_stance_ratio: f64,
        max_light_after_td_s: f64,
        max_peak_height_m: f64,
        max_peak_climb_mps: f64,
        liftoff_window_s: f64,
        max_liftoff_tilt_deg: f64,
        height_band_m: f64,
        max_tilt_deg: f64,
        max_speed_h_mps: f64,
        max_nav_gap_deg: f64,
        max_td_vz_mps: f64,
        max_td_vh_mps: f64,
        max_td_tilt_deg: f64,
        max_td_rate_deg_per_s: f64,
        idle_after_s: f64,
        stop_bound_s: f64,
        hover_trim_tolerance_frac: f64,
    },
    Adapt {
        adoptions: usize,
        entry_compare: bool,
        adopt_bound_s: f64,
        max_ref_error_pct: f64,
        entry_window_s: f64,
        max_saturated_pct: f64,
        max_height_error_m: f64,
    },
    HeavyRig {
        settle_window_s: f64,
        step_angle_deg: f64,
        climb_skip_s: f64,
        climb_window_s: f64,
    },
    Excite {
        axes: Vec<u8>,
        max_peak_tilt_deg: f64,
        motor_floor_level: u16,
        motor_max_level: u16,
    },
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Point {
    pub kf_scale_ratio: f64,
    pub inertia_scale_ratio: f64,
    pub lag_s: Option<f64>,
}

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Map {
    pub speed_at_level_min_rads: Option<f64>,
}

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Air {
    pub drag_rotor_linear_meas: Option<f64>,
    pub wind_ned_mps: Option<[f64; 3]>,
}

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Ground {
    pub imu1_gyro_bias_rads: Option<[f64; 3]>,
    pub imu1_accel_bias_mps2: Option<[f64; 3]>,
    pub roll_pitch_deg: Option<[f64; 2]>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Spread {
    pub scenarios: Vec<PathBuf>,
    pub points: Vec<Point>,
    pub maps: Vec<Map>,
    pub air: Vec<Air>,
    pub ground: Vec<Ground>,
    pub seeds: Option<Vec<u64>>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Cell {
    pub name: String,
    pub scenario: usize,
    pub point: usize,
    pub map: usize,
    pub air: usize,
    pub ground: usize,
    pub seed: u64,
}

const NAME_MAX: usize = 50;

fn table<'a>(root: &'a Table, name: &str, allowed: &[&str]) -> Result<&'a Table, String> {
    let t = root
        .get(name)
        .and_then(Value::as_table)
        .ok_or_else(|| format!("[{name}]: missing table"))?;
    known_keys(t, name, allowed)?;
    Ok(t)
}

pub(crate) fn known_keys(t: &Table, name: &str, allowed: &[&str]) -> Result<(), String> {
    for key in t.keys() {
        if !allowed.contains(&key.as_str()) {
            return Err(format!("{name}.{key}: unknown key"));
        }
    }
    Ok(())
}

pub(crate) fn rows<'a>(t: &'a Table, name: &str, key: &str, allowed: &[&str]) -> Result<Vec<&'a Table>, String> {
    let Some(v) = t.get(key) else { return Ok(Vec::new()) };
    let label = if name.is_empty() { key.to_string() } else { format!("{name}.{key}") };
    let bad = || format!("{label}: must be a list of tables");
    let mut out = Vec::new();
    for (i, row) in v.as_array().ok_or_else(bad)?.iter().enumerate() {
        let row = row.as_table().ok_or_else(bad)?;
        known_keys(row, &format!("{label}[{i}]"), allowed)?;
        out.push(row);
    }
    Ok(out)
}

fn micros(t: &Table, table: &str, key: &str) -> Result<u64, String> {
    let s = scalar_any(t, table, key)?;
    if s < 0.0 {
        return Err(format!("{table}.{key}: must be >= 0"));
    }
    Ok((s * 1e6).round() as u64)
}

fn ranged(t: &Table, table: &str, key: &str, lo: f64, hi: f64) -> Result<f32, String> {
    let x = scalar_any(t, table, key)?;
    if !(lo..=hi).contains(&x) {
        return Err(format!("{table}.{key}: must be in {lo}..{hi}"));
    }
    Ok(x as f32)
}

fn rc_script(rc: &Table) -> Result<Vec<RcRow>, String> {
    let keys = ["t_s", "roll", "pitch", "yaw", "throttle", "arm", "mode", "mission", "excite"];
    let mut script: Vec<RcRow> = Vec::new();
    for (i, row) in rows(rc, "rc", "script", &keys)?.into_iter().enumerate() {
        let name = format!("rc.script[{i}]");
        let t_us = micros(row, &name, "t_s")?;
        if script.last().is_some_and(|prev| prev.t_us >= t_us) || (script.is_empty() && t_us != 0) {
            return Err(format!("{name}.t_s: the first row must be at 0 and the times must increase"));
        }
        script.push(RcRow {
            t_us,
            roll_norm: ranged(row, &name, "roll", -1.0, 1.0)?,
            pitch_norm: ranged(row, &name, "pitch", -1.0, 1.0)?,
            yaw_norm: ranged(row, &name, "yaw", -1.0, 1.0)?,
            throttle_norm: ranged(row, &name, "throttle", 0.0, 1.0)?,
            arm: get(row, &name, "arm")?.as_bool().ok_or(format!("{name}.arm: must be true or false"))?,
            mode: match row.get("mode") {
                None => Switch3::Low,
                Some(Value::String(m)) if m == "low" => Switch3::Low,
                Some(Value::String(m)) if m == "middle" => Switch3::Middle,
                Some(Value::String(m)) if m == "high" => Switch3::High,
                Some(_) => return Err(format!("{name}.mode: must be \"low\", \"middle\" or \"high\"")),
            },
            mission: flag_of(row, &name, "mission")?,
            excite: flag_of(row, &name, "excite")?,
        });
    }
    if script.is_empty() {
        return Err("rc.script: missing or empty".to_string());
    }
    Ok(script)
}

fn pilot(p: &Table) -> Result<PilotParams, String> {
    let f = |key: &str| {
        let x = scalar_any(p, "pilot", key)?;
        if x < 0.0 {
            return Err(format!("pilot.{key}: must be >= 0"));
        }
        Ok(x)
    };
    Ok(PilotParams {
        delay_s: f("delay_s")?,
        stick_rate_per_s: f("stick_rate_per_s")?,
        ramp_stick_per_s: f("ramp_stick_per_s")?,
        airborne_m: f("airborne_m")?,
        k_h_per_s: f("k_h")?,
        k_v: f("k_v")?,
        k_i_per_s: f("k_i")?,
        accel_max_g: f("accel_max_g")?,
        v_up_mps: f("v_up_ms")?,
        v_dn_mps: f("v_dn_ms")?,
        xy_k: f("xy_k")?,
        xy_stick_max_norm: f("xy_stick_max")?,
        xy_ki_per_s: f("xy_ki")?,
        stick_thrust_max_g: f("stick_thrust_max_g")?,
    })
}

const PILOT_KEYS: [&str; 14] = ["delay_s", "stick_rate_per_s", "ramp_stick_per_s", "airborne_m", "k_h", "k_v", "k_i",
    "accel_max_g", "v_up_ms", "v_dn_ms", "xy_k", "xy_stick_max", "xy_ki", "stick_thrust_max_g"];

fn flag_of(row: &Table, at: &str, k: &str) -> Result<bool, String> {
    match row.get(k) {
        None => Ok(false),
        Some(v) => v.as_bool().ok_or(format!("{at}.{k}: must be true or false")),
    }
}

fn rc_phases(rc: &Table) -> Result<Vec<Phase>, String> {
    let keys = ["name", "after_s", "event", "below_m", "timeout_s", "arm", "throttle", "height_m", "descend_ms", "xy",
        "roll", "pitch", "yaw", "mode", "mission", "lost", "baro_lost", "gnss_lost"];
    let mut phases: Vec<Phase> = Vec::new();
    for (i, row) in rows(rc, "rc", "phase", &keys)?.into_iter().enumerate() {
        let at = format!("rc.phase[{i}]");
        let name = match get(row, &at, "name")? {
            Value::String(n) if !n.is_empty() => n.clone(),
            _ => return Err(format!("{at}.name: must be a non-empty string")),
        };
        if phases.iter().any(|p| p.name == name) {
            return Err(format!("{at}.name: \"{name}\" is used twice"));
        }
        let has = |k: &str| row.contains_key(k);
        let event = if has("event") {
            Some(get(row, &at, "event")?.as_str().ok_or(format!("{at}.event: must be a string"))?)
        } else {
            None
        };
        if has("below_m") && event != Some("below") {
            return Err(format!("{at}.below_m: only with event = \"below\""));
        }
        let end = match (has("after_s"), event) {
            (true, None) if !has("timeout_s") => PhaseEnd::After { us: micros(row, &at, "after_s")? },
            (false, Some(e)) => {
                let timeout_us = micros(row, &at, "timeout_s")?;
                match e {
                    "airborne" => PhaseEnd::Airborne { timeout_us },
                    "below" => PhaseEnd::Below { below_m: scalar_any(row, &at, "below_m")?, timeout_us },
                    "landed" => PhaseEnd::Landed { timeout_us },
                    _ => return Err(format!("{at}.event: must be \"airborne\", \"below\" or \"landed\"")),
                }
            }
            _ => return Err(format!("{at}: needs either after_s, or event with timeout_s")),
        };
        let throttle = match (has("throttle"), has("height_m"), has("descend_ms")) {
            (true, false, false) => match get(row, &at, "throttle")?.as_str() {
                Some("zero") => Throttle::Zero,
                Some("ramp") => Throttle::Ramp,
                _ => match get(row, &at, "throttle")?.as_float() {
                    Some(u) if (0.0..=1.0).contains(&u) => Throttle::Fixed { throttle_norm: u },
                    _ => return Err(format!("{at}.throttle: must be \"zero\", \"ramp\" or a number in [0, 1]")),
                },
            },
            (false, true, false) => Throttle::Height { height_m: scalar_any(row, &at, "height_m")? },
            (false, false, true) => Throttle::Descend { descend_mps: scalar_any(row, &at, "descend_ms")? },
            _ => return Err(format!("{at}: needs exactly one of throttle, height_m, descend_ms")),
        };
        let xy_hold = match row.get("xy") {
            None => false,
            Some(Value::String(x)) if x == "hold" => true,
            Some(_) => return Err(format!("{at}.xy: must be \"hold\"")),
        };
        if xy_hold && (has("roll") || has("pitch")) {
            return Err(format!("{at}.xy: the drift correction is off in a phase that scripts roll or pitch"));
        }
        let stick = |k: &str| if has(k) { ranged(row, &at, k, -1.0, 1.0) } else { Ok(0.0) };
        let arm = match row.get("arm") {
            None => None,
            Some(v) => Some(v.as_bool().ok_or(format!("{at}.arm: must be true or false"))?),
        };
        let mode = match row.get("mode") {
            None => None,
            Some(Value::String(m)) if m == "low" => Some(Switch3::Low),
            Some(Value::String(m)) if m == "middle" => Some(Switch3::Middle),
            Some(Value::String(m)) if m == "high" => Some(Switch3::High),
            Some(_) => return Err(format!("{at}.mode: must be \"low\", \"middle\" or \"high\"")),
        };
        let mission = match row.get("mission") {
            None => None,
            Some(v) => Some(v.as_bool().ok_or(format!("{at}.mission: must be true or false"))?),
        };
        phases.push(Phase { name, end, arm, throttle, roll_norm: stick("roll")?, pitch_norm: stick("pitch")?, yaw_norm: stick("yaw")?,
            xy_hold, mode, mission, lost: flag_of(row, &at, "lost")?, baro_lost: flag_of(row, &at, "baro_lost")?,
            gnss_lost: flag_of(row, &at, "gnss_lost")? });
    }
    if phases.is_empty() {
        return Err("rc.phase: empty".to_string());
    }
    Ok(phases)
}

fn verdict(root: &Table) -> Result<Verdict, String> {
    let v = root
        .get("verdict")
        .and_then(Value::as_table)
        .ok_or("[verdict]: missing table (a scenario without a verdict is a load error)")?;
    let check = get(v, "verdict", "check")?.as_str().unwrap_or("");
    let keys: &[&str] = match check {
        "hover" => &["from_s", "disturbance_s", "settle_from_s", "max_tilt_deg", "max_nav_gap_deg",
            "max_heading_change_deg", "max_peak_tilt_deg"],
        "steps" => &["roll_at_s", "pitch_at_s", "yaw_at_s", "hold_s", "step_angle_deg", "step_yaw_rate_dps",
            "max_rise_s", "max_overshoot_rp_pct", "max_overshoot_yaw_pct"],
        "stick_sign" => &["pulses", "min_move_deg", "max_off_axis_ratio", "throttle_from_s", "throttle_to_s",
            "min_accel_rise_ms2"],
        "rc_loss" => &["on_high_s", "low_s", "arm_s", "throttle_s", "lost_at_s", "rc_fs_timeout_s", "stop_bound_s",
            "resume_s", "rearm_s", "off_s", "off_bound_s"],
        "alt_hold" => &["windows", "max_height_error_m", "max_nav_gap_m", "climb_from_s", "climb_to_s",
            "descent_from_s", "descent_to_s", "enter_s", "enter_bound_s", "baro_lost_from_s", "baro_lost_to_s"],
        "pos_hold" => &["windows", "max_arm_to_position_s", "max_hold_error_m", "max_nav_gap_m", "max_height_error_m",
            "releases_s", "modes", "selected"],
        "takeoff_land" => &["arm_bound_s", "r_stance_m", "stance_floor_weight", "max_stance_ratio",
            "max_light_after_td_s", "max_peak_height_m", "max_peak_climb_ms", "liftoff_window_s",
            "max_liftoff_tilt_deg", "height_band_m", "max_tilt_deg",
            "max_speed_h_ms", "max_nav_gap_deg",
            "max_td_vz_ms", "max_td_vh_ms", "max_td_tilt_deg", "max_td_rate_dps", "idle_after_s", "stop_bound_s",
            "hover_trim_tolerance"],
        "adapt" => &["adoptions", "entry_compare", "adopt_bound_s", "max_ref_error_pct", "entry_window_s", "max_saturated_pct",
            "max_height_error_m"],
        "heavy_rig" => &["settle_window_s", "step_angle_deg", "climb_skip_s", "climb_window_s"],
        "excite" => &["axes", "max_peak_tilt_deg", "motor_floor_level", "motor_max_level"],
        _ => return Err("verdict.check: must be \"hover\", \"steps\", \"stick_sign\", \"rc_loss\", \"alt_hold\", \"pos_hold\", \"takeoff_land\", \"adapt\", \"heavy_rig\" or \"excite\""
            .to_string()),
    };
    known_keys(v, "verdict", &[&["check"], keys].concat())?;
    let f = |key: &str| scalar_any(v, "verdict", key);
    Ok(match check {
        "hover" => Verdict::Hover {
            from_s: f("from_s")?,
            disturbance_s: f("disturbance_s")?,
            settle_from_s: f("settle_from_s")?,
            max_tilt_deg: f("max_tilt_deg")?,
            max_nav_gap_deg: f("max_nav_gap_deg")?,
            max_heading_change_deg: f("max_heading_change_deg")?,
            max_peak_tilt_deg: f("max_peak_tilt_deg")?,
        },
        "steps" => Verdict::Steps {
            roll_at_s: f("roll_at_s")?,
            pitch_at_s: f("pitch_at_s")?,
            yaw_at_s: f("yaw_at_s")?,
            hold_s: f("hold_s")?,
            step_angle_deg: f("step_angle_deg")?,
            step_yaw_rate_deg_per_s: f("step_yaw_rate_dps")?,
            max_rise_s: f("max_rise_s")?,
            max_overshoot_rp_pct: f("max_overshoot_rp_pct")?,
            max_overshoot_yaw_pct: f("max_overshoot_yaw_pct")?,
        },
        "stick_sign" => {
            let mut pulses = Vec::new();
            for (i, row) in rows(v, "verdict", "pulses", &["from_s", "to_s", "axis", "sense"])?.into_iter().enumerate() {
                let name = format!("verdict.pulses[{i}]");
                let axis = match get(row, &name, "axis")?.as_str() {
                    Some("roll") => 0,
                    Some("pitch") => 1,
                    Some("yaw") => 2,
                    _ => return Err(format!("{name}.axis: must be \"roll\", \"pitch\" or \"yaw\"")),
                };
                let sense = scalar_any(row, &name, "sense")?;
                if sense != 1.0 && sense != -1.0 {
                    return Err(format!("{name}.sense: must be 1 or -1"));
                }
                pulses.push(Pulse { from_s: scalar_any(row, &name, "from_s")?, to_s: scalar_any(row, &name, "to_s")?, axis, sense_norm: sense });
            }
            Verdict::StickSign {
                pulses,
                min_move_deg: f("min_move_deg")?,
                max_off_axis_ratio: f("max_off_axis_ratio")?,
                throttle_from_s: f("throttle_from_s")?,
                throttle_to_s: f("throttle_to_s")?,
                min_accel_rise_mps2: f("min_accel_rise_ms2")?,
            }
        }
        "alt_hold" => Verdict::AltHold {
            windows: pairs(v, "verdict", "windows")?,
            max_height_error_m: f("max_height_error_m")?,
            max_nav_gap_m: f("max_nav_gap_m")?,
            climb_from_s: f("climb_from_s")?,
            climb_to_s: f("climb_to_s")?,
            descent_from_s: f("descent_from_s")?,
            descent_to_s: f("descent_to_s")?,
            enter_s: f("enter_s")?,
            enter_bound_s: f("enter_bound_s")?,
            baro_lost_from_s: f("baro_lost_from_s")?,
            baro_lost_to_s: f("baro_lost_to_s")?,
        },
        "pos_hold" => Verdict::PosHold {
            windows: pairs(v, "verdict", "windows")?,
            max_arm_to_position_s: f("max_arm_to_position_s")?,
            max_hold_error_m: f("max_hold_error_m")?,
            max_nav_gap_m: f("max_nav_gap_m")?,
            max_height_error_m: f("max_height_error_m")?,
            releases_s: numbers(v, "verdict", "releases_s")?,
            modes: codes(v, "verdict", "modes")?,
            selected: codes(v, "verdict", "selected")?,
        },
        "takeoff_land" => Verdict::TakeoffLand {
            airborne_m: root
                .get("pilot")
                .and_then(Value::as_table)
                .ok_or("verdict.check: \"takeoff_land\" needs [pilot] (airborne_m is the lift-off height)".to_string())
                .and_then(|p| scalar_any(p, "pilot", "airborne_m"))?,
            arm_bound_s: f("arm_bound_s")?,
            r_stance_m: f("r_stance_m")?,
            stance_floor_weight_ratio: f("stance_floor_weight")?,
            max_stance_ratio: f("max_stance_ratio")?,
            max_light_after_td_s: f("max_light_after_td_s")?,
            max_peak_height_m: f("max_peak_height_m")?,
            max_peak_climb_mps: f("max_peak_climb_ms")?,
            liftoff_window_s: f("liftoff_window_s")?,
            max_liftoff_tilt_deg: f("max_liftoff_tilt_deg")?,
            height_band_m: f("height_band_m")?,
            max_tilt_deg: f("max_tilt_deg")?,
            max_speed_h_mps: f("max_speed_h_ms")?,
            max_nav_gap_deg: f("max_nav_gap_deg")?,
            max_td_vz_mps: f("max_td_vz_ms")?,
            max_td_vh_mps: f("max_td_vh_ms")?,
            max_td_tilt_deg: f("max_td_tilt_deg")?,
            max_td_rate_deg_per_s: f("max_td_rate_dps")?,
            idle_after_s: f("idle_after_s")?,
            stop_bound_s: f("stop_bound_s")?,
            hover_trim_tolerance_frac: f("hover_trim_tolerance")?,
        },
        "adapt" => Verdict::Adapt {
            adoptions: match f("adoptions")? {
                n if n >= 0.0 && n.fract() == 0.0 && n <= 1e6 => n as usize,
                _ => return Err("verdict.adoptions: must be a whole number >= 0".to_string()),
            },
            entry_compare: match v.get("entry_compare") {
                None => true,
                Some(b) => b.as_bool().ok_or("verdict.entry_compare: must be true or false")?,
            },
            adopt_bound_s: f("adopt_bound_s")?,
            max_ref_error_pct: f("max_ref_error_pct")?,
            entry_window_s: match f("entry_window_s")? {
                w if w > 0.0 => w,
                _ => return Err("verdict.entry_window_s: must be > 0".to_string()),
            },
            max_saturated_pct: f("max_saturated_pct")?,
            max_height_error_m: f("max_height_error_m")?,
        },
        "heavy_rig" => {
            let positive = |key: &str| match f(key)? {
                x if x > 0.0 => Ok(x),
                _ => Err(format!("verdict.{key}: must be > 0")),
            };
            Verdict::HeavyRig {
                settle_window_s: positive("settle_window_s")?,
                step_angle_deg: positive("step_angle_deg")?,
                climb_skip_s: f("climb_skip_s")?,
                climb_window_s: positive("climb_window_s")?,
            }
        }
        "excite" => {
            let bad = || "verdict.axes: a non-empty list of \"roll\", \"pitch\", \"yaw\" or \"thrust\"".to_string();
            let mut axes = Vec::new();
            for a in get(v, "verdict", "axes")?.as_array().ok_or_else(bad)? {
                axes.push(axis_code(a.as_str().ok_or_else(bad)?).filter(|&c| (1..=4).contains(&c)).ok_or_else(bad)?);
            }
            if axes.is_empty() {
                return Err(bad());
            }
            let level = |key: &str| match f(key)? {
                x if (0.0..=2000.0).contains(&x) && x.fract() == 0.0 => Ok(x as u16),
                _ => Err(format!("verdict.{key}: must be a whole DShot level 0 to 2000")),
            };
            Verdict::Excite {
                axes,
                max_peak_tilt_deg: f("max_peak_tilt_deg")?,
                motor_floor_level: level("motor_floor_level")?,
                motor_max_level: level("motor_max_level")?,
            }
        }
        _ => Verdict::RcLoss {
            on_high_s: f("on_high_s")?,
            low_s: f("low_s")?,
            arm_s: f("arm_s")?,
            throttle_s: f("throttle_s")?,
            lost_at_s: f("lost_at_s")?,
            rc_fs_timeout_s: f("rc_fs_timeout_s")?,
            stop_bound_s: f("stop_bound_s")?,
            resume_s: f("resume_s")?,
            rearm_s: f("rearm_s")?,
            off_s: f("off_s")?,
            off_bound_s: f("off_bound_s")?,
        },
    })
}

fn axis_code(word: &str) -> Option<u8> {
    use fw_flight::excite::{AXIS_NEXT, AXIS_OFF, AXIS_PITCH, AXIS_ROLL, AXIS_THRUST, AXIS_YAW};
    match word {
        "off" => Some(AXIS_OFF),
        "roll" => Some(AXIS_ROLL),
        "pitch" => Some(AXIS_PITCH),
        "yaw" => Some(AXIS_YAW),
        "thrust" => Some(AXIS_THRUST),
        "next" => Some(AXIS_NEXT),
        _ => None,
    }
}

fn excite(root: &Table) -> Result<Option<fw_flight::excite::Settings>, String> {
    use fw_flight::excite::{Settings, WAVE_CHIRP, WAVE_DOUBLET};
    let t = match root.get("excite") {
        None => return Ok(None),
        Some(Value::Table(t)) => t,
        Some(_) => return Err("excite: must be a table".to_string()),
    };
    known_keys(t, "excite", &["axis", "wave", "scale"])?;
    let axis = get(t, "excite", "axis")?
        .as_str()
        .and_then(axis_code)
        .ok_or("excite.axis: must be \"off\", \"roll\", \"pitch\", \"yaw\", \"thrust\" or \"next\"")?;
    let wave = match get(t, "excite", "wave")?.as_str() {
        Some("doublet") => WAVE_DOUBLET,
        Some("chirp") => WAVE_CHIRP,
        _ => return Err("excite.wave: must be \"doublet\" or \"chirp\"".to_string()),
    };
    let settings = Settings { axis, wave, scale_frac: scalar_any(t, "excite", "scale")? as f32 };
    if !settings.in_range() {
        return Err(format!("excite: {settings:?} is outside the firmware's Settings::in_range"));
    }
    Ok(Some(settings))
}

fn pairs(t: &Table, table: &str, key: &str) -> Result<Vec<Window>, String> {
    let bad = || format!("{table}.{key}: must be a list of [from_s, to_s] pairs, 0 <= from_s < to_s");
    let mut out = Vec::new();
    for pair in get(t, table, key)?.as_array().ok_or_else(bad)? {
        match pair.as_array().map(|p| p.iter().map(number).collect::<Vec<_>>()).as_deref() {
            Some([Some(from), Some(to)]) if *from >= 0.0 && from < to => out.push(Window { from_s: *from, to_s: *to }),
            _ => return Err(bad()),
        }
    }
    Ok(out)
}

fn numbers(t: &Table, table: &str, key: &str) -> Result<Vec<f64>, String> {
    let bad = || format!("{table}.{key}: must be a list of numbers");
    get(t, table, key)?.as_array().ok_or_else(bad)?.iter().map(|v| number(v).ok_or_else(bad)).collect()
}

fn codes(t: &Table, table: &str, key: &str) -> Result<Vec<u8>, String> {
    let bad = || format!("{table}.{key}: must be a list of mode codes 1, 2 or 3");
    let list = get(t, table, key)?.as_array().ok_or_else(bad)?;
    list.iter().map(|v| v.as_integer().filter(|c| (1..=3).contains(c)).map(|c| c as u8).ok_or_else(bad)).collect()
}

fn number(v: &Value) -> Option<f64> {
    match v {
        Value::Float(x) if x.is_finite() => Some(*x),
        Value::Integer(i) => Some(*i as f64),
        _ => None,
    }
}

fn get<'a>(t: &'a Table, table: &str, key: &str) -> Result<&'a Value, String> {
    t.get(key).ok_or_else(|| format!("{table}.{key}: missing"))
}

pub(crate) fn scalar_any(t: &Table, table: &str, key: &str) -> Result<f64, String> {
    number(get(t, table, key)?).ok_or_else(|| format!("{table}.{key}: must be a number"))
}

pub(crate) fn vec3_any(t: &Table, table: &str, key: &str) -> Result<[f64; 3], String> {
    let bad = || format!("{table}.{key}: must be three numbers");
    let a = get(t, table, key)?.as_array().ok_or_else(bad)?;
    if a.len() != 3 {
        return Err(bad());
    }
    Ok([
        number(&a[0]).ok_or_else(bad)?,
        number(&a[1]).ok_or_else(bad)?,
        number(&a[2]).ok_or_else(bad)?,
    ])
}

fn quat_from_euler_deg(roll_pitch_yaw: [f64; 3]) -> Quat {
    let [roll, pitch, yaw] = roll_pitch_yaw.map(|d| d.to_radians() * 0.5);
    let qx = [roll.cos(), roll.sin(), 0.0, 0.0];
    let qy = [pitch.cos(), 0.0, pitch.sin(), 0.0];
    let qz = [yaw.cos(), 0.0, 0.0, yaw.sin()];
    let q = quat_mul_quat(qz, quat_mul_quat(qy, qx));
    let sign = if q[0] < 0.0 { -1.0 } else { 1.0 };
    q.map(|x| sign * x)
}

impl Scenario {
    pub fn load(path: impl AsRef<Path>) -> Result<Scenario, String> {
        let path = path.as_ref();
        let text = std::fs::read_to_string(path).map_err(|e| format!("{}: cannot read: {e}", path.display()))?;
        Scenario::parse(&text).map_err(|e| format!("{}: {e}", path.display()))
    }

    pub fn parse(text: &str) -> Result<Scenario, String> {
        let root: Table = text.parse().map_err(|e: toml::de::Error| format!("toml: {}", e.to_string().trim_end()))?;
        for key in root.keys() {
            if !["scenario", "initial", "pilot", "rc", "disturbance", "plant", "hover", "excite", "verdict"].contains(&key.as_str()) {
                return Err(format!("{key}: unknown table"));
            }
        }
        let s = table(&root, "scenario", &["name", "duration_s", "gnss_rate_hz", "mag_expected", "gnss_velocity", "baro_motion", "baro_lost", "gnss_lost", "gnss_hold", "mag_fault", "gnss_latency_s", "wind_steps", "yaw_inject", "yaw_hold", "gnss_jump", "motor_thrust", "push", "thrust_gain", "mission", "commands", "station_hb", "resume", "battery", "rc_source"])?;
        let ground = match root.get("initial").and_then(Value::as_table).and_then(|i| i.get("contact")) {
            None => false,
            Some(Value::String(c)) if c == "air" => false,
            Some(Value::String(c)) if c == "ground" => true,
            Some(Value::String(c)) if c == "air_over_ground" => false,
            Some(_) => return Err("initial.contact: must be \"air\", \"air_over_ground\" or \"ground\"".to_string()),
        };
        let over = root.get("initial").and_then(Value::as_table).and_then(|i| i.get("contact")).and_then(Value::as_str) == Some("air_over_ground");
        let i = if ground {
            table(&root, "initial", &["contact", "ground_roll_pitch_deg", "yaw_deg", "rotors", "settle_s"])?
        } else {
            table(
                &root,
                "initial",
                &["contact", "position_ned_m", "velocity_ned_ms", "roll_pitch_yaw_deg", "rates_rads", "rotors", "settle_s"][..if over { 7 } else { 6 }],
            )?
        };

        let name = match get(s, "scenario", "name")? {
            Value::String(n) if !n.is_empty() && n.len() <= NAME_MAX => n.clone(),
            _ => return Err(format!("scenario.name: must be a string of 1 to {NAME_MAX} bytes")),
        };
        let duration_s = scalar_any(s, "scenario", "duration_s")?;
        if duration_s <= 0.0 {
            return Err("scenario.duration_s: must be > 0".to_string());
        }
        let gnss_rate_hz = match optional_scalar_any(s, "scenario", "gnss_rate_hz")? {
            None => crate::slow_sensors::GNSS_DEFAULT_RATE_HZ,
            Some(r) if crate::slow_sensors::GNSS_RATES_HZ.iter().any(|&x| f64::from(x) == r) => r as u32,
            Some(_) => return Err("scenario.gnss_rate_hz: must be 1, 5 or 10".to_string()),
        };
        let flag = |key: &str| match s.get(key) {
            None => Ok(true),
            Some(Value::Boolean(b)) => Ok(*b),
            Some(_) => Err(format!("scenario.{key}: must be true or false")),
        };
        let mag_expected = flag("mag_expected")?;
        let gnss_velocity = flag("gnss_velocity")?;
        let baro_motion = flag("baro_motion")?;
        let rotors = match get(i, "initial", "rotors")? {
            Value::String(r) if r == "hover" => Rotors::Hover,
            Value::String(r) if r == "stopped" => Rotors::Stopped,
            _ => return Err("initial.rotors: must be \"hover\" or \"stopped\"".to_string()),
        };
        let rc = table(&root, "rc", &["script", "phase", "lost"])?;
        let (rc_script, phases, pilot) = match (rc.contains_key("script"), rc.contains_key("phase")) {
            (true, false) => {
                if root.contains_key("pilot") {
                    return Err("[pilot]: only with [rc] phase".to_string());
                }
                (rc_script(rc)?, Vec::new(), None)
            }
            (false, true) => {
                let p = pilot(table(&root, "pilot", &PILOT_KEYS)?)?;
                (Vec::new(), rc_phases(rc)?, Some(p))
            }
            _ => return Err("rc: needs either script or phase, not both".to_string()),
        };
        let mut rc_lost = Vec::new();
        for (i, row) in rows(rc, "rc", "lost", &["from_s", "to_s"])?.into_iter().enumerate() {
            let name = format!("rc.lost[{i}]");
            rc_lost.push((micros(row, &name, "from_s")?, micros(row, &name, "to_s")?));
        }
        let baro_lost = match s.get("baro_lost") {
            None => Vec::new(),
            Some(_) => pairs(s, "scenario", "baro_lost")?
                .into_iter()
                .map(|Window { from_s: from, to_s: to }| ((from * 1e6).round() as u64, (to * 1e6).round() as u64))
                .collect(),
        };
        let intervals = |key: &str| -> Result<Vec<(u64, u64)>, String> {
            match s.get(key) {
                None => Ok(Vec::new()),
                Some(_) => Ok(pairs(s, "scenario", key)?
                    .into_iter()
                    .map(|Window { from_s: from, to_s: to }| ((from * 1e6).round() as u64, (to * 1e6).round() as u64))
                    .collect()),
            }
        };
        let gnss_lost = intervals("gnss_lost")?;
        let gnss_hold = intervals("gnss_hold")?;
        let gnss_latency_s = optional_scalar_any(s, "scenario", "gnss_latency_s")?;
        if gnss_latency_s.is_some_and(|l| !(0.0..=1.0).contains(&l)) {
            return Err("scenario.gnss_latency_s: must be in [0, 1] s".to_string());
        }
        let wind_steps = match s.get("wind_steps") {
            None => Vec::new(),
            Some(v) => {
                let bad = || "scenario.wind_steps: must be a list of [t_s, d_north, d_east, d_down] rows, t_s >= 0".to_string();
                let mut out = Vec::new();
                for row in v.as_array().ok_or_else(bad)? {
                    let r: Vec<f64> = row.as_array().ok_or_else(bad)?.iter().map(|x| number(x).ok_or_else(bad)).collect::<Result<_, _>>()?;
                    let [t, n, e, d] = r.as_slice() else { return Err(bad()) };
                    if *t < 0.0 {
                        return Err(bad());
                    }
                    out.push(WindStep { t_us: (t * 1e6).round() as u64, delta_ned_mps: [*n, *e, *d] });
                }
                out
            }
        };
        let mag_fault = match s.get("mag_fault") {
            None => None,
            Some(Value::Table(t)) => {
                known_keys(t, "scenario.mag_fault", &["from_s", "kind", "deg", "below_m", "axis", "rate_dps"])?;
                let kind = match t.get("kind").and_then(Value::as_str) {
                    Some("rotate") => MagFaultKind::Rotate,
                    Some("stuck") => MagFaultKind::Stuck,
                    _ => return Err("scenario.mag_fault.kind: must be \"rotate\" or \"stuck\"".to_string()),
                };
                let from_s = scalar_any(t, "scenario.mag_fault", "from_s")?;
                let deg = if kind == MagFaultKind::Rotate { scalar_any(t, "scenario.mag_fault", "deg")? } else { 0.0 };
                let axis = match t.get("axis").map(Value::as_str) {
                    None | Some(Some("z")) => 2,
                    Some(Some("x")) => 0,
                    Some(Some("y")) => 1,
                    _ => return Err("scenario.mag_fault.axis: must be \"x\", \"y\" or \"z\"".to_string()),
                };
                let rate_dps = optional_scalar_any(t, "scenario.mag_fault", "rate_dps")?;
                if rate_dps.is_some_and(|r| kind != MagFaultKind::Rotate || !(r.is_finite() && r > 0.0)) {
                    return Err("scenario.mag_fault.rate_dps: only with kind \"rotate\", and > 0".to_string());
                }
                Some(MagFault {
                    from_us: (from_s * 1e6).round() as i64,
                    kind,
                    deg_rad: deg.to_radians(),
                    below_m: optional_scalar_any(t, "scenario.mag_fault", "below_m")?,
                    axis,
                    rate_rad_s: rate_dps.map(f64::to_radians),
                })
            }
            Some(_) => return Err("scenario.mag_fault: must be an inline table".to_string()),
        };
        let yaw_inject = match s.get("yaw_inject") {
            None => None,
            Some(Value::Table(t)) => {
                known_keys(t, "scenario.yaw_inject", &["at_s", "deg"])?;
                let at_s = scalar_any(t, "scenario.yaw_inject", "at_s")?;
                let deg = scalar_any(t, "scenario.yaw_inject", "deg")?;
                if !(at_s.is_finite() && at_s >= 0.0 && deg.is_finite()) {
                    return Err("scenario.yaw_inject: at_s must be >= 0 and deg finite".to_string());
                }
                Some(YawInject { at_us: (at_s * 1e6).round() as u64, yaw_rad: deg.to_radians() })
            }
            Some(_) => return Err("scenario.yaw_inject: must be an inline table".to_string()),
        };
        let yaw_hold = match s.get("yaw_hold") {
            None => None,
            Some(Value::Table(t)) => {
                known_keys(t, "scenario.yaw_hold", &["at_s", "deg"])?;
                let at_s = scalar_any(t, "scenario.yaw_hold", "at_s")?;
                let deg = scalar_any(t, "scenario.yaw_hold", "deg")?;
                if !(at_s.is_finite() && at_s >= 0.0 && deg.is_finite()) {
                    return Err("scenario.yaw_hold: at_s must be >= 0 and deg finite".to_string());
                }
                Some(YawInject { at_us: (at_s * 1e6).round() as u64, yaw_rad: deg.to_radians() })
            }
            Some(_) => return Err("scenario.yaw_hold: must be an inline table".to_string()),
        };
        let gnss_jump = match s.get("gnss_jump") {
            None => None,
            Some(Value::Table(t)) => {
                known_keys(t, "scenario.gnss_jump", &["at_s", "north_m", "east_m"])?;
                let at_s = scalar_any(t, "scenario.gnss_jump", "at_s")?;
                let (n, e) = (scalar_any(t, "scenario.gnss_jump", "north_m")?, scalar_any(t, "scenario.gnss_jump", "east_m")?);
                if !(at_s.is_finite() && at_s >= 0.0 && n.is_finite() && e.is_finite()) {
                    return Err("scenario.gnss_jump: at_s must be >= 0 and the metres finite".to_string());
                }
                Some(GnssJump { at_us: (at_s * 1e6).round() as u64, north_east_m: [n, e] })
            }
            Some(_) => return Err("scenario.gnss_jump: must be an inline table".to_string()),
        };
        let motor_thrust = match s.get("motor_thrust") {
            None => None,
            Some(Value::Table(t)) => {
                known_keys(t, "scenario.motor_thrust", &["at_s", "line", "scale"])?;
                let at_s = scalar_any(t, "scenario.motor_thrust", "at_s")?;
                let line = scalar_any(t, "scenario.motor_thrust", "line")?;
                let scale = scalar_any(t, "scenario.motor_thrust", "scale")?;
                if !(at_s.is_finite() && at_s >= 0.0 && [0.0, 1.0, 2.0, 3.0].contains(&line) && (0.0..=1.0).contains(&scale)) {
                    return Err("scenario.motor_thrust: at_s >= 0, line 0 to 3, scale 0 to 1".to_string());
                }
                Some(MotorThrust { at_us: (at_s * 1e6).round() as u64, line: line as usize, scale_frac: scale })
            }
            Some(_) => return Err("scenario.motor_thrust: must be an inline table".to_string()),
        };
        let push = match s.get("push") {
            None => None,
            Some(Value::Table(t)) => {
                known_keys(t, "scenario.push", &["from_s", "to_s", "north_n", "east_n"])?;
                let (a, b) = (scalar_any(t, "scenario.push", "from_s")?, scalar_any(t, "scenario.push", "to_s")?);
                let (n, e) = (scalar_any(t, "scenario.push", "north_n")?, scalar_any(t, "scenario.push", "east_n")?);
                if !(a.is_finite() && b.is_finite() && a >= 0.0 && b > a && n.is_finite() && e.is_finite()) {
                    return Err("scenario.push: 0 <= from_s < to_s and finite forces".to_string());
                }
                Some(Push { from_us: (a * 1e6).round() as u64, to_us: (b * 1e6).round() as u64, north_east_n: [n, e] })
            }
            Some(_) => return Err("scenario.push: must be an inline table".to_string()),
        };
        let thrust_gain = match s.get("thrust_gain") {
            None => None,
            Some(Value::Table(t)) => {
                known_keys(t, "scenario.thrust_gain", &["from_s", "to_s", "from", "to"])?;
                let (a, b) = (scalar_any(t, "scenario.thrust_gain", "from_s")?, scalar_any(t, "scenario.thrust_gain", "to_s")?);
                let (g0, g1) = (scalar_any(t, "scenario.thrust_gain", "from")?, scalar_any(t, "scenario.thrust_gain", "to")?);
                if !(a.is_finite() && b.is_finite() && a >= 0.0 && b > a && g0 > 0.0 && g0 <= 2.0 && g1 > 0.0 && g1 <= 2.0) {
                    return Err("scenario.thrust_gain: 0 <= from_s < to_s, gains in (0, 2]".to_string());
                }
                Some(ThrustGain { from_us: (a * 1e6).round() as u64, to_us: (b * 1e6).round() as u64, from_ratio: g0, to_ratio: g1 })
            }
            Some(_) => return Err("scenario.thrust_gain: must be an inline table".to_string()),
        };
        let receiver = match s.get("rc_source") {
            None => false,
            Some(Value::String(v)) if v == "crsf" => false,
            Some(Value::String(v)) if v == "receiver" => true,
            Some(_) => return Err("scenario.rc_source: must be \"crsf\" or \"receiver\"".to_string()),
        };
        let secs = |v: f64| (v * 1e6).round() as u64;
        let one = |t: &Table| -> Result<Mission, String> {
            known_keys(t, "scenario.mission", &["at_s", "radius_m", "return_h", "waypoints", "limits", "upload_limits"])?;
            let at = scalar_any(t, "scenario.mission", "at_s")?;
            let radius_m = scalar_any(t, "scenario.mission", "radius_m")?;
            let return_h = scalar_any(t, "scenario.mission", "return_h")?;
            let bad = || "scenario.mission.waypoints: 1 to 15 rows of [north_m, east_m, h_m]".to_string();
            let a = get(t, "scenario.mission", "waypoints")?.as_array().ok_or_else(bad)?;
            let mut waypoints = Vec::new();
            for r in a {
                let r = r.as_array().filter(|r| r.len() == 3).ok_or_else(bad)?;
                waypoints.push([number(&r[0]).ok_or_else(bad)?, number(&r[1]).ok_or_else(bad)?, number(&r[2]).ok_or_else(bad)?]);
            }
            if waypoints.is_empty() || waypoints.len() > 15 || !(at >= 0.0 && radius_m > 0.0 && return_h.is_finite()) {
                return Err(bad());
            }
            let pair = |k: &str| -> Result<(f32, f32), String> {
                match t.get(k) {
                    None => Ok((5.0, 50.0)),
                    Some(_) => {
                        let v = numbers(t, "scenario.mission", k)?;
                        if v.len() != 2 { return Err(format!("scenario.mission.{k}: [min, max]")); }
                        Ok((v[0] as f32, v[1] as f32))
                    }
                }
            };
            let (alt_min_m, alt_max_m) = pair("limits")?;
            let (upload_alt_min_m, upload_alt_max_m) = pair("upload_limits")?;
            Ok(Mission { at_us: secs(at), radius_m, return_h_m: return_h, waypoints_m: waypoints, alt_min_m, alt_max_m, upload_alt_min_m, upload_alt_max_m })
        };
        let mut mission = Vec::new();
        match s.get("mission") {
            None => {}
            Some(Value::Table(t)) => mission.push(one(t)?),
            Some(Value::Array(a)) => {
                for r in a {
                    mission.push(one(r.as_table().ok_or("scenario.mission: tables")?)?);
                }
            }
            Some(_) => return Err("scenario.mission: an inline table or an array of them".to_string()),
        }
        mission.sort_by_key(|m| m.at_us);
        let mut commands = Vec::new();
        if let Some(v) = s.get("commands") {
            let bad = || "scenario.commands: rows of { at_s, cmd = start|pause|abort|land|return, link = radio|usb }".to_string();
            for r in v.as_array().ok_or_else(bad)? {
                let t = r.as_table().ok_or_else(bad)?;
                known_keys(t, "scenario.commands", &["at_s", "after_hold_s", "cmd", "link"])?;
                let cmd = t.get("cmd").and_then(Value::as_str).filter(|c| ["start", "pause", "abort", "land", "return"].contains(c)).ok_or_else(bad)?;
                let radio = match t.get("link").map(|l| l.as_str()) {
                    None | Some(Some("radio")) => true,
                    Some(Some("usb")) => false,
                    _ => return Err(bad()),
                };
                let rel = t.contains_key("after_hold_s");
                let at = scalar_any(t, "scenario.commands", if rel { "after_hold_s" } else { "at_s" })?;
                commands.push((secs(at), cmd.to_string(), radio, rel));
            }
        }
        let station_hb = match s.get("station_hb") {
            None => None,
            Some(Value::Table(t)) => {
                known_keys(t, "scenario.station_hb", &["from_s", "to_s"])?;
                let (a, b) = (scalar_any(t, "scenario.station_hb", "from_s")?, scalar_any(t, "scenario.station_hb", "to_s")?);
                if !(a >= 0.0 && b > a) {
                    return Err("scenario.station_hb: 0 <= from_s < to_s".to_string());
                }
                Some((secs(a), secs(b)))
            }
            Some(_) => return Err("scenario.station_hb: must be an inline table".to_string()),
        };
        let resume = match s.get("resume") {
            None => None,
            Some(Value::Table(t)) => {
                known_keys(t, "scenario.resume", &["after_done_s", "after_start_s", "after_return_s"])?;
                if t.contains_key("after_return_s") {
                    Some((2, secs(scalar_any(t, "scenario.resume", "after_return_s")?)))
                } else if t.contains_key("after_done_s") {
                    Some((0, secs(scalar_any(t, "scenario.resume", "after_done_s")?)))
                } else {
                    Some((1, secs(scalar_any(t, "scenario.resume", "after_start_s")?)))
                }
            }
            Some(_) => return Err("scenario.resume: an inline table".to_string()),
        };
        let battery = match s.get("battery") {
            None => Battery { volts: vec![PackVolts { t_us: 0, volts_v: 16.0 }], config_any: [4.0, 3.6, 3.5, 10.0, 0.0] },
            Some(Value::Table(t)) => {
                known_keys(t, "scenario.battery", &["volts", "cells", "low_cell", "crt_cell", "timer_s", "act"])?;
                let bad = || "scenario.battery.volts: rows of [t_s, pack_V]".to_string();
                let mut v = Vec::new();
                for r in get(t, "scenario.battery", "volts")?.as_array().ok_or_else(bad)? {
                    let r = r.as_array().filter(|r| r.len() == 2).ok_or_else(bad)?;
                    v.push(PackVolts { t_us: secs(number(&r[0]).ok_or_else(bad)?), volts_v: number(&r[1]).ok_or_else(bad)? });
                }
                if v.is_empty() { return Err(bad()); }
                let d = [4.0, 3.6, 3.5, 10.0, 0.0];
                let mut c = d;
                for (i, k) in ["cells", "low_cell", "crt_cell", "timer_s", "act"].iter().enumerate() {
                    if t.contains_key(*k) { c[i] = scalar_any(t, "scenario.battery", k)?; }
                }
                Battery { volts: v, config_any: c }
            }
            Some(_) => return Err("scenario.battery: an inline table".to_string()),
        };
        let mut disturbances = Vec::new();
        for (i, row) in rows(&root, "", "disturbance", &["from_s", "to_s", "torque_nm"])?.into_iter().enumerate() {
            let name = format!("disturbance[{i}]");
            let to_us = if row.contains_key("to_s") { micros(row, &name, "to_s")? } else { u64::MAX };
            disturbances.push(Disturbance { from_us: micros(row, &name, "from_s")?, to_us, torque_nm: vec3_any(row, &name, "torque_nm")? });
        }
        let settle_s = if ground || over {
            let x = scalar_any(i, "initial", "settle_s")?;
            if x < 0.0 {
                return Err("initial.settle_s: must be >= 0".to_string());
            }
            x
        } else {
            0.0
        };
        let (position_ned_m, velocity_ned_mps, attitude_quat, rates_rads, start) = if ground {
            let bad = || "initial.ground_roll_pitch_deg: must be two numbers".to_string();
            let a = get(i, "initial", "ground_roll_pitch_deg")?.as_array().ok_or_else(bad)?;
            let [r, p] = a.as_slice() else { return Err(bad()) };
            let (r, p) = (number(r).ok_or_else(bad)?, number(p).ok_or_else(bad)?);
            let yaw = scalar_any(i, "initial", "yaw_deg")?;
            let start = Start::Ground { roll_pitch_rad: [r.to_radians(), p.to_radians()], yaw_rad: yaw.to_radians() };
            ([0.0; 3], [0.0; 3], quat_from_euler_deg([r, p, yaw]), [0.0; 3], start)
        } else {
            (
                vec3_any(i, "initial", "position_ned_m")?,
                vec3_any(i, "initial", "velocity_ned_ms")?,
                quat_from_euler_deg(vec3_any(i, "initial", "roll_pitch_yaw_deg")?),
                vec3_any(i, "initial", "rates_rads")?,
                if over { Start::AirOverGround } else { Start::Air },
            )
        };
        Ok(Scenario {
            name,
            duration_s,
            gnss_rate_hz,
            mag_expected,
            gnss_velocity,
            baro_motion,
            position_ned_m,
            velocity_ned_mps,
            attitude_quat,
            rates_rads,
            rotors,
            start,
            settle_s,
            rc_script,
            phases,
            pilot,
            rc_lost,
            receiver,
            baro_lost,
            gnss_lost,
            gnss_hold,
            mag_fault,
            yaw_inject,
            yaw_hold,
            gnss_jump,
            motor_thrust,
            push,
            thrust_gain,
            mission,
            commands,
            station_hb,
            resume,
            battery,
            gnss_latency_s,
            wind_steps,
            disturbances,
            payload: match root.get("plant") {
                None => Payload::default(),
                Some(Value::Table(t)) => Payload::from_table(t)?,
                Some(_) => return Err("plant: must be a table".to_string()),
            },
            hover_ref_n: match root.get("hover") {
                None => None,
                Some(Value::Table(t)) => {
                    known_keys(t, "hover", &["ref_n"])?;
                    let r = optional_scalar_any(t, "hover", "ref_n")?;
                    if r.is_some_and(|r| r <= 0.0) {
                        return Err("hover.ref_n: must be > 0".to_string());
                    }
                    r
                }
                Some(_) => return Err("hover: must be a table".to_string()),
            },
            excite: excite(&root)?,
            verdict: verdict(&root)?,
        })
    }
}

impl Point {
    pub fn parse(text: &str) -> Result<Point, String> {
        let bad = || format!("--point {text}: must be \"<kf_scale>,<inertia_scale>,<lag_s or ->\"");
        let parts: Vec<&str> = text.split(',').map(str::trim).collect();
        let [kf, inertia, lag] = parts.as_slice() else { return Err(bad()) };
        let num = |s: &str| s.parse::<f64>().ok().filter(|x| x.is_finite() && *x > 0.0).ok_or_else(bad);
        let lag_s = if *lag == "-" { None } else { Some(num(lag)?) };
        Ok(Point { kf_scale_ratio: num(kf)?, inertia_scale_ratio: num(inertia)?, lag_s })
    }

    pub fn apply(&self, card: &mut Card) {
        let prop = &mut card.propulsion;
        prop.thrust_coefficient.v = prop.thrust_coefficient.v.map(|k| k * self.kf_scale_ratio);
        card.mass.inertia.v = card.mass.inertia.v.map(|j| j.map(|row| row.map(|x| x * self.inertia_scale_ratio)));
        if let Some(lag) = self.lag_s {
            prop.time_constant_up.v = Some(lag);
            prop.time_constant_down.v = Some(lag);
        }
    }

    pub fn range_errors(&self, card: &Card) -> Vec<String> {
        let mut errs = Vec::new();
        let p = self;
        let prop = &card.propulsion;
        let thrust = &prop.thrust_coefficient;
        if let Some(k) = thrust.v {
            errs.extend(outside("point kf_scale -> propulsion.thrust_coefficient", &thrust.unit, k * p.kf_scale_ratio, thrust.v, &thrust.range));
        }
        let inertia = &card.mass.inertia;
        if let Some(j) = inertia.v {
            for (r, row) in j.iter().enumerate() {
                for (c, &x) in row.iter().enumerate() {
                    errs.extend(outside(&format!("point inertia_scale -> mass.inertia[{r}][{c}]"), &inertia.unit,
                        x * p.inertia_scale_ratio, Some(x), &inertia.range));
                }
            }
        }
        if let Some(lag) = p.lag_s {
            for (key, rec) in [("propulsion.time_constant_up", &prop.time_constant_up),
                ("propulsion.time_constant_down", &prop.time_constant_down)] {
                errs.extend(outside(&format!("point lag_s -> {key}"), &rec.unit, lag, rec.v, &rec.range));
            }
        }
        errs
    }

    pub fn text(&self) -> String {
        let lag = self.lag_s.map_or("card".to_string(), |l| format!("{l:.3}"));
        format!("kF x{} J x{} lag {lag}", self.kf_scale_ratio, self.inertia_scale_ratio)
    }
}

impl Map {
    pub fn text(&self) -> String {
        self.speed_at_level_min_rads.map_or("card".to_string(), |w| format!("speed_at_level_min {w} rad/s"))
    }
}

impl Air {
    pub fn text(&self) -> String {
        let drag = self.drag_rotor_linear_meas.map_or("card".to_string(), |d| format!("{d}"));
        let wind = self.wind_ned_mps.map_or("env".to_string(), |w| format!("{w:?}"));
        format!("drag {drag} wind_ned {wind}")
    }
}

impl Ground {
    pub fn parts(&self) -> Vec<String> {
        let mut parts = Vec::new();
        if let Some(b) = self.imu1_gyro_bias_rads {
            parts.push(format!("imu1 gyro_bias {b:?} rad/s"));
        }
        if let Some(b) = self.imu1_accel_bias_mps2 {
            parts.push(format!("imu1 accel_bias {b:?} m/s^2"));
        }
        if let Some([r, p]) = self.roll_pitch_deg {
            parts.push(format!("slope roll {r} pitch {p} deg"));
        }
        parts
    }
}

const EDGE: f64 = 1e-9;

fn interval(v: Option<f64>, range: &Option<Range>) -> Option<(f64, f64)> {
    match *range {
        Some(Range::Abs(lo, hi)) => Some((lo, hi)),
        Some(Range::Pct(lo, hi)) => {
            let v = v?;
            let (a, b) = (v * (1.0 + lo / 100.0), v * (1.0 + hi / 100.0));
            Some((a.min(b), a.max(b)))
        }
        _ => None,
    }
}

fn outside(key: &str, unit: &str, x: f64, v: Option<f64>, range: &Option<Range>) -> Option<String> {
    let (lo, hi) = interval(v, range)?;
    let slack = EDGE * lo.abs().max(hi.abs());
    (!(x >= lo - slack && x <= hi + slack))
        .then(|| format!("{key} = {x} {unit} is outside its card range [{lo}, {hi}] {unit}"))
}

pub(crate) fn optional_scalar_any(t: &Table, table: &str, key: &str) -> Result<Option<f64>, String> {
    if t.contains_key(key) { scalar_any(t, table, key).map(Some) } else { Ok(None) }
}

pub(crate) fn optional_vec3_any(t: &Table, table: &str, key: &str) -> Result<Option<[f64; 3]>, String> {
    if t.contains_key(key) { vec3_any(t, table, key).map(Some) } else { Ok(None) }
}

impl Scenario {
    pub fn on_slope(mut self, roll_pitch_deg: [f64; 2]) -> Result<Scenario, String> {
        let Start::Ground { yaw_rad, .. } = self.start else {
            return Err(format!("scenario {}: a ground slope needs [initial] contact = \"ground\"", self.name));
        };
        let [r, p] = roll_pitch_deg;
        self.start = Start::Ground { roll_pitch_rad: [r.to_radians(), p.to_radians()], yaw_rad };
        self.attitude_quat = quat_from_euler_deg([r, p, yaw_rad.to_degrees()]);
        Ok(self)
    }
}

impl Spread {
    pub fn load(path: impl AsRef<Path>) -> Result<Spread, String> {
        let path = path.as_ref();
        let text = std::fs::read_to_string(path).map_err(|e| format!("{}: cannot read: {e}", path.display()))?;
        let at = |e: String| format!("{}: {e}", path.display());
        let root: Table = text.parse().map_err(|e: toml::de::Error| at(format!("toml: {}", e.to_string().trim_end())))?;
        known_keys(&root, "spread", &["scenarios", "points", "maps", "air", "ground", "seeds"]).map_err(at)?;
        let dir = path.parent().unwrap_or(Path::new(""));
        let names = get(&root, "spread", "scenarios").map_err(at)?.as_array().ok_or(at("scenarios: must be a list".into()))?;
        let mut scenarios = Vec::new();
        for n in names {
            scenarios.push(dir.join(n.as_str().ok_or(at("scenarios: must be a list of file names".into()))?));
        }
        let mut points = Vec::new();
        for (i, row) in rows(&root, "spread", "points", &["kf_scale", "inertia_scale", "lag_s"]).map_err(at)?.into_iter().enumerate() {
            let name = format!("points[{i}]");
            let lag_s = if row.contains_key("lag_s") { Some(scalar_any(row, &name, "lag_s").map_err(at)?) } else { None };
            points.push(Point {
                kf_scale_ratio: scalar_any(row, &name, "kf_scale").map_err(at)?,
                inertia_scale_ratio: scalar_any(row, &name, "inertia_scale").map_err(at)?,
                lag_s,
            });
        }
        if scenarios.is_empty() || points.is_empty() {
            return Err(at("needs at least one scenario and one point".into()));
        }

        let mut maps = Vec::new();
        for (i, row) in rows(&root, "spread", "maps", &["speed_at_level_min"]).map_err(at)?.into_iter().enumerate() {
            let name = format!("maps[{i}]");
            maps.push(Map { speed_at_level_min_rads: optional_scalar_any(row, &name, "speed_at_level_min").map_err(at)? });
        }
        let mut air = Vec::new();
        for (i, row) in rows(&root, "spread", "air", &["drag", "wind_ned"]).map_err(at)?.into_iter().enumerate() {
            let name = format!("air[{i}]");
            air.push(Air {
                drag_rotor_linear_meas: optional_scalar_any(row, &name, "drag").map_err(at)?,
                wind_ned_mps: optional_vec3_any(row, &name, "wind_ned").map_err(at)?,
            });
        }
        let mut ground = Vec::new();
        let ground_keys = ["imu1_gyro_bias_rads", "imu1_accel_bias_ms2", "roll_pitch_deg"];
        for (i, row) in rows(&root, "spread", "ground", &ground_keys).map_err(at)?.into_iter().enumerate() {
            let name = format!("ground[{i}]");
            let roll_pitch_deg = match row.get("roll_pitch_deg") {
                None => None,
                Some(v) => match v.as_array().map(Vec::as_slice) {
                    Some([r, p]) => match (number(r), number(p)) {
                        (Some(r), Some(p)) => Some([r, p]),
                        _ => return Err(at(format!("{name}.roll_pitch_deg: must be two numbers"))),
                    },
                    _ => return Err(at(format!("{name}.roll_pitch_deg: must be two numbers"))),
                },
            };
            ground.push(Ground {
                imu1_gyro_bias_rads: optional_vec3_any(row, &name, "imu1_gyro_bias_rads").map_err(at)?,
                imu1_accel_bias_mps2: optional_vec3_any(row, &name, "imu1_accel_bias_ms2").map_err(at)?,
                roll_pitch_deg,
            });
        }
        let seeds = match root.get("seeds") {
            None => None,
            Some(v) => {
                let bad = || at("seeds: must be a non-empty list of distinct integers >= 0".to_string());
                let list: Vec<u64> = v
                    .as_array()
                    .ok_or_else(bad)?
                    .iter()
                    .map(|x| x.as_integer().and_then(|i| u64::try_from(i).ok()).ok_or_else(bad))
                    .collect::<Result<_, _>>()?;
                if list.is_empty() || list.iter().enumerate().any(|(i, s)| list[..i].contains(s)) {
                    return Err(bad());
                }
                Some(list)
            }
        };
        if maps.len() > 26 {
            return Err(at("maps: at most 26 values (the cell name letters A to Z)".into()));
        }
        if maps.is_empty() && root.contains_key("maps") || air.is_empty() && root.contains_key("air")
            || ground.is_empty() && root.contains_key("ground") {
            return Err(at("maps, air and ground: a list that is given needs at least one value".into()));
        }
        if maps.is_empty() {
            maps.push(Map::default());
        }
        if air.is_empty() {
            air.push(Air::default());
        }
        if ground.is_empty() {
            ground.push(Ground::default());
        }
        Ok(Spread { scenarios, points, maps, air, ground, seeds })
    }

    pub fn cells(&self, scenario_names: &[String], default_seed: Option<u64>) -> Result<Vec<Cell>, String> {
        let seeds = match (&self.seeds, default_seed) {
            (Some(list), None) => list.clone(),
            (None, Some(seed)) => vec![seed],
            (Some(_), Some(_)) => return Err("--seed: this file has a seeds axis; remove --seed".to_string()),
            (None, None) => return Err("--seed is required: this file has no seeds axis".to_string()),
        };
        let prefix = scenario_names.len() > 1;
        let mut cells = Vec::new();
        for (scenario, scenario_name) in scenario_names.iter().enumerate() {
            for point in 0..self.points.len() {
                for map in 0..self.maps.len() {
                    for air in 0..self.air.len() {
                        for ground in 0..self.ground.len() {
                            for &seed in &seeds {
                                let head = if prefix { format!("{scenario_name}-") } else { String::new() };
                                let name = format!("{head}p{point}-map{}-air{}-gnd{}-seed{seed}",
                                    (b'A' + map as u8) as char, air + 1, ground + 1);
                                cells.push(Cell { name, scenario, point, map, air, ground, seed });
                            }
                        }
                    }
                }
            }
        }
        Ok(cells)
    }

    pub fn range_errors(&self, cell: &Cell, card: &Card, env: &Env) -> Vec<String> {
        let mut errs = self.points[cell.point].range_errors(card);
        let prop = &card.propulsion;
        if let Some(w) = self.maps[cell.map].speed_at_level_min_rads {
            let r = &prop.speed_at_level_min;
            errs.extend(outside("map speed_at_level_min -> propulsion.speed_at_level_min", &r.unit, w, r.v, &r.range));
        }
        let air = &self.air[cell.air];
        if let Some(d) = air.drag_rotor_linear_meas {
            let r = &card.drag_rotor_linear;
            errs.extend(outside("air drag -> drag.rotor_linear", &r.unit, d, r.v, &r.range));
        }
        if let Some(w) = air.wind_ned_mps {
            let r = &env.wind_mean_ned;
            for (k, x) in w.into_iter().enumerate() {
                errs.extend(outside(&format!("air wind_ned[{k}] -> wind.mean_ned"), &r.unit, x, r.v.map(|v| v[k]), &r.range));
            }
        }
        let g = &self.ground[cell.ground];
        for (key, set, rec) in [
            ("imu1.gyro_bias", g.imu1_gyro_bias_rads, &card.imu1.gyro_bias),
            ("imu1.accel_bias", g.imu1_accel_bias_mps2, &card.imu1.accel_bias),
        ] {
            for (k, x) in set.into_iter().flatten().enumerate() {
                errs.extend(outside(&format!("ground {key}[{k}]"), &rec.unit, x, rec.v.map(|v| v[k]), &rec.range));
            }
        }
        errs
    }
}
