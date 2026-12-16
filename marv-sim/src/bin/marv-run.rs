
use fw_core::handshake::Handshake;
use fw_core::rc::{RcSample, RcSource, Sticks};
use fw_flight::alloc::CardAllocator;
use fw_core::esc::LINES;
use fw_flight::esc::hold;
use fw_flight::gate::MotorCommand;
use fw_flight::gnc::{Allocator, Controller, Estimator, Sensors, Setpoint};
use fw_flight::gnc::{NavState, RateLog, Refused, Saturation, ThrustTorque};
use fw_flight::mahony::Mahony;
use fw_flight::lab::{Contract, Ekf1, Ekf2, Ukf2};
use fw_flight::lab::adaptive_indi::AdaptiveIndi;
use fw_flight::lab::ctl::CtlContract;
use fw_flight::lab::empc::Empc;
use fw_flight::lab::geo_l1::GeoL1;
use fw_flight::lab::indi::Indi;
use fw_flight::lab::ladrc::Ladrc;
use fw_flight::lab::lqi::Lqi;
use fw_flight::lab::lmpc::Lmpc;
use fw_flight::lab::lqr::Lqr;
use fw_flight::lab::so3::So3;
use fw_flight::lab::stsmc::Stsmc;
use fw_flight::eskf::{Aiding, Eskf, EskfStats, RING, code};
use fw_flight::eskf_out::{EskfSteer, SteerMix};
use fw_flight::mahony_baro::MahonyBaro;
use fw_flight::pid::CascadedPid;
use fw_flight::step::{Flight, FlightInputs, ModeLog, StepOut, log_due, mode_code};
use fw_flight::tuning::{GAIN_NAMES, Gains, Tuning};
use marv_card::{Card, Env};
use marv_sim::log::Log;
use marv_sim::payload::Payload;
use marv_sim::pilot::{Ending, Pilot, PilotView};
use marv_sim::disturb::{Disturb, DisturbCard};
use marv_sim::rng::Rng;
use marv_sim::scenario::{Air, Cell, GnssJump, Ground, MagFaultKind, Map, MotorThrust, Point, Push, RcRow, Rotors, Scenario, Spread, ThrustGain, WindStep};
use marv_sim::sensors::{IMU_PERIOD_US, ImuModel};
use marv_sim::slow_sensors::{BARO_PERIOD_US, Origin, SlowSensors, geo_from_ned, ned_from_geo_m};
use marv_sim::verdict::{Adoption, Check, ExcStep, Sample, Trace, excite_line, excite_runs, judge};
use marv_sim::{Backend, MotorModel, NativeBackend, Plant, Reaction, Start, Truth};
use std::cell::{Cell as StdCell, RefCell};
use std::io::Write;
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::rc::Rc;
use std::time::Instant;

const TICK_US: u64 = 125;
const ESC_TICKS: u64 = 8;
const IMU_RATE_HZ: f32 = 1.0e6 / IMU_PERIOD_US as f32;
const MOTOR_POLES: i32 = 14;
static NO_HEARTBEAT: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);
static X_INF: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);
static LINEAR_MOTOR: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);
static LOG_NAV: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);
static DISTURB: std::sync::OnceLock<(DisturbCard, String)> = std::sync::OnceLock::new();
static BARO_REPLAY: std::sync::OnceLock<String> = std::sync::OnceLock::new();
static DUMP_CSV: std::sync::OnceLock<PathBuf> = std::sync::OnceLock::new();
static CONTROLLER: std::sync::OnceLock<CtlKind> = std::sync::OnceLock::new();
static INDI_MODEL_STEPS: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
static INDI_MODEL_ENTRIES: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
static AINDI_GAIN_RATIO: std::sync::Mutex<[f32; 3]> = std::sync::Mutex::new([0.0; 3]);
static AINDI_ADAPT_STEPS: std::sync::Mutex<[u32; 3]> = std::sync::Mutex::new([0; 3]);
static LMPC_UNCONVERGED: std::sync::Mutex<[u32; 3]> = std::sync::Mutex::new([0; 3]);
static LMPC_RESIDUAL: std::sync::Mutex<[f32; 3]> = std::sync::Mutex::new([0.0; 3]);
static PILOT_SPEED: std::sync::OnceLock<f32> = std::sync::OnceLock::new();
static GATED_STEP: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
static TRUTH_YAW: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
fn flag(f: &std::sync::atomic::AtomicBool) -> bool {
    f.load(std::sync::atomic::Ordering::Relaxed)
}

fn erpm_lines(speeds_rads: [f64; 4], t_us: u64) -> [Option<(u32, u64)>; LINES] {
    let mut erpm = [None; LINES];
    for (line, w) in speeds_rads.iter().enumerate() {
        let rpm = w.abs() * 60.0 / std::f64::consts::TAU;
        if let Some(slot) = erpm.get_mut(line) {
            *slot = Some(((rpm * f64::from(MOTOR_POLES / 2)).round() as u32, t_us));
        }
    }
    erpm
}
const RC_TICKS: u64 = 32;
const RX_TICKS: u64 = 80;
const STREAM_IMU1: u64 = 1;
const STREAM_IMU2: u64 = 2;

const USAGE: &str = "usage: marv-run --card <marv.toml> --env <env.toml> --seed <u64> --scenario <file> --out <file.BIN> \
[--point <kf_scale>,<inertia_scale>,<lag_s or ->] [--home <env/home.local.toml>] [--params <file>] [--plant-card <file>]
       marv-run --card <marv.toml> --env <env.toml> [--seed <u64>] --spread <file> --out-dir <dir> \
[--only <cell>] [--logs fail|all] [--home <env/home.local.toml>] [--params <file>] [--plant-card <file>]
--params <file>: the ground station's parameter file (NAME,VALUE per line, # comments; the board's tab-separated export
NAME VALUE f32|i32 too); the 21 gains in it reach the flight step through Flight::set_gains before arming, as on the board;
when it holds any of the nine HOV_* and PILOT_THR_MAX_G names, those (the others at their defaults) go through
fw_settings::hover::settings and Flight::set_hover_settings as the board does at start-up, in place of the scenario's hover
seed; others are ignored, missing gains keep their defaults; a gain or hover value out of range or not a number stops the
run; the summary lists the gains that differ from Tuning::DEFAULT and the hover settings in force.
--plant-card <file>: records laid over the card for the plant, the sensors and the environment side only (the flight code keeps
the compiled card); [plant] name and schema, any record of the card, and [motor_curve] (the plant's motor curve in place of
the top-end curve); an unknown key stops the run; the log header and the summary name it and its sha256.
--disturb <file>: disturbances for the plant and the baro, each section optional and off when absent, every value a record
{ v, unit, tag, src }: [disturb] name, schema 1; [gust] sd_ne (m/s), time_constant_ne (s), mean_ned (m/s): a first-order
Gauss-Markov wind per horizontal axis plus a mean, added to the scenario's wind (the rotor drag acts on ground velocity minus
wind); [vertical] sd (m/s^2), time_constant (s), one value or a list of components: a Gauss-Markov acceleration along NED
down; [force] mean_ne (m/s^2), sd_n, time_constant_n, sd_e, time_constant_e (lists of components): a horizontal NED
acceleration, mean plus Gauss-Markov; both applied as plant mass x it; [baro_air] coefficient (m/(m/s)), mean_window (s): baro
height error = coefficient x (horizontal air speed minus its mean over the window); [baro_force] coefficient (m/(m/s)),
speed_per_accel ((m/s)/(m/s^2)), mean_window (s): the same with speed_per_accel x |[force] acceleration| in place of the air
speed; [baro_rest] band_lo, band_hi (Hz), sd (m), lists: an independent baro height error per band (32 random tones each);
baro terms airborne only. --baro-replay <csv>: t_us,error_m rows added to the baro height at each baro sample (the last row
at or before it). --dump-csv <prefix>: <prefix>.baro.csv, .gnss.csv and .baroterm.csv (the baro_air and baro_force part) of
the samples the flight code gets.
--log-nav: an NKF1 row (instance 0, the flight step's nav state) with every logged step block.
(--seed is given exactly when the spread file has no seeds axis)
Either form takes --shadow mahony-baro or --shadow eskf: that estimator runs in the shadow slot and one `shadow` line
reports it, and --preroll <seconds> (air-start scenarios only, not a ground start: that has its own ground phase; the
flight code is stepped that long with the plant pinned at the initial state, disarmed, before scenario time 0), and --estimator mahony|mahony-baro|eskf1|eskf2|eskf3|ekf1|ekf2|ukf2 (the flight step's estimator, mahony-baro = MahonyBaro, eskf3 = SteerMix, ekf1, ekf2 and ukf2 = the controls lab's EKF1, EKF2 and UKF2 inside its contract; one `steer` line reports it; --window <from_s>,<to_s>, repeatable, adds a `window` line per interval) with
and --noaid-sigma <m> (replaces
Tuning::nav_noaid_sigma_m, the armed no-aid position hold's sigma), and --controller pid|lqr|lqi|so3|ladrc|indi|aindi|geol1|stsmc|empc|lmpc (the flight step's controller,
default pid = CascadedPid; the others = the controls lab's law of that name inside its CtlContract around a live CascadedPid; one
`ctl` line reports its fallbacks to the PID torque, for indi and aindi the steps it ran on its motor model, not the rotor speeds,
and for aindi its control-effectiveness ratio estimate and update count per axis, for lmpc its unconverged solves and last
residual per axis).
Every run gives the radio HEARTBEAT time fresh at every flight step (the step's own time) unless --no-heartbeat (a scenario's
station_hb window replaces it) and prints one `hands_off` line; --x-inf: the H12 control, the track distance forgotten after
every step (Flight::sim_clear_track_error) so the 5 m rule cannot trip.
The plant is the top-end motor curve with a sagging pack (the scenario's battery volts are the pack's rest voltage) unless
--linear-motor: the old level-to-speed line, no voltage dependence, the monitor sees the scenario's volts unsagged.";

static NOAID_SIGMA: std::sync::OnceLock<f32> = std::sync::OnceLock::new();

static GROUND_S: std::sync::OnceLock<f64> = std::sync::OnceLock::new();

static GDN_SIM_ORIGIN: std::sync::OnceLock<Origin> = std::sync::OnceLock::new();

static PARAM_GAINS: std::sync::OnceLock<Gains> = std::sync::OnceLock::new();

static PARAM_HOVER: std::sync::OnceLock<fw_settings::hover::Values> = std::sync::OnceLock::new();

fn parse_param_file(text: &str) -> Result<Vec<(String, f64)>, String> {
    let mut entries = Vec::new();
    let text = text.strip_prefix('\u{feff}').unwrap_or(text);
    for (number, line) in text.lines().enumerate() {
        let line = line.trim();
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        let at = |m: String| format!("line {}: {m}", number + 1);
        let name_end = line.find(|c: char| c == ',' || c.is_whitespace()).unwrap_or(line.len());
        let (name, rest) = line.split_at(name_end);
        if name.is_empty() {
            return Err(at("no parameter name".to_owned()));
        }
        if name.len() > 16 {
            return Err(at(format!("name {name} is longer than 16 characters")));
        }
        let rest = rest.trim_start();
        let rest = rest.strip_prefix(',').unwrap_or(rest).trim();
        if rest.is_empty() {
            return Err(at(format!("no value for {name}")));
        }
        let rest = match rest.rsplit_once(char::is_whitespace) {
            Some((value, "f32" | "i32")) => value.trim_end(),
            _ => rest,
        };
        match rest.parse::<f64>() {
            Ok(value) if value.is_finite() => entries.push((name.to_owned(), value)),
            _ => return Err(at(format!("{rest} is not a number"))),
        }
    }
    Ok(entries)
}

fn gains_from_param_file(text: &str) -> Result<Gains, String> {
    let mut g = Gains::of(&Tuning::DEFAULT);
    for (name, number) in parse_param_file(text)? {
        let Some(i) = GAIN_NAMES.iter().position(|n| *n == name) else { continue };
        let v = number as f32;
        if !v.is_finite() || !(Gains::MIN.values_any[i]..=Gains::MAX.values_any[i]).contains(&v) {
            return Err(format!("{name}: {number} is outside {} to {}", Gains::MIN.values_any[i], Gains::MAX.values_any[i]));
        }
        g.values_any[i] = v;
    }
    Ok(g)
}

fn hover_from_param_file(text: &str) -> Result<Option<fw_settings::hover::Values>, String> {
    use fw_settings::hover::{TABLE, Values};
    use mavlink_device::ParamValue;
    let mut values: Values = core::array::from_fn(|k| Some(TABLE[k].default));
    let mut any = false;
    for (name, number) in parse_param_file(text)? {
        let Some(k) = TABLE.iter().position(|d| d.name == name) else { continue };
        let def = &TABLE[k];
        let v = match def.default {
            ParamValue::I32(_) if number.fract() == 0.0 && number.abs() <= f64::from(i32::MAX) => ParamValue::I32(number as i32),
            ParamValue::I32(_) => return Err(format!("{name}: {number} is not a whole number")),
            ParamValue::F32(_) => ParamValue::F32(number as f32),
        };
        let inside = match (v, def.min, def.max) {
            (ParamValue::I32(x), ParamValue::I32(lo), ParamValue::I32(hi)) => (lo..=hi).contains(&x),
            (ParamValue::F32(x), ParamValue::F32(lo), ParamValue::F32(hi)) => x.is_finite() && (lo..=hi).contains(&x),
            _ => false,
        };
        if !inside {
            return Err(format!("{name}: {number} is outside {:?} to {:?}", def.min, def.max));
        }
        values[k] = Some(v);
        any = true;
    }
    Ok(any.then_some(values))
}

fn vertical_filter(t: &Tuning) -> Result<Eskf, String> {
    Eskf::with_gps_vd(t).map_err(|e| format!("Eskf (vertical): {e:?}"))
}

fn parm_in_force(name: &str, scenario: &Scenario) -> Option<f32> {
    use fw_flight::hover_ref::{Settings, Source};
    use fw_settings::{flight, hover};
    if let (Some(g), Some(i)) = (PARAM_GAINS.get(), GAIN_NAMES.iter().position(|n| *n == name)) {
        return Some(g.values_any[i]);
    }
    if let (Some(v), Some(k)) = (PARAM_HOVER.get(), fw_settings::hover::TABLE.iter().position(|d| d.name == name)) {
        return v[k].map(|x| match x {
            mavlink_device::ParamValue::I32(i) => i as f32,
            mavlink_device::ParamValue::F32(f) => f,
        });
    }
    let seeded = scenario.hover_ref_n.map(|r| r as f32).filter(|r| r.to_bits() != Settings::DEFAULT.ref_n.to_bits());
    match name {
        flight::SPEED_XY => PILOT_SPEED.get().copied(),
        flight::EXC_AXIS => scenario.excite.map(|x| f32::from(x.axis)),
        flight::EXC_WAVE => scenario.excite.map(|x| f32::from(x.wave)),
        flight::EXC_SCALE => scenario.excite.map(|x| x.scale_frac),
        hover::REF_N => seeded,
        hover::REF_SRC => seeded.map(|_| Source::Seed as i32 as f32),
        hover::REF_CARD => seeded.map(|_| fw_flight::hover_ref::card_hash() as f32),
        _ => None,
    }
}

fn apply_param_gains<E: Estimator, C: Controller, A: Allocator>(mut flight: Flight<E, C, A>) -> Result<Flight<E, C, A>, String> {
    if let Some(g) = PARAM_GAINS.get()
        && !flight.set_gains(*g)
    {
        return Err("--params: Flight::set_gains refused the gains".to_string());
    }
    Ok(flight)
}

fn apply_hover<E: Estimator, C: Controller, A: Allocator>(mut flight: Flight<E, C, A>, scenario: &Scenario) -> Result<Flight<E, C, A>, String> {
    use fw_flight::hover_ref::{Settings, Source};
    if let Some(v) = PARAM_HOVER.get() {
        let (s, _) = fw_settings::hover::settings(v);
        if !flight.set_hover_settings(s) {
            return Err(format!("--params: Flight::set_hover_settings refused {s:?}"));
        }
        return Ok(flight);
    }
    if let Some(r) = scenario.hover_ref_n
        && !flight.set_hover_settings(Settings { ref_n: r as f32, source: Source::Seed, ..Settings::DEFAULT })
    {
        return Err(format!("hover.ref_n = {r}: Flight::set_hover_settings refused it"));
    }
    Ok(flight)
}

fn apply_excite<E: Estimator, C: Controller, A: Allocator>(mut flight: Flight<E, C, A>, scenario: &Scenario) -> Result<Flight<E, C, A>, String> {
    if let Some(s) = scenario.excite
        && !flight.set_excitation(s)
    {
        return Err(format!("[excite] {s:?}: Flight::set_excitation refused it"));
    }
    Ok(flight)
}

static TUNING_OVERRIDE: std::sync::Mutex<Vec<(String, f32)>> = std::sync::Mutex::new(Vec::new());

struct Args {
    card: PathBuf,
    plant_card: Option<PathBuf>,
    env: PathBuf,
    home: Option<PathBuf>,
    seed: Option<u64>,
    shadow: Option<ShadowKind>,
    steer: Option<SteerCfg>,
    preroll: Option<u64>,
    windows: Vec<(u64, u64)>,
    job: Job,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum EstKind {
    Mahony,
    MahonyBaro,
    Eskf1,
    Eskf2,
    Eskf3,
    Ekf1,
    Ekf2,
    Ukf2,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum CtlKind {
    Pid,
    Lqr,
    Lqi,
    So3,
    Ladrc,
    Indi,
    Aindi,
    Geol1,
    Stsmc,
    Empc,
    Lmpc,
}

impl CtlKind {
    fn name(self) -> &'static str {
        match self {
            CtlKind::Pid => "pid",
            CtlKind::Lqr => "lqr",
            CtlKind::Lqi => "lqi",
            CtlKind::So3 => "so3",
            CtlKind::Ladrc => "ladrc",
            CtlKind::Indi => "indi",
            CtlKind::Aindi => "aindi",
            CtlKind::Geol1 => "geol1",
            CtlKind::Stsmc => "stsmc",
            CtlKind::Empc => "empc",
            CtlKind::Lmpc => "lmpc",
        }
    }
}

#[derive(Debug, Clone, Copy)]
struct SteerCfg {
    est: EstKind,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Logs {
    Fail,
    All,
}

enum Job {
    One { scenario: PathBuf, out: PathBuf, point: Option<Point> },
    Spread { spread: PathBuf, out_dir: PathBuf, only: Option<String>, logs: Logs },
}

fn parse_args(args: &[String]) -> Result<Option<Args>, String> {
    let (mut card, mut env, mut scenario, mut seed, mut out) = (None, None, None, None, None);
    let (mut point, mut spread, mut out_dir) = (None, None, None);
    let (mut only, mut logs, mut home) = (None, None, None);
    let mut plant_card = None;
    let mut shadow = None;
    let (mut estimator, mut preroll) = (None, None);
    let mut windows = Vec::new();
    let mut it = args.iter();
    while let Some(flag) = it.next() {
        if flag == "--help" || flag == "-h" {
            return Ok(None);
        }
        let switch = match flag.as_str() {
            "--no-heartbeat" => Some(&NO_HEARTBEAT),
            "--x-inf" => Some(&X_INF),
            "--linear-motor" => Some(&LINEAR_MOTOR),
            "--log-nav" => Some(&LOG_NAV),
            _ => None,
        };
        if let Some(sw) = switch {
            sw.store(true, std::sync::atomic::Ordering::Relaxed);
            continue;
        }
        let value = it.next().ok_or(format!("{flag}: needs a value"))?;
        match flag.as_str() {
            "--card" => card = Some(PathBuf::from(value)),
            "--env" => env = Some(PathBuf::from(value)),
            "--home" => home = Some(PathBuf::from(value)),
            "--plant-card" => plant_card = Some(PathBuf::from(value)),
            "--disturb" => {
                let text = std::fs::read_to_string(value).map_err(|e| format!("--disturb {value}: {e}"))?;
                let c = DisturbCard::parse(&text).map_err(|e| format!("--disturb {value}: {e}"))?;
                let _ = DISTURB.set((c, value.clone()));
            }
            "--baro-replay" => {
                let text = std::fs::read_to_string(value).map_err(|e| format!("--baro-replay {value}: {e}"))?;
                let _ = BARO_REPLAY.set(text);
            }
            "--dump-csv" => {
                let _ = DUMP_CSV.set(PathBuf::from(value));
            }
            "--scenario" => scenario = Some(PathBuf::from(value)),
            "--seed" => seed = Some(value.parse::<u64>().map_err(|_| format!("--seed: {value} is not a u64"))?),
            "--out" => out = Some(PathBuf::from(value)),
            "--point" => point = Some(Point::parse(value)?),
            "--spread" => spread = Some(PathBuf::from(value)),
            "--out-dir" => out_dir = Some(PathBuf::from(value)),
            "--only" => only = Some(value.clone()),
            "--shadow" if value == "mahony-baro" => shadow = Some(ShadowKind::MahonyBaro),
            "--shadow" if value == "eskf" => shadow = Some(ShadowKind::Eskf),
            "--shadow" => return Err(format!("--shadow: {value} is not mahony-baro or eskf")),
            "--params" => {
                let text = std::fs::read_to_string(value).map_err(|e| format!("--params {value}: {e}"))?;
                let g = gains_from_param_file(&text).map_err(|e| format!("--params {value}: {e}"))?;
                let _ = PARAM_GAINS.set(g);
                if let Some(h) = hover_from_param_file(&text).map_err(|e| format!("--params {value}: {e}"))? {
                    let _ = PARAM_HOVER.set(h);
                }
            }
            "--noaid-sigma" => {
                let v = value.parse::<f32>().ok().filter(|v| v.is_finite() && *v > 0.0).ok_or(format!("--noaid-sigma: {value} is not a positive number"))?;
                let _ = NOAID_SIGMA.set(v);
            }
            "--tuning-override" => {
                let (name, v) = value.split_once('=').ok_or(format!("--tuning-override: {value} is not name=value"))?;
                let v = v.parse::<f32>().ok().filter(|v| v.is_finite()).ok_or(format!("--tuning-override: {value}: not a number"))?;
                if !["psc_posz_p", "psc_velz_p", "psc_velz_i", "nav_baro_sigma_m", "notch_harmonics", "notch_min_hz", "notch_fade_hz"].contains(&name) {
                    return Err(format!("--tuning-override: {name} is not psc_posz_p, psc_velz_p, psc_velz_i, nav_baro_sigma_m, notch_harmonics, notch_min_hz or notch_fade_hz"));
                }
                if name == "notch_harmonics" && ![1.0, 2.0, 3.0].contains(&v) {
                    return Err(format!("--tuning-override: {value}: notch_harmonics is 1, 2 or 3"));
                }
                TUNING_OVERRIDE.lock().unwrap().push((name.to_string(), v));
            }
            "--preroll" => {
                let s = value.parse::<f64>().map_err(|_| format!("--preroll: {value} is not a number"))?;
                if !(s.is_finite() && s > 0.0 && s <= 60.0) {
                    return Err(format!("--preroll: {value} is not in (0, 60] seconds"));
                }
                preroll = Some((s * 1e6 / TICK_US as f64).round() as u64);
            }
            "--pilot-speed" => {
                let v = value.parse::<f32>().ok().filter(|v| v.is_finite()).ok_or(format!("--pilot-speed: {value} is not a number"))?;
                let _ = PILOT_SPEED.set(v);
            }
            "--ground-s" => {
                let v = value.parse::<f64>().ok().filter(|v| v.is_finite() && *v > 0.0 && *v <= 300.0).ok_or(format!("--ground-s: {value} is not in (0, 300] seconds"))?;
                let _ = GROUND_S.set(v);
            }
            "--window" => {
                let bad = || format!("--window: {value} is not <from_s>,<to_s> with 0 <= from_s < to_s");
                let (a, b) = value.split_once(',').ok_or_else(bad)?;
                let (a, b) = (a.parse::<f64>().map_err(|_| bad())?, b.parse::<f64>().map_err(|_| bad())?);
                if !(a.is_finite() && b.is_finite() && a >= 0.0 && a < b) {
                    return Err(bad());
                }
                windows.push(((a * 1e6).round() as u64, (b * 1e6).round() as u64));
            }
            "--estimator" => {
                estimator = Some(match value.as_str() {
                    "mahony" => EstKind::Mahony,
                    "mahony-baro" => EstKind::MahonyBaro,
                    "eskf1" => EstKind::Eskf1,
                    "eskf2" => EstKind::Eskf2,
                    "eskf3" => EstKind::Eskf3,
                    "ekf1" => EstKind::Ekf1,
                    "ekf2" => EstKind::Ekf2,
                    "ukf2" => EstKind::Ukf2,
                    _ => return Err(format!("--estimator: {value} is not mahony, mahony-baro, eskf1, eskf2, eskf3, ekf1, ekf2 or ukf2")),
                })
            }
            "--controller" => {
                let kind = match value.as_str() {
                    "pid" => CtlKind::Pid,
                    "lqr" => CtlKind::Lqr,
                    "lqi" => CtlKind::Lqi,
                    "so3" => CtlKind::So3,
                    "ladrc" => CtlKind::Ladrc,
                    "indi" => CtlKind::Indi,
                    "aindi" => CtlKind::Aindi,
                    "geol1" => CtlKind::Geol1,
                    "stsmc" => CtlKind::Stsmc,
                    "empc" => CtlKind::Empc,
                    "lmpc" => CtlKind::Lmpc,
                    _ => return Err(format!("--controller: {value} is not pid, lqr, lqi, so3, ladrc, indi, aindi, geol1, stsmc, empc or lmpc")),
                };
                let _ = CONTROLLER.set(kind);
            }
            "--logs" => {
                logs = Some(match value.as_str() {
                    "fail" => Logs::Fail,
                    "all" => Logs::All,
                    _ => return Err(format!("--logs: {value} is not fail or all")),
                })
            }
            _ => return Err(format!("unknown argument {flag}")),
        }
    }
    let job = match (scenario, out, spread, out_dir) {
        (Some(scenario), Some(out), None, None) if only.is_none() && logs.is_none() => Job::One { scenario, out, point },
        (None, None, Some(spread), Some(out_dir)) if point.is_none() => {
            Job::Spread { spread, out_dir, only, logs: logs.unwrap_or(Logs::Fail) }
        }
        _ => {
            return Err("give either --scenario and --out (and --point if wanted), or --spread and --out-dir \
(and --only, --logs if wanted)"
                .into());
        }
    };
    if matches!(job, Job::One { .. }) && seed.is_none() {
        return Err("--seed is required with --scenario".into());
    }
    let steer = estimator.map(|est| SteerCfg { est });
    Ok(Some(Args {
        steer,
        preroll,
        windows,
        card: card.ok_or("--card is required")?,
        plant_card,
        env: env.ok_or("--env is required")?,
        home,
        shadow,
        seed,
        job,
    }))
}

fn hover_speed(card: &Card, env: &Env) -> Result<f64, String> {
    let mass = card.mass.mass.v.ok_or("mass.mass is \"ask\"")?;
    let g = env.gravity.v.ok_or("gravity.g is \"ask\"")?;
    let k = card.propulsion.thrust_coefficient.v.ok_or("propulsion.thrust_coefficient is \"ask\"")?;
    Ok((mass * g / (4.0 * k)).sqrt())
}

fn plant_card(card: &Card, point: Option<Point>, map: &Map, air: &Air, payload: &Payload) -> Result<Card, String> {
    let mut c = card.clone();
    payload.apply(&mut c)?;
    if let Some(p) = point {
        p.apply(&mut c);
    }
    if let Some(w) = map.speed_at_level_min_rads {
        c.propulsion.speed_at_level_min.v = Some(w);
    }
    if let Some(d) = air.drag_rotor_linear_meas {
        c.drag_rotor_linear.v = Some(d);
    }
    Ok(c)
}

struct Shadow {
    est: MahonyBaro,
    armed: bool,
    init: Option<(u64, f64)>,
    n: u64,
    d2: f64,
    d_max: f64,
    v2: f64,
    v_max: f64,
    v_3sigma: u64,
    flags_lost: u64,
    airborne: bool,
    landed: bool,
    pre_td: (f64, f64, u64),
    pre_td_n: u64,
    drift0: f64,
    d_max_nodrift: f64,
    was_ground: Option<bool>,
    liftoff_us: u64,
    liftoffs: u64,
    air_n: u64,
    air_v3: u64,
    air_v3_since: (f64, f64),
    air_v3_ratio: f64,
    air_v3_2s: u64,
    air_v3_half_s: u64,
    td_us: Option<u64>,
    d_td: Option<(f64, f64)>,
    d_td2: Option<(f64, f64)>,
    identity_breaks: u64,
}

const SHADOW_SETTLE_US: u64 = 5_000_000;

impl Shadow {
    fn new(tuning: &Tuning) -> Shadow {
        Shadow { est: MahonyBaro::new(tuning), armed: false, init: None, n: 0, d2: 0.0, d_max: 0.0, v2: 0.0, v_max: 0.0,
            v_3sigma: 0, flags_lost: 0, airborne: false, landed: false, pre_td: (0.0, 0.0, 0), pre_td_n: 0, drift0: 0.0, d_max_nodrift: 0.0,
            was_ground: None, liftoff_us: 0, liftoffs: 0, air_n: 0, air_v3: 0, air_v3_since: (f64::NAN, f64::NAN), air_v3_ratio: 0.0,
            air_v3_2s: 0, air_v3_half_s: 0, td_us: None, d_td: None, d_td2: None, identity_breaks: 0 }
    }

    fn feed(&mut self, sensors: &Sensors, out: &StepOut, truth: &Truth, drift_m: f64, ground: bool) {
        self.est.set_armed(self.armed);
        self.armed = out.armed;
        let r = &sensors.imu1.reading;
        if !r.gyro_rads.iter().chain(&r.accel_mps2).all(|v| v.is_finite()) {
            return;
        }
        let nav: NavState = self.est.update(sensors);
        let same = nav.attitude_quat.map(f32::to_bits) == out.nav.attitude_quat.map(f32::to_bits)
            && nav.rates_rads.map(f32::to_bits) == out.nav.rates_rads.map(f32::to_bits)
            && nav.valid.tilt == out.nav.valid.tilt
            && nav.valid.rates == out.nav.valid.rates;
        self.identity_breaks += u64::from(!same);
        if self.init.is_none() && self.est.vert().initialised() {
            self.init = Some((nav.t_us, truth.position_m[2]));
            self.drift0 = drift_m;
        }
        if self.was_ground == Some(true) && !ground {
            self.liftoff_us = nav.t_us;
            self.liftoffs += 1;
        }
        self.was_ground = Some(ground);
        let Some((t0, d0)) = self.init else { return };
        let ed = f64::from(nav.position_m[2]) - (truth.position_m[2] - d0);
        let ed_nd = ed + (drift_m - self.drift0);
        let ev = f64::from(nav.velocity_mps[2]) - truth.velocity_mps[2];
        let sigma_v = nav.sigma.map_or(f64::INFINITY, |s| f64::from(s.velocity_d_mps));
        self.airborne |= !ground;
        if self.airborne && ground && !self.landed {
            self.td_us = Some(nav.t_us);
            self.d_td = Some((ed, ed_nd));
        }
        self.landed |= self.airborne && ground;
        if self.d_td2.is_none() && self.td_us.is_some_and(|t| nav.t_us >= t + 2_000_000) {
            self.d_td2 = Some((ed, ed_nd));
        }
        if nav.t_us < t0 + SHADOW_SETTLE_US {
            return;
        }
        self.d_max_nodrift = self.d_max_nodrift.max(ed_nd.abs());
        if !ground {
            self.air_n += 1;
            if ev.abs() > 3.0 * sigma_v {
                let since = (nav.t_us - self.liftoff_us) as f64 * 1e-6;
                self.air_v3 += 1;
                self.air_v3_since = (self.air_v3_since.0.min(since), self.air_v3_since.1.max(since));
                self.air_v3_ratio = self.air_v3_ratio.max(ev.abs() / sigma_v);
                self.air_v3_2s += u64::from(since < 2.0);
                self.air_v3_half_s += u64::from(since < 0.5);
            }
        }
        self.n += 1;
        self.d2 += ed * ed;
        self.d_max = self.d_max.max(ed.abs());
        self.v2 += ev * ev;
        self.v_max = self.v_max.max(ev.abs());
        self.v_3sigma += u64::from(ev.abs() > 3.0 * sigma_v);
        self.flags_lost += u64::from(!(nav.valid.velocity_d && nav.valid.position_d));
        if !self.landed {
            let (d, v, n3) = self.pre_td;
            self.pre_td_n += 1;
            self.pre_td = (d.max(ed.abs()), v.max(ev.abs()), n3 + u64::from(ev.abs() > 3.0 * sigma_v));
        }
    }

    fn line(&self) -> String {
        let v = self.est.vert();
        let n = self.n.max(1) as f64;
        format!(
            "shadow mahony-baro init_s {} judged {} d_rms {:.4} d_max {:.4} v_rms {:.4} v_max {:.4} v_3sigma {} bd {:.4} \
gated {} fused {} resets {} flags_lost {} identity_breaks {} d_max_pre_td {:.4} v_max_pre_td {:.4} v_3sigma_pre_td {} \
d_max_nodrift {:.4} air_judged {} v_3sigma_air {} air_v3_first_s {:.3} air_v3_last_s {:.3} air_v3_ratio_max {:.2} \
air_v3_within_2s {} air_v3_within_half_s {} liftoffs {} td_s {} d_td {} d_td_nodrift {} d_td2 {} d_td2_nodrift {} v_3sigma_pre_td_judged {}",
            self.init.map_or("none".to_string(), |(t, _)| format!("{:.3}", t as f64 * 1e-6)),
            self.n, (self.d2 / n).sqrt(), self.d_max, (self.v2 / n).sqrt(), self.v_max, self.v_3sigma, v.bias_d_mps2(),
            v.rejected(), v.fused(), v.resets(), self.flags_lost, self.identity_breaks, self.pre_td.0, self.pre_td.1,
            self.pre_td.2, self.d_max_nodrift, self.air_n, self.air_v3, self.air_v3_since.0, self.air_v3_since.1,
            self.air_v3_ratio, self.air_v3_2s, self.air_v3_half_s, self.liftoffs,
            self.td_us.map_or("none".to_string(), |t| format!("{:.3}", t as f64 * 1e-6)),
            self.d_td.map_or("none".to_string(), |d| format!("{:.4}", d.0)),
            self.d_td.map_or("none".to_string(), |d| format!("{:.4}", d.1)),
            self.d_td2.map_or("none".to_string(), |d| format!("{:.4}", d.0)),
            self.d_td2.map_or("none".to_string(), |d| format!("{:.4}", d.1)), self.pre_td_n
        )
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ShadowKind {
    MahonyBaro,
    Eskf,
}

trait Slot {
    fn feed(&mut self, sensors: &Sensors, out: &StepOut, truth: &Truth, drift_m: f64, ground: bool);
    fn line(&self) -> String;
}

impl Slot for Shadow {
    fn feed(&mut self, sensors: &Sensors, out: &StepOut, truth: &Truth, drift_m: f64, ground: bool) {
        Shadow::feed(self, sensors, out, truth, drift_m, ground);
    }
    fn line(&self) -> String {
        Shadow::line(self)
    }
}

fn tilt_err(a: [f64; 4], b: [f64; 4]) -> f64 {
    let z = |q: [f64; 4]| {
        let [w, x, y, zz] = q;
        [2.0 * (x * zz - w * y), 2.0 * (y * zz + w * x), 1.0 - 2.0 * (x * x + y * y)]
    };
    let (u, v) = (z(a), z(b));
    (u[0] * v[0] + u[1] * v[1] + u[2] * v[2]).clamp(-1.0, 1.0).acos()
}

fn yaw_of(q: [f64; 4]) -> f64 {
    let [w, x, y, z] = q;
    (2.0 * (x * y + w * z)).atan2(1.0 - 2.0 * (y * y + z * z))
}

fn wrap_pi(a: f64) -> f64 {
    (a + std::f64::consts::PI).rem_euclid(2.0 * std::f64::consts::PI) - std::f64::consts::PI
}

type TruthStep = (u64, [f64; 4], [f64; 3], [f64; 3], bool);

struct EskfShadow {
    est: Eskf,
    armed: bool,
    sim_origin: Origin,
    hist: std::collections::VecDeque<TruthStep>,
    dt_s: f64,
    last_t: Option<u64>,
    h_valid_s: f64,
    h_bad_s: f64,
    h_first_s: Option<f64>,
    h_worst: f64,
    ne_valid_s: f64,
    ne_out3_s: f64,
    ne_n: u64,
    ne_p2: f64,
    ne_pmax: f64,
    ne_vmax: f64,
    init: Option<(u64, f64)>,
    drift0: f64,
    v_n: u64,
    d2: f64,
    d_max: f64,
    d_max_nodrift: f64,
    vd2: f64,
    vd_max: f64,
    vd_3sigma: u64,
    pre_td_n: u64,
    pre_td_v3: u64,
    airborne: bool,
    landed: bool,
    t_n: u64,
    te2: f64,
    te_max: f64,
    tm2: f64,
    tm_max: f64,
    t_align: Option<u64>,
    split: [(u64, f64, f64); 2],
    te_now2: f64,
}

impl EskfShadow {
    fn new(tuning: &Tuning, env: &Env) -> Result<EskfShadow, String> {
        let mut t = *tuning;
        let f = env.magnetic_field_ned.v.ok_or("magnetic_field.ned is \"ask\"")?;
        t.nav_mag_declination_rad = f[1].atan2(f[0]) as f32;
        let est = Eskf::new(&t).map_err(|e| format!("Eskf: {e:?}"))?;
        Ok(EskfShadow { est, armed: false, sim_origin: Origin::from_env(env)?, hist: Default::default(), dt_s: 0.0, last_t: None,
            h_valid_s: 0.0, h_bad_s: 0.0, h_first_s: None, h_worst: 0.0, ne_valid_s: 0.0, ne_out3_s: 0.0, ne_n: 0, ne_p2: 0.0,
            ne_pmax: 0.0, ne_vmax: 0.0, init: None, drift0: 0.0, v_n: 0, d2: 0.0, d_max: 0.0, d_max_nodrift: 0.0, vd2: 0.0,
            vd_max: 0.0, vd_3sigma: 0, pre_td_n: 0, pre_td_v3: 0, airborne: false, landed: false, t_n: 0, te2: 0.0, te_max: 0.0,
            tm2: 0.0, tm_max: 0.0, t_align: None, split: [(0, 0.0, 0.0); 2], te_now2: 0.0 })
    }
}

impl Slot for EskfShadow {
    fn feed(&mut self, sensors: &Sensors, out: &StepOut, truth: &Truth, drift_m: f64, ground: bool) {
        self.est.set_armed(self.armed);
        self.armed = out.armed;
        let r = &sensors.imu1.reading;
        if !r.gyro_rads.iter().chain(&r.accel_mps2).all(|v| v.is_finite()) {
            return;
        }
        self.hist.push_back((truth.t_us, truth.attitude_quat, truth.velocity_mps, truth.position_m, ground));
        while self.hist.len() > 1_000 {
            self.hist.pop_front();
        }
        let nav = self.est.update(sensors);
        self.dt_s = self.last_t.map_or(0.0, |t| (nav.t_us.saturating_sub(t)) as f64 * 1e-6);
        self.last_t = Some(nav.t_us);
        let Some(&(_, q, v, p, h_ground)) = self.hist.iter().rev().find(|h| h.0 == nav.t_us) else { return };
        let dt = self.dt_s;
        let qe = nav.attitude_quat.map(f64::from);
        let sig = self.est.sigmas();
        if nav.valid.tilt {
            let (e, m) = (tilt_err(qe, q), tilt_err(out.nav.attitude_quat.map(f64::from), truth.attitude_quat));
            self.t_n += 1;
            self.te2 += e * e;
            self.te_max = self.te_max.max(e);
            self.tm2 += m * m;
            self.tm_max = self.tm_max.max(m);
            let t_al = *self.t_align.get_or_insert(nav.t_us);
            let k = usize::from(nav.t_us >= t_al + 5_000_000);
            self.split[k] = (self.split[k].0 + 1, self.split[k].1 + e * e, self.split[k].2 + m * m);
            let now = tilt_err(qe, truth.attitude_quat);
            self.te_now2 += now * now;
        }
        if nav.valid.heading {
            let e = wrap_pi(yaw_of(qe) - yaw_of(q)).abs();
            self.h_valid_s += dt;
            self.h_first_s.get_or_insert(nav.t_us as f64 * 1e-6);
            self.h_bad_s += if e > 15f64.to_radians() { dt } else { 0.0 };
            self.h_worst = self.h_worst.max(e);
        }
        if nav.valid.position_ne {
            let off = self.est.origin().map_or([0.0; 3], |o| ned_from_geo_m(&self.sim_origin, o.lat_e7, o.lon_e7, o.alt_mm));
            let pe = [f64::from(nav.position_m[0]) + off[0] - p[0], f64::from(nav.position_m[1]) + off[1] - p[1]];
            let ve = [f64::from(nav.velocity_mps[0]) - v[0], f64::from(nav.velocity_mps[1]) - v[1]];
            let out3 = pe[0].abs() > 3.0 * f64::from(sig.pos_m[0]) || pe[1].abs() > 3.0 * f64::from(sig.pos_m[1]) || ve[0].abs() > 3.0 * f64::from(sig.vel_mps[0]) || ve[1].abs() > 3.0 * f64::from(sig.vel_mps[1]);
            let h = pe[0].hypot(pe[1]);
            self.ne_valid_s += dt;
            self.ne_out3_s += if out3 { dt } else { 0.0 };
            self.ne_n += 1;
            self.ne_p2 += h * h;
            self.ne_pmax = self.ne_pmax.max(h);
            self.ne_vmax = self.ne_vmax.max(ve[0].hypot(ve[1]));
        }
        if self.init.is_none() && nav.valid.position_d {
            self.init = Some((nav.t_us, p[2]));
            self.drift0 = drift_m;
        }
        let Some((t0, d0)) = self.init else { return };
        if nav.t_us < t0 + SHADOW_SETTLE_US {
            return;
        }
        let ed = f64::from(nav.position_m[2]) - (p[2] - d0);
        let ev = f64::from(nav.velocity_mps[2]) - v[2];
        self.v_n += 1;
        self.d2 += ed * ed;
        self.d_max = self.d_max.max(ed.abs());
        self.d_max_nodrift = self.d_max_nodrift.max((ed + (drift_m - self.drift0)).abs());
        self.vd2 += ev * ev;
        self.vd_max = self.vd_max.max(ev.abs());
        self.vd_3sigma += u64::from(ev.abs() > 3.0 * f64::from(sig.vel_mps[2]));
        self.airborne |= !h_ground;
        self.landed |= self.airborne && h_ground;
        if !self.landed {
            self.pre_td_n += 1;
            self.pre_td_v3 += u64::from(ev.abs() > 3.0 * f64::from(sig.vel_mps[2]));
        }
    }

    fn line(&self) -> String {
        let s = self.est.stats();
        let rms = |sum: f64, n: u64| (sum / n.max(1) as f64).sqrt();
        let d = f64::to_degrees;
        format!(
            "shadow eskf hdg_valid_s {:.2} hdg_bad15_s {:.2} hdg_first_s {} hdg_worst_deg {:.2} ne_valid_s {:.2} ne_out3_s {:.2} \
ne_p_rms {:.3} ne_p_max {:.3} ne_v_max {:.3} init_s {} judged {} d_rms {:.4} d_max {:.4} d_max_nodrift {:.4} v_rms {:.4} v_max {:.4} \
v_3sigma {} v_3sigma_pre_td {} v_3sigma_pre_td_judged {} tilt_rms_deg {:.3} tilt_max_deg {:.3} mahony_tilt_rms_deg {:.3} mahony_tilt_max_deg {:.3} tilt_rms_first5_deg {:.3} \
mahony_tilt_rms_first5_deg {:.3} tilt_rms_after5_deg {:.3} mahony_tilt_rms_after5_deg {:.3} tilt_rms_vs_current_truth_deg {:.3} mag_refused {} \
screens {} gated {} resets_height {} resets_yaw {} resets_gps {} reinits {} yaw_aligned {} multi_job {}",
            self.h_valid_s, self.h_bad_s, self.h_first_s.map_or("none".to_string(), |t| format!("{t:.3}")), d(self.h_worst),
            self.ne_valid_s, self.ne_out3_s, rms(self.ne_p2, self.ne_n), self.ne_pmax, self.ne_vmax,
            self.init.map_or("none".to_string(), |(t, _)| format!("{:.3}", t as f64 * 1e-6)), self.v_n, rms(self.d2, self.v_n),
            self.d_max, self.d_max_nodrift, rms(self.vd2, self.v_n), self.vd_max, self.vd_3sigma, self.pre_td_v3, self.pre_td_n,
            d(rms(self.te2, self.t_n)), d(self.te_max), d(rms(self.tm2, self.t_n)), d(self.tm_max),
            d(rms(self.split[0].1, self.split[0].0)), d(rms(self.split[0].2, self.split[0].0)),
            d(rms(self.split[1].1, self.split[1].0)), d(rms(self.split[1].2, self.split[1].0)),
            d(rms(self.te_now2, self.t_n)), s.mag_refused, s.gps_e1s + s.gps_e3b,
            s.baro_gated + s.mag_gated + s.gps_pos_gated + s.gps_vel_gated, s.height_resets, s.yaw_resets, s.gps_resets,
            s.reinits, self.est.yaw_aligned(), if s.max_jobs_per_step > 1 { "yes" } else { "no" }
        )
    }
}

struct Steering {
    eskf: Eskf,
    info: Rc<StdCell<(f32, u32)>>,
}

impl Estimator for Steering {
    fn update(&mut self, sensors: &Sensors) -> NavState {
        let nav = self.eskf.update(sensors);
        let bg = self.eskf.biases().bg_rads;
        let (m, _) = self.info.get();
        let big = bg.iter().fold(m, |a, b| a.max(b.abs()));
        self.info.set((big, self.eskf.stats().reinits));
        nav
    }
    fn origin(&self) -> Option<fw_flight::gnc::GeoPoint> {
        self.eskf.origin()
    }
    fn set_armed(&mut self, armed: bool) {
        self.eskf.set_armed(armed);
    }
}

struct LabSteering {
    est: Contract<Ekf1>,
    info: Rc<StdCell<(f32, u32)>>,
}

impl Estimator for LabSteering {
    fn update(&mut self, sensors: &Sensors) -> NavState {
        let nav = self.est.update(sensors);
        let ekf = self.est.inner();
        let (m, _) = self.info.get();
        let big = ekf.gyro_bias_rads().iter().fold(m, |a, b| a.max(b.abs()));
        self.info.set((big, ekf.stats().recovered));
        nav
    }
    fn set_armed(&mut self, armed: bool) {
        self.est.set_armed(armed);
    }
}

struct Lab2Steering {
    est: Contract<Ekf2>,
    info: Rc<StdCell<(f32, u32)>>,
}

impl Estimator for Lab2Steering {
    fn update(&mut self, sensors: &Sensors) -> NavState {
        let nav = self.est.update(sensors);
        let ekf = self.est.inner();
        let (m, _) = self.info.get();
        let big = ekf.gyro_bias_rads().iter().fold(m, |a, b| a.max(b.abs()));
        self.info.set((big, ekf.stats().recovered));
        nav
    }
    fn set_armed(&mut self, armed: bool) {
        self.est.set_armed(armed);
    }
}

struct Lab3Steering {
    est: Contract<Ukf2>,
    info: Rc<StdCell<(f32, u32)>>,
}

impl Estimator for Lab3Steering {
    fn update(&mut self, sensors: &Sensors) -> NavState {
        let nav = self.est.update(sensors);
        let ukf = self.est.inner();
        let (m, _) = self.info.get();
        let big = ukf.gyro_bias_rads().iter().fold(m, |a, b| a.max(b.abs()));
        self.info.set((big, ukf.stats().recovered));
        nav
    }
    fn set_armed(&mut self, armed: bool) {
        self.est.set_armed(armed);
    }
}

enum SimCtl {
    Pid(Box<CascadedPid>),
    Lqr(Box<CtlContract<Lqr>>, Rc<StdCell<u32>>),
    Lqi(Box<CtlContract<Lqi>>, Rc<StdCell<u32>>),
    So3(Box<CtlContract<So3>>, Rc<StdCell<u32>>),
    Ladrc(Box<CtlContract<Ladrc>>, Rc<StdCell<u32>>),
    Indi(Box<CtlContract<Indi>>, Rc<StdCell<u32>>),
    Aindi(Box<CtlContract<AdaptiveIndi>>, Rc<StdCell<u32>>),
    Geol1(Box<CtlContract<GeoL1>>, Rc<StdCell<u32>>),
    Stsmc(Box<CtlContract<Stsmc>>, Rc<StdCell<u32>>),
    Empc(Box<CtlContract<Empc>>, Rc<StdCell<u32>>),
    Lmpc(Box<CtlContract<Lmpc>>, Rc<StdCell<u32>>),
}

impl SimCtl {
    fn new(tuning: &Tuning, fallbacks: &Rc<StdCell<u32>>) -> Self {
        let ref_n = fw_flight::hover_ref::Settings::DEFAULT.ref_n;
        let f = fallbacks.clone();
        match CONTROLLER.get().copied().unwrap_or(CtlKind::Pid) {
            CtlKind::Pid => SimCtl::Pid(Box::new(CascadedPid::new(tuning, IMU_RATE_HZ, ref_n))),
            CtlKind::Lqr => SimCtl::Lqr(Box::new(CtlContract::new(tuning, IMU_RATE_HZ, ref_n, Lqr::new())), f),
            CtlKind::Lqi => SimCtl::Lqi(Box::new(CtlContract::new(tuning, IMU_RATE_HZ, ref_n, Lqi::new())), f),
            CtlKind::So3 => SimCtl::So3(Box::new(CtlContract::new(tuning, IMU_RATE_HZ, ref_n, So3::new())), f),
            CtlKind::Ladrc => SimCtl::Ladrc(Box::new(CtlContract::new(tuning, IMU_RATE_HZ, ref_n, Ladrc::new())), f),
            CtlKind::Indi => SimCtl::Indi(Box::new(CtlContract::new(tuning, IMU_RATE_HZ, ref_n, Indi::new())), f),
            CtlKind::Aindi => SimCtl::Aindi(Box::new(CtlContract::new(tuning, IMU_RATE_HZ, ref_n, AdaptiveIndi::new())), f),
            CtlKind::Geol1 => SimCtl::Geol1(Box::new(CtlContract::new(tuning, IMU_RATE_HZ, ref_n, GeoL1::new())), f),
            CtlKind::Stsmc => SimCtl::Stsmc(Box::new(CtlContract::new(tuning, IMU_RATE_HZ, ref_n, Stsmc::new())), f),
            CtlKind::Empc => SimCtl::Empc(Box::new(CtlContract::new(tuning, IMU_RATE_HZ, ref_n, Empc::new())), f),
            CtlKind::Lmpc => SimCtl::Lmpc(Box::new(CtlContract::new(tuning, IMU_RATE_HZ, ref_n, Lmpc::new())), f),
        }
    }
}

impl Controller for SimCtl {
    fn update(&mut self, nav: &NavState, sp: &Setpoint, limited: &Saturation) -> Result<ThrustTorque, Refused> {
        match self {
            SimCtl::Pid(c) => c.update(nav, sp, limited),
            SimCtl::Lqr(c, n) => {
                let out = c.update(nav, sp, limited);
                n.set(c.fallbacks());
                out
            }
            SimCtl::Lqi(c, n) => {
                let out = c.update(nav, sp, limited);
                n.set(c.fallbacks());
                out
            }
            SimCtl::So3(c, n) => {
                let out = c.update(nav, sp, limited);
                n.set(c.fallbacks());
                out
            }
            SimCtl::Ladrc(c, n) => {
                let out = c.update(nav, sp, limited);
                n.set(c.fallbacks());
                out
            }
            SimCtl::Indi(c, n) => {
                let out = c.update(nav, sp, limited);
                n.set(c.fallbacks());
                INDI_MODEL_STEPS.store(c.law().model_steps(), std::sync::atomic::Ordering::Relaxed);
                INDI_MODEL_ENTRIES.store(c.law().model_entries(), std::sync::atomic::Ordering::Relaxed);
                out
            }
            SimCtl::Aindi(c, n) => {
                let out = c.update(nav, sp, limited);
                n.set(c.fallbacks());
                INDI_MODEL_STEPS.store(c.law().model_steps(), std::sync::atomic::Ordering::Relaxed);
                INDI_MODEL_ENTRIES.store(c.law().model_entries(), std::sync::atomic::Ordering::Relaxed);
                if let Ok(mut g) = AINDI_GAIN_RATIO.lock() {
                    *g = c.law().gain_ratio();
                }
                if let Ok(mut a) = AINDI_ADAPT_STEPS.lock() {
                    *a = c.law().adapt_steps();
                }
                out
            }
            SimCtl::Geol1(c, n) => {
                let out = c.update(nav, sp, limited);
                n.set(c.fallbacks());
                out
            }
            SimCtl::Stsmc(c, n) => {
                let out = c.update(nav, sp, limited);
                n.set(c.fallbacks());
                out
            }
            SimCtl::Empc(c, n) => {
                let out = c.update(nav, sp, limited);
                n.set(c.fallbacks());
                out
            }
            SimCtl::Lmpc(c, n) => {
                let out = c.update(nav, sp, limited);
                n.set(c.fallbacks());
                if let Ok(mut u) = LMPC_UNCONVERGED.lock() {
                    *u = c.law().unconverged();
                }
                if let Ok(mut r) = LMPC_RESIDUAL.lock() {
                    *r = c.law().residual_nm();
                }
                out
            }
        }
    }
    fn reset(&mut self) {
        match self {
            SimCtl::Pid(c) => c.reset(),
            SimCtl::Lqr(c, _) => c.reset(),
            SimCtl::Lqi(c, _) => c.reset(),
            SimCtl::So3(c, _) => c.reset(),
            SimCtl::Ladrc(c, _) => c.reset(),
            SimCtl::Indi(c, _) => c.reset(),
            SimCtl::Aindi(c, _) => c.reset(),
            SimCtl::Geol1(c, _) => c.reset(),
            SimCtl::Stsmc(c, _) => c.reset(),
            SimCtl::Empc(c, _) => c.reset(),
            SimCtl::Lmpc(c, _) => c.reset(),
        }
    }
    fn set_speed_limit_xy(&mut self, speed_mps: f32) {
        match self {
            SimCtl::Pid(c) => c.set_speed_limit_xy(speed_mps),
            SimCtl::Lqr(c, _) => c.set_speed_limit_xy(speed_mps),
            SimCtl::Lqi(c, _) => c.set_speed_limit_xy(speed_mps),
            SimCtl::So3(c, _) => c.set_speed_limit_xy(speed_mps),
            SimCtl::Ladrc(c, _) => c.set_speed_limit_xy(speed_mps),
            SimCtl::Indi(c, _) => c.set_speed_limit_xy(speed_mps),
            SimCtl::Aindi(c, _) => c.set_speed_limit_xy(speed_mps),
            SimCtl::Geol1(c, _) => c.set_speed_limit_xy(speed_mps),
            SimCtl::Stsmc(c, _) => c.set_speed_limit_xy(speed_mps),
            SimCtl::Empc(c, _) => c.set_speed_limit_xy(speed_mps),
            SimCtl::Lmpc(c, _) => c.set_speed_limit_xy(speed_mps),
        }
    }
    fn set_gains(&mut self, gains: &Gains) {
        match self {
            SimCtl::Pid(c) => c.set_gains(gains),
            SimCtl::Lqr(c, _) => c.set_gains(gains),
            SimCtl::Lqi(c, _) => c.set_gains(gains),
            SimCtl::So3(c, _) => c.set_gains(gains),
            SimCtl::Ladrc(c, _) => c.set_gains(gains),
            SimCtl::Indi(c, _) => c.set_gains(gains),
            SimCtl::Aindi(c, _) => c.set_gains(gains),
            SimCtl::Geol1(c, _) => c.set_gains(gains),
            SimCtl::Stsmc(c, _) => c.set_gains(gains),
            SimCtl::Empc(c, _) => c.set_gains(gains),
            SimCtl::Lmpc(c, _) => c.set_gains(gains),
        }
    }
    fn set_thrust_ref(&mut self, weight_ref_n: f32, pilot_thrust_max_g: f32) {
        match self {
            SimCtl::Pid(c) => c.set_thrust_ref(weight_ref_n, pilot_thrust_max_g),
            SimCtl::Lqr(c, _) => c.set_thrust_ref(weight_ref_n, pilot_thrust_max_g),
            SimCtl::Lqi(c, _) => c.set_thrust_ref(weight_ref_n, pilot_thrust_max_g),
            SimCtl::So3(c, _) => c.set_thrust_ref(weight_ref_n, pilot_thrust_max_g),
            SimCtl::Ladrc(c, _) => c.set_thrust_ref(weight_ref_n, pilot_thrust_max_g),
            SimCtl::Indi(c, _) => c.set_thrust_ref(weight_ref_n, pilot_thrust_max_g),
            SimCtl::Aindi(c, _) => c.set_thrust_ref(weight_ref_n, pilot_thrust_max_g),
            SimCtl::Geol1(c, _) => c.set_thrust_ref(weight_ref_n, pilot_thrust_max_g),
            SimCtl::Stsmc(c, _) => c.set_thrust_ref(weight_ref_n, pilot_thrust_max_g),
            SimCtl::Empc(c, _) => c.set_thrust_ref(weight_ref_n, pilot_thrust_max_g),
            SimCtl::Lmpc(c, _) => c.set_thrust_ref(weight_ref_n, pilot_thrust_max_g),
        }
    }
    fn attitude_setpoint_quat(&self) -> [f32; 4] {
        match self {
            SimCtl::Pid(c) => c.attitude_setpoint_quat(),
            SimCtl::Lqr(c, _) => c.attitude_setpoint_quat(),
            SimCtl::Lqi(c, _) => c.attitude_setpoint_quat(),
            SimCtl::So3(c, _) => c.attitude_setpoint_quat(),
            SimCtl::Ladrc(c, _) => c.attitude_setpoint_quat(),
            SimCtl::Indi(c, _) => c.attitude_setpoint_quat(),
            SimCtl::Aindi(c, _) => c.attitude_setpoint_quat(),
            SimCtl::Geol1(c, _) => c.attitude_setpoint_quat(),
            SimCtl::Stsmc(c, _) => c.attitude_setpoint_quat(),
            SimCtl::Empc(c, _) => c.attitude_setpoint_quat(),
            SimCtl::Lmpc(c, _) => c.attitude_setpoint_quat(),
        }
    }
    fn set_rotor_hz(&mut self, f1_hz: [Option<f32>; LINES], on: bool) {
        match self {
            SimCtl::Pid(c) => c.set_rotor_hz(f1_hz, on),
            SimCtl::Lqr(c, _) => c.set_rotor_hz(f1_hz, on),
            SimCtl::Lqi(c, _) => c.set_rotor_hz(f1_hz, on),
            SimCtl::So3(c, _) => c.set_rotor_hz(f1_hz, on),
            SimCtl::Ladrc(c, _) => c.set_rotor_hz(f1_hz, on),
            SimCtl::Indi(c, _) => c.set_rotor_hz(f1_hz, on),
            SimCtl::Aindi(c, _) => c.set_rotor_hz(f1_hz, on),
            SimCtl::Geol1(c, _) => c.set_rotor_hz(f1_hz, on),
            SimCtl::Stsmc(c, _) => c.set_rotor_hz(f1_hz, on),
            SimCtl::Empc(c, _) => c.set_rotor_hz(f1_hz, on),
            SimCtl::Lmpc(c, _) => c.set_rotor_hz(f1_hz, on),
        }
    }
    fn rate_log(&self) -> RateLog {
        match self {
            SimCtl::Pid(c) => c.rate_log(),
            SimCtl::Lqr(c, _) => c.rate_log(),
            SimCtl::Lqi(c, _) => c.rate_log(),
            SimCtl::So3(c, _) => c.rate_log(),
            SimCtl::Ladrc(c, _) => c.rate_log(),
            SimCtl::Indi(c, _) => c.rate_log(),
            SimCtl::Aindi(c, _) => c.rate_log(),
            SimCtl::Geol1(c, _) => c.rate_log(),
            SimCtl::Stsmc(c, _) => c.rate_log(),
            SimCtl::Empc(c, _) => c.rate_log(),
            SimCtl::Lmpc(c, _) => c.rate_log(),
        }
    }
}

#[derive(Default)]
struct Info3 {
    off_us: u64,
    stats: EskfStats,
    vert_reinits: u32,
    skipped: u32,
    ring_dropped: u32,
    corrected: u32,
    origin: Option<fw_flight::gnc::GeoPoint>,
    latch_t_us: Option<u64>,
    align_t_us: Option<u64>,
    track: [(u64, f64, f64); 3],
    bias_max: f32,
    bias_max_t_us: u64,
    bias_max_axis: usize,
    bias_by_s: Vec<(u64, [f32; 3])>,
    hm_inject_t_us: Option<u64>,
}

struct Mix3 {
    mix: SteerMix<'static, RING>,
    info: Rc<RefCell<Info3>>,
    inject: Option<(u64, f32)>,
    hold: Option<(u64, f32)>,
    last_yaw: Option<f32>,
}

impl Estimator for Mix3 {
    fn update(&mut self, sensors: &Sensors) -> NavState {
        if let Some((_, rad)) = self.inject.filter(|(at, _)| sensors.imu1.t_us >= *at) {
            self.mix.sim_rotate_yaw(rad);
            self.inject = None;
            let mut i = self.info.borrow_mut();
            i.hm_inject_t_us = Some(sensors.imu1.t_us.saturating_sub(i.off_us));
        }
        if let (Some((at, rad)), Some(yaw)) = (self.hold, self.last_yaw)
            && sensors.imu1.t_us >= at
        {
            let truth = f64::from_bits(TRUTH_YAW.load(std::sync::atomic::Ordering::Relaxed));
            self.mix.sim_rotate_yaw(wrap_pi(truth + f64::from(rad) - f64::from(yaw)) as f32);
        }
        let nav = self.mix.update(sensors);
        self.last_yaw = Some(yaw_of(nav.attitude_quat.map(f64::from)) as f32);
        let steer = self.mix.steer();
        let core = steer.core();
        let mut i = self.info.borrow_mut();
        let t = nav.t_us.saturating_sub(i.off_us);
        i.stats = *core.stats();
        i.vert_reinits = self.mix.vert().stats().reinits;
        i.skipped = steer.skipped();
        i.ring_dropped = steer.ring_dropped();
        if steer.corrected() != i.corrected {
            i.corrected = steer.corrected();
            let tr = steer.tracking();
            for (k, x) in [tr.att_rad, tr.vel_mps, tr.pos_m].into_iter().enumerate() {
                let x = f64::from(x);
                let a = i.track[k];
                i.track[k] = (a.0 + 1, a.1 + x * x, a.2.max(x));
            }
        }
        if i.latch_t_us.is_none() && core.events().any(|e| e.src == code::YAW_RESET && e.ok == code::GATED) {
            i.latch_t_us = Some(t);
        }
        let gated = core.events().filter(|e| e.ok == code::GATED && matches!(e.src, 0..=3 | 12)).fold(0u32, |m, e| m | 1 << e.src);
        GATED_STEP.store(gated, std::sync::atomic::Ordering::Relaxed);
        if i.align_t_us.is_none() && i.stats.yaw_aligns > 0 {
            i.align_t_us = Some(t);
        }
        let bg = core.biases().bg_rads;
        for (k, b) in bg.iter().enumerate() {
            if b.abs() > i.bias_max {
                i.bias_max = b.abs();
                i.bias_max_t_us = nav.t_us;
                i.bias_max_axis = k;
            }
        }
        match i.bias_by_s.last_mut() {
            Some(l) if l.0 == nav.t_us / 1_000_000 => l.1 = bg,
            _ => i.bias_by_s.push((nav.t_us / 1_000_000, bg)),
        }
        i.origin = self.mix.origin();
        nav
    }
    fn origin(&self) -> Option<fw_flight::gnc::GeoPoint> {
        self.mix.origin()
    }
    fn set_armed(&mut self, armed: bool) {
        self.mix.set_armed(armed);
    }
}

type ErrorRow = (u64, Option<f64>, Option<f64>, Option<f64>, f64);

struct Ext {
    info: Rc<RefCell<Info3>>,
    sim_origin: Origin,
    hdg: (u64, f64, f64),
    ne: (u64, f64, f64),
    hdg_flag_steps: u64,
    ne_flag_steps: u64,
    steps: u64,
    rows: Vec<ErrorRow>,
    ne_prev: bool,
    ne_drops: Vec<(u64, bool)>,
}

#[derive(Default)]
struct Steer {
    t0: Option<u64>,
    tilt: [(u64, f64, f64); 2],
    prev: Option<[u16; 4]>,
    dm2: f64,
    dm_n: u64,
    hist: Vec<(u64, f64)>,
    t_arm: Option<u64>,
    yaw_max: f64,
    ext: Option<Ext>,
}

impl Steer {
    fn feed(&mut self, out: &StepOut, truth: &Truth) {
        if out.armed && self.t_arm.is_none() {
            self.t_arm = Some(out.t_us);
        }
        if let Some(x) = self.ext.as_mut() {
            x.steps += 1;
            let v = &out.nav.valid;
            let tilt = v.tilt.then(|| tilt_err(out.nav.attitude_quat.map(f64::from), truth.attitude_quat));
            let hdg = v.heading.then(|| wrap_pi(yaw_of(out.nav.attitude_quat.map(f64::from)) - yaw_of(truth.attitude_quat)).abs());
            let ne = v.position_ne.then(|| {
                let off = x.info.borrow().origin.map_or([0.0; 3], |o| ned_from_geo_m(&x.sim_origin, o.lat_e7, o.lon_e7, o.alt_mm));
                let pe = [f64::from(out.nav.position_m[0]) + off[0] - truth.position_m[0],
                    f64::from(out.nav.position_m[1]) + off[1] - truth.position_m[1]];
                pe[0].hypot(pe[1])
            });
            if let Some(h) = hdg {
                x.hdg = (x.hdg.0 + 1, x.hdg.1 + h * h, x.hdg.2.max(h));
            }
            if let Some(h) = ne {
                x.ne = (x.ne.0 + 1, x.ne.1 + h * h, x.ne.2.max(h));
            }
            x.hdg_flag_steps += u64::from(v.heading);
            x.ne_flag_steps += u64::from(v.position_ne);
            if v.position_ne != x.ne_prev {
                x.ne_drops.push((out.t_us, v.position_ne));
                x.ne_prev = v.position_ne;
            }
            let z = truth.attitude_quat;
            let truth_tilt = (1.0 - 2.0 * (z[1] * z[1] + z[2] * z[2])).clamp(-1.0, 1.0).acos();
            x.rows.push((out.t_us, tilt, hdg, ne, truth_tilt));
        }
        if out.nav.valid.tilt {
            let e = tilt_err(out.nav.attitude_quat.map(f64::from), truth.attitude_quat);
            let t0 = *self.t0.get_or_insert(out.t_us);
            let k = usize::from(out.t_us >= t0 + 5_000_000);
            self.hist.push((out.t_us, e));
            self.yaw_max = self.yaw_max.max(wrap_pi(yaw_of(out.nav.attitude_quat.map(f64::from)) - yaw_of(truth.attitude_quat)).abs());
            let t = &mut self.tilt[k];
            *t = (t.0 + 1, t.1 + e * e, t.2.max(e));
        }
        let now = out.motors.throttles().map(|t| t.map(|x| x.level()));
        if let (Some(p), Some(n)) = (self.prev, now) {
            for i in 0..4 {
                let d = f64::from(n[i]) - f64::from(p[i]);
                self.dm2 += d * d;
                self.dm_n += 1;
            }
        }
        self.prev = now;
    }

    fn line(&self, cfg: SteerCfg, info: Option<(f32, u32)>, t_lo: Option<u64>, windows: &[(u64, u64)]) -> String {
        let d = f64::to_degrees;
        let rms = |t: (u64, f64, f64)| d((t.1 / t.0.max(1) as f64).sqrt());
        let (bias, reinits) = info.unwrap_or((0.0, 0));
        let est = match cfg.est {
            EstKind::Mahony => "mahony",
            EstKind::MahonyBaro => "mahony-baro",
            EstKind::Eskf1 => "eskf1",
            EstKind::Eskf2 => "eskf2",
            EstKind::Eskf3 => "eskf3",
            EstKind::Ekf1 => "ekf1",
            EstKind::Ekf2 => "ekf2",
            EstKind::Ukf2 => "ukf2",
        };
        let w: Vec<f64> = match (self.t_arm, t_lo) {
            (Some(a), Some(l)) => self.hist.iter().filter(|(t, _)| *t >= a && *t <= l + 3_000_000).map(|h| h.1).collect(),
            _ => Vec::new(),
        };
        let to_rms = d((w.iter().map(|e| e * e).sum::<f64>() / w.len().max(1) as f64).sqrt());
        let to_max = d(w.iter().copied().fold(0.0, f64::max));
        let mut text = format!(
            "steer {est} tilt_rms_first5_deg {:.4} tilt_max_first5_deg {:.4} tilt_rms_after_deg {:.4} tilt_max_after_deg {:.4} \
tilt_n_first5 {} tilt_n_after {} bias_max_dps {:.4} motor_dlevel_rms {:.4} motor_dlevel_n {} reinits {} takeoff_rms_deg {:.4} takeoff_max_deg {:.4} takeoff_n {} yaw_diff_max_deg {:.3}",
            rms(self.tilt[0]), d(self.tilt[0].2), rms(self.tilt[1]), d(self.tilt[1].2), self.tilt[0].0, self.tilt[1].0,
            d(f64::from(bias)), (self.dm2 / self.dm_n.max(1) as f64).sqrt(), self.dm_n, reinits, to_rms, to_max, w.len(), d(self.yaw_max)
        );
        if let Some(x) = &self.ext {
            let i = x.info.borrow();
            let s = &i.stats;
            let rms3 = |t: (u64, f64, f64)| (t.1 / t.0.max(1) as f64).sqrt();
            let tr = |k: usize, unit: fn(f64) -> f64| (unit(rms3(i.track[k])), unit(i.track[k].2));
            let (a_rms, a_max) = tr(0, f64::to_degrees);
            let (v_rms, v_max) = tr(1, |x| x);
            let (p_rms, p_max) = tr(2, |x| x);
            let secs = |t: Option<u64>| t.map_or("none".to_string(), |t| format!("{:.2}", t as f64 * 1e-6));
            let all: Vec<f64> = x.rows.iter().filter_map(|r| r.1).collect();
            let tmax = d(all.iter().copied().fold(0.0, f64::max));
            let trms = d((all.iter().map(|e| e * e).sum::<f64>() / all.len().max(1) as f64).sqrt());
            let airborne = match (i.align_t_us, t_lo) {
                (Some(a), Some(l)) => if a > l { "yes" } else { "no" },
                (Some(_), None) => "no",
                _ => "n/a",
            };
            let after: Vec<f64> = i.align_t_us.map_or(Vec::new(), |a| {
                x.rows.iter().filter(|r| r.0 >= a && r.0 < a + 5_000_000).filter_map(|r| r.1).collect()
            });
            let edges: Vec<String> = x.ne_drops.iter().take(8).map(|(t, v)| format!("{:.1}:{}", *t as f64 * 1e-6, if *v { "T" } else { "F" })).collect();
            let bias_at: Vec<String> = [1u64, 2, 3, 5, 10, 20, 40, 60, 62, 65, 70, 80]
                .iter()
                .filter_map(|&b| i.bias_by_s.iter().find(|e| e.0 == b))
                .map(|e| format!("{}:{:.2}/{:.2}/{:.2}", e.0, d(f64::from(e.1[0])), d(f64::from(e.1[1])), d(f64::from(e.1[2]))))
                .collect();
            text += &format!(
                " | bias_max_board_s {:.2} bias_max_axis {} scenario_start_board_s {:.2} bias_dps_xyz_by_board_s {} out_att_track_rms_deg {a_rms:.4} out_att_track_max_deg {a_max:.4} out_vel_track_rms {v_rms:.4} out_vel_track_max {v_max:.4} \
out_pos_track_rms {p_rms:.4} out_pos_track_max {p_max:.4} corrections {} skipped {} ring_dropped {} yaw_aligns {} yaw_align_s {} \
align_airborne {airborne} tilt_5s_after_align_rms_deg {:.4} tilt_5s_after_align_max_deg {:.4} yaw_resets {} gps_pos_fused {} gps_resets {} \
reinits {} vert_reinits {} latch {} latch_s {} tilt_all_rms_deg {trms:.4} tilt_all_max_deg {tmax:.4} hdg_rms_deg {:.4} hdg_max_deg {:.4} hdg_flag_steps {} \
ne_rms_m {:.4} ne_max_m {:.4} ne_flag_steps {} steps {} ne_flag_edges {}",
                i.bias_max_t_us as f64 * 1e-6, ["x", "y", "z"][i.bias_max_axis], i.off_us as f64 * 1e-6, bias_at.join(","),
                i.corrected, i.skipped, i.ring_dropped, s.yaw_aligns, secs(i.align_t_us),
                d((after.iter().map(|e| e * e).sum::<f64>() / after.len().max(1) as f64).sqrt()), d(after.iter().copied().fold(0.0, f64::max)),
                s.yaw_resets, s.gps_pos_fused, s.gps_resets, s.reinits, i.vert_reinits,
                if i.latch_t_us.is_some() { "yes" } else { "no" }, secs(i.latch_t_us),
                d(rms3(x.hdg)), d(x.hdg.2), x.hdg_flag_steps, rms3(x.ne), x.ne.2, x.ne_flag_steps, x.steps,
                if edges.is_empty() { "none".to_string() } else { edges.join(",") }
            );
            for &(a, b) in windows {
                let r: Vec<_> = x.rows.iter().filter(|r| r.0 >= a && r.0 < b).collect();
                let tl: Vec<f64> = r.iter().filter_map(|r| r.1).collect();
                let hl: Vec<f64> = r.iter().filter_map(|r| r.2).collect();
                let nl: Vec<f64> = r.iter().filter_map(|r| r.3).collect();
                let mx = |v: &[f64]| v.iter().copied().fold(0.0, f64::max);
                let rm = |v: &[f64]| (v.iter().map(|e| e * e).sum::<f64>() / v.len().max(1) as f64).sqrt();
                text += &format!(
                    "\nwindow {:.2}-{:.2} s tilt_rms_deg {:.4} tilt_max_deg {:.4} tilt_n {} truth_tilt_max_deg {:.3} hdg_max_deg {:.3} hdg_n {} ne_rms_m {:.4} ne_max_m {:.4} ne_n {}",
                    a as f64 * 1e-6, b as f64 * 1e-6, d(rm(&tl)), d(mx(&tl)), tl.len(),
                    d(r.iter().map(|r| r.4).fold(0.0, f64::max)), d(mx(&hl)), hl.len(), rm(&nl), mx(&nl), nl.len()
                );
            }
        }
        text
    }
}

struct World {
    plant: Plant,
    backend: NativeBackend,
    imu1: ImuModel,
    imu2: ImuModel,
    slow: SlowSensors,
    wind_ned_mps: [f64; 3],
    disturb: Option<Disturb>,
    mass: f64,
    origin_alt: f64,
    wind_now: [f64; 3],
    accel_now: [f64; 3],
    dump: Option<[String; 3]>,
}

fn disturb_baro(world: &mut World, truth: &Truth, baro: Option<&mut fw_core::sample::BaroSample>) {
    let (Some(d), Some(b)) = (world.disturb.as_mut(), baro) else { return };
    if !d.baro_active() {
        return;
    }
    let w = world.wind_now;
    let air = (truth.velocity_mps[0] - w[0]).hypot(truth.velocity_mps[1] - w[1]);
    let f = world.accel_now[0].hypot(world.accel_now[1]);
    let e = d.baro_error_m(air, f, !truth.on_ground);
    let total = e + d.baro_extra_m(b.t_us, !truth.on_ground);
    let h = world.origin_alt - truth.position_m[2];
    let dp = world.slow.baro.isa_pa(h + total) - world.slow.baro.isa_pa(h);
    b.reading.pressure_pa += dp as f32;
    if let Some(dump) = world.dump.as_mut() {
        dump[2].push_str(&format!("{},{},{}\n", b.t_us, e, air));
    }
}

fn dump_rows(world: &mut World, truth: &Truth, baro: Option<&fw_core::sample::BaroSample>, gnss: Option<&fw_core::sample::GnssSample>) {
    let Some(dump) = world.dump.as_mut() else { return };
    let (p, v) = (truth.position_m, truth.velocity_mps);
    if let Some(b) = baro {
        dump[0].push_str(&format!("{},{},{},{},{}\n", truth.t_us, b.t_us, b.reading.pressure_pa, b.reading.temperature_c, p[2]));
    }
    if let Some(g) = gnss {
        let r = &g.reading;
        let vel = r.vel_ned_mm_s.unwrap_or([i32::MIN; 3]);
        dump[1].push_str(&format!("{},{},{},{},{},{},{},{},{},{},{},{},{},{}\n", truth.t_us, g.t_us, r.lat_e7.unwrap_or(0), r.lon_e7.unwrap_or(0),
            r.alt_mm.unwrap_or(0), vel[0], vel[1], vel[2], p[0], p[1], p[2], v[0], v[1], v[2]));
    }
}

fn row_at(script: &[RcRow], t_us: u64) -> RcRow {
    *script.iter().rfind(|r| r.t_us <= t_us).unwrap_or(&script[0])
}

fn sample(truth: &Truth, out: &StepOut, baro_drift_m: f64) -> Sample {
    let (sp_quat, sp_heading_rate_rads) = match out.setpoint {
        Setpoint::Attitude { attitude_quat, heading_rate_rads, .. } => (attitude_quat.map(f64::from), f64::from(heading_rate_rads)),
        _ => ([1.0, 0.0, 0.0, 0.0], 0.0),
    };
    let flags = out.allocation.map(|a| {
        let s = a.saturation;
        u8::from(s.roll) | u8::from(s.pitch) << 1 | u8::from(s.yaw) << 2 | u8::from(s.thrust_low) << 3
            | u8::from(s.thrust_high) << 4
    });
    let target_d_m = match out.setpoint {
        Setpoint::Altitude { down_m, .. } => f64::from(down_m),
        Setpoint::Position { position_m, .. } => f64::from(position_m[2]),
        _ => f64::NAN,
    };
    let pos_target_ne_m = match out.setpoint {
        Setpoint::Position { position_m, .. } => [f64::from(position_m[0]), f64::from(position_m[1])],
        _ => [f64::NAN; 2],
    };
    let position_covered = out.nav.valid.covers(
        &Setpoint::Position { position_m: [0.0; 3], velocity_mps: [0.0; 3], heading_rad: 0.0, heading_rate_rads: 0.0, accel_d_mps2: 0.0, accel_ne_mps2: [0.0; 2] }.requires());
    let mut logged: Vec<f32> = [out.nav.attitude_quat.as_slice(), &out.nav.rates_rads, &out.nav.velocity_mps, &out.nav.position_m].concat();
    match out.setpoint {
        Setpoint::Attitude { attitude_quat, heading_rate_rads, thrust_n } => {
            logged.extend(attitude_quat);
            logged.extend([heading_rate_rads, thrust_n]);
        }
        Setpoint::Altitude { attitude_quat, heading_rate_rads, down_m, velocity_d_mps } => {
            logged.extend(attitude_quat);
            logged.extend([heading_rate_rads, down_m, velocity_d_mps]);
        }
        Setpoint::Position { position_m, velocity_mps, heading_rad, heading_rate_rads, .. } => {
            logged.extend(position_m);
            logged.extend(velocity_mps);
            logged.extend([heading_rad, heading_rate_rads]);
            logged.extend(out.attitude_sp_quat);
        }
        _ => {}
    }
    if let Ok(d) = out.demand {
        logged.push(d.thrust_n);
        logged.extend(d.torque_nm);
    }
    Sample {
        t_us: truth.t_us,
        truth_quat: truth.attitude_quat,
        truth_rates_rads: truth.rates_rads,
        truth_accel_mps2: truth.accel_mps2,
        nav_quat: out.nav.attitude_quat.map(f64::from),
        sp_quat,
        sp_heading_rate_rads,
        armed: out.armed,
        flags,
        truth_pos_m: truth.position_m,
        truth_vel_mps: truth.velocity_mps,
        on_ground: truth.on_ground,
        settling: truth.settling,
        reaction: truth.reaction,
        selected: mode_code(out.selected),
        mode: mode_code(out.mode),
        vel_d_valid: out.nav.valid.velocity_d,
        pos_d_valid: out.nav.valid.position_d,
        nav_d_m: f64::from(out.nav.position_m[2]),
        target_d_m,
        thrust_n: out.demand.map_or(0.0, |d| f64::from(d.thrust_n)),
        finite: logged.iter().all(|x| x.is_finite()),
        baro_drift_m,
        nav_ne_m: [f64::from(out.nav.position_m[0]), f64::from(out.nav.position_m[1])],
        pos_target_ne_m,
        position_covered,
        attitude_sp_quat: out.attitude_sp_quat.map(f64::from),
        rate_sp_rads: out.rate.target_rads.map(f64::from),
        rate_i_nm: out.rate.i_nm.map(f64::from),
    }
}

#[derive(Default)]
struct Faults {
    gnss_prev: Option<fw_core::sample::GnssSample>,
    mag_stuck: Option<[f32; 3]>,
}

impl Faults {
    fn apply(&mut self, sc: &Scenario, t_us: i64, height_m: f64, s: &mut Sensors) {
        let within = |w: &[(u64, u64)]| t_us >= 0 && w.iter().any(|&(from, to)| t_us as u64 >= from && (t_us as u64) < to);
        if within(&sc.gnss_lost) {
            s.gnss = None;
        } else if let Some(g) = s.gnss.as_mut() {
            match self.gnss_prev.as_ref().filter(|_| within(&sc.gnss_hold)) {
                Some(prev) => {
                    g.reading.lat_e7 = prev.reading.lat_e7;
                    g.reading.lon_e7 = prev.reading.lon_e7;
                    g.reading.alt_mm = prev.reading.alt_mm;
                    g.reading.speed_mm_s = Some(0);
                    g.reading.vel_ned_mm_s = g.reading.vel_ned_mm_s.map(|_| [0; 3]);
                }
                None if within(&sc.gnss_hold) => {}
                None => self.gnss_prev = Some(*g),
            }
            if let Some(GnssJump { at_us: at, north_east_m: [n, e] }) = sc.gnss_jump.filter(|j| t_us >= 0 && t_us as u64 >= j.at_us) {
                let _ = at;
                if let (Some(la), Some(lo)) = (g.reading.lat_e7.as_mut(), g.reading.lon_e7.as_mut()) {
                    let lat = *la as f64 * 1e-7;
                    let r = 6_378_137.0;
                    *la += (n / r * 180.0 / std::f64::consts::PI * 1e7).round() as i32;
                    *lo += (e / (r * lat.to_radians().cos()) * 180.0 / std::f64::consts::PI * 1e7).round() as i32;
                }
            }
        }
        if let (Some(f), Some(m)) = (sc.mag_fault, s.mag.as_mut())
            && t_us >= f.from_us
        {
            match f.kind {
                MagFaultKind::Rotate if f.below_m.is_none_or(|b| height_m < b) => {
                    let (a, b) = ((f.axis + 1) % 3, (f.axis + 2) % 3);
                    let ang = match f.rate_rad_s {
                        None => f.deg_rad,
                        Some(r) => f.deg_rad.signum() * (r * (t_us - f.from_us) as f64 * 1e-6).min(f.deg_rad.abs()),
                    };
                    let (sn, cs) = (ang.sin() as f32, ang.cos() as f32);
                    let v = m.reading.field_ut;
                    m.reading.field_ut[a] = cs * v[a] - sn * v[b];
                    m.reading.field_ut[b] = sn * v[a] + cs * v[b];
                }
                MagFaultKind::Rotate => {}
                MagFaultKind::Stuck => m.reading.field_ut = *self.mag_stuck.get_or_insert(m.reading.field_ut),
            }
        }
    }
}

#[allow(clippy::too_many_arguments, reason = "the tick loop takes the flight step, the world and each optional rig (pilot, log, shadow, steer) as its own argument so each is borrowed mutably on its own")]
fn run<E: Estimator, C: Controller, A: Allocator>(
    mut flight: Flight<E, C, A>,
    world: &mut World,
    scenario: &Scenario,
    mut pilot: Option<&mut Pilot>,
    ticks: u64,
    log: &mut Log,
    mut shadow: Option<&mut (dyn Slot + 'static)>,
    mut steer: Option<&mut Steer>,
    preroll_ticks: u64,
) -> (u64, u64, Trace, Vec<HoStep>) {
    let mut ho: Vec<HoStep> = Vec::new();
    let mut newest = (0, MotorCommand::STOP);
    let mut levels = [0u16; 4];
    let mut pending: Option<RcSample> = None;
    let mut trace = Trace::default();
    let mut drift0: Option<f64> = None;
    let mut mode_log = ModeLog::new();
    MSN.with(|m| *m.borrow_mut() = MsnRec::default());
    let mut msvc = fw_core::mission::MissionService::new();
    let (mut up_next, mut hb_last, mut cmd_next) = (0usize, None, 0usize);
    let mut gdn_in: Option<fw_core::mission::GdnTargets> = None;
    let (mut t_hold1, mut t_start1, mut t_done, mut t_ret1) = (None::<u64>, None::<u64>, None::<u64>, None::<u64>);
    let (mut st_prev, mut leg_prev) = (0u8, None::<u8>);
    let (bvolts, bc) = (&scenario.battery.volts, &scenario.battery.config_any);
    let bcfg = fw_core::battery::Config { cells: bc[0] as i32, low_cell_v: bc[1] as f32, crt_cell_v: bc[2] as f32, timer_s: bc[3] as i32, act: bc[4] as i32 };
    let mut bmon = fw_core::battery::Monitor::new();
    let (mut bnext, mut bcell, mut barmed) = (0u64, 0u8, false);
    let volts_at = |t: u64| -> f64 {
        let i = bvolts.partition_point(|r| r.t_us <= t);
        if i == 0 { return bvolts[0].volts_v; }
        if i == bvolts.len() { return bvolts[i - 1].volts_v; }
        let (a, b) = (bvolts[i - 1], bvolts[i]);
        a.volts_v + (b.volts_v - a.volts_v) * (t - a.t_us) as f64 / (b.t_us - a.t_us) as f64
    };
    let mut flight_steps: u64 = 0;
    let mut esc_since_us: u64 = 0;
    let mut ran = 0;
    let mut faults = Faults::default();
    let (mut phase_baro_lost, mut phase_gnss_lost) = (false, false);
    let mut touched = false;
    let mut contact = false;
    let off = preroll_ticks * TICK_US;
    flight.set_notch(MOTOR_POLES);
    if let Some(&v) = PILOT_SPEED.get() {
        assert!(flight.set_pilot_speed_xy(v), "--pilot-speed {v} refused by Flight::set_pilot_speed_xy");
    }
    if preroll_ticks > 0 {
        let mut pinned = world.backend.truth().clone();
        let row = row_at(&scenario.rc_script, 0);
        let mut pending: Option<RcSample> = None;
        let mut contact = false;
        let (period, source) = if scenario.receiver { (RX_TICKS, RcSource::Receiver) } else { (RC_TICKS, RcSource::Crsf) };
        for k in 1..=preroll_ticks {
            pinned.t_us = k * TICK_US;
            world.slow.tick(&pinned);
            if (k - 1).is_multiple_of(period) {
                let sticks = Sticks { roll_norm: row.roll_norm, pitch_norm: row.pitch_norm, throttle_norm: row.throttle_norm, yaw_norm: row.yaw_norm };
                pending = Some(RcSample { sticks, arm: row.arm, switch6: row.mode, source, mission: row.mission,
                    excite: row.excite, t_us: pinned.t_us - TICK_US });
            }
            if pinned.t_us.is_multiple_of(IMU_PERIOD_US) {
                let s1 = world.imu1.sample(&pinned);
                let s2 = world.imu2.sample(&pinned);
                let (baro, mag, gnss) = world.slow.take();
                let mut sensors = Sensors { imu1: s1, imu2: Some(s2), baro, mag, gnss, external: None };
                faults.apply(scenario, pinned.t_us as i64 - off as i64, -pinned.position_m[2], &mut sensors);
                if baro.is_some() && drift0.is_none() {
                    drift0 = Some(world.slow.baro.drift_m());
                }
                flight.set_last_radio_heartbeat_us((!flag(&NO_HEARTBEAT)).then_some(sensors.imu1.t_us));
                TRUTH_YAW.store(yaw_of(pinned.attitude_quat).to_bits(), std::sync::atomic::Ordering::Relaxed);
                let out = flight.step(&FlightInputs { sensors, rc: pending.take(), erpm: erpm_lines(world.plant.rotor_speeds_rads(), pinned.t_us) });
                if let Some(a) = flight.take_hover_adoption() {
                    trace.adoptions.push(Adoption { t_us: pinned.t_us, old_n: a.old_n as f64, new_n: a.new_n as f64 });
                }
                if flag(&X_INF) {
                    flight.sim_clear_track_error();
                }
                if let Some(sh) = shadow.as_deref_mut() {
                    sh.feed(&sensors, &out, &pinned, world.slow.baro.drift_m(), std::mem::replace(&mut contact, false));
                }
            }
        }
        let _ = world.slow.take();
    }
    let mut rx_newest: Option<(marv_sim::scenario::RcRow, bool)> = None;
    for k in 0..ticks {
        let now = world.backend.truth().t_us;
        if k.is_multiple_of(ESC_TICKS) {
            levels = hold(newest.0, newest.1, now).throttles().map_or([0; 4], |t| t.map(|x| x.level()));
            trace.esc.push((now, levels));
        }
        if k.is_multiple_of(RC_TICKS) {
            let mut phase_lost = false;
            let row = match pilot.as_deref_mut() {
                None => row_at(&scenario.rc_script, now),
                Some(p) => {
                    let due = match scenario.resume {
                        Some((0, d)) => t_done.is_some_and(|t| now >= t + d),
                        Some((2, d)) => t_ret1.is_some_and(|t| now >= t + d),
                        Some((_, d)) => t_start1.is_some_and(|t| now >= t + d),
                        None => false,
                    };
                    if due && scenario.phases.get(p.index()).is_some_and(|ph| ph.lost) {
                        p.end_phase(now);
                    }
                    let view = PilotView::see(world.backend.truth(), touched);
                    touched = false;
                    let Some(report) = p.report(now, view) else { break };
                    log.pilot(&report);
                    trace.pilot.push(report);
                    phase_lost = scenario.phases.get(report.phase).is_some_and(|p| p.lost);
                    phase_baro_lost |= scenario.phases.get(report.phase).is_some_and(|p| p.baro_lost);
                    phase_gnss_lost |= scenario.phases.get(report.phase).is_some_and(|p| p.gnss_lost);
                    report.row
                }
            };
            let lost = phase_lost || scenario.rc_lost.iter().any(|&(from, to)| now >= from && now < to);
            rx_newest = Some((row, phase_lost));
            if !lost && !scenario.receiver {
                let given = row;
                let sticks = Sticks { roll_norm: given.roll_norm, pitch_norm: given.pitch_norm, throttle_norm: given.throttle_norm, yaw_norm: given.yaw_norm };
                pending = Some(RcSample { sticks, arm: given.arm, switch6: given.mode, source: RcSource::Crsf,
                    mission: given.mission, excite: given.excite, t_us: now + off });
                trace.rc_us.push(now);
                log.rc(now, [given.roll_norm, given.pitch_norm, given.throttle_norm, given.yaw_norm], given.arm);
            }
        }
        if scenario.receiver
            && k.is_multiple_of(RX_TICKS)
            && let Some((given, phase_lost)) = rx_newest
            && !(phase_lost || scenario.rc_lost.iter().any(|&(from, to)| now >= from && now < to))
        {
            let sticks = Sticks { roll_norm: given.roll_norm, pitch_norm: given.pitch_norm, throttle_norm: given.throttle_norm, yaw_norm: given.yaw_norm };
            pending = Some(RcSample { sticks, arm: given.arm, switch6: given.mode, source: RcSource::Receiver,
                mission: given.mission, excite: given.excite, t_us: now + off });
            trace.rc_us.push(now);
            log.rc(now, [given.roll_norm, given.pitch_norm, given.throttle_norm, given.yaw_norm], given.arm);
        }
        let mut wind = world.wind_ned_mps;
        for &WindStep { delta_ned_mps: delta, .. } in scenario.wind_steps.iter().filter(|w| now >= w.t_us) {
            for k in 0..3 {
                wind[k] += delta[k];
            }
        }
        if let Some(d) = world.disturb.as_mut() {
            wind = d.wind_ned_mps(wind, TICK_US as f64 * 1e-6);
            world.accel_now = d.accel_ned_mps2(TICK_US as f64 * 1e-6);
        }
        world.wind_now = wind;
        let gain = scenario.thrust_gain.map_or(1.0, |ThrustGain { from_us: a, to_us: b, from_ratio: g0, to_ratio: g1 }| g0 + (g1 - g0) * ((now.clamp(a, b) - a) as f64 / (b - a) as f64));
        if scenario.thrust_gain.is_some() {
            for line in 0..4 {
                world.plant.set_thrust_scale(line, gain);
            }
        }
        if let Some(MotorThrust { at_us: at, line, scale_frac: scale }) = scenario.motor_thrust.filter(|m| now >= m.at_us) {
            let _ = at;
            world.plant.set_thrust_scale(line, scale * gain);
        }
        world.plant.set_rest_voltage(Some(volts_at(now)));
        let mut wrench = world.plant.step(levels, world.backend.truth(), wind, TICK_US);
        if let Some(Push { north_east_n: [fn_, fe], .. }) = scenario.push.filter(|p| now >= p.from_us && now < p.to_us) {
            let rot = marv_sim::math::rot_matrix_norm(world.backend.truth().attitude_quat);
            let fb = marv_sim::math::mat_t_vec_any(&rot, [fn_, fe, 0.0]);
            for (f, b) in wrench.force_n.iter_mut().zip(fb) {
                *f += b;
            }
        }
        for d in scenario.disturbances.iter().filter(|d| now >= d.from_us && now < d.to_us) {
            for i in 0..3 {
                wrench.torque_nm[i] += d.torque_nm[i];
            }
        }
        if world.accel_now != [0.0; 3] {
            let rot = marv_sim::math::rot_matrix_norm(world.backend.truth().attitude_quat);
            let fb = marv_sim::math::mat_t_vec_any(&rot, world.accel_now.map(|a| world.mass * a));
            for (f, b) in wrench.force_n.iter_mut().zip(fb) {
                *f += b;
            }
        }
        let was_on_ground = world.backend.truth().on_ground;
        let truth = world.backend.step(&wrench, TICK_US).clone();
        ran += 1;
        touched |= truth.on_ground;
        contact |= truth.on_ground;
        world.slow.tick(&truth);
        if truth.on_ground && !was_on_ground {
            trace.touchdowns.extend(world.backend.touchdown().copied());
        } else if was_on_ground && !truth.on_ground {
            trace.liftoffs.push(truth.t_us);
        }

        if truth.t_us.is_multiple_of(IMU_PERIOD_US) {
            let s1 = world.imu1.sample(&truth);
            let s2 = world.imu2.sample(&truth);
            let (mut baro, mag, gnss) = world.slow.take();
            disturb_baro(world, &truth, baro.as_mut());
            dump_rows(world, &truth, baro.as_ref(), gnss.as_ref());
            let sensors = Sensors { imu1: s1, imu2: Some(s2), baro, mag, gnss, external: None };
            let mut sensors_f = sensors;
            sensors_f.imu1.t_us += off;
            if let Some(i) = sensors_f.imu2.as_mut() {
                i.t_us += off;
            }
            if scenario.baro_lost.iter().any(|&(from, to)| truth.t_us >= from && truth.t_us < to) {
                sensors_f.baro = None;
            }
            faults.apply(scenario, truth.t_us as i64, -truth.position_m[2], &mut sensors_f);
            if phase_baro_lost {
                sensors_f.baro = None;
            }
            if phase_gnss_lost {
                sensors_f.gnss = None;
            }
            if sensors_f.baro.is_some() && drift0.is_none() {
                drift0 = Some(world.slow.baro.drift_m());
            }
            if let Some(b) = sensors_f.baro.as_mut() {
                b.t_us += off;
            }
            if let Some(m) = sensors_f.mag.as_mut() {
                m.t_us += off;
            }
            if let Some(g) = sensors_f.gnss.as_mut() {
                g.t_us += off;
            }
            flight.set_last_radio_heartbeat_us((!flag(&NO_HEARTBEAT)).then_some(sensors_f.imu1.t_us));
            TRUTH_YAW.store(yaw_of(truth.attitude_quat).to_bits(), std::sync::atomic::Ordering::Relaxed);
            if let Some(m) = scenario.mission.get(up_next).filter(|m| truth.t_us >= m.at_us) {
                up_next += 1;
                let origin = GDN_SIM_ORIGIN.get().expect("sim origin for the mission");
                let (ack, g) = upload(&mut msvc, m, sensors_f.imu1.t_us, false, origin);
                MSN.with(|r| r.borrow_mut().uploads.push((truth.t_us, ack, msvc.count(), msvc.plan_id(), g.count,
                    g.alts_m[..usize::from(g.count)].to_vec(), g.return_m, g.heights_ok, m.waypoints_m.clone())));
                gdn_in = Some(g);
            }
            if !scenario.mission.is_empty()
                && let Some(g) = gdn_in
            {
                flight.set_mission(g);
            }
            if let Some((a, b)) = scenario.station_hb {
                if truth.t_us >= a && truth.t_us < b {
                    hb_last = Some(sensors_f.imu1.t_us);
                }
                flight.set_last_radio_heartbeat_us(hb_last);
            }
            if truth.t_us >= bnext {
                bnext = truth.t_us + 100_000;
                let t_ms = (truth.t_us + off) / 1000;
                let pack_v = world.plant.pack_v().unwrap_or_else(|| volts_at(truth.t_us)) as f32;
                log.bat(truth.t_us, pack_v, world.plant.pack_current_a().unwrap_or(0.0) as f32);
                let up = bmon.step(&bcfg, t_ms, barmed, Some(fw_core::battery::Sample { pack_v, t_ms }));
                let cell = up.cell | if bmon.known_not_critical() { fw_core::battery::CELL_KNOWN_OK } else { 0 };
                if cell != bcell || MSN.with(|m| m.borrow().batt.is_empty()) {
                    MSN.with(|m| m.borrow_mut().batt.push((truth.t_us, cell)));
                }
                bcell = cell;
            }
            flight.set_battery_cell(bcell);
            let mut cmd_now: Option<&'static str> = None;
            if let Some(c) = scenario.commands.get(cmd_next).filter(|c| if c.3 { t_hold1.is_some_and(|h| truth.t_us >= h + c.0) } else { truth.t_us >= c.0 }) {
                use fw_flight::hands_off::{Command, Link as CLink, StationCommand};
                cmd_next += 1;
                let (name, command) = match c.1.as_str() {
                    "start" => ("start", Command::Start),
                    "pause" => ("pause", Command::Pause),
                    "abort" => ("abort", Command::Abort),
                    "land" => ("land", Command::Land),
                    _ => ("return", Command::Return),
                };
                flight.set_command(StationCommand { command, link: if c.2 { CLink::Radio } else { CLink::Usb } });
                cmd_now = Some(name);
            }
            let erpm_in = erpm_lines(world.plant.rotor_speeds_rads(), sensors_f.imu1.t_us);
            let out_f = flight.step(&FlightInputs { sensors: sensors_f, rc: pending.take(), erpm: erpm_in });
            if let Some(a) = flight.take_hover_adoption() {
                trace.adoptions.push(Adoption { t_us: sensors_f.imu1.t_us, old_n: a.old_n as f64, new_n: a.new_n as f64 });
                let t_log = sensors_f.imu1.t_us.saturating_sub(off);
                log.parm_changed(t_log, fw_settings::hover::REF_N, a.new_n);
                log.parm_changed(t_log, fw_settings::hover::REF_SRC, fw_flight::hover_ref::Source::Learned as i32 as f32);
                log.parm_changed(t_log, fw_settings::hover::REF_CARD, fw_flight::hover_ref::card_hash() as f32);
            }
            if let Some(name) = cmd_now {
                use fw_flight::hands_off::CommandResult;
                let r = match flight.take_command_result() {
                    Some(CommandResult::Accepted) => {
                        if name == "start" {
                            t_start1.get_or_insert(truth.t_us);
                        }
                        "accepted".to_string()
                    }
                    Some(CommandResult::Denied(why)) => format!("denied:{}:{:?}", why.code(), why),
                    None => "no-answer".to_string(),
                };
                MSN.with(|m| m.borrow_mut().cmds.push((truth.t_us, name, r)));
            }
            barmed = out_f.armed;
            let anchor = flight.sim_anchor().map(|a| (a.ne_m, a.braking_m));
            {
                let (code, leg) = (flight.hands_off_state().code(), flight.leg_active());
                if code == 3 {
                    t_hold1.get_or_insert(truth.t_us);
                }
                if code == 5 {
                    t_ret1.get_or_insert(truth.t_us);
                }
                let last = gdn_in.map(|g| g.count.saturating_sub(1));
                if st_prev == 4 && code == 3 && leg_prev.is_some() && leg_prev == last {
                    t_done.get_or_insert(truth.t_us);
                }
                (st_prev, leg_prev) = (code, leg);
            }
            if flag(&X_INF) {
                flight.sim_clear_track_error();
            }
            ho.push(HoStep { state: flight.hands_off_state().code(), tf: flight.sim_track_fault(), hdg: out_f.nav.valid.heading, anchor,
                x_m: fw_flight::hands_off::track_fault_m(flight.speed_xy_in_force_mps()), vne: out_f.nav.valid.velocity_ne,
                pne: out_f.nav.valid.position_ne, nav_v: [out_f.nav.velocity_mps[0], out_f.nav.velocity_mps[1]],
                gated: GATED_STEP.swap(0, std::sync::atomic::Ordering::Relaxed),
                coll_n: out_f.demand.map_or(f32::NAN, |d| d.thrust_n), hover: { let h = flight.sim_hover(); (h.weight_n, h.hover_n, h.hover_valid, h.blind_trim_n) },
                crash: flight.crash_would_fire(), td: flight.sim_td(), leg: flight.leg_active() });
            let mut out = out_f;
            out.t_us -= off;
            out.nav.t_us -= off;
            let ground = std::mem::replace(&mut contact, false);
            newest = (out.t_us, out.motors);
            if let Some(l) = flight.excitation_log() {
                log.exc(out.t_us, &l);
                trace.exc.push(ExcStep { t_us: out.t_us, ax: l.ax, st: l.st, val_any: l.val_any,
                    levels: out.motors.throttles().map_or([0; 4], |t| t.map(|x| x.level())) });
            }
            if let Some(sh) = shadow.as_deref_mut() {
                let mut truth_f = truth.clone();
                truth_f.t_us += off;
                sh.feed(&sensors_f, &out_f, &truth_f, world.slow.baro.drift_m(), ground);
            }
            if let Some(st) = steer.as_deref_mut() {
                st.feed(&out, &truth);
            }
            flight_steps += 1;

            let due = log_due((flight_steps - 1) as u32, out.armed);
            if due.imu {
                log.imu(truth.t_us, 0, &s1.reading);
            }
            log.imu(truth.t_us, 1, &s2.reading);
            log.truth(&truth);
            log.rotors(truth.t_us, levels, world.plant.rotor_speeds_rads());
            if due.block {
                log.step(&out);
                if flag(&LOG_NAV) {
                    log.nav(&out.nav, out.t_us);
                }
            }
            if due.esc {
                let seen = erpm_in.map(|l| l.map(|(e, t)| (e, t.saturating_sub(off))));
                log.esc(out.t_us, &seen, esc_since_us, out.motors.throttles().is_some(), 0);
                esc_since_us = out.t_us;
            }
            if mode_log.pending(&out) {
                log.mode(&out);
                mode_log.done(&out);
            }
            if due.block && matches!(out.setpoint, Setpoint::Altitude { .. } | Setpoint::Position { .. }) {
                log.spn(&out);
            }
            if pilot.is_some() {
                log.ground(&truth);
            }
            trace.steps.push(sample(&truth, &out, world.slow.baro.drift_m()));
        }
    }
    trace.baro_drift0_m = drift0.unwrap_or(0.0);
    (ran, flight_steps, trace, ho)
}

#[derive(Clone, Copy)]
struct HoStep {
    state: u8,
    tf: bool,
    hdg: bool,
    anchor: Option<([f32; 2], f32)>,
    x_m: f32,
    vne: bool,
    pne: bool,
    nav_v: [f32; 2],
    gated: u32,
    coll_n: f32,
    hover: (f32, f32, bool, Option<f32>),
    crash: bool,
    td: (u64, u64, bool),
    leg: Option<u8>,
}

type Upload = (u64, String, u8, u32, u8, Vec<f32>, f32, bool, Vec<[f64; 3]>);

#[derive(Default)]
struct MsnRec {
    uploads: Vec<Upload>,
    cmds: Vec<(u64, &'static str, String)>,
    batt: Vec<(u64, u8)>,
}

thread_local! {
    static MSN: RefCell<MsnRec> = RefCell::new(MsnRec::default());
    static DUMP2: RefCell<String> = const { RefCell::new(String::new()) };
}

fn upload(svc: &mut fw_core::mission::MissionService, m: &marv_sim::scenario::Mission, now_us: u64, armed: bool, origin: &Origin)
    -> (String, fw_core::mission::GdnTargets) {
    svc.set_limits(m.upload_alt_min_m, m.upload_alt_max_m);
    use fw_core::mission::{Frame, Link as MLink, Rx, RxItem, select_targets};
    let frame = |msg| Frame { link: MLink::Radio, src_system: 255, src_component: 190, target_system: 1, target_component: 1, msg };
    let n = m.waypoints_m.len() + 1;
    let mut last = svc.handle(now_us, armed, &frame(Rx::Count { count: n as u16, mission_type: 0 }));
    for seq in 0..n {
        let (w, command) = if seq + 1 < n { (m.waypoints_m[seq], 16) } else { ([0.0, 0.0, m.return_h_m], 20) };
        let (x, y) = if command == 20 { (0, 0) } else { let (x, y, _) = geo_from_ned(origin, [w[0], w[1], 0.0]); (x, y) };
        let item = RxItem { seq: seq as u16, frame: 3, command, x, y, z_bits: (w[2] as f32).to_bits(), mission_type: 0 };
        last = svc.handle(now_us, armed, &frame(Rx::ItemInt(item)));
    }
    let g = select_targets(m.radius_m as f32, svc.items(), svc.plan_id(), (m.alt_min_m, m.alt_max_m));
    (format!("{:?}", last.map(|t| t.msg)).replace(' ', ""), g)
}

fn ho_line(scenario: &Scenario, trace: &Trace, ho: &[HoStep]) -> String {
    let st = &trace.steps;
    let n = st.len().min(ho.len());
    if n == 0 {
        return "hands_off no steps".to_string();
    }
    let secs = |t: u64| t as f64 * 1e-6;
    let opt = |t: Option<u64>| t.map_or("none".to_string(), |t| format!("{:.3}", secs(t)));
    let num = |v: Option<f64>, p: usize| v.map_or("none".to_string(), |v| format!("{v:.p$}"));
    let letter = |c: u8| ["?", "P", "T", "H", "A", "R", "L", "S", "B"].get(usize::from(c)).copied().unwrap_or("?");
    let mut hist: Vec<String> = Vec::new();
    for k in 0..n {
        if k == 0 || ho[k].state != ho[k - 1].state {
            hist.push(format!("{}@{:.3}", letter(ho[k].state), secs(st[k].t_us)));
        }
    }
    let k_hold = (0..n).find(|&k| ho[k].state == 3).or_else(|| (0..n).find(|&k| !matches!(ho[k].state, 1 | 7)));
    let hp = k_hold.map(|k| {
        let p = &st[k];
        if p.pos_target_ne_m.iter().all(|v| v.is_finite()) {
            [p.pos_target_ne_m[0] + p.truth_pos_m[0] - p.nav_ne_m[0], p.pos_target_ne_m[1] + p.truth_pos_m[1] - p.nav_ne_m[1]]
        } else {
            [p.truth_pos_m[0], p.truth_pos_m[1]]
        }
    });
    let d = |k: usize| hp.map(|h| (st[k].truth_pos_m[0] - h[0]).hypot(st[k].truth_pos_m[1] - h[1]));
    let k0 = k_hold.unwrap_or(n);
    let first = |from: usize, f: &dyn Fn(usize) -> bool| (from..n).find(|&k| f(k));
    let k_tf = first(k0, &|k| ho[k].tf);
    let k_land = first(k0, &|k| ho[k].state == 6 || ho[k].state == 8);
    let k_blind = first(k0, &|k| ho[k].state == 8);
    let k_stop = first(k0, &|k| ho[k].state == 7);
    let k_disarm = first(k0, &|k| !st[k].armed);
    let t3 = |k: usize| st[k].position_covered && ho[k].hdg && !ho[k].tf;
    let land_by = k_land.map(|kl| {
        let mut k = kl;
        while k > k0 && !t3(k - 1) {
            k -= 1;
        }
        if k == kl {
            "link".to_string()
        } else {
            let mut w = Vec::new();
            if ho[k].tf {
                w.push("tf");
            }
            if !ho[k].hdg {
                w.push("hdg");
            }
            if !st[k].position_covered {
                w.push("ne");
            }
            format!("{}@{:.3}", w.join("+"), secs(st[k].t_us))
        }
    });
    let mut refs: Vec<u64> = Vec::new();
    refs.extend(scenario.yaw_inject.map(|y| y.at_us));
    refs.extend(scenario.yaw_hold.map(|y| y.at_us));
    refs.extend(scenario.mag_fault.filter(|f| f.from_us >= 0).map(|f| f.from_us as u64));
    refs.extend(scenario.gnss_lost.iter().map(|w| w.0));
    refs.extend(scenario.gnss_jump.map(|j| j.at_us));
    refs.extend(scenario.motor_thrust.map(|m| m.at_us));
    refs.extend(scenario.wind_steps.iter().map(|w| w.t_us));
    let t_ref = refs.into_iter().min().or(k_hold.map(|k| st[k].t_us));
    let dt = |k: Option<usize>| k.zip(t_ref).map(|(k, r)| secs(st[k].t_us) - secs(r));
    let dmax = |from: usize, to: usize| (from..to).filter_map(|k| d(k).map(|v| (v, k))).fold(None, |a: Option<(f64, usize)>, b| match a {
        Some(a) if a.0 >= b.0 => Some(a),
        _ => Some(b),
    });
    let all = dmax(k0, n);
    let hold_max = dmax(k0, k_land.unwrap_or(n));
    let trk_max = (k0..k_land.unwrap_or(n)).filter(|&k| ho[k].state == 3)
        .map(|k| (st[k].nav_ne_m[0] - st[k].pos_target_ne_m[0]).hypot(st[k].nav_ne_m[1] - st[k].pos_target_ne_m[1]))
        .filter(|v| v.is_finite()).fold(None, |a: Option<f64>, b| Some(a.map_or(b, |a| a.max(b))));
    let drop = |f: &dyn Fn(usize) -> bool| first(k0, &|k| !f(k)).map(|k| st[k].t_us);
    let hdg_drop = drop(&|k| ho[k].hdg);
    let ne_drop = drop(&|k| st[k].position_covered);
    let e_deg = |k: usize| wrap_pi(yaw_of(st[k].nav_quat) - yaw_of(st[k].truth_quat)).to_degrees();
    let t_hold = k_hold.map(|k| st[k].t_us).unwrap_or(0);
    let tds: Vec<&marv_sim::backend::Touchdown> = trace.touchdowns.iter().filter(|t| t.t_us >= t_hold).collect();
    let td = k_land.and_then(|kl| tds.iter().find(|t| t.t_us >= st[kl].t_us).copied()).or(tds.first().copied());
    let k_td = td.map(|t| st[..n].partition_point(|p| p.t_us < t.t_us).min(n - 1));
    let lift_after = td.map_or(0, |t| trace.liftoffs.iter().filter(|&&l| l > t.t_us).count());
    let mot_off = trace.esc.last().is_some_and(|e| e.1 == [0; 4]);
    let hp_off = k_hold.zip(hp).map(|(k, h)| (st[k].truth_pos_m[0] - h[0]).hypot(st[k].truth_pos_m[1] - h[1]));
    let per = if scenario.receiver { RX_TICKS } else { RC_TICKS } * TICK_US;
    let rc_gap = trace.rc_us.windows(2).find(|w| w[1] - w[0] > 3 * per).map(|w| w[0] + per)
        .or(trace.rc_us.last().filter(|&&l| l + 1_000_000 < st[n - 1].t_us).map(|l| l + per));
    let lost = scenario.rc_lost.first().map(|w| w.0).or(rc_gap);
    let e_max = (k0..k_land.unwrap_or(n)).map(|k| e_deg(k).abs()).fold(None, |a: Option<f64>, b| Some(a.map_or(b, |a| a.max(b))));
    let k_end = k_stop.unwrap_or(n);
    let k_end_hold = k_land.unwrap_or(n);
    let r0 = k_hold.map(|k| st[k].pos_target_ne_m);
    let r_walk = r0.and_then(|r| (k0..k_end_hold).filter(|&k| ho[k].state == 3).map(|k| (st[k].pos_target_ne_m[0] - r[0]).hypot(st[k].pos_target_ne_m[1] - r[1]))
        .filter(|v| v.is_finite()).fold(None, |a: Option<f64>, b| Some(a.map_or(b, |a| a.max(b)))));
    let r_moving_s = (k0 + 1..k_end_hold).filter(|&k| ho[k].state == 3 && st[k].pos_target_ne_m != st[k - 1].pos_target_ne_m).count() as f64 * IMU_PERIOD_US as f64 * 1e-6;
    let g0 = k_hold.map(|k| [st[k].nav_ne_m[0] - st[k].truth_pos_m[0], st[k].nav_ne_m[1] - st[k].truth_pos_m[1]]);
    let nav_gap = g0.and_then(|g| (k0..k_end_hold).map(|k| (st[k].nav_ne_m[0] - st[k].truth_pos_m[0] - g[0]).hypot(st[k].nav_ne_m[1] - st[k].truth_pos_m[1] - g[1]))
        .fold(None, |a: Option<f64>, b| Some(a.map_or(b, |a| a.max(b)))));
    let k_a = (0..n).find(|&k| ho[k].anchor.is_some());
    let an = k_a.and_then(|k| ho[k].anchor.map(|(a, b)| (k, [f64::from(a[0]), f64::from(a[1])], f64::from(b))));
    let a_true = an.map(|(k, a, _)| [a[0] + st[k].truth_pos_m[0] - st[k].nav_ne_m[0], a[1] + st[k].truth_pos_m[1] - st[k].nav_ne_m[1]]);
    let da_t = |k: usize| a_true.map(|a| (st[k].truth_pos_m[0] - a[0]).hypot(st[k].truth_pos_m[1] - a[1]));
    let da_n = |k: usize| an.map(|(_, a, _)| (st[k].nav_ne_m[0] - a[0]).hypot(st[k].nav_ne_m[1] - a[1]));
    let x_m = f64::from(ho[n - 1].x_m);
    let trip_by = k_tf.map(|k| match (da_n(k), an) {
        (Some(d), Some((_, _, b))) if st[k].position_covered && d > x_m + b => "anchor",
        _ => "target",
    });
    let ka0 = k_a.unwrap_or(n);
    let fold_max = |from: usize, to: usize, f: &dyn Fn(usize) -> Option<f64>| (from..to).filter_map(f).fold(None, |a: Option<f64>, b| Some(a.map_or(b, |a| a.max(b))));
    let da_max_pre = fold_max(ka0, k_land.unwrap_or(n), &da_t);
    let da_max = fold_max(ka0, n, &da_t);
    let dan_max_pre = fold_max(ka0, k_land.unwrap_or(n), &|k| if st[k].position_covered { da_n(k) } else { None });
    let k_stopped = (ka0..n).find(|&k| st[k].truth_vel_mps[0].hypot(st[k].truth_vel_mps[1]) < 0.3);
    let v_entry = k_a.map(|k| st[k].truth_vel_mps[0].hypot(st[k].truth_vel_mps[1]));
    let mut short_drops = 0;
    let mut run_from: Option<u64> = None;
    for s in st.iter().take(k_land.unwrap_or(n)).skip(k0) {
        if !s.position_covered {
            run_from.get_or_insert(s.t_us);
        } else if let Some(f) = run_from.take() {
            short_drops += usize::from(s.t_us - f < 1_000_000);
        }
    }
    let dt_step = IMU_PERIOD_US as f64 * 1e-6;
    let law = |k: usize| -> Option<u8> {
        (ho[k].state == 6).then(|| if st[k].pos_target_ne_m.iter().all(|v| v.is_finite()) { if ho[k].tf { 0 } else { 1 } } else { 2 })
    };
    let k_land_end = k_td.unwrap_or(n);
    let mut law_s = [0.0f64; 3];
    let (mut brake_vmax, mut brake_tilt) = (0.0f64, 0.0f64);
    for (k, s) in st.iter().enumerate().take(k_land_end).skip(k_land.unwrap_or(n)) {
        if let Some(l) = law(k) {
            law_s[usize::from(l)] += dt_step;
            if l == 0 {
                brake_vmax = brake_vmax.max(s.truth_vel_mps[0].hypot(s.truth_vel_mps[1]));
                brake_tilt = brake_tilt.max(tilt_err(s.truth_quat, [1.0, 0.0, 0.0, 0.0]).to_degrees());
            }
        }
    }
    let law_td = k_td.and_then(|k| (k.saturating_sub(5)..=k).rev().find_map(law));
    let law_name = |l: Option<u8>| ["brake", "hold", "level"].get(usize::from(l.unwrap_or(9))).copied().unwrap_or("none");
    let land_to_td = k_land.zip(k_td).map(|(a, b)| (st[b].truth_pos_m[0] - st[a].truth_pos_m[0]).hypot(st[b].truth_pos_m[1] - st[a].truth_pos_m[1]));
    let t_arm = st.iter().find(|p| p.armed).map_or(u64::MAX, |p| p.t_us);
    let mut air_stops = 0usize;
    let mut air_stop_first: Option<(u64, f64)> = None;
    for &(t, lv) in &trace.esc {
        if t <= t_arm + 100_000 || !lv.contains(&0) {
            continue;
        }
        let k = st[..n].partition_point(|p| p.t_us < t).min(n - 1);
        let h = -st[k].truth_pos_m[2];
        if h > 0.3 {
            air_stops += 1;
            air_stop_first.get_or_insert((t, h));
        }
    }
    let hop = k_td.map(|kt| (kt..k_end).map(|k| -st[k].truth_pos_m[2]).fold(0.0, f64::max));
    let mg = f64::from(ho[n - 1].hover.0);
    let coll = |k: usize| f64::from(ho[k].coll_n) / mg;
    let h_at = |k: usize| -st[k].truth_pos_m[2];
    let k_of = |t: u64| st[..n].partition_point(|p| p.t_us < t).min(n - 1);
    let h_entry = k_land.map(h_at);
    let h_entry_mg = k_land.map(|k| f64::from(ho[k].hover.1) / mg);
    let h_valid_entry = k_land.map(|k| ho[k].hover.2);
    let kb_end = k_blind.map(|kb| (kb..n).find(|&k| ho[k].state != 8).unwrap_or(n));
    let k_trim = k_blind.zip(kb_end).and_then(|(kb, ke)| (kb..ke).find(|&k| ho[k].hover.3.is_some()));
    let mean = |a: usize, b: usize, f: &dyn Fn(usize) -> f64| {
        let v: Vec<f64> = (a..b).map(f).filter(|x| x.is_finite()).collect();
        (!v.is_empty()).then(|| v.iter().sum::<f64>() / v.len() as f64)
    };
    let blind_c0 = k_blind.and_then(|kb| mean(kb, k_trim.or(kb_end).unwrap_or(n), &coll));
    let blind_c1 = k_trim.and_then(|k| ho[k].hover.3).map(|c| f64::from(c) / mg);
    let acc = |a: usize, b: usize| (b > a + 1).then(|| (st[b - 1].truth_vel_mps[2] - st[a].truth_vel_mps[2]) / (secs(st[b - 1].t_us) - secs(st[a].t_us)));
    let k_contact = td.map(|t| k_of(t.t_us));
    let a0 = k_blind.and_then(|kb| acc(kb, k_trim.unwrap_or(k_of(st[kb].t_us + 1_000_000))));
    let a1 = k_trim.and_then(|kt| acc(kt, k_of(st[kt].t_us + 3_000_000).min(k_contact.unwrap_or(n)).min(kb_end.unwrap_or(n))));
    let desc_end = k_contact.unwrap_or(n);
    let vz_mean = k_land.filter(|&kl| desc_end > kl + 1).map(|kl| (h_at(kl) - h_at(desc_end - 1)) / (secs(st[desc_end - 1].t_us) - secs(st[kl].t_us)));
    let vz_max = k_land.and_then(|kl| fold_max(kl, desc_end, &|k| Some(st[k].truth_vel_mps[2])));
    let h_gain = k_land.zip(h_entry).and_then(|(kl, he)| fold_max(kl, n, &|k| Some(h_at(k) - he)));
    let k5 = k_land.map(|kl| k_of(st[kl].t_us + 5_000_000));
    let dh5 = k_land.zip(k5).map(|(kl, k)| h_at(k) - h_at(kl));
    let dh5_max = k_land.zip(k5).and_then(|(kl, k)| fold_max(kl, k + 1, &|j| Some(h_at(j) - h_at(kl))));
    let dh5_min = k_land.zip(k5).and_then(|(kl, k)| fold_max(kl, k + 1, &|j| Some(h_at(kl) - h_at(j)))).map(|v| -v);
    let c1s_min = k_land.and_then(|kl| fold_max(kl, k_of(st[kl].t_us + 1_000_000), &|k| Some(-coll(k)).filter(|v| v.is_finite()))).map(|v| -v);
    let t_from = lost.or(trace.liftoffs.first().copied()).unwrap_or(0);
    let mstop = trace.esc.iter().find(|e| e.0 >= t_from && e.1 == [0; 4]).map(|e| e.0);
    let mstop_after_contact = td.and_then(|t| trace.esc.iter().find(|e| e.0 >= t.t_us && e.1 == [0; 4]).map(|e| e.0 - t.t_us));
    let base = format!(
        "hands_off hb {} xinf {} lost_s {} hold_s {} hp_off_m {} t_ref_s {} states {} tf_s {} land_s {} land_by {} blind_s {} td_s {} stop_s {} disarm_s {} \
dt_tf_s {} dt_land_s {} d_tf_m {} d_land_m {} d_td_m {} d_stop_m {} d_max_m {} d_max_s {} d_hold_max_m {} trk_max_m {} hdg_drop_s {} ne_drop_s {} \
e_land_deg {} h_land_m {} h_stop_m {} vz_stop_ms {} td_vz_ms {} td_vh_ms {} td_tilt_deg {} n_td {} liftoff_after_td {} mot_off {} armed_end {} d_end_m {} h_end_m {:.2} e_hold_deg {} e_max_hold_deg {} hop_after_td_m {} r_walk_max_m {} r_moving_s {:.1} nav_gap_max_m {} \
anchor_s {} b_m {} x_m {:.2} v_entry_ms {} trip_by {} dA_tf_m {} dAn_tf_m {} dA_land_m {} dAn_land_m {} dA_max_pre_land_m {} dAn_max_pre_land_m {} dA_max_m {} \
dA_td_m {} stop_dist_m {} stopped_s {} ne_short_drops {} \
law_brake_s {:.2} law_hold_s {:.2} law_level_s {:.2} law_td {} brake_vmax_ms {:.2} brake_tilt_deg {:.1} land_to_td_m {} air_stops {} air_stop_first {} \
h_entry_m {} H_entry_mg {} H_valid {} blind_c0_mg {} blind_c1_mg {} a_net0_mss {} a_net1_mss {} vz_mean_ms {} vz_max_ms {} h_gain_max_m {} \
dh5_m {} dh5_max_m {} dh5_min_m {} coll_min_1s_mg {} mstop_s {} h_mstop_m {} contact_to_mstop_s {} h_disarm_m {} h_lost_m {} vz_lost_ms {} vz_entry_ms {}",
        if flag(&NO_HEARTBEAT) { "absent" } else { "fed" }, u8::from(flag(&X_INF)), opt(lost), opt(k_hold.map(|k| st[k].t_us)), num(hp_off, 3),
        opt(t_ref), hist.join(","), opt(k_tf.map(|k| st[k].t_us)), opt(k_land.map(|k| st[k].t_us)), land_by.unwrap_or("none".to_string()),
        opt(k_blind.map(|k| st[k].t_us)), opt(td.map(|t| t.t_us)), opt(k_stop.map(|k| st[k].t_us)), opt(k_disarm.map(|k| st[k].t_us)),
        num(dt(k_tf), 3), num(dt(k_land), 3), num(k_tf.and_then(d), 2), num(k_land.and_then(d), 2), num(k_td.and_then(d), 2),
        num(k_stop.and_then(d), 2), num(all.map(|a| a.0), 2), opt(all.map(|a| st[a.1].t_us)), num(hold_max.map(|a| a.0), 2), num(trk_max, 2),
        opt(hdg_drop), opt(ne_drop), num(k_land.map(e_deg), 1), num(k_land.map(|k| -st[k].truth_pos_m[2]), 2),
        num(k_stop.map(|k| -st[k].truth_pos_m[2]), 3), num(k_stop.map(|k| st[k].truth_vel_mps[2]), 3),
        num(td.map(|t| t.velocity_mps[2]), 3), num(td.map(|t| t.velocity_mps[0].hypot(t.velocity_mps[1])), 3), num(td.map(|t| t.tilt_rad.to_degrees()), 2),
        tds.len(), lift_after, if mot_off { "yes" } else { "no" }, st[n - 1].armed, num(d(n - 1), 2), -st[n - 1].truth_pos_m[2],
        num(k_hold.map(e_deg), 1), num(e_max, 1), num(hop, 3), num(r_walk, 2), r_moving_s, num(nav_gap, 2),
        opt(k_a.map(|k| st[k].t_us)), num(an.map(|a| a.2), 3), x_m, num(v_entry, 2), trip_by.unwrap_or("none"),
        num(k_tf.and_then(da_t), 2), num(k_tf.and_then(da_n), 2), num(k_land.and_then(da_t), 2), num(k_land.and_then(da_n), 2),
        num(da_max_pre, 2), num(dan_max_pre, 2), num(da_max, 2), num(k_td.and_then(da_t), 2), num(k_stopped.and_then(da_t), 2),
        opt(k_stopped.map(|k| st[k].t_us)), short_drops,
        law_s[0], law_s[1], law_s[2], law_name(law_td), brake_vmax, brake_tilt, num(land_to_td, 2), air_stops,
        air_stop_first.map_or("none".to_string(), |(t, h)| format!("{:.3}@{:.2}m", secs(t), h)),
        num(h_entry, 2), num(h_entry_mg, 3), h_valid_entry.map_or("none", |v| if v { "yes" } else { "no" }),
        num(blind_c0, 3), num(blind_c1, 3), num(a0, 3), num(a1, 3), num(vz_mean, 2), num(vz_max, 2), num(h_gain, 2),
        num(dh5, 2), num(dh5_max, 2), num(dh5_min, 2), num(c1s_min, 3), opt(mstop), num(mstop.map(|t| h_at(k_of(t))), 2),
        num(mstop_after_contact.map(secs), 2), num(k_disarm.map(h_at), 2),
        num(lost.map(|t| h_at(k_of(t))), 2), num(lost.map(|t| st[k_of(t)].truth_vel_mps[2]), 2), num(k_land.map(|k| st[k].truth_vel_mps[2]), 2)
    );
    format!("{base} {}", ho_extra(scenario, trace, ho, n, td.map(|t| t.t_us), k_stop, lost.or(k_land.map(|k| st[k].t_us))))
}

fn ho_extra(scenario: &Scenario, trace: &Trace, ho: &[HoStep], n: usize, t_contact: Option<u64>, k_stop: Option<usize>, t_dump: Option<u64>) -> String {
    let st = &trace.steps;
    let secs = |t: u64| t as f64 * 1e-6;
    let h = |k: usize| -st[k].truth_pos_m[2];
    let at = |k: usize| format!("{:.3}@{:.2}m", secs(st[k].t_us), h(k));
    let fire: Vec<usize> = (0..n).filter(|&k| ho[k].crash).collect();
    let air: Vec<usize> = fire.iter().copied().filter(|&k| h(k) > 0.3 && !st[k].on_ground).collect();
    let floor = |k: usize| st[k].flags.is_some_and(|f| f & 8 != 0);
    let kc = t_contact.map(|t| st[..n].partition_point(|p| p.t_us < t).min(n - 1));
    let (mut restarts, mut drops) = (0usize, 0usize);
    let mut floor_first = None;
    if let Some(kc) = kc {
        let end = k_stop.filter(|&s| s > kc).unwrap_or(n);
        for k in kc + 1..end {
            restarts += usize::from(ho[k - 1].td.0 > 0 && ho[k].td.0 == 0 && st[k].armed);
            drops += usize::from(floor(k - 1) && !floor(k));
        }
        floor_first = (kc..end).find(|&k| floor(k)).map(|k| secs(st[k].t_us) - secs(st[kc].t_us));
    }
    let td_air = (0..n).filter(|&k| h(k) > 0.3 && !st[k].on_ground && st[k].armed).map(|k| ho[k].td.0).max();
    let mut out = format!(
        "crash_fire_steps {} crash_fire_air {} crash_fire_first {} crash_fire_air_first {} td_restarts_after_contact {} floor_drops_after_contact {} \
floor_first_after_contact_s {} td_max_air_ms {}",
        fire.len(), air.len(), fire.first().map_or("none".to_string(), |&k| at(k)), air.first().map_or("none".to_string(), |&k| at(k)),
        kc.map_or("none".to_string(), |_| restarts.to_string()), kc.map_or("none".to_string(), |_| drops.to_string()),
        floor_first.map_or("none".to_string(), |v| format!("{v:.3}")), td_air.map_or("none".to_string(), |v| format!("{:.0}", v as f64 * 1e-3)));
    if std::env::var("MARV_HO_DUMP2").is_ok() {
        let mut text = String::from("t_s,state,mode,true_h,true_vz,on_ground,nav_h,target_h,pos_d_valid,vel_d_valid,coll_mg,floor,td_ms,lifted,crash_fire\n");
        if let Some(t0) = t_dump {
            for k in (0..n).filter(|&k| st[k].t_us + 2_000_000 >= t0 && st[k].t_us <= t0 + 40_000_000) {
                text.push_str(&format!("{:.3},{},{},{:.3},{:.3},{},{:.3},{:.3},{},{},{:.3},{},{:.0},{},{}\n", secs(st[k].t_us), ho[k].state, st[k].mode,
                    h(k), st[k].truth_vel_mps[2], u8::from(st[k].on_ground), -st[k].nav_d_m, -st[k].target_d_m, u8::from(st[k].pos_d_valid),
                    u8::from(st[k].vel_d_valid), f64::from(ho[k].coll_n / ho[k].hover.0), u8::from(floor(k)), ho[k].td.0 as f64 * 1e-3,
                    u8::from(ho[k].td.2), u8::from(ho[k].crash)));
            }
        }
        DUMP2.with(|d| *d.borrow_mut() = text);
    }
    if let Some(kl) = (0..n).find(|&k| ho[k].state == 6 || ho[k].state == 8) {
        let kc = trace.touchdowns.iter().find(|t| t.t_us >= st[kl].t_us).map(|t| st[..n].partition_point(|p| p.t_us < t.t_us).min(n - 1));
        let end = kc.unwrap_or(n);
        let kf = (kl..end).find(|&k| st[k].truth_vel_mps[2] <= 0.0);
        let rise = kf.map(|f| (f..end).map(|k| h(k) - h(f)).fold(0.0f64, f64::max));
        let hov = kf.map(|f| (f..end).filter(|&k| st[k].truth_vel_mps[2].abs() < 0.1 && h(k) > 1.0).count() as f64 * IMU_PERIOD_US as f64 * 1e-6);
        out.push_str(&format!(" fall_stop_s {} fall_stop_h_m {} rise_after_fall_m {} hover_after_fall_s {} contact_after_land_s {}",
            kf.map_or("none".to_string(), |k| format!("{:.3}", secs(st[k].t_us))), kf.map_or("none".to_string(), |k| format!("{:.2}", h(k))),
            rise.map_or("none".to_string(), |v| format!("{v:.2}")), hov.map_or("none".to_string(), |v| format!("{v:.1}")),
            kc.map_or("none".to_string(), |k| format!("{:.3}", secs(st[k].t_us)))));
    }
    if let Some(kp) = (1..n).find(|&k| ho[k].state == 1 && ho[k - 1].state == 2) {
        let drift = |a: usize| {
            let b = st[..n].partition_point(|p| p.t_us < st[a].t_us + 30_000_000).min(n - 1);
            let d = |k: usize| (st[k].truth_pos_m[0] - st[a].truth_pos_m[0]).hypot(st[k].truth_pos_m[1] - st[a].truth_pos_m[1]);
            format!("{:.3} {:.2} {:.2} {}/{}", secs(st[a].t_us), d(b), (a..=b).map(d).fold(0.0f64, f64::max), st[a].selected, st[a].mode)
        };
        let kq = (kp + 1..n).find(|&k| st[k].selected == 3);
        let w = |s: String| s.split(' ').collect::<Vec<_>>().join(" ");
        let a = drift(kp);
        let p: Vec<&str> = a.split(' ').collect();
        out.push_str(&format!(" hb_pilot_s {} hb_drift30_m {} hb_drift30_max_m {} hb_mode {}", p[0], p[1], p[2], p[3]));
        match kq {
            Some(q) => { let b = w(drift(q)); let p: Vec<&str> = b.split(' ').collect(); out.push_str(&format!(" hb_pos_s {} hb_pos_drift30_m {} hb_pos_drift30_max_m {} hb_pos_mode {}", p[0], p[1], p[2], p[3])); }
            None => out.push_str(" hb_pos_s none"),
        }
    }
    {
        let b: Vec<String> = MSN.with(|m| m.borrow().batt.iter().map(|(t, c)| format!("{c}@{:.1}", secs(*t))).collect());
        out.push_str(&format!(" batt_cells {}", if b.is_empty() { "none".to_string() } else { b.join(",") }));
    }
    if let Some(kr) = (0..n).find(|&k| ho[k].state == 5) {
        let hd = |k: usize| st[k].truth_pos_m[0].hypot(st[k].truth_pos_m[1]);
        let p0 = [st[kr].truth_pos_m[0], st[kr].truth_pos_m[1]];
        let c0 = st[kr].pos_target_ne_m;
        let kre = (kr..n).find(|&k| ho[k].state != 5).unwrap_or(n);
        let kc = (kr..kre).find(|&k| { let c = st[k].pos_target_ne_m; c.iter().all(|v| v.is_finite()) && (c[0] - c0[0]).hypot(c[1] - c0[1]) > 0.5 }).unwrap_or(kre);
        let drift = (kr..kc).map(|k| (st[k].truth_pos_m[0] - p0[0]).hypot(st[k].truth_pos_m[1] - p0[1])).fold(0.0f64, f64::max);
        let ktop = (kr..kre.max(kr + 1).min(n)).max_by(|&a, &b| h(a).total_cmp(&h(b))).unwrap_or(kr);
        let car = (kr..kre).filter_map(|k| { let c = st[k].pos_target_ne_m; c.iter().all(|v| v.is_finite()).then(|| (st[k].nav_ne_m[0] - c[0]).hypot(st[k].nav_ne_m[1] - c[1])) }).fold(0.0f64, f64::max);
        let tr = st[kr].t_us;
        let tdn = trace.touchdowns.iter().find(|t| t.t_us >= tr);
        let ktd = tdn.map(|t| st[..n].partition_point(|p| p.t_us < t.t_us).min(n - 1));
        let mstop = trace.esc.iter().find(|e| e.0 >= tr && e.1 == [0; 4]).map(|e| e.0);
        let vmean = |lo: f64, hi: f64| {
            let v: Vec<f64> = (kre..ktd.unwrap_or(n)).filter(|&k| h(k) > lo && h(k) < hi && ho[k].state == 6).map(|k| st[k].truth_vel_mps[2]).collect();
            (!v.is_empty()).then(|| v.iter().sum::<f64>() / v.len() as f64)
        };
        let o = |v: Option<f64>, p: usize| v.map_or("none".to_string(), |v| format!("{v:.p$}"));
        let after = if kre < n { ho[kre].state } else { 0 };
        out.push_str(&format!(
            " ret_s {:.3} ret_h_entry_m {:.2} ret_d_home_entry_m {:.2} ret_climb_s {:.2} ret_h_climb_end_m {:.2} ret_climb_drift_m {:.2} ret_h_max_m {:.2} \
ret_top_est_err_m {:.2} ret_leg_s {} ret_exit_state {} ret_exit_s {} ret_d_home_exit_m {} ret_carrot_max_m {:.2} ret_land_vz_hi_ms {} ret_land_vz_lo_ms {} \
ret_td_s {} ret_td_d_home_m {} ret_td_vz_ms {} ret_mstop_s {} ret_to_stop_s {} ret_contact_to_stop_s {} ret_land_vz_band_ms {}",
            secs(tr), h(kr), hd(kr), secs(st[kc.min(n - 1)].t_us) - secs(tr), h(kc.min(n - 1)), drift, h(ktop), (-st[ktop].nav_d_m) - h(ktop),
            o((kre > kc).then(|| secs(st[kre.min(n - 1)].t_us) - secs(st[kc.min(n - 1)].t_us)), 2), after,
            if kre < n { format!("{:.3}", secs(st[kre].t_us)) } else { "none".to_string() }, o((kre < n).then(|| hd(kre)), 2), car,
            o(vmean(10.5, 1e9), 2), o(vmean(0.5, 9.5), 2), o(tdn.map(|t| secs(t.t_us)), 3), o(ktd.map(hd), 2), o(tdn.map(|t| t.velocity_mps[2]), 2),
            o(mstop.map(secs), 3), o(mstop.map(|m| secs(m) - secs(tr)), 2), o(mstop.zip(tdn).map(|(m, t)| secs(m) - secs(t.t_us)), 2),
            o(if kre < n { vmean(11.0, h(kre) - 2.0) } else { None }, 2)));
    } else {
        out.push_str(" ret_s none");
    }
    if scenario.mission.is_empty() && scenario.commands.is_empty() {
        return out;
    }
    MSN.with(|m| {
        let m = m.borrow();
        let ups: Vec<String> = m.uploads.iter().map(|(t, ack, items, plan, gc, alts, ret, hok, _)| {
            let a: Vec<String> = alts.iter().map(|v| format!("{v:.1}")).collect();
            format!("{:.3}:{ack}:items{items}:plan{plan:08x}:gdn{gc}:alts{}:ret{ret:.1}:hok{}", secs(*t), a.join("/"), u8::from(*hok))
        }).collect();
        let cmds: Vec<String> = m.cmds.iter().map(|(t, c, r)| format!("{c}@{:.3}:{r}", secs(*t))).collect();
        let list = |v: Vec<String>| if v.is_empty() { "none".to_string() } else { v.join(",") };
        out.push_str(&format!(" msn_uploads {} msn_cmds {}", list(ups), list(cmds)));
        let t_go = m.cmds.iter().rev().find(|c| c.1 == "start" && c.2 == "accepted").map(|c| c.0);
        let wps: Vec<[f64; 3]> = t_go.and_then(|tg| m.uploads.iter().rev().find(|u| u.0 <= tg)).map_or(Vec::new(), |u| u.8.clone());
        let nw = wps.len();
        let (mut arr, mut xt) = (vec![None::<usize>; nw], vec![0.0f64; nw]);
        let (mut car_e, mut car_t, mut sag, mut hdg) = (0.0f64, 0.0f64, f64::NEG_INFINITY, 0.0f64);
        let mut land_at = "none".to_string();
        let k_go = t_go.map(|t| st[..n].partition_point(|p| p.t_us < t).min(n - 1));
        if let Some(k0) = k_go.filter(|_| nw > 0) {
            let off = [st[k0].truth_pos_m[0] - st[k0].nav_ne_m[0], st[k0].truth_pos_m[1] - st[k0].nav_ne_m[1]];
            let off_h = (-st[k0].nav_d_m) - h(k0);
            let yaw0 = yaw_of(st[k0].truth_quat);
            let seg = |i: usize| (if i == 0 { [st[k0].truth_pos_m[0], st[k0].truth_pos_m[1]] } else { [wps[i - 1][0], wps[i - 1][1]] }, [wps[i][0], wps[i][1]]);
            let xtd = |k: usize, i: usize| {
                let (a, b) = seg(i);
                let p = [st[k].truth_pos_m[0], st[k].truth_pos_m[1]];
                let (sx, sy) = (b[0] - a[0], b[1] - a[1]);
                let l2 = sx * sx + sy * sy;
                let u = if l2 > 0.0 { (((p[0] - a[0]) * sx + (p[1] - a[1]) * sy) / l2).clamp(0.0, 1.0) } else { 0.0 };
                (p[0] - a[0] - u * sx).hypot(p[1] - a[1] - u * sy)
            };
            let mut landed_once = false;
            for k in k0 + 1..n {
                if let (Some(a), Some(b)) = (ho[k - 1].leg, ho[k].leg)
                    && b == a + 1
                    && usize::from(a) < nw
                {
                    arr[usize::from(a)] = Some(k);
                }
                if ho[k - 1].state == 4 && ho[k].state != 4 && ho[k - 1].leg.is_some_and(|l| usize::from(l) + 1 == nw) && arr[nw - 1].is_none() {
                    arr[nw - 1] = Some(k);
                }
                if ho[k].state == 4 {
                    if let Some(i) = ho[k].leg.map(usize::from).filter(|&i| i < nw) {
                        xt[i] = xt[i].max(xtd(k, i));
                    }
                    let c = st[k].pos_target_ne_m;
                    if c.iter().all(|v| v.is_finite()) {
                        car_e = car_e.max((st[k].nav_ne_m[0] - c[0]).hypot(st[k].nav_ne_m[1] - c[1]));
                        car_t = car_t.max((st[k].truth_pos_m[0] - c[0] - off[0]).hypot(st[k].truth_pos_m[1] - c[1] - off[1]));
                    }
                    if st[k].target_d_m.is_finite() {
                        sag = sag.max((-st[k].target_d_m - off_h) - h(k));
                    }
                    hdg = hdg.max(wrap_pi(yaw_of(st[k].truth_quat) - yaw0).to_degrees().abs());
                }
                if !landed_once && (ho[k].state == 6 || ho[k].state == 8) {
                    landed_once = true;
                    let i = ho[k - 1].leg.map(usize::from).filter(|&i| i < nw);
                    let c = st[k - 1].pos_target_ne_m;
                    land_at = format!("{:.3}:xt{}:carrot_true{}", secs(st[k].t_us), i.map_or("none".to_string(), |i| format!("{:.2}", xtd(k, i))),
                        if c.iter().all(|v| v.is_finite()) { format!("{:.2}", (st[k].truth_pos_m[0] - c[0] - off[0]).hypot(st[k].truth_pos_m[1] - c[1] - off[1])) } else { "none".to_string() });
                }
            }
        }
        let tk = |k: usize| secs(st[k].t_us);
        let o = |v: Option<f64>, p: usize| v.map_or("none".to_string(), |v| format!("{v:.p$}"));
        let t_arr: Vec<Option<f64>> = arr.iter().map(|k| k.map(tk)).collect();
        let d_arr: Vec<String> = (0..nw).map(|i| o(arr[i].map(|k| (st[k].truth_pos_m[0] - wps[i][0]).hypot(st[k].truth_pos_m[1] - wps[i][1])), 2)).collect();
        let herr: Vec<String> = (0..nw).map(|i| o(arr[i].map(|k| h(k) - wps[i][2]), 2)).collect();
        let legt: Vec<String> = (0..nw).map(|i| o(t_arr[i].zip(if i == 0 { t_go.map(secs) } else { t_arr[i - 1] }).map(|(a, b)| a - b), 1)).collect();
        let vh = (0..n).filter(|&k| !matches!(ho[k].state, 1 | 7) && st[k].armed).map(|k| st[k].truth_vel_mps[0].hypot(st[k].truth_vel_mps[1])).fold(0.0f64, f64::max);
        let mut modes: Vec<String> = Vec::new();
        let mut codes: Vec<String> = Vec::new();
        let mut legs: Vec<String> = Vec::new();
        for k in 0..n {
            if k == 0 || (st[k].selected, st[k].mode) != (st[k - 1].selected, st[k - 1].mode) {
                modes.push(format!("{}/{}@{:.3}", st[k].selected, st[k].mode, secs(st[k].t_us)));
            }
            if k == 0 || ho[k].state != ho[k - 1].state {
                codes.push(format!("{}@{:.3}", ho[k].state, secs(st[k].t_us)));
            }
            if k > 0 && ho[k].leg != ho[k - 1].leg {
                legs.push(format!("{}@{:.3}", ho[k].leg.map_or("-".to_string(), |l| l.to_string()), secs(st[k].t_us)));
            }
        }
        out.push_str(&format!(
            " msn_go_s {} msn_nwp {nw} msn_wp_t_s {} msn_leg_time_s {} msn_wp_d_arr_m {} msn_wp_herr_m {} msn_leg_xt_max_m {} msn_carrot_est_max_m {:.2} \
msn_carrot_true_max_m {:.2} msn_x_m {:.2} msn_sag_true_max_m {} msn_hdg_dev_max_deg {:.1} msn_land {} ho_vh_max_ms {:.2} msn_legs {} msn_modes {} msn_state_codes {}",
            o(t_go.map(secs), 3), list(t_arr.iter().map(|x| o(*x, 3)).collect()), list(legt), list(d_arr), list(herr),
            list(xt.iter().map(|x| format!("{x:.2}")).collect()), car_e, car_t, ho[n - 1].x_m, if sag.is_finite() { format!("{sag:.2}") } else { "none".to_string() },
            hdg, land_at, vh, list(legs), list(modes), list(codes)));
    });
    out
}

fn firmware_text() -> String {
    let commit = env!("FW_COMMIT");
    let dirty = if env!("FW_DIRTY") == "1" { "-dirty" } else { "" };
    format!("firmware {}{dirty}", &commit[..commit.len().min(12)])
}

struct Outcome {
    summary: Vec<String>,
    checks: Vec<Check>,
    notes: Vec<String>,
    shadow: Option<String>,
    steer: Option<String>,
    hands_off: Option<String>,
}

struct Run<'a> {
    cell: &'a Cell,
    map: Map,
    air: Air,
    ground: Ground,
}

#[allow(clippy::too_many_arguments, reason = "one run takes the card, the environment, the scenario and each per-cell option of the campaign grid as its own argument")]
fn run_one(card: &Card, sim: &Card, env: &Env, scenario: &Scenario, seed: u64, point: Option<Point>, cell: Option<&Run>, out: &Path,
    keep: bool, shadow: Option<ShadowKind>, steer_cfg: Option<SteerCfg>, preroll: Option<u64>, windows: &[(u64, u64)]) -> Result<Outcome, String> {
    let (map, air, ground) = cell.map_or((Map::default(), Air::default(), Ground::default()), |r| (r.map, r.air, r.ground));
    let sloped;
    let scenario = match ground.roll_pitch_deg {
        Some(roll_pitch) => {
            sloped = scenario.clone().on_slope(roll_pitch)?;
            &sloped
        }
        None => scenario,
    };
    let lengthened;
    let scenario = match (GROUND_S.get(), scenario.phases.first()) {
        (Some(&g), Some(first)) if matches!(first.end, marv_sim::scenario::PhaseEnd::After { .. }) => {
            let mut sc = scenario.clone();
            let marv_sim::scenario::PhaseEnd::After { us } = sc.phases[0].end else { unreachable!() };
            let new = (g * 1e6).round() as u64;
            sc.phases[0].end = marv_sim::scenario::PhaseEnd::After { us: new };
            sc.duration_s += (new as f64 - us as f64) * 1e-6;
            lengthened = sc;
            &lengthened
        }
        _ => scenario,
    };
    let plant_card = plant_card(sim, point, &map, &air, &scenario.payload)?;
    let mut plant = Plant::new(&plant_card, env)?;
    if !flag(&LINEAR_MOTOR) {
        plant.set_motor_model(MotorModel::of_card(&plant_card)?);
    }
    if scenario.rotors == Rotors::Hover {
        plant.set_rotor_speeds([hover_speed(&plant_card, env)?; 4]);
    }
    let initial = Truth {
        t_us: 0,
        position_m: scenario.position_ned_m,
        velocity_mps: scenario.velocity_ned_mps,
        attitude_quat: scenario.attitude_quat,
        rates_rads: scenario.rates_rads,
        accel_mps2: [0.0; 3],
        ang_accel_rad_per_s2: [0.0; 3],
        on_ground: false,
        settling: false,
        reaction: Reaction::default(),
    };
    let backend = NativeBackend::with_start(&plant_card, initial, scenario.start)?.with_settle(scenario.settle_s);
    let mut imu1_profile = plant_card.imu1.clone();
    if let Some(b) = ground.imu1_gyro_bias_rads {
        imu1_profile.gyro_bias.v = Some(b);
    }
    if let Some(b) = ground.imu1_accel_bias_mps2 {
        imu1_profile.accel_bias.v = Some(b);
    }
    let imu1 = ImuModel::new("imu1", &imu1_profile, env, Rng::new(seed, STREAM_IMU1))?;
    let imu2 = ImuModel::new("imu2", &plant_card.imu2, env, Rng::new(seed, STREAM_IMU2))?;
    let slow = SlowSensors::new(sim, env, scenario.gnss_rate_hz, seed)?
        .with_outputs(scenario.mag_expected, scenario.gnss_velocity, scenario.baro_motion);
    let slow = match scenario.gnss_latency_s {
        Some(l) => slow.with_gnss_latency_s(l),
        None => slow,
    };
    let wind = match air.wind_ned_mps {
        Some(w) => w,
        None => env.wind_mean_ned.v.ok_or("wind.mean_ned is \"ask\"")?,
    };

    if !scenario.mission.is_empty() {
        let _ = GDN_SIM_ORIGIN.set(Origin::from_env(env)?);
    }
    let mut log = Log::with_header();
    log.msg(0, &format!("marv-sim {}", env!("CARGO_PKG_VERSION")));
    log.msg(0, &firmware_text());
    log.msg(0, &format!("card sha256 {}", &card.sha256[..16]));
    if let Some(p) = &sim.plant {
        log.msg(0, &format!("plant card {} sha256 {}", p.name, &p.sha256[..16]));
    }
    log.msg(0, &format!("scenario {}", scenario.name));
    log.msg(0, &format!("seed {}", seed));
    if let Some(n) = preroll {
        log.msg(0, &format!(
            "preroll {} s: flight code stepped with the plant pinned before scenario time 0; its rows are not in this log; \
every row's time is scenario time (the flight code's clock was scenario time + {} us)", n * TICK_US / 1000 / 1000, n * TICK_US));
    }
    if let Some(p) = point {
        log.msg(0, &format!("point {}", p.text()));
    }
    if let Some(r) = cell {
        log.msg(0, &format!("cell {}", r.cell.name));
        log.msg(0, &format!("map {} {}", (b'A' + r.cell.map as u8) as char, map.text()));
        log.msg(0, &format!("air {} {}", r.cell.air + 1, air.text()));
        let parts = ground.parts();
        if parts.is_empty() {
            log.msg(0, &format!("ground {} card", r.cell.ground + 1));
        }
        for part in parts {
            log.msg(0, &format!("ground {} {part}", r.cell.ground + 1));
        }
    }
    log.parm_table(0, &|name| parm_in_force(name, scenario));
    let mut pilot = match scenario.pilot {
        Some(p) => Some(Pilot::new(card, env, p, scenario.phases.clone())?),
        None => None,
    };
    if pilot.is_some() {
        log.declare_phase_records();
    }

    let ticks = (scenario.duration_s * 1e6 / TICK_US as f64).round() as u64;
    let handshake: &'static Handshake = Box::leak(Box::new(Handshake::new()));
    handshake.set_permit(true);
    let mut tuning = Tuning::DEFAULT;
    if let Some(s) = NOAID_SIGMA.get() {
        tuning.nav_noaid_sigma_m = *s;
    }
    for (name, v) in TUNING_OVERRIDE.lock().unwrap().iter() {
        match name.as_str() {
            "psc_posz_p" => tuning.psc_posz_p_per_s = *v,
            "psc_velz_p" => tuning.psc_velz_p_per_s = *v,
            "nav_baro_sigma_m" => tuning.nav_baro_sigma_m = *v,
            "notch_harmonics" => tuning.notch_harmonics = *v as usize,
            "notch_min_hz" => tuning.notch_min_hz = *v,
            "notch_fade_hz" => tuning.notch_fade_hz = *v,
            _ => tuning.psc_velz_i_per_s2 = *v,
        }
    }
    let disturb = match (DISTURB.get(), BARO_REPLAY.get()) {
        (None, None) => None,
        (c, r) => {
            let empty = DisturbCard { name: "replay only".into(), gust: None, vertical: None, force: None, baro_air: None, baro_force: None, baro_rest: None };
            let d = Disturb::new(c.map_or(&empty, |c| &c.0), seed, BARO_PERIOD_US as f64 * 1e-6);
            let d = match r {
                Some(text) => d.with_replay(text)?,
                None => d,
            };
            log.msg(0, &format!("disturb {} ({}){}", d.name, c.map_or("-", |c| c.1.as_str()), if r.is_some() { ", baro replay" } else { "" }));
            Some(d)
        }
    };
    let mass = plant_card.mass.mass.v.ok_or("mass.mass is \"ask\"")?;
    let origin_alt = env.origin_altitude.v.ok_or("origin.altitude is \"ask\"")?;
    let dump = DUMP_CSV.get().map(|_| [String::new(), String::new(), String::new()]);
    let mut world = World { plant, backend, imu1, imu2, slow, wind_ned_mps: wind, disturb, mass, origin_alt, wind_now: wind, accel_now: [0.0; 3], dump };
    let mut shadow: Option<Box<dyn Slot>> = match shadow {
        None => None,
        Some(ShadowKind::MahonyBaro) => Some(Box::new(Shadow::new(&tuning))),
        Some(ShadowKind::Eskf) => Some(Box::new(EskfShadow::new(&tuning, env)?)),
    };
    let mut steer = steer_cfg.map(|_| Steer::default());
    let info = Rc::new(StdCell::new((0.0f32, 0u32)));
    let ctl_fallbacks = Rc::new(StdCell::new(0u32));
    let info3 = Rc::new(RefCell::new(Info3 { off_us: preroll.unwrap_or(0) * TICK_US, ..Info3::default() }));
    if let (Some(st), Some(SteerCfg { est: EstKind::Eskf3 })) = (steer.as_mut(), steer_cfg) {
        st.ext = Some(Ext { info: info3.clone(), sim_origin: Origin::from_env(env)?, hdg: (0, 0.0, 0.0), ne: (0, 0.0, 0.0),
            hdg_flag_steps: 0, ne_flag_steps: 0, steps: 0, rows: Vec::new(), ne_prev: false, ne_drops: Vec::new() });
    }
    if (scenario.yaw_inject.is_some() || scenario.yaw_hold.is_some()) && !matches!(steer_cfg, Some(SteerCfg { est: EstKind::Eskf3 })) {
        return Err(format!("scenario {}: yaw_inject needs --estimator eskf3", scenario.name));
    }
    let (ran, flight_steps, mut trace, ho) = match steer_cfg {
        None | Some(SteerCfg { est: EstKind::Mahony, .. }) => {
            let flight = Flight::new(Mahony::new(&tuning), SimCtl::new(&tuning, &ctl_fallbacks), CardAllocator::new(), &tuning, handshake, fw_flight::hover_ref::Settings::DEFAULT.ref_n);
            let flight = apply_excite(apply_hover(apply_param_gains(flight)?, scenario)?, scenario)?;
            run(flight, &mut world, scenario, pilot.as_mut(), ticks, &mut log, shadow.as_deref_mut(), steer.as_mut(), preroll.unwrap_or(0))
        }
        Some(SteerCfg { est: EstKind::MahonyBaro }) => {
            let flight = Flight::new(MahonyBaro::new(&tuning), SimCtl::new(&tuning, &ctl_fallbacks), CardAllocator::new(), &tuning, handshake, fw_flight::hover_ref::Settings::DEFAULT.ref_n);
            let flight = apply_excite(apply_hover(apply_param_gains(flight)?, scenario)?, scenario)?;
            run(flight, &mut world, scenario, pilot.as_mut(), ticks, &mut log, shadow.as_deref_mut(), steer.as_mut(), preroll.unwrap_or(0))
        }
        Some(SteerCfg { est: EstKind::Eskf3 }) => {
            let mut t = tuning;
            let f = env.magnetic_field_ned.v.ok_or("magnetic_field.ned is \"ask\"")?;
            t.nav_mag_declination_rad = f[1].atan2(f[0]) as f32;
            let core: &'static mut Eskf = Box::leak(Box::new(Eskf::new(&t).map_err(|e| format!("Eskf: {e:?}"))?));
            let vert: &'static mut Eskf = Box::leak(Box::new(vertical_filter(&t)?));
            let h = EskfSteer::new(core, &t).map_err(|e| format!("EskfSteer: {e:?}"))?;
            let mix = SteerMix::new(h, vert);
            let inject = scenario.yaw_inject.map(|y| (y.at_us + preroll.unwrap_or(0) * TICK_US, y.yaw_rad as f32));
            let hold = scenario.yaw_hold.map(|y| (y.at_us + preroll.unwrap_or(0) * TICK_US, y.yaw_rad as f32));
            let est = Mix3 { mix, info: info3.clone(), inject, hold, last_yaw: None };
            let flight = Flight::new(est, SimCtl::new(&tuning, &ctl_fallbacks), CardAllocator::new(), &tuning, handshake, fw_flight::hover_ref::Settings::DEFAULT.ref_n);
            let flight = apply_excite(apply_hover(apply_param_gains(flight)?, scenario)?, scenario)?;
            run(flight, &mut world, scenario, pilot.as_mut(), ticks, &mut log, shadow.as_deref_mut(), steer.as_mut(), preroll.unwrap_or(0))
        }
        Some(SteerCfg { est: EstKind::Ekf1 }) => {
            let est = LabSteering { est: Contract::new(Ekf1::new(&tuning)), info: info.clone() };
            let flight = Flight::new(est, SimCtl::new(&tuning, &ctl_fallbacks), CardAllocator::new(), &tuning, handshake, fw_flight::hover_ref::Settings::DEFAULT.ref_n);
            let flight = apply_excite(apply_hover(apply_param_gains(flight)?, scenario)?, scenario)?;
            run(flight, &mut world, scenario, pilot.as_mut(), ticks, &mut log, shadow.as_deref_mut(), steer.as_mut(), preroll.unwrap_or(0))
        }
        Some(SteerCfg { est: EstKind::Ekf2 }) => {
            let est = Lab2Steering { est: Contract::new(Ekf2::new(&tuning)), info: info.clone() };
            let flight = Flight::new(est, SimCtl::new(&tuning, &ctl_fallbacks), CardAllocator::new(), &tuning, handshake, fw_flight::hover_ref::Settings::DEFAULT.ref_n);
            let flight = apply_excite(apply_hover(apply_param_gains(flight)?, scenario)?, scenario)?;
            run(flight, &mut world, scenario, pilot.as_mut(), ticks, &mut log, shadow.as_deref_mut(), steer.as_mut(), preroll.unwrap_or(0))
        }
        Some(SteerCfg { est: EstKind::Ukf2 }) => {
            let est = Lab3Steering { est: Contract::new(Ukf2::new(&tuning)), info: info.clone() };
            let flight = Flight::new(est, SimCtl::new(&tuning, &ctl_fallbacks), CardAllocator::new(), &tuning, handshake, fw_flight::hover_ref::Settings::DEFAULT.ref_n);
            let flight = apply_excite(apply_hover(apply_param_gains(flight)?, scenario)?, scenario)?;
            run(flight, &mut world, scenario, pilot.as_mut(), ticks, &mut log, shadow.as_deref_mut(), steer.as_mut(), preroll.unwrap_or(0))
        }
        Some(cfg) => {
            let mut t = tuning;
            let f = env.magnetic_field_ned.v.ok_or("magnetic_field.ned is \"ask\"")?;
            t.nav_mag_declination_rad = f[1].atan2(f[0]) as f32;
            let aiding = if cfg.est == EstKind::Eskf1 { Aiding::Imu } else { Aiding::ImuBaro };
            let eskf = Eskf::with_aiding(&t, aiding).map_err(|e| format!("Eskf: {e:?}"))?;
            let est = Steering { eskf, info: info.clone() };
            let flight = Flight::new(est, SimCtl::new(&tuning, &ctl_fallbacks), CardAllocator::new(), &tuning, handshake, fw_flight::hover_ref::Settings::DEFAULT.ref_n);
            let flight = apply_excite(apply_hover(apply_param_gains(flight)?, scenario)?, scenario)?;
            run(flight, &mut world, scenario, pilot.as_mut(), ticks, &mut log, shadow.as_deref_mut(), steer.as_mut(), preroll.unwrap_or(0))
        }
    };

    if let (Some(prefix), Some(d)) = (DUMP_CSV.get(), &world.dump) {
        let name = cell.map_or(format!("{}-seed{seed}", scenario.name), |r| r.cell.name.clone());
        let heads = ["t_us,st_us,press,temp,tru_d", "t_us,st_us,lat,lon,alt_mm,vn,ve,vd,tn,te,td,tvn,tve,tvd", "t_us,error_m,airspeed_mps"];
        for ((ext, head), body) in ["baro", "gnss", "baroterm"].iter().zip(heads).zip(d) {
            let path = PathBuf::from(format!("{}-{name}.{ext}.csv", prefix.display()));
            std::fs::write(&path, format!("{head}\n{body}")).map_err(|e| format!("--dump-csv {}: {e}", path.display()))?;
        }
    }
    trace.weight_n = plant_card.mass.mass.v.unwrap_or(f64::NAN) * env.gravity.v.unwrap_or(f64::NAN);
    trace.thrust_scale_ratio = point.map_or(1.0, |p| p.kf_scale_ratio)
        * scenario.thrust_gain.map_or(1.0, |ThrustGain { from_ratio: g0, to_ratio: g1, .. }| if g0 == g1 { g0 } else { f64::NAN });
    let in_force = PARAM_GAINS.get().map_or(tuning, |g| tuning.with_gains(*g));
    trace.rate_imax_nm = in_force.atc_rat_imax_nm.map(f64::from);
    trace.angle_p_per_s = f64::from(in_force.atc_ang_rp_p_per_s);
    trace.angle_max_rad = f64::from(in_force.angle_max_rad);
    trace.battery_end_us = scenario.battery.volts.last().map_or(0, |r| r.t_us);
    if let Some(p) = &pilot {
        trace.phases = p.timeline().to_vec();
        let same = |set: Option<f64>, card: Option<f64>| set.is_none_or(|x| Some(x) == card);
        let same3 = |set: Option<[f64; 3]>, card: Option<[f64; 3]>| set.is_none_or(|x| Some(x) == card);
        trace.nominal = scenario.payload.is_empty()
            && sim.plant.is_none()
            && point.is_none_or(|q| q.kf_scale_ratio == 1.0 && q.inertia_scale_ratio == 1.0 && q.lag_s.is_none())
            && same(map.speed_at_level_min_rads, card.propulsion.speed_at_level_min.v)
            && same(air.drag_rotor_linear_meas, card.drag_rotor_linear.v)
            && same3(air.wind_ned_mps, env.wind_mean_ned.v)
            && same3(ground.imu1_gyro_bias_rads, card.imu1.gyro_bias.v)
            && same3(ground.imu1_accel_bias_mps2, card.imu1.accel_bias.v)
            && ground.roll_pitch_deg.is_none_or(|rp| rp == [0.0, 0.0]);
    }
    let (checks, mut notes) = judge(&scenario.verdict, &trace);
    match CONTROLLER.get().copied().unwrap_or(CtlKind::Pid) {
        CtlKind::Pid => {}
        CtlKind::Indi => notes.push(format!("ctl indi fallbacks {} model_steps {} model_entries {}", ctl_fallbacks.get(),
            INDI_MODEL_STEPS.load(std::sync::atomic::Ordering::Relaxed), INDI_MODEL_ENTRIES.load(std::sync::atomic::Ordering::Relaxed))),
        CtlKind::Aindi => {
            let g = AINDI_GAIN_RATIO.lock().map(|g| *g).unwrap_or([f32::NAN; 3]);
            let a = AINDI_ADAPT_STEPS.lock().map(|a| *a).unwrap_or([0; 3]);
            notes.push(format!("ctl aindi fallbacks {} model_steps {} model_entries {} gain_ratio {:.4} {:.4} {:.4} adapt_steps {} {} {}", ctl_fallbacks.get(),
                INDI_MODEL_STEPS.load(std::sync::atomic::Ordering::Relaxed), INDI_MODEL_ENTRIES.load(std::sync::atomic::Ordering::Relaxed),
                g[0], g[1], g[2], a[0], a[1], a[2]))
        }
        CtlKind::Lmpc => {
            let u = LMPC_UNCONVERGED.lock().map(|u| *u).unwrap_or([0; 3]);
            let r = LMPC_RESIDUAL.lock().map(|r| *r).unwrap_or([f32::NAN; 3]);
            notes.push(format!("ctl lmpc fallbacks {} unconverged {} {} {} residual_nm {:.3e} {:.3e} {:.3e}", ctl_fallbacks.get(),
                u[0], u[1], u[2], r[0], r[1], r[2]))
        }
        k => notes.push(format!("ctl {} fallbacks {}", k.name(), ctl_fallbacks.get())),
    }
    for &Adoption { t_us, old_n, new_n } in &trace.adoptions {
        notes.push(format!("HOVREF t_s {:.3} {:.3} -> {:.3} N adopted", t_us as f64 * 1e-6, old_n, new_n));
    }
    if let Some(st) = &steer {
        for d in &trace.touchdowns {
            let w: Vec<f64> = st.hist.iter().filter(|(t, _)| *t <= d.t_us && *t + 2_000_000 > d.t_us).map(|h| h.1).collect();
            let deg = f64::to_degrees;
            notes.push(format!(
                "TD t_s {:.4} tilt_err_max_2s_deg {:.4} tilt_err_mean_2s_deg {:.4} n {} truth_rate_dps {:.3} truth_tilt_deg {:.3} \
vh_ms {:.4} vz_ms {:.4}",
                d.t_us as f64 * 1e-6, deg(w.iter().copied().fold(0.0, f64::max)),
                deg(w.iter().sum::<f64>() / w.len().max(1) as f64), w.len(),
                deg(d.rates_rads.iter().map(|r| r * r).sum::<f64>().sqrt()), deg(d.tilt_rad),
                d.velocity_mps[0].hypot(d.velocity_mps[1]), d.velocity_mps[2]));
        }
    }
    let gains_line = PARAM_GAINS.get().map(|g| {
        let d = Gains::of(&Tuning::DEFAULT);
        let diff: Vec<String> = (0..GAIN_NAMES.len()).filter(|&i| g.values_any[i].to_bits() != d.values_any[i].to_bits())
            .map(|i| format!("{} {} (default {})", GAIN_NAMES[i], g.values_any[i], d.values_any[i])).collect();
        if diff.is_empty() { "gains         from --params: all 14 at the defaults".to_string() } else { format!("gains         from --params, differing from the defaults: {}", diff.join(", ")) }
    });
    let kept = keep || checks.iter().any(|c| !c.pass);
    if kept {
        log.write(out)?;
    }

    let last = world.backend.truth();
    let c = log.counts;
    let mut summary = vec![
        format!("scenario      {}", scenario.name),
        format!("point         {}", point.map_or("card".to_string(), |p| p.text())),
        format!("duration      {} s", scenario.duration_s),
        format!("ticks         {} (125 us each)", ran),
        format!("flight steps  {}", flight_steps),
        format!("records       MSG {}, IMU {}, TRU {}, ROT {}, NAV/SETP/DMD/MOT {} each, RCS {}",
            c.msg, c.imu, c.tru, c.rot, c.step, c.rcs),
        format!("final position NED {:.4?} m", last.position_m),
        format!("final velocity NED {:.4?} m/s", last.velocity_mps),
        if kept { format!("log           {}", out.display()) } else { "log           not kept (every check passed)".to_string() },
    ];
    summary.extend(gains_line);
    summary.extend(sim.plant.as_ref().map(|p| format!("plant card    {} sha256 {}", p.name, p.sha256)));
    summary.extend(PARAM_HOVER.get().map(|v| {
        let (s, note) = fw_settings::hover::settings(v);
        format!("hover         from --params: ref {} N ({}), learn {}, bounds {}..{} N, PILOT_THR_MAX_G {}, compiled card hash {}{}",
            s.ref_n, s.source.text(), s.learn, s.min_n, s.max_n, s.pilot_thrust_max_g, fw_flight::hover_ref::card_hash(),
            note.map_or(String::new(), |n| format!("; {n}")))
    }));
    if let Some(x) = scenario.excite {
        let (runs, refusals) = excite_runs(&trace);
        let wave = if x.wave == fw_flight::excite::WAVE_CHIRP { "chirp" } else { "doublet" };
        summary.push(format!("excite        axis {} wave {wave} scale {} records EXC {}: {} runs, {} refusals", x.axis, x.scale_frac, c.exc, runs.len(), refusals.len()));
        summary.extend(runs.iter().enumerate().map(|(i, r)| excite_line(i, wave, r)));
        summary.extend(refusals.iter().map(|&(t, ax, st)| format!("EXC refusal at {:.3} s axis {ax} code {st}", t as f64 * 1e-6)));
    }
    if let Some(p) = &pilot {
        summary.push(format!("records       GND {}, PIL {}", c.gnd, c.pil));
        summary.push(format!("pilot         full collective / m g = {:.4} (nominal card)", p.full_ratio()));
        let (c_lift, at_switch) = (p.c_lift_ratio(), p.at_switch_ratio());
        summary.push(format!(
            "pilot         thrust ratio at lift-off seen (c_lift) {:.4}, at the ramp-to-height switch {:.4}",
            c_lift.unwrap_or(f64::NAN),
            at_switch.unwrap_or(f64::NAN)
        ));
        for (i, ph) in p.timeline().iter().enumerate() {
            let how = match ph.end {
                None => "not ended (duration_s reached)".to_string(),
                Some((t, Ending::Time)) => format!("ended {:.3} s by time", t as f64 * 1e-6),
                Some((t, Ending::Event)) => format!("ended {:.3} s by event", t as f64 * 1e-6),
                Some((t, Ending::Timeout)) => format!("ended {:.3} s by TIMEOUT", t as f64 * 1e-6),
            };
            summary.push(format!("PHASE {i:>2} {:<8} start {:>7.3} s  {how}", ph.name, ph.start_us as f64 * 1e-6));
        }
    }
    let hands_off = Some(ho_line(scenario, &trace, &ho));
    if let (Ok(dir), Some(_)) = (std::env::var("MARV_HO_DUMP2"), &hands_off) {
        let name = cell.map_or(format!("{}-seed{seed}", scenario.name), |r| r.cell.name.clone());
        DUMP2.with(|d| std::fs::write(Path::new(&dir).join(format!("{}-{name}.csv", scenario.name)), d.borrow().as_bytes())).map_err(|e| format!("MARV_HO_DUMP2: {e}"))?;
    }
    if let (Ok(dir), Some(&(lost, _))) = (std::env::var("MARV_HO_DUMP"), scenario.rc_lost.first()) {
        let name = cell.map_or(format!("{}-seed{seed}", scenario.name), |r| r.cell.name.clone());
        let mut text = String::from("t_s,state,tf,vel_ne,pos_ne,heading,pos_covered,pos_d,vel_d,nav_vn,nav_ve,true_vn,true_ve,true_n,true_e,true_h,gated,anchor\n");
        for (p, h) in trace.steps.iter().zip(&ho) {
            if p.t_us + 2_000_000 < lost || p.t_us > lost + 25_000_000 {
                continue;
            }
            text.push_str(&format!("{:.5},{},{},{},{},{},{},{},{},{:.3},{:.3},{:.3},{:.3},{:.3},{:.3},{:.3},{},{}\n", p.t_us as f64 * 1e-6, h.state,
                u8::from(h.tf), u8::from(h.vne), u8::from(h.pne), u8::from(h.hdg), u8::from(p.position_covered), u8::from(p.pos_d_valid),
                u8::from(p.vel_d_valid), h.nav_v[0], h.nav_v[1], p.truth_vel_mps[0], p.truth_vel_mps[1], p.truth_pos_m[0], p.truth_pos_m[1],
                -p.truth_pos_m[2], h.gated, u8::from(h.anchor.is_some())));
        }
        std::fs::write(Path::new(&dir).join(format!("{name}.csv")), text).map_err(|e| format!("MARV_HO_DUMP: {e}"))?;
    }
    if let Ok(dir) = std::env::var("MARV_MS_CSV") {
        let name = cell.map_or(format!("{}-seed{seed}", scenario.name), |r| r.cell.name.clone());
        let mut text = String::from("t_s,state,mode,leg,armed,motors,on_ground,true_n,true_e,true_h,true_vn,true_ve,true_vd\n");
        let mut prev = u8::MAX;
        for (k, (p, h)) in trace.steps.iter().zip(&ho).enumerate() {
            if k % 8 != 0 && h.state == prev {
                continue;
            }
            prev = h.state;
            let i = trace.esc.partition_point(|e| e.0 <= p.t_us);
            let motors = i > 0 && trace.esc[i - 1].1.iter().any(|&l| l > 0);
            text.push_str(&format!("{:.4},{},{},{},{},{},{},{:.3},{:.3},{:.3},{:.3},{:.3},{:.3}\n", p.t_us as f64 * 1e-6, h.state, p.mode,
                h.leg.map_or(-1, i32::from), u8::from(p.armed), u8::from(motors), u8::from(p.on_ground), p.truth_pos_m[0], p.truth_pos_m[1],
                -p.truth_pos_m[2], p.truth_vel_mps[0], p.truth_vel_mps[1], p.truth_vel_mps[2]));
        }
        std::fs::write(Path::new(&dir).join(format!("{name}.csv")), text).map_err(|e| format!("MARV_MS_CSV: {e}"))?;
    }
    let steer = steer_cfg.zip(steer).map(|(cfg, st)| {
        let info = match cfg.est {
            EstKind::Mahony | EstKind::MahonyBaro => None,
            EstKind::Eskf3 => {
                let i = info3.borrow();
                Some((i.bias_max, i.stats.reinits))
            }
            _ => Some(info.get()),
        };
        st.line(cfg, info, trace.liftoffs.first().copied(), windows)
    });
    Ok(Outcome { summary, checks, notes, shadow: shadow.map(|s| s.line()), steer, hands_off })
}

fn refusals(spread: &Spread, scenarios: &[Scenario], cells: &[Cell], card: &Card, env: &Env) -> Vec<String> {
    let mut seen: Vec<String> = Vec::new();
    let mut out = Vec::new();
    for cell in cells {
        let mut faults = spread.range_errors(cell, card, env);
        if spread.ground[cell.ground].roll_pitch_deg.is_some() && !matches!(scenarios[cell.scenario].start, Start::Ground { .. }) {
            faults.push(format!("ground slope: scenario {} does not start on the ground", scenarios[cell.scenario].name));
        }
        for f in faults {
            if !seen.contains(&f) {
                out.push(format!("cell {}: {f}", cell.name));
                seen.push(f);
            }
        }
    }
    out
}

enum Failure {
    Usage(String),
    Error(String),
}

impl From<String> for Failure {
    fn from(e: String) -> Failure {
        Failure::Error(e)
    }
}

impl From<&str> for Failure {
    fn from(e: &str) -> Failure {
        Failure::Error(e.to_string())
    }
}

fn preroll_ok(sc: &Scenario) -> Result<(), String> {
    let at = |m: &str| format!("--preroll: scenario {} {m}", sc.name);
    if !matches!(sc.start, Start::Air | Start::AirOverGround) || sc.pilot.is_some() {
        return Err(at("is a ground start or has a pilot; it has its own ground phase"));
    }
    if sc.velocity_ned_mps != [0.0; 3] || sc.rates_rads != [0.0; 3] {
        return Err(at("has a non-zero initial velocity or rate"));
    }
    if row_at(&sc.rc_script, 0).arm {
        return Err(at("arms at time 0"));
    }
    Ok(())
}

fn go(args: &Args) -> Result<bool, Failure> {
    let join = |errs: Vec<String>| errs.join("\n");
    let card = Card::load(&args.card).map_err(join)?;
    if marv_card::CARD_SHA256 != card.sha256 {
        return Err(format!(
            "card {} (sha256 {}) is not the card compiled into the firmware constants (sha256 {}); rebuild",
            args.card.display(), card.sha256, marv_card::CARD_SHA256
        )
        .into());
    }
    let sim = match &args.plant_card {
        Some(p) => Card::load_with_plant(&args.card, p).map_err(join)?,
        None => card.clone(),
    };
    let env = match &args.home {
        None => Env::load(&args.env).map_err(join)?,
        Some(home) => {
            marv_card::check_home_override(&args.env, &home.to_string_lossy())?;
            Env::load_with_home(&args.env, home).map_err(join)?
        }
    };
    match &args.job {
        Job::One { scenario, out, point } => {
            let seed = args.seed.ok_or(Failure::Usage("--seed is required with --scenario".to_string()))?;
            let scenario = Scenario::load(scenario)?;
            if args.preroll.is_some() {
                preroll_ok(&scenario).map_err(Failure::Usage)?;
            }
            let o = run_one(&card, &sim, &env, &scenario, seed, *point, None, out, true, args.shadow, args.steer, args.preroll, &args.windows)?;
            for line in o.summary.iter().chain(&o.notes).chain(&o.shadow).chain(&o.steer).chain(&o.hands_off) {
                println!("{line}");
            }
            for c in &o.checks {
                println!("CHECK {} {} {} {}", c.name, c.measured, c.limit, if c.pass { "PASS" } else { "FAIL" });
            }
            let pass = o.checks.iter().all(|c| c.pass);
            println!("RESULT: {}", if pass { "PASS" } else { "FAIL" });
            Ok(pass)
        }
        Job::Spread { spread: spread_file, out_dir, only, logs } => {
            let started = Instant::now();
            let spread = Spread::load(spread_file)?;
            let scenarios = spread.scenarios.iter().map(Scenario::load).collect::<Result<Vec<_>, _>>()?;
            if args.preroll.is_some() {
                for sc in &scenarios {
                    preroll_ok(sc).map_err(Failure::Usage)?;
                }
            }
            let names: Vec<String> = scenarios.iter().map(|s| s.name.clone()).collect();
            let mut cells = spread.cells(&names, args.seed).map_err(Failure::Usage)?;
            let refused = refusals(&spread, &scenarios, &cells, &card, &env);
            if !refused.is_empty() {
                return Err(format!("refused, nothing was run:\n{}", refused.join("\n")).into());
            }
            if let Some(name) = only {
                cells.retain(|c| &c.name == name);
                if cells.is_empty() {
                    return Err(format!("--only {name}: no such cell in {}", spread_file.display()).into());
                }
            }
            if let Some(p) = &sim.plant {
                println!("plant card  {} sha256 {}", p.name, p.sha256);
            }
            for (i, p) in spread.points.iter().enumerate() {
                println!("P{i}  {}", p.text());
            }
            for (i, m) in spread.maps.iter().enumerate() {
                println!("map {}  {}", (b'A' + i as u8) as char, m.text());
            }
            for (i, a) in spread.air.iter().enumerate() {
                println!("air{}  {}", i + 1, a.text());
            }
            for (i, g) in spread.ground.iter().enumerate() {
                let parts = g.parts();
                println!("gnd{}  {}", i + 1, if parts.is_empty() { "card".to_string() } else { parts.join("; ") });
            }
            let width = cells.iter().map(|c| c.name.len()).max().unwrap_or(0);
            let mut counts: Vec<(String, usize, usize)> = Vec::new();
            let mut passed = 0;
            let mut cell_pass: Vec<bool> = Vec::new();
            for cell in &cells {
                let run = Run {
                    cell,
                    map: spread.maps[cell.map],
                    air: spread.air[cell.air],
                    ground: spread.ground[cell.ground],
                };
                let out = out_dir.join(format!("{}.BIN", cell.name));
                let keep = only.is_some() || *logs == Logs::All;
                let o = run_one(&card, &sim, &env, &scenarios[cell.scenario], cell.seed, Some(spread.points[cell.point]),
                    Some(&run), &out, keep, args.shadow, args.steer, args.preroll, &args.windows)?;
                if only.is_some() {
                    for line in o.summary.iter().chain(&o.notes) {
                        println!("{line}");
                    }
                    for c in &o.checks {
                        println!("CHECK {} {} {} {}", c.name, c.measured, c.limit, if c.pass { "PASS" } else { "FAIL" });
                    }
                }
                let mut failing = Vec::new();
                for c in &o.checks {
                    let i = counts.iter().position(|(n, _, _)| *n == c.name).unwrap_or_else(|| {
                        counts.push((c.name.clone(), 0, 0));
                        counts.len() - 1
                    });
                    counts[i].2 += 1;
                    if !c.pass {
                        counts[i].1 += 1;
                        failing.push(c.name.as_str());
                    }
                }
                passed += usize::from(failing.is_empty());
                cell_pass.push(failing.is_empty());
                println!("{:<width$}  {}  {}", cell.name, if failing.is_empty() { "PASS" } else { "FAIL" }, failing.join(", "));
                if let Some(line) = &o.shadow {
                    println!("{:<width$}  {line}", cell.name);
                }
                if let Some(line) = &o.steer {
                    println!("{:<width$}  {line}", cell.name);
                }
                if let Some(line) = &o.hands_off {
                    println!("{:<width$}  {line}", cell.name);
                }
                let _ = std::io::stdout().flush();
            }
            println!("failures by check (cells failing / cells judged):");
            for (name, failed, judged) in &counts {
                println!("  {name:<22} {failed:>4} / {judged}");
            }
            println!("PASS cells {passed} of {}", cells.len());
            let mut grid = vec![vec![(0usize, 0usize); spread.air.len()]; spread.ground.len()];
            for (cell, ok) in cells.iter().zip(&cell_pass) {
                let g = &mut grid[cell.ground][cell.air];
                g.0 += usize::from(*ok);
                g.1 += 1;
            }
            for (g, row) in grid.iter().enumerate() {
                let (p, n) = row.iter().fold((0, 0), |a, c| (a.0 + c.0, a.1 + c.1));
                println!("PASS gnd{} {p} of {n}", g + 1);
            }
            for a in 0..spread.air.len() {
                let (p, n) = grid.iter().fold((0, 0), |s, row| (s.0 + row[a].0, s.1 + row[a].1));
                println!("PASS air{} {p} of {n}", a + 1);
            }
            println!("PASS by ground (rows) x air (columns), cells passing / cells run:");
            for (g, row) in grid.iter().enumerate() {
                let cols: Vec<String> = row.iter().map(|(p, n)| format!("{p:>3} / {n:<3}")).collect();
                println!("  gnd{}  {}", g + 1, cols.join("  "));
            }
            println!("wall time {:.1} s", started.elapsed().as_secs_f64());
            let all = passed == cells.len();
            println!("RESULT: {}", if all { "PASS" } else { "FAIL" });
            Ok(all)
        }
    }
}

fn main() -> ExitCode {
    let argv: Vec<String> = std::env::args().skip(1).collect();
    let args = match parse_args(&argv) {
        Ok(Some(args)) => args,
        Ok(None) => {
            println!("{USAGE}");
            return ExitCode::SUCCESS;
        }
        Err(e) => {
            eprintln!("marv-run: {e}\n{USAGE}");
            return ExitCode::from(2);
        }
    };
    match go(&args) {
        Ok(true) => ExitCode::SUCCESS,
        Ok(false) => ExitCode::from(3),
        Err(Failure::Usage(e)) => {
            eprintln!("marv-run: {e}\n{USAGE}");
            ExitCode::from(2)
        }
        Err(Failure::Error(e)) => {
            eprintln!("marv-run: {e}");
            ExitCode::from(1)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{MOTOR_POLES, erpm_lines, tilt_err, vertical_filter};
    use fw_flight::tuning::Tuning;

    #[test]
    fn the_eskf3_vertical_filter_fuses_gps_vertical_velocity_as_the_firmware_builds_it() {
        let f = vertical_filter(&Tuning::DEFAULT).unwrap();
        assert!(f.gps_vd());
    }

    #[test]
    fn each_plant_rotor_reports_on_its_own_dshot_line() {
        let rads = [0.0, 300.0, 600.0, 900.0];
        let lines = erpm_lines(rads, 7);
        for (line, w) in rads.iter().enumerate() {
            let want = (w * 60.0 / std::f64::consts::TAU * f64::from(MOTOR_POLES / 2)).round() as u32;
            assert_eq!(lines[line], Some((want, 7)), "line {line}");
        }
    }

    fn q(roll: f64, pitch: f64, yaw: f64) -> [f64; 4] {
        let (cr, sr, cp, sp, cy, sy) = ((roll / 2.0).cos(), (roll / 2.0).sin(), (pitch / 2.0).cos(), (pitch / 2.0).sin(),
            (yaw / 2.0).cos(), (yaw / 2.0).sin());
        [cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy]
    }

    #[test]
    fn tilt_error_ignores_yaw() {
        let (r, p) = (0.3f64, -0.2f64);
        for yaw in [90f64, 180.0] {
            assert!(tilt_err(q(r, p, 0.0), q(r, p, yaw.to_radians())) < 1e-9, "yaw {yaw}");
        }
        let e = tilt_err(q(0.0, 0.0, 0.7), q(10f64.to_radians(), 0.0, 0.7));
        assert!((e.to_degrees() - 10.0).abs() < 1e-9, "{}", e.to_degrees());
    }
}
