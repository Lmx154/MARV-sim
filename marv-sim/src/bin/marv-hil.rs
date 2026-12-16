use fw_core::hil;
use fw_core::rc::{Sticks, Switch3};
use fw_core::sample::{BaroReading, GnssReading, MagReading};
use marv_card::{Card, Env, PlantCard};
use marv_sim::payload::{Item, Payload};
use marv_sim::rng::Rng;
use marv_sim::scenario::Point;
use marv_sim::sensors::ImuModel;
use marv_sim::slow_sensors::SlowSensors;
use marv_sim::{Backend, MotorModel, NativeBackend, Plant, Reaction, Start, Truth};
use nix::poll::{PollFd, PollFlags, PollTimeout, poll};
use nix::sys::signal::{SigSet, Signal};
use nix::sys::termios::{FlushArg, SetArg, SpecialCharacterIndices, cfmakeraw, tcflush, tcgetattr, tcsetattr};
use std::collections::VecDeque;
use std::fs::{File, OpenOptions};
use std::io::{BufRead, Read, Write};
use std::net::UdpSocket;
use std::os::fd::AsFd;
use std::os::unix::fs::OpenOptionsExt;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{Receiver, Sender, channel};
use std::time::{Duration, Instant};

const TICK_US: u64 = 125;
const MOTOR_POLES: i32 = 14;
const PACK_REST_V: f64 = 16.0;
const POSE_PERIOD: Duration = Duration::from_micros(16_667);
const REPORT_PERIOD: Duration = Duration::from_secs(1);
const BATT_PERIOD_US: u64 = 100_000;
const MAX_STEP_US: u64 = 20_000;
const THROTTLE_OFFSET: u16 = 47;
const STOPPED_ERPM_VALUE: u16 = 0xFFF;
const MAX_PERIOD_US: u32 = 0x1FF << 7;
const TOKEN_RING: usize = 4096;
const RC_PERIOD_US: u64 = 20_000;
const RC_ANGLE_US: f32 = 400.0;
const RC_THROTTLE_MIN_US: f32 = 1100.0;
const RC_THROTTLE_SPAN_US: f32 = 800.0;
const RC_CENTER_US: u16 = 1500;
const RC_SWITCH_HIGH_US: u16 = 2000;
const RC_SWITCH_LOW_US: u16 = 1000;
const RC_MODE_LOW_US: u16 = 1100;
const RC_MODE_HIGH_US: u16 = 1900;
const ARM_LOW_US: u64 = 500_000;
const ARM_HIGH_US: u64 = 1_000_000;
const ARM_PC_SLACK: Duration = Duration::from_secs(2);
const READ_WAIT: Duration = Duration::from_millis(2);
const SETTLE_DEFAULT_S: f64 = 12.0;
const RTT_BUCKET_US: u64 = 10;
const RTT_BUCKETS: usize = 10_000;
const MIN_MASS_KG: f64 = 0.5;
const HIL_SATS: u8 = 14;
const HIL_HDOP_X100: u16 = 80;
const HIL_VDOP_X100: u16 = 120;
const THRUST_GAIN_RANGE: (f64, f64) = (0.5, 1.5);
const WIND_RANGE_MPS: (f64, f64) = (0.0, 15.0);
const WIND_FROM_RANGE_DEG: (f64, f64) = (0.0, 360.0);
const GUST_RANGE_MPS: (f64, f64) = (0.0, 5.0);
const WIND_ROTOR_DRAG_N_PER_MPS: f64 = 0.2;
const GUST_TAU_S: f64 = 2.0;
const GUST_STREAM: u64 = 20;
const ENV_WORDS: [&str; 3] = ["payload", "thrust", "wind"];
const TORQUE_RANGE_NM: (f64, f64) = (-1.0, 1.0);
const TORQUE_HOLD_RANGE_S: (f64, f64) = (0.001, 10.0);
const RC_WORDS: [&str; 9] = ["arm", "arm_wait", "disarm", "mode", "mission", "exc", "thr", "stick", "center"];

static STOP: AtomicBool = AtomicBool::new(false);
static READY: AtomicBool = AtomicBool::new(false);
static ARM_WAITING: AtomicBool = AtomicBool::new(false);

const USAGE: &str = "usage: marv-hil [--port /dev/serial/by-id/...-if02] [--card marv-card/marv.toml] [--env env/default.toml]
                [--seed 1] [--gz 127.0.0.1:14660 | --no-gz] [--script <file>] [--no-reset] [--selftest]
                [--rc virtual|none] [--settle <s>] [--payload-kg <kg>] [--thrust-gain <g>]
                [--point <kf_scale>,<inertia_scale>,<lag_s or ->] [--plant-card <file>]
                [--wind-mps <s>] [--wind-from-deg <d>] [--gust-mps <sd>]
Virtual transmitter (stdin, or --script with `sleep <s>` lines): arm | arm_wait <s> | disarm | mode angle|alt|pos | mission on|off | exc on|off |
thr <0..1> | stick <roll> <pitch> <yaw> (-1..1) | center | status | mute | quit. Rc frames start with the first such command.
arm_wait <s> arms like a pilot who waits for the vehicle: arm switch low, then high; if any motor level is above 0 within 1 s
the script goes on, else the switch goes low and it tries again; after <s> seconds of the board's clock it stops with a message
and a non-zero exit, switch low. Use it in a script instead of a fixed `sleep` before `arm`.
--rc none refuses those RC commands and never sends an Rc frame (fly with a real transmitter). --settle <s> (default 12):
RC commands wait until the board has run that long since its (re)start. A summary line is printed at exit.
The board is the clock master. This tool opens the board's second USB serial port, steps the plant by each Motors frame
and answers with sensors. Arm with the transmitter; connect marv-gcs to the board's first USB port.
At start it sends Reset (honoured only while disarmed), waits for the board to re-enumerate and reopens the port,
so each session starts from a clean boot; --no-reset skips that.
Vehicle and environment (defaults: the card and the env file). --payload-kg <kg>: a point mass at the card's centre of mass,
negative for a lighter vehicle; the total must stay >= 0.5 kg. --thrust-gain <g> (0.5..1.5): propeller and motor efficiency,
a scale on all four rotors' thrust. The card has no drag (placeholder 0), so while wind or gust is nonzero the rotors get 0.2 N/(m/s). --point <kf_scale>,<inertia_scale>,<lag_s or -> (as marv-run): thrust coefficient and inertia scales and one motor lag, each kept inside the card's range; not together with --thrust-gain. --wind-mps <s> (0..15), --wind-from-deg <d> (0..360, meteorological: 0 = from north,
90 = from east), --gust-mps <sd> (0..5, horizontal gusts, first-order lag 2 s). Console, at any time and in both --rc modes,
applied at the next plant step with the plant state unchanged: payload <kg> | thrust <g> | wind <mps> <from_deg> <gust_mps>.
`hil: env | mass ...` is printed at start and after every change. --plant-card <file> (as marv-run): records laid over the card
for the plant and the sensors only, the board keeps its compiled card; `hil: plant card <name> sha256 <hex>` is printed at start
and after the summary.
Faults, console or script, at any time: torque <roll> <pitch> <yaw> <s>: a body-frame torque (N m, each -1..1) added to the plant
for <s> seconds (0.001..10) of plant time, from the next plant step; a new torque replaces the one in force. radio off|on: only
the Rc frames stop (the board sees its receiver go silent) and come back with the radio's present state. baro off|on: only the
Baro frames stop and come back. Each prints the board time of the last Motors frame; the torque prints it again when it ends.";

const GCR: [u8; 16] = [
    0b11001, 0b11011, 0b10010, 0b10011, 0b11101, 0b10101, 0b10110, 0b10111, 0b11010, 0b01001, 0b01010, 0b01011, 0b11110,
    0b01101, 0b01110, 0b01111,
];

struct Args {
    port: Option<PathBuf>,
    card: PathBuf,
    plant_card: Option<PathBuf>,
    env: PathBuf,
    seed: u64,
    gz: Option<String>,
    selftest: bool,
    script: Option<PathBuf>,
    reset: bool,
    rc_virtual: bool,
    settle_s: f64,
    payload_kg: Option<f64>,
    thrust_gain: Option<f64>,
    point: Option<Point>,
    wind_mps: Option<f64>,
    wind_from_deg: Option<f64>,
    gust_mps: Option<f64>,
}

fn checked(value: f64, name: &str, range: (f64, f64)) -> Result<f64, String> {
    Some(value).filter(|v| (range.0..=range.1).contains(v)).ok_or(format!("{name}: a number in {}..{}", range.0, range.1))
}

fn in_range(text: &str, name: &str, range: (f64, f64)) -> Result<f64, String> {
    checked(text.parse::<f64>().unwrap_or(f64::NAN), name, range)
}

fn finite(text: &str, name: &str) -> Result<f64, String> {
    text.parse::<f64>().ok().filter(|v| v.is_finite()).ok_or(format!("{name}: a number"))
}

struct Ambient {
    card_kg: f64,
    card_drag_n_per_mps: f64,
    payload_kg: f64,
    thrust_gain: f64,
    point: Option<Point>,
    wind_mps: f64,
    wind_from_deg: f64,
    gust_mps: f64,
    wind_down_mps: f64,
}

impl Ambient {
    fn mass_kg(&self) -> f64 {
        Payload { items: vec![Item { name: "payload".into(), mass_meas: self.payload_kg, position_frd_m: [0.0; 3], inertia_meas: None }], ..Payload::default() }
            .compose(self.card_kg, &[[0.0; 3]; 3])
            .mass_meas
    }

    fn set_payload_kg(&mut self, payload_kg: f64) -> Result<(), String> {
        if !payload_kg.is_finite() || self.card_kg + payload_kg < MIN_MASS_KG {
            return Err(format!("payload: a number that keeps the total mass >= {MIN_MASS_KG} kg (card {:.3} kg)", self.card_kg));
        }
        self.payload_kg = payload_kg;
        Ok(())
    }

    fn set_thrust_gain(&mut self, gain: f64) -> Result<(), String> {
        self.thrust_gain = checked(gain, "thrust", THRUST_GAIN_RANGE)?;
        Ok(())
    }

    fn set_wind(&mut self, mps: f64, from_deg: f64, gust_mps: f64) -> Result<(), String> {
        let mps = checked(mps, "wind speed", WIND_RANGE_MPS)?;
        let from_deg = checked(from_deg, "wind from", WIND_FROM_RANGE_DEG)?;
        let gust_mps = checked(gust_mps, "gust", GUST_RANGE_MPS)?;
        (self.wind_mps, self.wind_from_deg, self.gust_mps) = (mps, from_deg, gust_mps);
        Ok(())
    }

    fn rotor_drag_n_per_mps(&self) -> f64 {
        if self.wind_mps > 0.0 || self.gust_mps > 0.0 {
            self.card_drag_n_per_mps.max(WIND_ROTOR_DRAG_N_PER_MPS)
        } else {
            self.card_drag_n_per_mps
        }
    }

    fn mean_ned_mps(&self) -> [f64; 3] {
        let from_rad = self.wind_from_deg.to_radians();
        [-self.wind_mps * from_rad.cos(), -self.wind_mps * from_rad.sin(), self.wind_down_mps]
    }

    fn line(&self) -> String {
        let point = self.point.map_or(String::new(), |p| format!(" | point {}", p.text()));
        format!(
            "hil: env | mass {:.3} kg (card {:.3} kg, payload {:.3} kg) | thrust gain {:.2} | wind {:.2} m/s from {:.2} deg | gust {:.2} m/s{}",
            self.mass_kg(),
            self.card_kg,
            self.payload_kg,
            self.thrust_gain,
            self.wind_mps,
            self.wind_from_deg,
            self.gust_mps,
            point
        )
    }

    fn apply_console(&mut self, line: &str) -> Result<(), String> {
        let w: Vec<&str> = line.split_whitespace().collect();
        match w.as_slice() {
            ["payload", kg] => self.set_payload_kg(finite(kg, "payload")?),
            ["thrust", g] => self.set_thrust_gain(finite(g, "thrust")?),
            ["wind", s, d, g] => self.set_wind(finite(s, "wind speed")?, finite(d, "wind from")?, finite(g, "gust")?),
            _ => Err("payload <kg> | thrust <g> | wind <mps> <from_deg> <gust_mps>".into()),
        }
    }
}

fn is_env_command(line: &str) -> bool {
    line.split_whitespace().next().is_some_and(|w| ENV_WORDS.contains(&w))
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Fault {
    Torque { torque_nm: [f64; 3], hold_s: f64 },
    Radio(bool),
    Baro(bool),
}

fn fault(line: &str) -> Option<Result<Fault, String>> {
    let w: Vec<&str> = line.split_whitespace().collect();
    let on = |word: &str| match word {
        "on" => Ok(true),
        "off" => Ok(false),
        _ => Err(format!("{line}: on or off")),
    };
    Some(match w.as_slice() {
        ["torque", r, p, y, s] => (|| {
            let axis = |text: &str, name: &str| in_range(text, name, TORQUE_RANGE_NM);
            Ok(Fault::Torque {
                torque_nm: [axis(r, "torque roll")?, axis(p, "torque pitch")?, axis(y, "torque yaw")?],
                hold_s: in_range(s, "torque seconds", TORQUE_HOLD_RANGE_S)?,
            })
        })(),
        ["torque", ..] => Err("torque <roll> <pitch> <yaw> <s>".into()),
        ["radio", word] => on(word).map(Fault::Radio),
        ["baro", word] => on(word).map(Fault::Baro),
        ["radio" | "baro", ..] => Err(format!("{line}: radio on|off or baro on|off")),
        _ => return None,
    })
}

fn perturbed_card(card: &Card, point: Option<Point>) -> Result<Card, String> {
    let mut plant_card = card.clone();
    if let Some(p) = point {
        let faults = p.range_errors(card);
        if !faults.is_empty() {
            return Err(format!("--point {}: {}", p.text(), faults.join("; ")));
        }
        p.apply(&mut plant_card);
    }
    Ok(plant_card)
}

fn parse_args() -> Result<Option<Args>, String> {
    parse_from(std::env::args().skip(1))
}

fn parse_from(mut it: impl Iterator<Item = String>) -> Result<Option<Args>, String> {
    let mut a = Args {
        port: None,
        card: "marv-card/marv.toml".into(),
        plant_card: None,
        env: "env/default.toml".into(),
        seed: 1,
        gz: Some("127.0.0.1:14660".into()),
        selftest: false,
        script: None,
        reset: true,
        rc_virtual: true,
        settle_s: SETTLE_DEFAULT_S,
        payload_kg: None,
        thrust_gain: None,
        point: None,
        wind_mps: None,
        wind_from_deg: None,
        gust_mps: None,
    };
    while let Some(k) = it.next() {
        let mut v = || it.next().ok_or(format!("{k} needs a value"));
        match k.as_str() {
            "--port" => a.port = Some(v()?.into()),
            "--card" => a.card = v()?.into(),
            "--plant-card" => a.plant_card = Some(v()?.into()),
            "--env" => a.env = v()?.into(),
            "--seed" => a.seed = v()?.parse().map_err(|e| format!("--seed: {e}"))?,
            "--gz" => a.gz = Some(v()?),
            "--no-gz" => a.gz = None,
            "--script" => a.script = Some(v()?.into()),
            "--selftest" => a.selftest = true,
            "--no-reset" => a.reset = false,
            "--rc" => {
                a.rc_virtual = match v()?.as_str() {
                    "virtual" => true,
                    "none" => false,
                    other => return Err(format!("--rc {other}: virtual or none")),
                }
            }
            "--settle" => {
                a.settle_s = v()?.parse().ok().filter(|s: &f64| s.is_finite() && *s >= 0.0).ok_or("--settle: seconds >= 0")?
            }
            "--payload-kg" => a.payload_kg = Some(finite(&v()?, "--payload-kg")?),
            "--thrust-gain" => a.thrust_gain = Some(in_range(&v()?, "--thrust-gain", THRUST_GAIN_RANGE)?),
            "--point" => a.point = Some(Point::parse(&v()?)?),
            "--wind-mps" => a.wind_mps = Some(in_range(&v()?, "--wind-mps", WIND_RANGE_MPS)?),
            "--wind-from-deg" => a.wind_from_deg = Some(in_range(&v()?, "--wind-from-deg", WIND_FROM_RANGE_DEG)?),
            "--gust-mps" => a.gust_mps = Some(in_range(&v()?, "--gust-mps", GUST_RANGE_MPS)?),
            "-h" | "--help" => return Ok(None),
            _ => return Err(format!("unknown argument {k}")),
        }
    }
    if a.point.is_some() && a.thrust_gain.is_some() {
        return Err("--point and --thrust-gain both scale thrust: give one of them".into());
    }
    Ok(Some(a))
}

fn default_port() -> Result<PathBuf, String> {
    let dir = std::fs::read_dir("/dev/serial/by-id").map_err(|e| format!("/dev/serial/by-id: {e}"))?;
    let mut found: Vec<PathBuf> =
        dir.filter_map(Result::ok).map(|e| e.path()).filter(|p| p.to_string_lossy().ends_with("-if02")).collect();
    found.sort();
    match found.len() {
        1 => found.pop().ok_or_else(|| "no -if02 port".to_string()),
        0 => Err("no /dev/serial/by-id/*-if02 port; pass --port".into()),
        n => Err(format!("{n} ports match *-if02; pass --port")),
    }
}

trait Port {
    fn read_some(&mut self, buf: &mut [u8], wait: Duration) -> std::io::Result<usize>;
    fn write_all_bytes(&mut self, bytes: &[u8]) -> std::io::Result<()>;
}

struct Serial {
    file: File,
}

impl Serial {
    fn open(path: &std::path::Path) -> Result<Serial, String> {
        let file = OpenOptions::new()
            .read(true)
            .write(true)
            .custom_flags(nix::libc::O_NOCTTY)
            .open(path)
            .map_err(|e| format!("{}: {e}", path.display()))?;
        let mut t = tcgetattr(file.as_fd()).map_err(|e| format!("tcgetattr: {e}"))?;
        cfmakeraw(&mut t);
        t.control_chars[SpecialCharacterIndices::VMIN as usize] = 0;
        t.control_chars[SpecialCharacterIndices::VTIME as usize] = 0;
        tcsetattr(file.as_fd(), SetArg::TCSANOW, &t).map_err(|e| format!("tcsetattr: {e}"))?;
        tcflush(file.as_fd(), FlushArg::TCIOFLUSH).map_err(|e| format!("tcflush: {e}"))?;
        Ok(Serial { file })
    }
}

impl Port for Serial {
    fn read_some(&mut self, buf: &mut [u8], wait: Duration) -> std::io::Result<usize> {
        let mut fds = [PollFd::new(self.file.as_fd(), PollFlags::POLLIN)];
        let timeout = PollTimeout::try_from(wait).unwrap_or(PollTimeout::ZERO);
        let ready = poll(&mut fds, timeout).map_err(std::io::Error::from)?;
        if ready == 0 {
            return Ok(0);
        }
        match self.file.read(buf) {
            Err(e) if e.kind() == std::io::ErrorKind::WouldBlock || e.kind() == std::io::ErrorKind::Interrupted => Ok(0),
            other => other,
        }
    }

    fn write_all_bytes(&mut self, bytes: &[u8]) -> std::io::Result<()> {
        self.file.write_all(bytes)
    }
}

#[derive(Default)]
struct Loopback {
    to_pc: VecDeque<u8>,
    from_pc: Vec<u8>,
}

impl Port for Loopback {
    fn read_some(&mut self, buf: &mut [u8], _wait: Duration) -> std::io::Result<usize> {
        let n = buf.len().min(self.to_pc.len());
        for (slot, byte) in buf.iter_mut().zip(self.to_pc.drain(..n)) {
            *slot = byte;
        }
        Ok(n)
    }

    fn write_all_bytes(&mut self, bytes: &[u8]) -> std::io::Result<()> {
        self.from_pc.extend_from_slice(bytes);
        Ok(())
    }
}

fn erpm_value(erpm: u32) -> u16 {
    if erpm == 0 {
        return STOPPED_ERPM_VALUE;
    }
    let period_us = (60_000_000 / erpm).max(1);
    if period_us > MAX_PERIOD_US {
        return STOPPED_ERPM_VALUE;
    }
    let mut exponent = 0u32;
    while exponent < 7 && (period_us >> exponent) > 0x1FF {
        exponent += 1;
    }
    let mantissa = (period_us >> exponent).min(0x1FF);
    ((exponent << 9) | mantissa) as u16
}

fn value_checksum(value: u16) -> u16 {
    !(value ^ (value >> 4) ^ (value >> 8)) & 0xF
}

fn reply_word(erpm: u32) -> u32 {
    let value = erpm_value(erpm);
    let word = (value << 4) | value_checksum(value);
    let mut code = 0u32;
    for shift in [12, 8, 4, 0] {
        code = (code << 5) | u32::from(GCR[usize::from((word >> shift) & 0xF)]);
    }
    let mut level = 0u32;
    let mut levels = 0u32;
    for k in (0..20).rev() {
        level ^= (code >> k) & 1;
        levels = (levels << 1) | level;
    }
    levels
}

fn wire_level(word: u16) -> u16 {
    (word >> 5).saturating_sub(THROTTLE_OFFSET)
}

fn erpm_of(rotor_rads: f64) -> u32 {
    let rpm = rotor_rads.abs() * 60.0 / std::f64::consts::TAU;
    (rpm * f64::from(MOTOR_POLES / 2)).round() as u32
}

fn replies_of(speeds_rads: [f64; 4]) -> [u32; fw_core::esc::LINES] {
    let mut out = [reply_word(0); fw_core::esc::LINES];
    for (line, w) in speeds_rads.iter().enumerate() {
        if let Some(slot) = out.get_mut(line) {
            *slot = reply_word(erpm_of(*w));
        }
    }
    out
}

#[derive(Clone, Copy)]
struct Radio {
    arm: bool,
    mode: Switch3,
    mission: bool,
    excite: bool,
    sticks: Sticks,
}

impl Radio {
    fn new() -> Radio {
        Radio {
            arm: false,
            mode: Switch3::High,
            mission: false,
            excite: false,
            sticks: Sticks { roll_norm: 0.0, pitch_norm: 0.0, throttle_norm: 0.0, yaw_norm: 0.0 },
        }
    }

    fn apply(&mut self, line: &str) -> Result<(), String> {
        let w: Vec<&str> = line.split_whitespace().collect();
        let num = |s: &str, lo: f32, hi: f32| -> Result<f32, String> {
            s.parse::<f32>().ok().filter(|v| (lo..=hi).contains(v)).ok_or(format!("{s}: a number in {lo}..{hi}"))
        };
        match w.as_slice() {
            ["arm"] => self.arm = true,
            ["disarm"] => self.arm = false,
            ["mode", m] => {
                self.mode = match *m {
                    "angle" => Switch3::Low,
                    "alt" => Switch3::Middle,
                    "pos" => Switch3::High,
                    _ => return Err("mode angle|alt|pos".into()),
                }
            }
            ["mission", "on"] => self.mission = true,
            ["mission", "off"] => self.mission = false,
            ["exc", "on"] => self.excite = true,
            ["exc", "off"] => self.excite = false,
            ["thr", t] => self.sticks.throttle_norm = num(t, 0.0, 1.0)?,
            ["stick", r, p, y] => {
                self.sticks.roll_norm = num(r, -1.0, 1.0)?;
                self.sticks.pitch_norm = num(p, -1.0, 1.0)?;
                self.sticks.yaw_norm = num(y, -1.0, 1.0)?;
            }
            ["center"] => self.sticks = Sticks { roll_norm: 0.0, pitch_norm: 0.0, throttle_norm: 0.5, yaw_norm: 0.0 },
            _ => return Err(format!("unknown command {line:?}")),
        }
        Ok(())
    }

    fn channels_us(&self) -> [u16; hil::RC_CHANNELS] {
        let angle = |norm: f32| (f32::from(RC_CENTER_US) + norm * RC_ANGLE_US).round() as u16;
        let switch = |on: bool| if on { RC_SWITCH_HIGH_US } else { RC_SWITCH_LOW_US };
        let mut ch = [RC_CENTER_US; hil::RC_CHANNELS];
        let values = [
            angle(self.sticks.roll_norm),
            angle(self.sticks.pitch_norm),
            (RC_THROTTLE_MIN_US + self.sticks.throttle_norm * RC_THROTTLE_SPAN_US).round() as u16,
            angle(self.sticks.yaw_norm),
            switch(self.arm),
            match self.mode {
                Switch3::Low => RC_MODE_LOW_US,
                Switch3::Middle => RC_CENTER_US,
                Switch3::High => RC_MODE_HIGH_US,
            },
            switch(self.excite),
            switch(self.mission),
            RC_SWITCH_LOW_US,
        ];
        for (slot, v) in ch.iter_mut().zip(values) {
            *slot = v;
        }
        ch
    }
}

fn is_rc_command(line: &str) -> bool {
    line.split_whitespace().next().is_some_and(|w| RC_WORDS.contains(&w))
}

fn console(script: Option<PathBuf>, tx: Sender<String>) {
    let scripted = script.is_some();
    if let Some(path) = script {
        let tx = tx.clone();
        std::thread::spawn(move || {
            let text = std::fs::read_to_string(&path).unwrap_or_else(|e| {
                eprintln!("marv-hil: --script {}: {e}", path.display());
                std::process::exit(1)
            });
            for line in text.lines().map(str::trim).filter(|l| !l.is_empty() && !l.starts_with('#')) {
                if let Some(s) = line.strip_prefix("sleep ") {
                    std::thread::sleep(Duration::from_secs_f64(s.trim().parse().unwrap_or(0.0)));
                    continue;
                }
                while !READY.load(Ordering::SeqCst) && !STOP.load(Ordering::SeqCst) {
                    std::thread::sleep(Duration::from_millis(20));
                }
                let waiting = line.starts_with("arm_wait ");
                if waiting {
                    ARM_WAITING.store(true, Ordering::SeqCst);
                }
                if tx.send(line.to_string()).is_err() {
                    return;
                }
                while waiting && ARM_WAITING.load(Ordering::SeqCst) && !STOP.load(Ordering::SeqCst) {
                    std::thread::sleep(Duration::from_millis(20));
                }
            }
            let _ = tx.send("quit".to_string());
        });
    }
    std::thread::spawn(move || {
        for line in std::io::stdin().lock().lines().map_while(Result::ok) {
            if tx.send(line.trim().to_string()).is_err() {
                return;
            }
        }
        if !scripted {
            let _ = tx.send("quit".to_string());
        }
    });
}

struct World {
    plant: Plant,
    backend: NativeBackend,
    imu: ImuModel,
    slow: SlowSensors,
    ambient: Ambient,
    gust_rng: Rng,
    gust_ned_mps: [f64; 2],
    carry_us: u64,
    batt_due_us: u64,
    torque_nm: [f64; 3],
    torque_until_us: Option<u64>,
    plant_card: Option<PlantCard>,
}

fn plant_and_backend(card: &Card, env: &Env, point: Option<Point>, start: Start) -> Result<(Plant, NativeBackend, Card), String> {
    let plant_card = perturbed_card(card, point)?;
    let mut plant = Plant::new(&plant_card, env)?;
    plant.set_motor_model(MotorModel::of_card(&plant_card)?);
    let initial = Truth {
        t_us: 0,
        position_m: [0.0; 3],
        velocity_mps: [0.0; 3],
        attitude_quat: [1.0, 0.0, 0.0, 0.0],
        rates_rads: [0.0; 3],
        accel_mps2: [0.0; 3],
        ang_accel_rad_per_s2: [0.0; 3],
        on_ground: false,
        settling: false,
        reaction: Reaction::default(),
    };
    let backend = NativeBackend::with_start(&plant_card, initial, start)?.with_settle(0.08);
    Ok((plant, backend, plant_card))
}

impl World {
    fn print_plant_card(&self) {
        if let Some(p) = &self.plant_card {
            println!("hil: plant card {} sha256 {}", p.name, p.sha256);
        }
    }

    fn new(args: &Args) -> Result<World, String> {
        let join = |e: Vec<String>| e.join("\n");
        let card = match &args.plant_card {
            Some(p) => Card::load_with_plant(&args.card, p).map_err(join)?,
            None => Card::load(&args.card).map_err(join)?,
        };
        let env = Env::load(&args.env).map_err(join)?;
        let (plant, backend, plant_card) =
            plant_and_backend(&card, &env, args.point, Start::Ground { roll_pitch_rad: [0.0; 2], yaw_rad: 0.0 })?;
        let imu = ImuModel::new("imu1", &plant_card.imu1, &env, Rng::new(args.seed, 1))?;
        let slow = SlowSensors::new(&card, &env, 5, args.seed)?.with_outputs(true, true, true);
        let mean = env.wind_mean_ned.v.unwrap_or([0.0; 3]);
        let plant_drag_n_per_mps = card.drag_rotor_linear.v.unwrap_or(0.0);
        let card_kg = card.mass.mass.v.ok_or("mass.mass is \"ask\", the plant needs a value")?;
        let mut ambient = Ambient {
            card_kg,
            card_drag_n_per_mps: plant_drag_n_per_mps,
            payload_kg: 0.0,
            thrust_gain: 1.0,
            point: args.point,
            wind_mps: mean[0].hypot(mean[1]),
            wind_from_deg: if mean[0] == 0.0 && mean[1] == 0.0 { 0.0 } else { (-mean[1]).atan2(-mean[0]).to_degrees().rem_euclid(360.0) },
            gust_mps: env.wind_gust_sd.v.unwrap_or(0.0).clamp(GUST_RANGE_MPS.0, GUST_RANGE_MPS.1),
            wind_down_mps: mean[2],
        };
        if let Some(kg) = args.payload_kg {
            ambient.set_payload_kg(kg)?;
        }
        if let Some(g) = args.thrust_gain {
            ambient.set_thrust_gain(g)?;
        }
        if let Some(s) = args.wind_mps {
            ambient.wind_mps = s;
        }
        if let Some(d) = args.wind_from_deg {
            ambient.wind_from_deg = d;
        }
        if let Some(g) = args.gust_mps {
            ambient.gust_mps = g;
        }
        let mut world = World {
            plant,
            backend,
            imu,
            slow,
            ambient,
            gust_rng: Rng::new(args.seed, GUST_STREAM),
            gust_ned_mps: [0.0; 2],
            carry_us: 0,
            batt_due_us: 0,
            torque_nm: [0.0; 3],
            torque_until_us: None,
            plant_card: card.plant.clone(),
        };
        world.push_ambient();
        Ok(world)
    }

    fn push_ambient(&mut self) {
        let mass_kg = self.ambient.mass_kg();
        self.plant.set_mass(mass_kg);
        self.backend.set_mass(mass_kg);
        for line in 0..4 {
            self.plant.set_thrust_scale(line, self.ambient.thrust_gain);
        }
        self.plant.set_rotor_drag_linear(self.ambient.rotor_drag_n_per_mps());
    }

    fn wind_ned_mps(&mut self, dt_s: f64) -> [f64; 3] {
        let decay = (-dt_s / GUST_TAU_S).exp();
        let drive = self.ambient.gust_mps * (1.0 - decay * decay).sqrt();
        for g in &mut self.gust_ned_mps {
            *g = *g * decay + drive * self.gust_rng.gaussian_norm();
        }
        let mean = self.ambient.mean_ned_mps();
        [mean[0] + self.gust_ned_mps[0], mean[1] + self.gust_ned_mps[1], mean[2]]
    }

    fn advance(&mut self, levels: [u16; 4], dt_us: u64) {
        self.carry_us += dt_us.min(MAX_STEP_US);
        while self.carry_us >= TICK_US {
            self.carry_us -= TICK_US;
            self.plant.set_rest_voltage(Some(PACK_REST_V));
            let wind = self.wind_ned_mps(TICK_US as f64 * 1e-6);
            let mut wrench = self.plant.step(levels, self.backend.truth(), wind, TICK_US);
            if self.torque_until_us.is_some_and(|until| self.backend.truth().t_us < until) {
                for (t, d) in wrench.torque_nm.iter_mut().zip(self.torque_nm) {
                    *t += d;
                }
            }
            let truth = self.backend.step(&wrench, TICK_US);
            self.slow.tick(truth);
        }
    }
}

fn arm_wait_seconds(line: &str) -> Option<f64> {
    line.strip_prefix("arm_wait ")?.trim().parse::<f64>().ok().filter(|s| s.is_finite() && *s > 0.0)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum ArmPoll {
    Waiting,
    Armed,
    TimedOut,
}

#[derive(Clone, Copy, Debug)]
struct ArmWait {
    timeout_us: u64,
    start_us: Option<u64>,
    phase_us: u64,
    high: bool,
    pc_deadline: Instant,
}

impl ArmWait {
    fn new(timeout_s: f64) -> ArmWait {
        ArmWait {
            timeout_us: (timeout_s * 1e6) as u64,
            start_us: None,
            phase_us: 0,
            high: false,
            pc_deadline: Instant::now() + Duration::from_secs_f64(timeout_s) + ARM_PC_SLACK,
        }
    }

    fn pc_expired(&self, now: Instant) -> bool {
        now >= self.pc_deadline
    }

    fn step(&mut self, t_us: u64, motor_on: bool, arm_switch: &mut bool) -> ArmPoll {
        let start = *self.start_us.get_or_insert_with(|| {
            self.phase_us = t_us;
            t_us
        });
        if self.high && motor_on {
            return ArmPoll::Armed;
        }
        if t_us.saturating_sub(start) >= self.timeout_us {
            *arm_switch = false;
            return ArmPoll::TimedOut;
        }
        let held_us = t_us.saturating_sub(self.phase_us);
        if self.high && held_us >= ARM_HIGH_US {
            self.high = false;
            self.phase_us = t_us;
        } else if !self.high && held_us >= ARM_LOW_US {
            self.high = true;
            self.phase_us = t_us;
        }
        *arm_switch = self.high;
        ArmPoll::Waiting
    }
}

#[derive(Default)]
struct Stats {
    motors: u32,
    armed_looking: bool,
    rtt_us: Option<u64>,
    bad_bytes: u64,
    last_levels: [u16; 4],
}

struct Tally {
    rtt: Vec<u64>,
    rtt_count: u64,
    rtt_max_us: u64,
    motors_total: u64,
    rate_min: Option<f64>,
    height_max_m: f64,
    armed_us: u64,
}

impl Tally {
    fn new() -> Tally {
        Tally { rtt: vec![0; RTT_BUCKETS + 1], rtt_count: 0, rtt_max_us: 0, motors_total: 0, rate_min: None, height_max_m: 0.0, armed_us: 0 }
    }

    fn record_rtt(&mut self, us: u64) {
        let bucket = usize::try_from(us / RTT_BUCKET_US).unwrap_or(RTT_BUCKETS).min(RTT_BUCKETS);
        if let Some(c) = self.rtt.get_mut(bucket) {
            *c += 1;
        }
        self.rtt_count += 1;
        self.rtt_max_us = self.rtt_max_us.max(us);
    }

    fn rtt_percentile_us(&self, per_mille: u64) -> u64 {
        let target = (self.rtt_count * per_mille).div_ceil(1000);
        let mut seen = 0;
        for (bucket, count) in self.rtt.iter().enumerate() {
            seen += count;
            if seen >= target && seen > 0 {
                return (bucket as u64 * RTT_BUCKET_US).min(self.rtt_max_us);
            }
        }
        self.rtt_max_us
    }
}

struct Session<P: Port> {
    port: P,
    world: World,
    deframer: hil::Deframer,
    tx: Vec<u8>,
    token: u16,
    sent_at: Vec<Option<Instant>>,
    prev_t_us: Option<u64>,
    radio: Radio,
    arm_wait: Option<ArmWait>,
    arm_failed: bool,
    rc_active: bool,
    rc_due_us: u64,
    stats: Stats,
    muted: bool,
    mute_levels: Option<[u16; 4]>,
    radio_silent: bool,
    baro_silent: bool,
    rc_virtual: bool,
    settle_us: u64,
    base_us: Option<u64>,
    ready: bool,
    tally: Tally,
}

impl<P: Port> Session<P> {
    fn new(port: P, world: World) -> Session<P> {
        Session {
            port,
            world,
            deframer: hil::Deframer::new(),
            tx: Vec::new(),
            token: 0,
            sent_at: vec![None; TOKEN_RING],
            prev_t_us: None,
            radio: Radio::new(),
            arm_wait: None,
            arm_failed: false,
            rc_active: false,
            rc_due_us: 0,
            stats: Stats::default(),
            muted: false,
            mute_levels: None,
            radio_silent: false,
            baro_silent: false,
            rc_virtual: true,
            settle_us: 0,
            base_us: None,
            ready: false,
            tally: Tally::new(),
        }
    }

    fn clock(&mut self, t_us: u64) {
        let base = *self.base_us.get_or_insert(t_us);
        if !self.ready && t_us.saturating_sub(base) >= self.settle_us {
            self.ready = true;
            READY.store(true, Ordering::SeqCst);
            println!("hil: ready");
        }
    }

    fn queue(&mut self, message: &hil::Message) {
        let mut frame = [0u8; hil::MAX_FRAME];
        if let Some(n) = hil::encode(message, &mut frame) {
            self.tx.extend_from_slice(frame.get(..n).unwrap_or_default());
        }
    }

    fn iterate(&mut self, wait: Duration) -> Result<usize, String> {
        let mut buf = [0u8; 512];
        let n = self.port.read_some(&mut buf, wait).map_err(|e| format!("serial read: {e}"))?;
        let mut motors: Vec<hil::Motors> = Vec::new();
        self.deframer.feed(buf.get(..n).unwrap_or_default(), |message| {
            if let hil::Message::Motors(m) = message {
                motors.push(m);
            }
        });
        self.stats.bad_bytes = u64::from(self.deframer.rejected());
        for m in &motors {
            self.clock(m.t_us);
        }
        let drained = motors.len();
        if self.muted {
            for m in &motors {
                let levels = m.words.map(wire_level);
                if self.mute_levels != Some(levels) {
                    self.mute_levels = Some(levels);
                    println!(
                        "hil mute: board t {} us, levels {:?}, {} us after the last Sense the board got (token {})",
                        m.t_us, levels, m.echo_age_us, m.token
                    );
                }
            }
            self.stats.motors += drained as u32;
            return Ok(drained);
        }
        for m in &motors {
            self.step_with(m);
        }
        if drained > 0 {
            self.send_sensors();
        }
        if !self.tx.is_empty() {
            self.port.write_all_bytes(&self.tx).map_err(|e| format!("serial write: {e}"))?;
            self.tx.clear();
        }
        Ok(drained)
    }

    fn step_with(&mut self, m: &hil::Motors) {
        let levels = m.words.map(wire_level);
        let dt_us = self.prev_t_us.map_or(0, |p| m.t_us.saturating_sub(p));
        self.prev_t_us = Some(m.t_us);
        self.world.advance(levels, dt_us);
        if let Some(until) = self.world.torque_until_us.filter(|u| self.world.backend.truth().t_us >= *u) {
            self.world.torque_until_us = None;
            println!("hil: torque off at board t {} us (plant t {until} us)", m.t_us);
        }
        let height_m = -self.world.backend.truth().position_m[2];
        if height_m > self.tally.height_max_m {
            self.tally.height_max_m = height_m;
        }
        if levels.iter().any(|l| *l > 0) {
            self.tally.armed_us += dt_us;
        }
        if let Some(mut wait) = self.arm_wait {
            let poll = wait.step(m.t_us, levels.iter().any(|l| *l > 0), &mut self.radio.arm);
            match poll {
                ArmPoll::Waiting => self.arm_wait = Some(wait),
                ArmPoll::Armed => {
                    self.arm_wait = None;
                    ARM_WAITING.store(false, Ordering::SeqCst);
                    println!("hil> arm_wait: armed after {:.1} s", m.t_us.saturating_sub(wait.start_us.unwrap_or(m.t_us)) as f64 / 1e6);
                }
                ArmPoll::TimedOut => self.arm_wait_abort(wait.timeout_us as f64 / 1e6),
            }
        }
        if self.rc_active && !self.radio_silent && m.t_us >= self.rc_due_us {
            self.rc_due_us = m.t_us + RC_PERIOD_US;
            self.queue(&hil::Message::Rc(hil::Rc { channels_us: self.radio.channels_us() }));
        }
        self.stats.motors += 1;
        self.stats.armed_looking = levels.iter().any(|l| *l > 0);
        self.stats.last_levels = levels;
        if let Some(t0) = self.sent_at.get(usize::from(m.token) % TOKEN_RING).copied().flatten() {
            let rtt_us = t0.elapsed().as_micros() as u64;
            self.stats.rtt_us = Some(rtt_us);
            self.tally.record_rtt(rtt_us);
        }
    }

    fn arm_wait_abort(&mut self, timeout_s: f64) {
        self.arm_wait = None;
        self.arm_failed = true;
        self.radio.arm = false;
        self.radio.sticks.throttle_norm = 0.0;
        self.rc_active = true;
        println!("hil> arm_wait: the vehicle did not arm within {timeout_s:.1} s, arm switch low, script stopped");
        self.queue(&hil::Message::Rc(hil::Rc { channels_us: self.radio.channels_us() }));
        if let Err(e) = self.port.write_all_bytes(&self.tx) {
            eprintln!("marv-hil: the low arm switch could not be sent: {e}");
        }
        self.tx.clear();
        ARM_WAITING.store(false, Ordering::SeqCst);
    }

    fn command(&mut self, line: &str) -> bool {
        match line {
            "" => {}
            "quit" | "exit" => return true,
            "mute" => {
                self.muted = true;
                println!("hil> mute: no sensor or Rc frame from now on, as if this tool died; Motors frames are logged");
            }
            "status" => {
                let r = self.radio;
                println!(
                    "hil status: rc {} | radio arm {} mode {:?} mission {} thr {:.2} sticks {:.2} {:.2} {:.2}",
                    if self.rc_active { "sending" } else { "silent" },
                    r.arm,
                    r.mode,
                    r.mission,
                    r.sticks.throttle_norm,
                    r.sticks.roll_norm,
                    r.sticks.pitch_norm,
                    r.sticks.yaw_norm
                );
            }
            _ if fault(line).is_some() => match fault(line) {
                Some(Ok(f)) => self.apply_fault(f, line),
                Some(Err(e)) => println!("hil> {e}"),
                None => {}
            },
            _ if is_env_command(line) => match self.world.ambient.apply_console(line) {
                Ok(()) => {
                    self.world.push_ambient();
                    println!("{}", self.world.ambient.line());
                }
                Err(e) => println!("hil> {e}"),
            },
            _ if !self.rc_virtual && is_rc_command(line) => {
                println!("hil: rc none: {line} refused");
                ARM_WAITING.store(false, Ordering::SeqCst);
            }
            _ if line.starts_with("arm_wait ") => {
                match arm_wait_seconds(line) {
                    Some(s) => {
                        self.radio.arm = false;
                        self.rc_active = true;
                        self.arm_wait = Some(ArmWait::new(s));
                        println!("hil> {line}");
                    }
                    None => {
                        ARM_WAITING.store(false, Ordering::SeqCst);
                        println!("hil> arm_wait <s>: a positive number of seconds");
                    }
                }
            }
            _ => match self.radio.apply(line) {
                Ok(()) => {
                    self.rc_active = true;
                    println!("hil> {line}");
                }
                Err(e) => println!("hil> {e}\n{USAGE}"),
            },
        }
        false
    }

    fn apply_fault(&mut self, f: Fault, line: &str) {
        let board_us = self.prev_t_us.map_or_else(|| "-".to_string(), |t| t.to_string());
        match f {
            Fault::Torque { torque_nm, hold_s } => {
                self.world.torque_nm = torque_nm;
                self.world.torque_until_us = Some(self.world.backend.truth().t_us + (hold_s * 1e6).round() as u64);
            }
            Fault::Radio(on) => self.radio_silent = !on,
            Fault::Baro(on) => self.baro_silent = !on,
        }
        println!("hil> {line} at board t {board_us} us");
    }

    fn send_sensors(&mut self) {
        let truth = self.world.backend.truth().clone();
        let imu = self.world.imu.sample(&truth);
        self.token = self.token.wrapping_add(1);
        if let Some(slot) = self.sent_at.get_mut(usize::from(self.token) % TOKEN_RING) {
            *slot = Some(Instant::now());
        }
        let replies = replies_of(self.world.plant.rotor_speeds_rads());
        let r = imu.reading;
        self.queue(&hil::Message::Sense(hil::Sense {
            token: self.token,
            gyro_rads: r.gyro_rads,
            accel_mps2: r.accel_mps2,
            temperature_c: r.temperature_c,
            reply_words: replies,
        }));
        let (baro, mag, gnss) = self.world.slow.take();
        if let Some(s) = baro.filter(|_| !self.baro_silent) {
            let reading: BaroReading = s.reading;
            self.queue(&hil::Message::Baro(reading));
        }
        if let Some(s) = mag {
            let reading: MagReading = s.reading;
            self.queue(&hil::Message::Mag(hil::Mag { reading, expected: s.expected }));
        }
        if let Some(s) = gnss {
            let mut reading: GnssReading = s.reading;
            reading.sats_used.get_or_insert(HIL_SATS);
            reading.hdop_x100.get_or_insert(HIL_HDOP_X100);
            reading.vdop_x100.get_or_insert(HIL_VDOP_X100);
            self.queue(&hil::Message::Gnss(reading));
        }
        if truth.t_us >= self.world.batt_due_us {
            self.world.batt_due_us = truth.t_us + BATT_PERIOD_US;
            self.queue(&hil::Message::Batt(hil::Batt {
                voltage_v: self.world.plant.pack_v().unwrap_or(PACK_REST_V) as f32,
                current_a: self.world.plant.pack_current_a().unwrap_or(0.0) as f32,
            }));
        }
    }
}

fn report<P: Port>(s: &mut Session<P>, window: Duration) {
    let p = s.world.backend.truth().position_m;
    println!(
        "hil: motors {:.0}/s | rtt {} us | plant NED {:.2} {:.2} {:.2} m | levels {:?} | armed-looking {} | bad bytes {}",
        f64::from(s.stats.motors) / window.as_secs_f64(),
        s.stats.rtt_us.map_or_else(|| "-".to_string(), |r| r.to_string()),
        p[0],
        p[1],
        p[2],
        s.stats.last_levels,
        s.stats.armed_looking,
        s.stats.bad_bytes
    );
    let rate = f64::from(s.stats.motors) / window.as_secs_f64();
    s.tally.rate_min = Some(s.tally.rate_min.map_or(rate, |m| m.min(rate)));
    s.tally.motors_total += u64::from(s.stats.motors);
    s.stats.motors = 0;
}

fn summary<P: Port>(s: &mut Session<P>, duration: Duration) {
    s.tally.motors_total += u64::from(s.stats.motors);
    let t = &s.tally;
    let mean = t.motors_total as f64 / duration.as_secs_f64().max(1e-3);
    println!(
        "hil: summary | duration {:.1} s | motors mean {:.0}/s min {:.0}/s | rtt p50 {} us p95 {} us max {} us | bad bytes {} | max height {:.2} m | armed time {:.1} s",
        duration.as_secs_f64(),
        mean,
        t.rate_min.unwrap_or(mean),
        t.rtt_percentile_us(500),
        t.rtt_percentile_us(950),
        t.rtt_max_us,
        s.stats.bad_bytes,
        t.height_max_m,
        t.armed_us as f64 / 1e6
    );
}

fn wait_for(path: &std::path::Path, present: bool, limit: Duration) -> bool {
    let start = Instant::now();
    while start.elapsed() < limit {
        if path.exists() == present {
            return true;
        }
        std::thread::sleep(Duration::from_millis(50));
    }
    false
}

fn reset_board(path: &std::path::Path) -> Result<(), String> {
    let mut port = Serial::open(path)?;
    let mut frame = [0u8; hil::MAX_FRAME];
    let n = hil::encode(&hil::Message::Reset, &mut frame).ok_or("encode Reset")?;
    port.write_all_bytes(&frame[..n]).map_err(|e| format!("{}: {e}", path.display()))?;
    drop(port);
    let sent = Instant::now();
    println!("hil: Reset sent, waiting for the board to re-enumerate");
    if !wait_for(path, false, Duration::from_secs(5)) {
        return Err("the board did not reset within 5 s (armed? it refuses Reset while armed); --no-reset skips it".into());
    }
    if !wait_for(path, true, Duration::from_secs(20)) {
        return Err(format!("{} did not come back within 20 s of the reset", path.display()));
    }
    std::thread::sleep(Duration::from_millis(500));
    println!("hil: board back after {:.1} s", sent.elapsed().as_secs_f64());
    Ok(())
}

fn run(args: &Args) -> Result<(), String> {
    let path = match &args.port {
        Some(p) => p.clone(),
        None => default_port()?,
    };
    if args.reset {
        reset_board(&path)?;
    }
    let port = Serial::open(&path)?;
    println!("hil: {} open, board is the clock master", path.display());
    let world = World::new(args)?;
    println!("{}", world.ambient.line());
    world.print_plant_card();
    let gz = match &args.gz {
        Some(a) => Some((UdpSocket::bind("127.0.0.1:0").map_err(|e| format!("udp: {e}"))?, a.clone())),
        None => None,
    };
    let mut session = Session::new(port, world);
    session.rc_virtual = args.rc_virtual;
    READY.store(!args.rc_virtual, Ordering::SeqCst);
    session.settle_us = (args.settle_s * 1e6) as u64;
    if args.reset {
        session.base_us = Some(0);
    }
    if session.settle_us > 0 {
        println!("hil: settling {} s before RC", args.settle_s);
    }
    let started = Instant::now();
    let outcome = drive(&mut session, args, gz.as_ref());
    summary(&mut session, started.elapsed());
    session.world.print_plant_card();
    outcome
}

fn drive<P: Port>(session: &mut Session<P>, args: &Args, gz: Option<&(UdpSocket, String)>) -> Result<(), String> {
    let (con_tx, con_rx): (Sender<String>, Receiver<String>) = channel();
    console(args.script.clone(), con_tx);
    let mut pending: VecDeque<String> = VecDeque::new();
    let (mut report_at, mut pose_due) = (Instant::now(), Instant::now());
    loop {
        if STOP.load(Ordering::SeqCst) {
            return Ok(());
        }
        pending.extend(con_rx.try_iter());
        let mut held: VecDeque<String> = VecDeque::new();
        for line in pending.drain(..) {
            if !session.ready && session.rc_virtual && is_rc_command(&line) {
                held.push_back(line);
            } else if session.command(&line) {
                return Ok(());
            }
        }
        pending = held;
        session.iterate(READ_WAIT)?;
        if let Some(wait) = session.arm_wait.filter(|w| w.pc_expired(Instant::now())) {
            session.arm_wait_abort(wait.timeout_us as f64 / 1e6);
        }
        if session.arm_failed {
            return Err("arm_wait: the vehicle did not arm in time".into());
        }
        if let Some((sock, addr)) = gz.filter(|_| Instant::now() >= pose_due) {
            pose_due = (pose_due + POSE_PERIOD).max(Instant::now());
            let truth = session.world.backend.truth();
            let (p, q) = (truth.position_m, truth.attitude_quat);
            let _ = sock.send_to(format!("{} {} {} {} {} {} {}", p[0], p[1], p[2], q[0], q[1], q[2], q[3]).as_bytes(), addr);
        }
        if report_at.elapsed() >= REPORT_PERIOD {
            let window = report_at.elapsed();
            report_at = Instant::now();
            report(session, window);
        }
    }
}

fn selftest(args: &Args) -> Result<(), String> {
    for erpm in [0u32, 1, 1_000, 12_345, 100_000, 400_000, 1_000_000] {
        let word = reply_word(erpm);
        match dshot::decode_reply(word) {
            Ok(dshot::Reply::Erpm(e)) if erpm <= 1 && e.is_stopped() => {}
            Ok(dshot::Reply::Erpm(e)) if erpm > 1 && e.erpm().abs_diff(erpm) * 100 <= erpm.max(1) * 2 => {}
            other => return Err(format!("gcr round trip of {erpm} eRPM gave {other:?}")),
        }
    }
    let mut session = Session::new(Loopback::default(), World::new(args)?);
    let mut wire = Vec::new();
    let level = 900u16;
    for k in 0..8u32 {
        let word = dshot::LineFrame::new(
            dshot::Value::Throttle(dshot::Throttle::new(level).ok_or("throttle level")?),
            false,
        )
        .word();
        let motors = hil::Motors { seq: k, t_us: 1_000_000 + u64::from(k) * 1_000, words: [word; 4], token: 0, echo_age_us: 0 };
        let mut frame = [0u8; hil::MAX_FRAME];
        let n = hil::encode(&hil::Message::Motors(motors), &mut frame).ok_or("encode Motors")?;
        wire.extend_from_slice(frame.get(..n).unwrap_or_default());
    }
    session.port.to_pc.extend(wire);
    if session.command("arm") || session.command("thr 0.3") {
        return Err("console quit".into());
    }
    let drained = session.iterate(Duration::ZERO)?;
    if drained != 8 {
        return Err(format!("drained {drained} Motors frames, expected 8"));
    }
    if session.stats.last_levels != [level; 4] {
        return Err(format!("levels {:?}", session.stats.last_levels));
    }
    let mut back = hil::Deframer::new();
    let (mut senses, mut rcs) = (0, 0);
    let mut bad_reply = false;
    back.feed(&session.port.from_pc, |message| {
        if let hil::Message::Rc(_) = message {
            rcs += 1;
        }
        if let hil::Message::Sense(s) = message {
            senses += 1;
            bad_reply |= s.reply_words.iter().any(|w| !matches!(dshot::decode_reply(*w), Ok(dshot::Reply::Erpm(_))));
        }
    });
    if bad_reply {
        return Err("a Sense reply word does not decode".into());
    }
    if senses != 1 {
        return Err(format!("{senses} Sense frames, expected 1"));
    }
    if rcs != 1 {
        return Err(format!("{rcs} Rc frames, expected 1 in 7 ms of board time"));
    }
    println!("hil selftest: gcr round trip, codec, 8 Motors frames stepped {} us, 1 Sense and 1 Rc sent", 7 * 1_000);
    Ok(())
}

fn watch_signals() {
    let mut set = SigSet::empty();
    set.add(Signal::SIGINT);
    set.add(Signal::SIGTERM);
    if set.thread_block().is_err() {
        return;
    }
    std::thread::spawn(move || {
        if set.wait().is_ok() {
            STOP.store(true, Ordering::SeqCst);
        }
    });
}

fn main() -> std::process::ExitCode {
    watch_signals();
    let args = match parse_args() {
        Ok(Some(a)) => a,
        Ok(None) => {
            println!("{USAGE}");
            return std::process::ExitCode::SUCCESS;
        }
        Err(e) => {
            eprintln!("marv-hil: {e}\n{USAGE}");
            return std::process::ExitCode::from(2);
        }
    };
    let job = move || if args.selftest { selftest(&args) } else { run(&args) };
    let sim = match std::thread::Builder::new().stack_size(64 << 20).spawn(job) {
        Ok(h) => h,
        Err(e) => {
            eprintln!("marv-hil: sim thread: {e}");
            return std::process::ExitCode::FAILURE;
        }
    };
    match sim.join() {
        Ok(Ok(())) => std::process::ExitCode::SUCCESS,
        Ok(Err(e)) => {
            eprintln!("marv-hil: {e}");
            std::process::ExitCode::FAILURE
        }
        Err(_) => std::process::ExitCode::FAILURE,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn arm_wait_run(timeout_s: f64, arms_on_try: Option<u32>, until_us: u64) -> (ArmPoll, u64, bool, u32) {
        let mut wait = ArmWait::new(timeout_s);
        let mut switch = false;
        let (mut rises, mut was_high) = (0u32, false);
        let mut t_us = 1_000_000;
        loop {
            let high_before = switch;
            let motor_on = arms_on_try.is_some_and(|n| rises >= n) && high_before;
            let poll = wait.step(t_us, motor_on, &mut switch);
            if switch && !was_high {
                rises += 1;
            }
            was_high = switch;
            if poll != ArmPoll::Waiting || t_us >= until_us {
                return (poll, t_us - 1_000_000, switch, rises);
            }
            t_us += 1_000;
        }
    }

    fn test_session() -> Session<Loopback> {
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("..");
        let mut args = parse(&[]).unwrap_or_else(|e| panic!("{e}")).unwrap_or_else(|| panic!("no args"));
        args.card = root.join("marv-card/marv.toml");
        args.env = root.join("env/default.toml");
        Session::new(Loopback::default(), World::new(&args).unwrap_or_else(|e| panic!("{e}")))
    }

    fn sent_rc_frames(bytes: &[u8]) -> Vec<[u16; hil::RC_CHANNELS]> {
        let mut out = Vec::new();
        hil::Deframer::new().feed(bytes, |m| {
            if let hil::Message::Rc(rc) = m {
                out.push(rc.channels_us);
            }
        });
        out
    }

    #[test]
    fn arm_wait_timeout_sends_an_rc_frame_with_the_arm_switch_low_and_throttle_zero_before_returning() {
        let mut s = test_session();
        s.radio.arm = true;
        s.radio.sticks.throttle_norm = 0.8;
        s.arm_wait = Some(ArmWait::new(5.0));
        s.arm_wait_abort(5.0);
        assert!(s.arm_failed && s.arm_wait.is_none());
        assert!(s.tx.is_empty());
        let frames = sent_rc_frames(&s.port.from_pc);
        assert_eq!(frames.len(), 1);
        assert!(!fw_settings::rc::arm_switch(frames[0][4]));
        assert_eq!(frames[0][2], RC_THROTTLE_MIN_US as u16);
    }

    #[test]
    fn arm_wait_times_out_on_the_pc_clock_when_the_board_sends_no_motor_frames() {
        let wait = ArmWait::new(1.0);
        let now = Instant::now();
        assert!(!wait.pc_expired(now));
        assert!(wait.pc_expired(now + Duration::from_secs(1) + ARM_PC_SLACK + Duration::from_millis(100)));
        let mut s = test_session();
        s.arm_wait = Some(wait);
        s.radio.arm = true;
        s.arm_wait_abort(1.0);
        assert!(!s.radio.arm && s.arm_failed);
        assert_eq!(sent_rc_frames(&s.port.from_pc).len(), 1);
    }

    #[test]
    fn arm_wait_goes_on_at_once_when_the_first_raise_arms() {
        let (poll, took_us, switch, rises) = arm_wait_run(30.0, Some(1), 40_000_000);
        assert_eq!((poll, rises, switch), (ArmPoll::Armed, 1, true));
        assert!(took_us > ARM_LOW_US && took_us < ARM_LOW_US + 10_000, "{took_us}");
    }

    #[test]
    fn arm_wait_arms_on_the_third_try_after_two_one_second_waits_with_the_switch_low_between() {
        let (poll, took_us, switch, rises) = arm_wait_run(30.0, Some(3), 40_000_000);
        assert_eq!((poll, rises, switch), (ArmPoll::Armed, 3, true));
        let expected_us = 3 * ARM_LOW_US + 2 * ARM_HIGH_US;
        assert!(took_us >= expected_us && took_us < expected_us + 10_000, "{took_us}");
    }

    #[test]
    fn arm_wait_that_never_arms_times_out_with_the_switch_low() {
        let (poll, took_us, switch, rises) = arm_wait_run(10.0, None, 40_000_000);
        assert_eq!((poll, switch), (ArmPoll::TimedOut, false));
        assert_eq!(took_us, 10_000_000);
        assert!(rises >= 6, "{rises}");
    }

    #[test]
    fn exc_words_drive_channel_7_only_and_it_starts_off() {
        let mut r = Radio::new();
        assert!(is_rc_command("exc on") && is_rc_command("exc off"));
        assert_eq!(r.channels_us()[6], 1000);
        r.apply("exc on").unwrap();
        assert_eq!(r.channels_us()[6], 2000);
        let on = r.channels_us();
        r.apply("exc off").unwrap();
        let off = r.channels_us();
        assert_eq!(off[6], 1000);
        for i in (0..off.len()).filter(|&i| i != 6) {
            assert_eq!(on[i], off[i], "channel {}", i + 1);
        }
    }

    #[test]
    fn no_other_word_moves_channel_7() {
        let mut r = Radio::new();
        for line in ["arm", "mode angle", "mission on", "thr 0.5", "stick 0.1 0.1 0.1", "center", "disarm"] {
            r.apply(line).unwrap();
            assert_eq!(r.channels_us()[6], 1000, "{line}");
        }
        assert!(r.apply("exc maybe").is_err());
        assert!(r.apply("exc").is_err());
    }

    #[test]
    fn arm_wait_command_is_an_rc_word_and_refuses_a_bad_timeout() {
        assert!(is_rc_command("arm_wait 30"));
        for line in ["arm_wait", "arm_wait ", "arm_wait 0", "arm_wait -1", "arm_wait x", "arm_wait NaN", "arm_wait inf"] {
            assert_eq!(arm_wait_seconds(line), None, "{line}");
        }
        assert_eq!(arm_wait_seconds("arm_wait 30"), Some(30.0));
        assert_eq!(arm_wait_seconds("arm_wait 2.5 "), Some(2.5));
    }

    #[test]
    fn gcr_replies_round_trip_through_the_firmware_decoder() {
        for erpm in [1_000u32, 5_000, 12_345, 60_000, 100_000, 400_000, 1_000_000] {
            match dshot::decode_reply(reply_word(erpm)) {
                Ok(dshot::Reply::Erpm(e)) => {
                    assert!(!e.is_stopped());
                    assert!(e.erpm().abs_diff(erpm) * 100 <= erpm * 2, "{erpm} came back {}", e.erpm());
                }
                other => panic!("{erpm}: {other:?}"),
            }
        }
    }

    #[test]
    fn stopped_motor_replies_0xfff() {
        assert_eq!(reply_word(0), 0x52951);
        assert!(matches!(dshot::decode_reply(reply_word(0)), Ok(dshot::Reply::Erpm(e)) if e.is_stopped()));
    }

    #[test]
    fn each_plant_rotor_reports_on_its_own_dshot_line() {
        let rads = [0.0, 300.0, 600.0, 900.0];
        let words = replies_of(rads);
        for (line, w) in rads.iter().enumerate() {
            let want = erpm_of(*w);
            let got = match dshot::decode_reply(words[line]) {
                Ok(dshot::Reply::Erpm(e)) => e.erpm(),
                other => panic!("{other:?}"),
            };
            assert!(got.abs_diff(want) * 100 <= want.max(1) * 2 || (want == 0 && got == 0));
        }
    }

    #[test]
    fn console_states_map_back_through_the_boards_rc_map() {
        let map = fw_settings::rc::RcMap::defaults();
        let mut radio = Radio::new();
        for line in ["arm", "mode angle", "mission on", "thr 0.75", "stick 0.5 -0.5 1"] {
            radio.apply(line).unwrap_or_else(|e| panic!("{line}: {e}"));
        }
        let ch = radio.channels_us();
        let s = map.sticks(&ch);
        assert!((s.roll_norm - 0.5).abs() < 0.01 && (s.pitch_norm + 0.5).abs() < 0.01 && (s.yaw_norm - 1.0).abs() < 0.01);
        assert!((s.throttle_norm - 0.75).abs() < 0.01);
        assert!(fw_settings::rc::arm_switch(ch[4]));
        assert!(fw_settings::rc::arm_switch(ch[7]));
        assert_eq!(fw_settings::rc::mode_switch(ch[5], &map.channels[5]), Switch3::Low);
        assert!(!fw_settings::rc::arm_switch(ch[8]));
        for (line, mode) in [("mode alt", Switch3::Middle), ("mode pos", Switch3::High), ("mode angle", Switch3::Low)] {
            radio.apply(line).unwrap_or_else(|e| panic!("{line}: {e}"));
            assert_eq!(fw_settings::rc::mode_switch(radio.channels_us()[5], &map.channels[5]), mode);
        }
        radio.apply("disarm").unwrap_or_else(|e| panic!("{e}"));
        radio.apply("mission off").unwrap_or_else(|e| panic!("{e}"));
        radio.apply("center").unwrap_or_else(|e| panic!("{e}"));
        let ch = radio.channels_us();
        assert!(!fw_settings::rc::arm_switch(ch[4]) && !fw_settings::rc::arm_switch(ch[7]));
        let s = map.sticks(&ch);
        assert!(s.roll_norm == 0.0 && s.pitch_norm == 0.0 && s.yaw_norm == 0.0 && (s.throttle_norm - 0.5).abs() < 0.01);
        assert!(ch.iter().all(|c| (800..=2200).contains(c)));
    }

    fn ambient() -> Ambient {
        Ambient {
            card_kg: 1.2,
            card_drag_n_per_mps: 0.0,
            payload_kg: 0.0,
            thrust_gain: 1.0,
            point: None,
            wind_mps: 0.0,
            wind_from_deg: 0.0,
            gust_mps: 0.0,
            wind_down_mps: 0.0,
        }
    }

    #[test]
    fn env_line_has_the_agreed_format() {
        let mut a = ambient();
        a.apply_console("payload 0.3").unwrap_or_else(|e| panic!("{e}"));
        a.apply_console("wind 5 270 1").unwrap_or_else(|e| panic!("{e}"));
        assert_eq!(
            a.line(),
            "hil: env | mass 1.500 kg (card 1.200 kg, payload 0.300 kg) | thrust gain 1.00 | wind 5.00 m/s from 270.00 deg | gust 1.00 m/s"
        );
    }

    #[test]
    fn payload_keeps_the_total_mass_at_half_a_kilogram() {
        let mut a = ambient();
        assert!(a.apply_console("payload -0.7").is_ok());
        assert!((a.mass_kg() - 0.5).abs() < 1e-12);
        assert!(a.apply_console("payload -0.71").is_err());
        assert!(a.apply_console("payload nan").is_err());
        assert!(a.apply_console("payload inf").is_err());
        assert!(a.apply_console("payload").is_err());
        assert!((a.payload_kg + 0.7).abs() < 1e-12);
    }

    #[test]
    fn thrust_and_wind_bounds_are_enforced_and_leave_the_state_alone() {
        let mut a = ambient();
        for ok in ["thrust 0.5", "thrust 1.5", "wind 0 0 0", "wind 15 360 5"] {
            assert!(a.apply_console(ok).is_ok(), "{ok}");
        }
        let before = a.line();
        for bad in ["thrust 0.49", "thrust 1.51", "thrust x", "wind 15.1 0 0", "wind -1 0 0", "wind 1 361 0", "wind 1 -1 0", "wind 1 0 5.1", "wind 1 0", "wind nan 0 0", "bogus 1"] {
            assert!(a.apply_console(bad).is_err(), "{bad}");
        }
        assert_eq!(a.line(), before);
    }

    #[test]
    fn wind_gives_the_rotors_a_drag_and_calm_air_restores_the_card() {
        let mut a = ambient();
        assert_eq!(a.rotor_drag_n_per_mps(), 0.0);
        a.set_wind(0.0, 0.0, 1.0).unwrap_or_else(|e| panic!("{e}"));
        assert_eq!(a.rotor_drag_n_per_mps(), WIND_ROTOR_DRAG_N_PER_MPS);
        a.set_wind(0.0, 0.0, 0.0).unwrap_or_else(|e| panic!("{e}"));
        assert_eq!(a.rotor_drag_n_per_mps(), 0.0);
    }

    fn parse(args: &[&str]) -> Result<Option<Args>, String> {
        parse_from(args.iter().map(|s| s.to_string()))
    }

    fn card() -> Card {
        Card::load(format!("{}/../marv-card/marv.toml", env!("CARGO_MANIFEST_DIR"))).expect("card")
    }

    #[test]
    fn point_flag_is_parsed_like_marv_run() {
        let a = parse(&["--point", "1.1,0.9,0.04"]).unwrap().unwrap();
        assert_eq!(a.point, Some(Point::parse("1.1,0.9,0.04").unwrap()));
        let a = parse(&["--point", "1,1,-"]).unwrap().unwrap();
        assert_eq!(a.point, Some(Point { kf_scale_ratio: 1.0, inertia_scale_ratio: 1.0, lag_s: None }));
        assert!(parse(&[]).unwrap().unwrap().point.is_none());
    }

    #[test]
    fn malformed_point_is_refused_naming_the_flag() {
        for bad in ["1,1", "1,1,1,1", "a,1,-", "0,1,-", "-1,1,-", "1,nan,-", "1,1,0", ""] {
            let e = parse(&["--point", bad]).err().unwrap_or_else(|| panic!("{bad} accepted"));
            assert!(e.contains("--point"), "{e}");
        }
        assert!(parse(&["--point"]).is_err());
    }

    #[test]
    fn point_with_thrust_gain_is_refused_and_thrust_gain_alone_is_unchanged() {
        let e = parse(&["--point", "1,1,-", "--thrust-gain", "1.1"]).err().unwrap();
        assert!(e.contains("--point") && e.contains("--thrust-gain"), "{e}");
        let e = parse(&["--thrust-gain", "1.1", "--point", "1,1,-"]).err().unwrap();
        assert!(e.contains("--thrust-gain"), "{e}");
        let a = parse(&["--thrust-gain", "1.1"]).unwrap().unwrap();
        assert_eq!((a.thrust_gain, a.point), (Some(1.1), None));
    }

    #[test]
    fn point_outside_the_card_range_is_refused_naming_the_flag_and_the_range() {
        let card = card();
        for bad in ["1.31,1,-", "0.69,1,-", "1,1.26,-", "1,0.74,-", "1,1,0.029", "1,1,0.061"] {
            let e = perturbed_card(&card, Some(Point::parse(bad).unwrap())).err().unwrap_or_else(|| panic!("{bad} accepted"));
            assert!(e.contains("--point") && e.contains("card range"), "{bad}: {e}");
        }
        for good in ["1.3,1.25,0.06", "0.7,0.75,0.03", "1,1,-"] {
            perturbed_card(&card, Some(Point::parse(good).unwrap())).unwrap_or_else(|e| panic!("{good}: {e}"));
        }
    }

    #[test]
    fn no_point_leaves_the_plant_card_unchanged_and_the_header_silent() {
        let card = card();
        assert_eq!(perturbed_card(&card, None).unwrap(), card);
        assert_eq!(perturbed_card(&card, Some(Point::parse("1,1,-").unwrap())).unwrap(), card);
        assert!(!ambient().line().contains("point"));
    }

    #[test]
    fn header_states_the_point_in_force() {
        let mut a = ambient();
        a.point = Some(Point::parse("1.1,0.9,0.04").unwrap());
        assert!(a.line().ends_with("| point kF x1.1 J x0.9 lag 0.040"), "{}", a.line());
    }

    #[test]
    fn hil_plant_card_equals_the_one_marv_run_builds_for_the_same_point() {
        let card = card();
        for text in ["1.1,0.9,0.04", "0.8,1.2,-", "1,1,0.05"] {
            let p = Point::parse(text).unwrap();
            let mut run = card.clone();
            p.apply(&mut run);
            assert_eq!(perturbed_card(&card, Some(p)).unwrap(), run, "{text}");
        }
    }

    fn env() -> Env {
        Env::load(format!("{}/../env/default.toml", env!("CARGO_MANIFEST_DIR"))).expect("env")
    }

    fn fly(card: &Card, point: Option<Point>, steps: usize) -> Vec<Truth> {
        let (mut plant, mut backend, _) = plant_and_backend(card, &env(), point, Start::Air).unwrap();
        let mut truth = backend.step(&marv_sim::plant::Wrench { force_n: [0.0; 3], torque_nm: [0.0; 3] }, TICK_US).clone();
        let mut out = Vec::new();
        for _ in 0..steps {
            let wrench = plant.step([1500, 1300, 1500, 1300], &truth, [0.0; 3], TICK_US);
            truth = backend.step(&wrench, TICK_US).clone();
            out.push(truth.clone());
        }
        out
    }

    #[test]
    fn point_inertia_reaches_the_backend_and_matches_the_marv_run_construction() {
        let card = card();
        let norm = |v: [f64; 3]| v.iter().map(|x| x * x).sum::<f64>().sqrt();
        let base = fly(&card, None, 40);
        let heavy = fly(&card, Some(Point::parse("1,1.25,-").unwrap()), 40);
        let (a0, a1) = (norm(base[0].ang_accel_rad_per_s2), norm(heavy[0].ang_accel_rad_per_s2));
        assert!(a0 > 1e-4, "no angular acceleration to compare: {a0}");
        assert!((a1 / a0 - 0.8).abs() < 1e-3, "ratio {}", a1 / a0);

        for text in ["1.1,0.9,0.04", "1,1.25,-"] {
            let p = Point::parse(text).unwrap();
            let mut run = card.clone();
            p.apply(&mut run);
            assert_eq!(fly(&card, Some(p), 200), fly(&run, None, 200), "{text}");
        }
    }

    #[test]
    fn wind_from_is_meteorological() {
        let mut a = ambient();
        a.set_wind(5.0, 0.0, 0.0).unwrap_or_else(|e| panic!("{e}"));
        assert!((a.mean_ned_mps()[0] + 5.0).abs() < 1e-9 && a.mean_ned_mps()[1].abs() < 1e-9);
        a.set_wind(5.0, 270.0, 0.0).unwrap_or_else(|e| panic!("{e}"));
        assert!((a.mean_ned_mps()[1] - 5.0).abs() < 1e-9 && a.mean_ned_mps()[0].abs() < 1e-9);
    }

    #[test]
    fn startup_flag_ranges() {
        assert!(in_range("0.85", "x", THRUST_GAIN_RANGE).is_ok());
        assert!(in_range("1.6", "x", THRUST_GAIN_RANGE).is_err());
        assert!(in_range("15", "x", WIND_RANGE_MPS).is_ok());
        assert!(in_range("360", "x", WIND_FROM_RANGE_DEG).is_ok());
        assert!(in_range("5.5", "x", GUST_RANGE_MPS).is_err());
        assert!(in_range("nan", "x", GUST_RANGE_MPS).is_err());
        assert!(finite("-0.2", "x").is_ok() && finite("inf", "x").is_err());
    }

    #[test]
    fn wire_words_map_back_to_levels() {
        for level in [1u16, 2, 900, 2000] {
            let word = dshot::LineFrame::new(dshot::Value::Throttle(dshot::Throttle::new(level).unwrap_or_else(|| unreachable!())), false)
                .word();
            assert_eq!(wire_level(word), level);
        }
        assert_eq!(wire_level(dshot::LineFrame::STOP.word()), 0);
    }

    #[test]
    fn fault_words_parse_within_their_ranges_and_refuse_the_rest() {
        assert_eq!(fault("torque 0.3 -1 1 10"), Some(Ok(Fault::Torque { torque_nm: [0.3, -1.0, 1.0], hold_s: 10.0 })));
        assert_eq!(fault("torque 0 0 0 0.001"), Some(Ok(Fault::Torque { torque_nm: [0.0; 3], hold_s: 0.001 })));
        assert_eq!(fault("radio off"), Some(Ok(Fault::Radio(false))));
        assert_eq!(fault("radio on"), Some(Ok(Fault::Radio(true))));
        assert_eq!(fault("baro off"), Some(Ok(Fault::Baro(false))));
        assert_eq!(fault("baro  on "), Some(Ok(Fault::Baro(true))));
        for bad in [
            "torque 1.01 0 0 1",
            "torque 0 -1.01 0 1",
            "torque 0 0 nan 1",
            "torque 0 0 0 0",
            "torque 0 0 0 10.01",
            "torque 0 0 0 inf",
            "torque 0 0 0",
            "torque",
            "radio",
            "radio maybe",
            "baro off now",
        ] {
            assert!(matches!(fault(bad), Some(Err(_))), "{bad}");
        }
        for other in ["thr 0.5", "payload 0.1", "mute", "status", "arm", "exc on"] {
            assert_eq!(fault(other), None, "{other}");
        }
        assert!(!is_rc_command("radio off") && !is_rc_command("baro off") && !is_rc_command("torque 0 0 0 1"));
    }

    fn feed_motors(s: &mut Session<Loopback>, from_us: u64, frames: u32) -> (usize, usize, usize) {
        let word = dshot::LineFrame::new(dshot::Value::Throttle(dshot::Throttle::new(900).unwrap_or_else(|| unreachable!())), false).word();
        let mut wire = Vec::new();
        for k in 0..frames {
            let motors = hil::Motors { seq: k, t_us: from_us + u64::from(k) * 1_000, words: [word; 4], token: 0, echo_age_us: 0 };
            let mut frame = [0u8; hil::MAX_FRAME];
            let n = hil::encode(&hil::Message::Motors(motors), &mut frame).unwrap_or_else(|| unreachable!());
            wire.extend_from_slice(&frame[..n]);
        }
        s.port.to_pc.extend(wire);
        s.port.from_pc.clear();
        while !s.port.to_pc.is_empty() {
            s.iterate(Duration::ZERO).unwrap_or_else(|e| panic!("{e}"));
        }
        let (mut senses, mut rcs, mut baros) = (0, 0, 0);
        hil::Deframer::new().feed(&s.port.from_pc, |m| match m {
            hil::Message::Sense(_) => senses += 1,
            hil::Message::Rc(_) => rcs += 1,
            hil::Message::Baro(_) => baros += 1,
            _ => {}
        });
        (senses, rcs, baros)
    }

    #[test]
    fn radio_off_stops_only_the_rc_frames_and_radio_on_brings_them_back() {
        let mut s = test_session();
        assert!(!s.command("thr 0.4"));
        let (senses, rcs, baros) = feed_motors(&mut s, 1_000_000, 400);
        assert!(senses > 0 && rcs > 0 && baros > 0, "{senses} {rcs} {baros}");
        assert!(!s.command("radio off"));
        let (senses, rcs, baros) = feed_motors(&mut s, 1_400_000, 400);
        assert!(senses > 0 && baros > 0, "{senses} {baros}");
        assert_eq!(rcs, 0);
        assert!(!s.command("stick 0.2 0 0"));
        assert_eq!(feed_motors(&mut s, 1_800_000, 400).1, 0);
        assert!(!s.command("radio on"));
        let mut channels = Vec::new();
        feed_motors(&mut s, 2_200_000, 400);
        hil::Deframer::new().feed(&s.port.from_pc, |m| {
            if let hil::Message::Rc(rc) = m {
                channels.push(rc.channels_us);
            }
        });
        assert!(!channels.is_empty());
        assert!(channels.iter().all(|c| c[0] == 1580), "{:?}", channels.first());
    }

    #[test]
    fn baro_off_stops_only_the_baro_frames_and_baro_on_brings_them_back() {
        let mut s = test_session();
        assert!(!s.command("thr 0"));
        assert!(feed_motors(&mut s, 1_000_000, 400).2 > 0);
        assert!(!s.command("baro off"));
        let (senses, rcs, baros) = feed_motors(&mut s, 1_400_000, 1_200);
        assert!(senses > 0 && rcs > 0, "{senses} {rcs}");
        assert_eq!(baros, 0);
        assert!(!s.command("baro on"));
        assert!(feed_motors(&mut s, 2_600_000, 400).2 > 0);
    }

    fn roll_rate_after(command: Option<&str>, steps_us: &[u64]) -> Vec<f64> {
        let mut s = test_session();
        let (plant, backend, _) = plant_and_backend(&card(), &env(), None, Start::Air).unwrap_or_else(|e| panic!("{e}"));
        (s.world.plant, s.world.backend) = (plant, backend);
        if let Some(line) = command {
            assert!(!s.command(line));
        }
        steps_us
            .iter()
            .map(|dt| {
                s.world.advance([900; 4], *dt);
                s.world.backend.truth().rates_rads[0]
            })
            .collect()
    }

    #[test]
    fn torque_is_added_for_its_hold_of_plant_time_and_then_ends() {
        let steps = [10_000, 10_000];
        let calm = roll_rate_after(None, &steps);
        let short = roll_rate_after(Some("torque 0.2 0 0 0.01"), &steps);
        let long = roll_rate_after(Some("torque 0.2 0 0 0.02"), &steps);
        let kick = short[0] - calm[0];
        assert!(kick > 0.05, "{kick}");
        assert!(((short[1] - calm[1]) / kick - 1.0).abs() < 0.05, "{short:?} {calm:?}");
        assert!(((long[1] - calm[1]) / kick - 2.0).abs() < 0.1, "{long:?} {calm:?}");
        let mut s = test_session();
        assert!(!s.command("torque 0.2 0 0 0.01"));
        assert!(s.world.torque_until_us.is_some());
        assert!(!s.command("torque 2 0 0 0.01"));
        assert_eq!(s.world.torque_nm, [0.2, 0.0, 0.0]);
    }
}
