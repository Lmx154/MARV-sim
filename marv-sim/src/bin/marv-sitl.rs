use fw_core::flight_cmd::{Decoded, FlightCommand, decode, request_byte, station_heartbeat_us};
use fw_core::handshake::Handshake;
use fw_core::mission::{
    Frame, Link as MLink, MISSION_ACK_ID, MISSION_CLEAR_ALL_ID, MISSION_COUNT_ID, MISSION_ITEM_INT_ID, MISSION_REQUEST_INT_ID,
    MISSION_REQUEST_LIST_ID, MissionService, Tx, TxMsg, result, select_targets,
};
use fw_core::params::Params;
use fw_core::rc::{RcSample, RcSource, Sticks, Switch3};
use fw_core::sample::GnssSample;
use fw_flight::alloc::CardAllocator;
use fw_flight::esc::hold;
use fw_flight::eskf::{Eskf, RING, geo_from_ned};
use fw_flight::eskf_out::{EskfSteer, SteerMix};
use fw_flight::gate::MotorCommand;
use fw_flight::gnc::{Estimator, GeoPoint, NavState, Sensors};
use fw_flight::hands_off::State;
use fw_flight::hover_ref::Settings as HoverSettings;
use fw_flight::imu::ImuSample;
use fw_flight::pid::CascadedPid;
use fw_flight::step::{Flight, FlightInputs};
use fw_flight::tuning::Tuning;
use marv_card::{Card, Env};
use marv_sim::rng::Rng;
use marv_sim::sensors::{IMU_PERIOD_US, ImuModel};
use marv_sim::slow_sensors::SlowSensors;
use marv_sim::{Backend, MotorModel, NativeBackend, Plant, Reaction, Start, Truth};
use mavlink_device::dialect::{
    ATTITUDE_DATA, GLOBAL_POSITION_INT_DATA, GPS_RAW_INT_DATA, GpsFixType, HIGHRES_IMU_DATA, HOME_POSITION_DATA,
    HighresImuUpdatedFlags, MISSION_ACK_DATA, MISSION_COUNT_DATA, MISSION_ITEM_INT_DATA, MISSION_REQUEST_INT_DATA,
    MavFrame, MavMissionResult, MavMissionType, MavSeverity, MavState, MavSysStatusSensor, SYS_STATUS_DATA,
};
use mavlink_device::marv::{MavCmd, MavResult};
use mavlink_device::{
    CommandOutcome, CommandRequest, Config, FRAME_BUF, LateAck, Node, Outgoing, ParamValue, Stream, StreamSlot, Telemetry,
    Texts,
};
use std::collections::VecDeque;
use std::io::{BufRead, Read, Write};
use std::net::{TcpListener, TcpStream, UdpSocket};
use std::path::PathBuf;
use std::sync::mpsc::{Receiver, Sender, channel};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

const TICK_US: u64 = 125;
const ESC_TICKS: u64 = 8;
const BATCH_STEPS: u32 = 8;
const RC_PERIOD_US: u64 = 20_000;
const MOTOR_POLES: i32 = 14;
const PACK_REST_V: f64 = 16.0;
const POSE_PERIOD: Duration = Duration::from_micros(16_667);
const GPS_STALE_US: u64 = 2_000_000;

const USAGE: &str = "usage: marv-sitl [--card marv-card/marv.toml] [--env env/default.toml] [--seed 1] [--settle <s, 20>]
                  [--tcp 127.0.0.1:5760] [--gz 127.0.0.1:14660 | --no-gz] [--script <file>] [--plant-card <file>]
--plant-card <file> (as marv-run): records laid over the card for the plant and the sensors only, the flight code keeps the
compiled card; `sitl: plant card <name> sha256 <hex>` is printed at start.
Console (stdin, or --script with `sleep <s>` lines): arm | disarm | mode angle|alt|pos | mission on|off | thr <0..1> |
stick <roll> <pitch> <yaw> (-1..1) | center (sticks 0, throttle 0.5 = hold height in alt/pos) | status | quit";

const STREAMS: [(u32, i32); 7] = [
    (1, 1_000_000),
    (24, 200_000),
    (30, 50_000),
    (33, 200_000),
    (242, 1_000_000),
    (105, 100_000),
    (MISSION_ITEM_INT_ID, 40_000),
];

const ACCEPT: [(u32, u8); 6] = [
    (MISSION_REQUEST_LIST_ID, 132),
    (MISSION_COUNT_ID, 221),
    (MISSION_CLEAR_ALL_ID, 232),
    (MISSION_ACK_ID, 153),
    (MISSION_REQUEST_INT_ID, 196),
    (MISSION_ITEM_INT_ID, 38),
];

type ParamStore = Params<{ fw_settings::COUNT }>;
type BoardMix = SteerMix<'static, RING>;

struct Args {
    card: PathBuf,
    plant_card: Option<PathBuf>,
    env: PathBuf,
    seed: u64,
    settle_s: f64,
    tcp: String,
    gz: Option<String>,
    script: Option<PathBuf>,
}

fn parse_args() -> Result<Option<Args>, String> {
    let mut a = Args {
        card: "marv-card/marv.toml".into(),
        plant_card: None,
        env: "env/default.toml".into(),
        seed: 1,
        settle_s: 20.0,
        tcp: "127.0.0.1:5760".into(),
        gz: Some("127.0.0.1:14660".into()),
        script: None,
    };
    let mut it = std::env::args().skip(1);
    while let Some(k) = it.next() {
        let mut v = || it.next().ok_or(format!("{k} needs a value"));
        match k.as_str() {
            "--card" => a.card = v()?.into(),
            "--plant-card" => a.plant_card = Some(v()?.into()),
            "--env" => a.env = v()?.into(),
            "--seed" => a.seed = v()?.parse().map_err(|e| format!("--seed: {e}"))?,
            "--settle" => a.settle_s = v()?.parse().map_err(|e| format!("--settle: {e}"))?,
            "--tcp" => a.tcp = v()?,
            "--gz" => a.gz = Some(v()?),
            "--no-gz" => a.gz = None,
            "--script" => a.script = Some(v()?.into()),
            "-h" | "--help" => return Ok(None),
            _ => return Err(format!("unknown argument {k}")),
        }
    }
    Ok(Some(a))
}

enum Net {
    Up(std::net::SocketAddr),
    Bytes(Vec<u8>),
    Down,
}

fn serve(addr: String, ev: Sender<Net>, out: Arc<Mutex<Option<TcpStream>>>) {
    let listener = match TcpListener::bind(&addr) {
        Ok(l) => l,
        Err(e) => {
            eprintln!("marv-sitl: tcp {addr}: {e}");
            std::process::exit(1);
        }
    };
    println!("sitl: MAVLink 2 on tcp:{addr}");
    for stream in listener.incoming() {
        let Ok(mut s) = stream else { continue };
        let _ = s.set_nodelay(true);
        let _ = s.set_write_timeout(Some(Duration::from_millis(100)));
        let peer = s.peer_addr().ok();
        *out.lock().unwrap_or_else(std::sync::PoisonError::into_inner) = s.try_clone().ok();
        if let Some(p) = peer {
            let _ = ev.send(Net::Up(p));
        }
        let mut buf = [0u8; 2048];
        loop {
            match s.read(&mut buf) {
                Ok(0) | Err(_) => break,
                Ok(n) => {
                    if ev.send(Net::Bytes(buf.get(..n).unwrap_or_default().to_vec())).is_err() {
                        return;
                    }
                }
            }
        }
        *out.lock().unwrap_or_else(std::sync::PoisonError::into_inner) = None;
        let _ = ev.send(Net::Down);
    }
}

fn console(script: Option<PathBuf>, tx: Sender<String>) {
    if let Some(path) = script {
        let tx = tx.clone();
        std::thread::spawn(move || {
            let text = std::fs::read_to_string(&path).unwrap_or_else(|e| {
                eprintln!("marv-sitl: --script {}: {e}", path.display());
                std::process::exit(1)
            });
            for line in text.lines().map(str::trim).filter(|l| !l.is_empty() && !l.starts_with('#')) {
                if let Some(s) = line.strip_prefix("sleep ") {
                    std::thread::sleep(Duration::from_secs_f64(s.trim().parse().unwrap_or(0.0)));
                } else if tx.send(line.to_string()).is_err() {
                    return;
                }
            }
        });
    }
    std::thread::spawn(move || {
        for line in std::io::stdin().lock().lines().map_while(Result::ok) {
            if tx.send(line.trim().to_string()).is_err() {
                return;
            }
        }
    });
}

#[derive(Clone, Copy)]
struct Radio {
    arm: bool,
    mode: Switch3,
    mission: bool,
    sticks: Sticks,
}

impl Radio {
    fn sample(&self, t_us: u64) -> RcSample {
        RcSample { sticks: self.sticks, arm: self.arm, switch6: self.mode, source: RcSource::Receiver, mission: self.mission, excite: false, t_us }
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
}

#[derive(Default)]
struct View {
    armed: bool,
    nav: Option<NavState>,
    origin: Option<GeoPoint>,
    home: Option<(fw_flight::hands_off::Home, GeoPoint)>,
    gnss: Option<GnssSample>,
    imu: Option<ImuSample>,
    volts_v: f64,
    amps_a: f64,
    ho: u8,
}

struct Pending {
    req: CommandRequest,
    command: FlightCommand,
    applied: bool,
}

#[derive(Default)]
struct LinkState {
    svc: MissionService,
    tx: Option<Tx>,
    texts: VecDeque<String>,
    cmd: Option<Pending>,
    ack: Option<LateAck>,
    arm_shim: Option<bool>,
    view: View,
}

impl LinkState {
    fn text(&mut self, s: String) {
        println!("sitl text: {s}");
        if self.texts.len() >= 32 {
            self.texts.pop_front();
        }
        self.texts.push_back(s);
    }
}

fn outcome(byte: u8) -> CommandOutcome {
    let (accepted, code) = fw_flight::station::ack_of(byte);
    CommandOutcome {
        result: if accepted { MavResult::MAV_RESULT_ACCEPTED } else { MavResult::MAV_RESULT_DENIED },
        progress: 0,
        result_param2: code,
    }
}

fn euler(q: [f32; 4]) -> [f32; 3] {
    let [w, x, y, z] = q;
    let roll = (2.0 * (w * x + y * z)).atan2(1.0 - 2.0 * (x * x + y * y));
    let pitch = (2.0 * (w * y - z * x)).clamp(-1.0, 1.0).asin();
    let yaw = (2.0 * (w * z + x * y)).atan2(1.0 - 2.0 * (y * y + z * z));
    [roll, pitch, yaw]
}

impl Telemetry for LinkState {
    fn sample(&mut self, message_id: u32, now_us: u64, out: &mut Outgoing<'_>) -> bool {
        let v = &self.view;
        let ms = (now_us / 1000) as u32;
        match message_id {
            1 => {
                let s = MavSysStatusSensor::MAV_SYS_STATUS_SENSOR_3D_GYRO
                    | MavSysStatusSensor::MAV_SYS_STATUS_SENSOR_3D_ACCEL
                    | MavSysStatusSensor::MAV_SYS_STATUS_SENSOR_3D_MAG
                    | MavSysStatusSensor::MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE
                    | MavSysStatusSensor::MAV_SYS_STATUS_SENSOR_GPS;
                out.push(&SYS_STATUS_DATA {
                    onboard_control_sensors_present: s,
                    onboard_control_sensors_enabled: s,
                    onboard_control_sensors_health: s,
                    voltage_battery: (v.volts_v * 1000.0).clamp(0.0, 65_534.0) as u16,
                    current_battery: (v.amps_a * 100.0).clamp(-32_768.0, 32_767.0) as i16,
                    battery_remaining: -1,
                    ..SYS_STATUS_DATA::DEFAULT
                })
                .is_ok()
            }
            24 => {
                let Some(g) = v.gnss.filter(|g| now_us.saturating_sub(g.t_us) < GPS_STALE_US) else { return false };
                let r = g.reading;
                out.push(&GPS_RAW_INT_DATA {
                    time_usec: g.t_us,
                    lat: r.lat_e7.unwrap_or(0),
                    lon: r.lon_e7.unwrap_or(0),
                    alt: r.alt_mm.unwrap_or(0),
                    eph: r.hdop_x100.unwrap_or(u16::MAX),
                    epv: r.vdop_x100.unwrap_or(u16::MAX),
                    vel: r.speed_mm_s.map_or(u16::MAX, |s| u16::try_from(s / 10).unwrap_or(u16::MAX)),
                    cog: r.course_cdeg.unwrap_or(u16::MAX),
                    fix_type: match r.fix_type {
                        2 => GpsFixType::GPS_FIX_TYPE_2D_FIX,
                        3 => GpsFixType::GPS_FIX_TYPE_3D_FIX,
                        4 => GpsFixType::GPS_FIX_TYPE_DGPS,
                        _ => GpsFixType::GPS_FIX_TYPE_NO_FIX,
                    },
                    satellites_visible: r.sats_used.unwrap_or(u8::MAX),
                    h_acc: fw_core::sample::horizontal_std_mm(r.lat_std_mm, r.lon_std_mm).unwrap_or(0),
                    v_acc: r.alt_std_mm.unwrap_or(0),
                    ..GPS_RAW_INT_DATA::DEFAULT
                })
                .is_ok()
            }
            30 => {
                let Some(n) = v.nav.filter(|n| n.valid.tilt) else { return false };
                let [roll, pitch, yaw] = euler(n.attitude_quat);
                let [rollspeed, pitchspeed, yawspeed] = n.rates_rads;
                out.push(&ATTITUDE_DATA { time_boot_ms: ms, roll, pitch, yaw, rollspeed, pitchspeed, yawspeed }).is_ok()
            }
            33 => {
                let (Some(n), Some(o)) = (v.nav.filter(|n| n.valid.position_ne), v.origin) else { return false };
                let p = geo_from_ned(&o, n.position_m);
                let home_d = v.home.map_or(0.0, |(h, _)| h.d_m);
                let yaw = euler(n.attitude_quat)[2].to_degrees().rem_euclid(360.0);
                let cm = |x: f32| (x * 100.0) as i16;
                out.push(&GLOBAL_POSITION_INT_DATA {
                    time_boot_ms: ms,
                    lat: p.lat_e7,
                    lon: p.lon_e7,
                    alt: p.alt_mm,
                    relative_alt: ((home_d - n.position_m[2]) * 1000.0) as i32,
                    vx: cm(n.velocity_mps[0]),
                    vy: cm(n.velocity_mps[1]),
                    vz: cm(n.velocity_mps[2]),
                    hdg: (yaw * 100.0) as u16,
                })
                .is_ok()
            }
            242 => {
                let Some((home, origin)) = v.home else { return false };
                let [x, y] = home.ne_m;
                let p = geo_from_ned(&origin, [x, y, home.d_m]);
                out.push(&HOME_POSITION_DATA {
                    latitude: p.lat_e7,
                    longitude: p.lon_e7,
                    altitude: p.alt_mm,
                    x,
                    y,
                    z: home.d_m,
                    q: [1.0, 0.0, 0.0, 0.0],
                    approach_x: 0.0,
                    approach_y: 0.0,
                    approach_z: 0.0,
                    time_usec: 0,
                })
                .is_ok()
            }
            105 => {
                let Some(s) = v.imu else { return false };
                let r = s.reading;
                let f = HighresImuUpdatedFlags::HIGHRES_IMU_UPDATED_XACC
                    | HighresImuUpdatedFlags::HIGHRES_IMU_UPDATED_YACC
                    | HighresImuUpdatedFlags::HIGHRES_IMU_UPDATED_ZACC
                    | HighresImuUpdatedFlags::HIGHRES_IMU_UPDATED_XGYRO
                    | HighresImuUpdatedFlags::HIGHRES_IMU_UPDATED_YGYRO
                    | HighresImuUpdatedFlags::HIGHRES_IMU_UPDATED_ZGYRO
                    | HighresImuUpdatedFlags::HIGHRES_IMU_UPDATED_TEMPERATURE;
                out.push(&HIGHRES_IMU_DATA {
                    time_usec: s.t_us,
                    xacc: r.accel_mps2[0],
                    yacc: r.accel_mps2[1],
                    zacc: r.accel_mps2[2],
                    xgyro: r.gyro_rads[0],
                    ygyro: r.gyro_rads[1],
                    zgyro: r.gyro_rads[2],
                    temperature: r.temperature_c,
                    fields_updated: f,
                    ..HIGHRES_IMU_DATA::DEFAULT
                })
                .is_ok()
            }
            MISSION_ITEM_INT_ID => {
                if let Some(tx) = self.svc.poll(now_us)
                    && self.tx.is_none()
                {
                    self.tx = Some(tx);
                }
                self.tx.take().is_some_and(|tx| push(&tx, out))
            }
            _ => false,
        }
    }

    fn status(&mut self, _now_us: u64) -> Option<MavState> {
        Some(if self.view.armed { MavState::MAV_STATE_ACTIVE } else { MavState::MAV_STATE_STANDBY })
    }

    fn custom_mode(&mut self, _now_us: u64) -> u32 {
        u32::from(self.view.ho)
    }

    fn texts(&mut self, _now_us: u64, out: &mut Texts<'_>) {
        if let Some(t) = self.texts.pop_front() {
            let _ = out.push(MavSeverity::MAV_SEVERITY_INFO, &t);
        }
    }

    fn command_deferrable(&mut self, req: &CommandRequest, _now_us: u64) -> Option<CommandOutcome> {
        match decode(req.command, &req.params) {
            Decoded::Command(command) => {
                if self.cmd.is_some() {
                    return Some(outcome(0));
                }
                self.cmd = Some(Pending { req: *req, command, applied: false });
                None
            }
            Decoded::BadParams => Some(outcome(0)),
            Decoded::Other if req.command == MavCmd::MAV_CMD_COMPONENT_ARM_DISARM => {
                let on = req.params[0] == 1.0;
                self.arm_shim = Some(on);
                self.text(format!("SITL only: arm switch {} (cmd 400)", if on { "on" } else { "off" }));
                Some(CommandOutcome::new(MavResult::MAV_RESULT_ACCEPTED))
            }
            Decoded::Other => Some(CommandOutcome::UNSUPPORTED),
        }
    }

    fn acks(&mut self, _now_us: u64) -> Option<LateAck> {
        self.ack.take()
    }
}

fn result_code(r: u8) -> MavMissionResult {
    match r {
        result::ACCEPTED => MavMissionResult::MAV_MISSION_ACCEPTED,
        result::UNSUPPORTED_FRAME => MavMissionResult::MAV_MISSION_UNSUPPORTED_FRAME,
        result::UNSUPPORTED => MavMissionResult::MAV_MISSION_UNSUPPORTED,
        result::NO_SPACE => MavMissionResult::MAV_MISSION_NO_SPACE,
        result::INVALID => MavMissionResult::MAV_MISSION_INVALID,
        result::INVALID_PARAM5_X => MavMissionResult::MAV_MISSION_INVALID_PARAM5_X,
        result::INVALID_PARAM6_Y => MavMissionResult::MAV_MISSION_INVALID_PARAM6_Y,
        result::INVALID_PARAM7 => MavMissionResult::MAV_MISSION_INVALID_PARAM7,
        result::INVALID_SEQUENCE => MavMissionResult::MAV_MISSION_INVALID_SEQUENCE,
        result::DENIED => MavMissionResult::MAV_MISSION_DENIED,
        result::OPERATION_CANCELLED => MavMissionResult::MAV_MISSION_OPERATION_CANCELLED,
        _ => MavMissionResult::MAV_MISSION_ERROR,
    }
}

fn plan_type(t: u8) -> MavMissionType {
    match t {
        1 => MavMissionType::MAV_MISSION_TYPE_FENCE,
        2 => MavMissionType::MAV_MISSION_TYPE_RALLY,
        255 => MavMissionType::MAV_MISSION_TYPE_ALL,
        _ => MavMissionType::MAV_MISSION_TYPE_MISSION,
    }
}

fn push(tx: &Tx, out: &mut Outgoing<'_>) -> bool {
    let (target_system, target_component) = (tx.dst_system, tx.dst_component);
    let mission_type = MavMissionType::MAV_MISSION_TYPE_MISSION;
    let item = |seq, command, x, y, z_bits: u32| MISSION_ITEM_INT_DATA {
        param1: 0.0,
        param2: 0.0,
        param3: 0.0,
        param4: 0.0,
        x,
        y,
        z: f32::from_bits(z_bits),
        seq,
        command,
        target_system,
        target_component,
        frame: MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT,
        current: 0,
        autocontinue: 1,
        mission_type,
    };
    match tx.msg {
        TxMsg::RequestInt { seq } => {
            out.push(&MISSION_REQUEST_INT_DATA { seq, target_system, target_component, mission_type }).is_ok()
        }
        TxMsg::Count { count, opaque_id } => {
            out.push(&MISSION_COUNT_DATA { count, target_system, target_component, mission_type, opaque_id }).is_ok()
        }
        TxMsg::Ack { result, mission_type: t, opaque_id } => out
            .push(&MISSION_ACK_DATA {
                target_system,
                target_component,
                mavtype: result_code(result),
                mission_type: plan_type(t),
                opaque_id,
            })
            .is_ok(),
        TxMsg::ReturnItem { seq, z_bits } => out.push(&item(seq, mavlink_device::dialect::MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, z_bits)).is_ok(),
        TxMsg::Item { seq, x, y, z_bits } => out.push(&item(seq, mavlink_device::dialect::MavCmd::MAV_CMD_NAV_WAYPOINT, x, y, z_bits)).is_ok(),
    }
}

fn erpm_lines(speeds_rads: [f64; 4], t_us: u64) -> [Option<(u32, u64)>; fw_core::esc::LINES] {
    let mut erpm = [None; fw_core::esc::LINES];
    for (e, w) in speeds_rads.iter().enumerate() {
        let rpm = w.abs() * 60.0 / std::f64::consts::TAU;
        if let Some(slot) = fw_core::esc::line_of_element(e).and_then(|line| erpm.get_mut(line)) {
            *slot = Some(((rpm * f64::from(MOTOR_POLES / 2)).round() as u32, t_us));
        }
    }
    erpm
}

fn param_f32(p: &ParamStore, name: &str, or: f32) -> f32 {
    match p.get_named(name) {
        Some(ParamValue::F32(v)) => v,
        _ => or,
    }
}

fn cstr(b: &[u8]) -> String {
    String::from_utf8_lossy(b).trim_end_matches('\0').to_string()
}

fn run(args: Args) -> Result<(), String> {
    let join = |e: Vec<String>| e.join("\n");
    let card = Card::load(&args.card).map_err(join)?;
    if marv_card::CARD_SHA256 != card.sha256 {
        return Err(format!("card {} is not the card compiled into the firmware constants; rebuild", args.card.display()));
    }
    let card = match &args.plant_card {
        Some(p) => Card::load_with_plant(&args.card, p).map_err(join)?,
        None => card,
    };
    if let Some(p) = &card.plant {
        println!("sitl: plant card {} sha256 {}", p.name, p.sha256);
    }
    let env = Env::load(&args.env).map_err(join)?;
    let mut plant = Plant::new(&card, &env)?;
    plant.set_motor_model(MotorModel::of_card(&card)?);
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
    let mut backend = NativeBackend::with_start(&card, initial, Start::Ground { roll_pitch_rad: [0.0; 2], yaw_rad: 0.0 })?
        .with_settle(0.08);
    let mut imu1 = ImuModel::new("imu1", &card.imu1, &env, Rng::new(args.seed, 1))?;
    let mut slow = SlowSensors::new(&card, &env, 5, args.seed)?.with_outputs(true, true, true);
    let wind = env.wind_mean_ned.v.unwrap_or([0.0; 3]);

    let mut t = Tuning::DEFAULT;
    let f = env.magnetic_field_ned.v.ok_or("magnetic_field.ned is \"ask\"")?;
    t.nav_mag_declination_rad = f[1].atan2(f[0]) as f32;
    let core: &'static mut Eskf = Box::leak(Box::new(Eskf::new(&t).map_err(|e| format!("Eskf: {e:?}"))?));
    let vert: &'static mut Eskf = Box::leak(Box::new(Eskf::with_gps_vd(&t).map_err(|e| format!("Eskf: {e:?}"))?));
    let mix: &'static mut BoardMix =
        Box::leak(Box::new(SteerMix::new(EskfSteer::new(core, &t).map_err(|e| format!("EskfSteer: {e:?}"))?, vert)));
    let handshake: &'static Handshake = Box::leak(Box::new(Handshake::new()));
    handshake.set_permit(true);
    let ref_n = HoverSettings::DEFAULT.ref_n;
    let rate_hz = 1.0e6 / IMU_PERIOD_US as f32;
    let mut flight = Flight::new(mix, CascadedPid::new(&Tuning::DEFAULT, rate_hz, ref_n), CardAllocator::new(), &Tuning::DEFAULT, handshake, ref_n);
    flight.set_notch(MOTOR_POLES);

    let mut params = ParamStore::new(&fw_settings::TABLE).map_err(|e| format!("parameter table: {e:?}"))?;
    let mut slots = STREAMS.map(|(message_id, interval)| {
        StreamSlot::new(Stream { message_id, default_interval_us: interval, min_interval_us: 20_000 })
    });
    let config = Config::new(fw_core::mission::VEHICLE_SYSTEM, fw_core::mission::VEHICLE_COMPONENT)
        .with_accept_list(&ACCEPT)
        .map_err(|_| "accept list")?;
    let mut node = Node::new(config, &mut slots);
    let mut link = LinkState::default();

    let (net_tx, net_rx): (Sender<Net>, Receiver<Net>) = channel();
    let out_stream: Arc<Mutex<Option<TcpStream>>> = Arc::new(Mutex::new(None));
    {
        let (addr, out) = (args.tcp.clone(), out_stream.clone());
        std::thread::spawn(move || serve(addr, net_tx, out));
    }
    let (con_tx, con_rx) = channel::<String>();
    let gz = match &args.gz {
        Some(a) => Some((UdpSocket::bind("127.0.0.1:0").map_err(|e| format!("udp: {e}"))?, a.clone())),
        None => None,
    };

    let mut radio = Radio {
        arm: false,
        mode: Switch3::High,
        mission: false,
        sticks: Sticks { roll_norm: 0.0, pitch_norm: 0.0, throttle_norm: 0.0, yaw_norm: 0.0 },
    };
    let bcfg = fw_core::battery::Config { cells: 4, low_cell_v: 3.6, crt_cell_v: 3.5, timer_s: 10, act: 0 };
    let mut bmon = fw_core::battery::Monitor::new();
    let (mut bnext, mut bcell) = (0u64, 0u8);
    let mut newest = (0u64, MotorCommand::STOP);
    let mut levels = [0u16; 4];
    let mut rc_next = 0u64;
    let mut station_hb: Option<u64> = None;
    let mut changes: Option<u32> = None;
    let (mut was_armed, mut was_mode, mut was_ho, mut was_leg) = (false, None, None, None);
    let mut frames: Vec<u8> = Vec::new();
    let mut frame = [0u8; FRAME_BUF];
    let settle_us = (args.settle_s * 1e6) as u64;
    let mut paced: Option<(Instant, u64)> = None;
    let (mut overruns, mut report_at, mut pose_due) = (0u32, Instant::now(), Instant::now());
    let mut quit = false;

    println!("sitl: settling {:.0} s of sim time on the ground, disarmed", args.settle_s);
    while !quit {
        for _ in 0..BATCH_STEPS {
            let now = loop {
                let now = backend.truth().t_us;
                if now % (ESC_TICKS * TICK_US) == 0 {
                    levels = hold(newest.0, newest.1, now).throttles().map_or([0; 4], |t| t.map(|x| x.level()));
                }
                plant.set_rest_voltage(Some(PACK_REST_V));
                let wrench = plant.step(levels, backend.truth(), wind, TICK_US);
                let truth = backend.step(&wrench, TICK_US);
                slow.tick(truth);
                if truth.t_us.is_multiple_of(IMU_PERIOD_US) {
                    break truth.t_us;
                }
            };
            let truth = backend.truth().clone();
            let imu = imu1.sample(&truth);
            let (baro, mag, gnss) = slow.take();
            if gnss.is_some() {
                link.view.gnss = gnss;
            }
            let rc = (now >= rc_next).then(|| {
                rc_next = now + RC_PERIOD_US;
                radio.sample(now)
            });
            if now >= bnext {
                bnext = now + 100_000;
                let t_ms = now / 1000;
                let up = bmon.step(&bcfg, t_ms, was_armed, plant.pack_v().map(|v| fw_core::battery::Sample { pack_v: v as f32, t_ms }));
                bcell = up.cell | if bmon.known_not_critical() { fw_core::battery::CELL_KNOWN_OK } else { 0 };
            }
            flight.set_battery_cell(bcell);
            flight.set_last_radio_heartbeat_us(station_hb);
            if let Some(p) = link.cmd.as_mut().filter(|p| !p.applied) {
                if let Some(c) = fw_flight::station::command_of(request_byte(p.command, true)) {
                    flight.set_command(c);
                }
                p.applied = true;
            }
            let sensors = Sensors { imu1: imu, imu2: None, baro, mag, gnss, external: None };
            let out = flight.step(&FlightInputs { sensors, rc, erpm: erpm_lines(plant.rotor_speeds_rads(), now) });
            newest = (out.t_us, out.motors);
            if let Some(p) = link.cmd.take_if(|p| p.applied) {
                let r = flight.take_command_result();
                link.ack = Some(LateAck { command: p.req.command, target: p.req.sender, outcome: outcome(fw_flight::station::answer_byte(r)) });
                link.text(cstr(&fw_flight::step::command_msg(fw_flight::station::command_of(request_byte(p.command, true)).map_or(fw_flight::hands_off::Command::Start, |c| c.command), r)));
            }
            let ho = flight.hands_off_state();
            link.view = View {
                armed: out.armed,
                nav: Some(out.nav),
                origin: Estimator::origin(&**flight.estimator()),
                home: flight.home_origin().filter(|_| ho != State::Stop),
                gnss: link.view.gnss,
                imu: Some(imu),
                volts_v: plant.pack_v().unwrap_or(PACK_REST_V),
                amps_a: plant.pack_current_a().unwrap_or(0.0),
                ho: ho.code(),
            };
            if out.armed != was_armed {
                link.text(if out.armed { "ARMED".into() } else { "DISARMED".into() });
                was_armed = out.armed;
            }
            if was_mode != Some(out.mode) {
                link.text(format!("MODE {:?}", out.mode));
                was_mode = Some(out.mode);
            }
            if was_ho != Some(ho) {
                link.text(cstr(&fw_flight::step::hands_off_reason_msg(ho, flight.hands_off_reason())));
                was_ho = Some(ho);
            }
            if let Some(note) = flight.arm_note() {
                link.text(cstr(&fw_flight::step::arm_msg(note)));
            }
            let leg = flight.leg_active();
            if leg != was_leg {
                if let Some(k) = leg {
                    link.text(cstr(&fw_flight::step::leg_msg(k)));
                }
                was_leg = leg;
            }
            if let Some((sock, addr)) = gz.as_ref().filter(|_| Instant::now() >= pose_due) {
                pose_due = (pose_due + POSE_PERIOD).max(Instant::now());
                let (p, q) = (truth.position_m, truth.attitude_quat);
                let _ = sock.send_to(format!("{} {} {} {} {} {} {}", p[0], p[1], p[2], q[0], q[1], q[2], q[3]).as_bytes(), addr);
            }
        }
        let now = backend.truth().t_us;

        while let Ok(ev) = net_rx.try_recv() {
            match ev {
                Net::Up(peer) => println!("sitl: ground station connected from {peer}"),
                Net::Bytes(b) => {
                    let svc = &mut link.svc;
                    let tx = &mut link.tx;
                    let (lo, hi) = (
                        param_f32(&params, fw_settings::flight::GDN_ALT_MIN, f32::NAN),
                        param_f32(&params, fw_settings::flight::GDN_ALT_MAX, f32::NAN),
                    );
                    node.receive_with(&b, now, &mut params, &mut |m| {
                        let Some((target_system, target_component, msg)) = fw_core::mission::decode(m.message_id, m.payload) else {
                            return;
                        };
                        let frame = Frame { link: MLink::Radio, src_system: m.system_id, src_component: m.component_id, target_system, target_component, msg };
                        svc.set_limits(lo, hi);
                        if let Some(t) = svc.handle(m.now_us, false, &frame) {
                            *tx = Some(t);
                        }
                    });
                    let sender = node.stats().last_gcs.map(|p| (p.system_id, p.component_id));
                    station_hb = station_heartbeat_us(station_hb, node.gcs_seen_us(), sender);
                }
                Net::Down => {
                    println!("sitl: ground station disconnected");
                    node.on_link_down();
                    link.svc.link_down(MLink::Radio);
                    (link.tx, link.cmd, link.ack) = (None, None, None);
                }
            }
        }
        if changes != Some(link.svc.change_counter()) {
            changes = Some(link.svc.change_counter());
            let radius = param_f32(&params, fw_settings::flight::GDN_RADIUS, 2.0);
            let limits = (
                param_f32(&params, fw_settings::flight::GDN_ALT_MIN, f32::NAN),
                param_f32(&params, fw_settings::flight::GDN_ALT_MAX, f32::NAN),
            );
            let g = select_targets(radius, link.svc.items(), link.svc.plan_id(), limits);
            flight.set_mission(g);
            println!("sitl: mission {} targets, plan 0x{:08X}, heights ok {}", g.count, g.plan_id, g.heights_ok);
        }
        while let Ok(line) = con_rx.try_recv() {
            match line.as_str() {
                "" => {}
                "quit" | "exit" => quit = true,
                "status" => status(&link.view, &radio, &backend.truth().clone(), now),
                _ => match radio.apply(&line) {
                    Ok(()) => println!("sitl> {line}"),
                    Err(e) => println!("sitl> {e}\n{USAGE}"),
                },
            }
        }
        if let Some(on) = link.arm_shim.take() {
            radio.arm = on;
        }
        while let Some(n) = node.poll_transmit(now, &params, &mut link, &mut frame) {
            frames.extend_from_slice(frame.get(..n).unwrap_or_default());
        }
        if !frames.is_empty() {
            let mut g = out_stream.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
            if let Some(s) = g.as_mut()
                && s.write_all(&frames).is_err()
            {
                let _ = s.shutdown(std::net::Shutdown::Both);
                *g = None;
            }
            frames.clear();
        }

        if now < settle_us {
            continue;
        }
        let (wall0, sim0) = *paced.get_or_insert_with(|| {
            println!("sitl: ready, real time from here; type `status` or see --help");
            console(args.script.clone(), con_tx.clone());
            (Instant::now(), now)
        });
        let target = wall0 + Duration::from_micros(now - sim0);
        let wall = Instant::now();
        if target > wall {
            std::thread::sleep(target - wall);
        } else if wall - target > Duration::from_millis(20) {
            overruns += 1;
            if wall - target > Duration::from_millis(200) {
                paced = Some((wall, now));
            }
        }
        if report_at.elapsed() >= Duration::from_secs(10) {
            report_at = Instant::now();
            let (w0, s0) = paced.unwrap_or((wall0, sim0));
            println!(
                "sitl: sim {:.1} s wall {:.1} s since the last resync, overruns {overruns}, sim clock {:.1} s",
                (now - s0) as f64 * 1e-6,
                w0.elapsed().as_secs_f64(),
                now as f64 * 1e-6
            );
        }
    }
    Ok(())
}

fn status(v: &View, r: &Radio, truth: &Truth, now: u64) {
    let p = truth.position_m;
    let (lat, lon) = v.gnss.map_or((0, 0), |g| (g.reading.lat_e7.unwrap_or(0), g.reading.lon_e7.unwrap_or(0)));
    println!(
        "sitl status: t {:.1} s armed {} hands-off {} | truth NED {:.2} {:.2} {:.2} m | gps {:.7} {:.7} | pack {:.2} V | \
radio arm {} mode {:?} mission {} thr {:.2} sticks {:.2} {:.2} {:.2}",
        now as f64 * 1e-6,
        v.armed,
        v.ho,
        p[0],
        p[1],
        p[2],
        f64::from(lat) * 1e-7,
        f64::from(lon) * 1e-7,
        v.volts_v,
        r.arm,
        r.mode,
        r.mission,
        r.sticks.throttle_norm,
        r.sticks.roll_norm,
        r.sticks.pitch_norm,
        r.sticks.yaw_norm
    );
}

fn main() -> std::process::ExitCode {
    let args = match parse_args() {
        Ok(Some(a)) => a,
        Ok(None) => {
            println!("{USAGE}");
            return std::process::ExitCode::SUCCESS;
        }
        Err(e) => {
            eprintln!("marv-sitl: {e}\n{USAGE}");
            return std::process::ExitCode::from(2);
        }
    };
    let sim = match std::thread::Builder::new().stack_size(64 << 20).spawn(move || run(args)) {
        Ok(h) => h,
        Err(e) => {
            eprintln!("marv-sitl: sim thread: {e}");
            return std::process::ExitCode::FAILURE;
        }
    };
    match sim.join() {
        Ok(Ok(())) => std::process::ExitCode::SUCCESS,
        Ok(Err(e)) => {
            eprintln!("marv-sitl: {e}");
            std::process::ExitCode::FAILURE
        }
        Err(_) => std::process::ExitCode::FAILURE,
    }
}
