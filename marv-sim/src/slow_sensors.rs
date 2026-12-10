
use crate::backend::Truth;
use crate::math::{Mat3, Quat, Vec3, mat_t_vec_any, mat_vec_any, rot_matrix_norm};
use crate::rng::Rng;
use fw_core::sample::{BaroReading, BaroSample, GnssReading, GnssSample, MagExpected, MagReading, MagSample};
use marv_card::{Card, Env, Record};
use std::collections::VecDeque;

pub const TICK_US: u64 = 125;
pub const BARO_PERIOD_US: u64 = 20_000;
pub const MAG_PERIOD_US: u64 = 10_000;
pub const GNSS_RATES_HZ: [u32; 3] = [1, 5, 10];
pub const GNSS_DEFAULT_RATE_HZ: u32 = 5;
pub const COURSE_HOLD_MPS: f64 = 0.3;
pub const STREAM_BARO: u64 = 3;
pub const STREAM_MAG: u64 = 4;
pub const STREAM_GNSS: u64 = 5;
pub const STREAM_GNSS_VEL: u64 = 6;
pub const STREAM_BARO_MOTION: u64 = 7;
const MOTION_TONES: usize = 32;
pub const MAG_HLT_STR_PCT: f32 = 10.0;
pub const MAG_HLT_INC_DEG: f32 = 10.0;
const ISA_GAS_CONSTANT: f64 = 287.05287;
const WGS84_A: f64 = 6_378_137.0;
const WGS84_F: f64 = 1.0 / 298.257_223_563;

fn need<T: Copy>(record: &Record<T>, key: &str) -> Result<T, String> {
    record.v.ok_or_else(|| format!("{key} is \"ask\", the slow-sensor models need a value"))
}

fn ticks(seconds: f64) -> usize {
    (seconds * 1e6 / TICK_US as f64).round() as usize
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Snapshot {
    pub position_m: Vec3,
    pub velocity_mps: Vec3,
    pub attitude_quat: Quat,
    pub on_ground: bool,
}

impl Snapshot {
    pub fn of(truth: &Truth) -> Snapshot {
        Snapshot {
            position_m: truth.position_m,
            velocity_mps: truth.velocity_mps,
            attitude_quat: truth.attitude_quat,
            on_ground: truth.on_ground,
        }
    }
}

pub struct TruthDelay {
    buf: VecDeque<Snapshot>,
    depth: usize,
}

impl TruthDelay {
    pub fn new(depth: usize) -> TruthDelay {
        TruthDelay { buf: VecDeque::with_capacity(depth + 1), depth }
    }

    pub fn push(&mut self, s: Snapshot) {
        self.buf.push_back(s);
        if self.buf.len() > self.depth + 1 {
            self.buf.pop_front();
        }
    }

    pub fn ago(&self, ticks: usize) -> Snapshot {
        let n = self.buf.len();
        self.buf[n - 1 - ticks.min(n - 1)]
    }
}


pub struct BaroModel {
    origin_alt_m: f64,
    p0: f64,
    t0: f64,
    lapse: f64,
    exponent: f64,
    bias_pa: f64,
    noise_pa: f64,
    airborne_sd_m: f64,
    drift_step_m: f64,
    drift_m: f64,
    pub latency_ticks: usize,
    rng: Rng,
    seq: u32,
    motion: Option<Motion>,
}

struct Motion {
    per_deg: f64,
    tones: Vec<(f64, f64)>,
}

impl Motion {
    fn new(per_deg: f64, lo_hz: f64, hi_hz: f64, rng: &mut Rng) -> Motion {
        let tones = (0..MOTION_TONES)
            .map(|_| (std::f64::consts::TAU * (lo_hz + (hi_hz - lo_hz) * rng.uniform_frac()), std::f64::consts::TAU * rng.uniform_frac()))
            .collect();
        Motion { per_deg, tones }
    }

    fn error_m(&self, t_s: f64, past: &Snapshot) -> f64 {
        let tilt_deg = rot_matrix_norm(past.attitude_quat)[2][2].clamp(-1.0, 1.0).acos().to_degrees();
        let n: f64 = self.tones.iter().map(|&(w, p)| (w * t_s + p).cos()).sum::<f64>() * (2.0 / MOTION_TONES as f64).sqrt();
        self.per_deg * tilt_deg * n
    }
}

impl BaroModel {
    pub fn new(card: &Card, env: &Env, rng: Rng) -> Result<BaroModel, String> {
        let b = &card.baro;
        let g = need(&env.gravity, "gravity.g")?;
        let lapse = need(&env.lapse_rate, "atmosphere.lapse_rate")?;
        let drift_time = need(&b.drift_time, "baro.drift_time")?;
        Ok(BaroModel {
            origin_alt_m: need(&env.origin_altitude, "origin.altitude")?,
            p0: need(&env.sea_level_pressure, "atmosphere.sea_level_pressure")?,
            t0: need(&env.sea_level_temperature, "atmosphere.sea_level_temperature")?,
            lapse,
            exponent: g / (lapse * ISA_GAS_CONSTANT),
            bias_pa: need(&b.pressure_bias, "baro.pressure_bias")?,
            noise_pa: need(&b.pressure_noise_sd, "baro.pressure_noise_sd")?,
            airborne_sd_m: need(&b.airborne_height_noise_sd, "baro.airborne_height_noise_sd")?,
            drift_step_m: need(&b.drift_sd, "baro.drift_sd")? * (BARO_PERIOD_US as f64 * 1e-6 / drift_time).sqrt(),
            drift_m: 0.0,
            latency_ticks: ticks(need(&b.latency, "baro.latency")?),
            rng,
            seq: 0,
            motion: None,
        })
    }

    pub fn with_motion(mut self, card: &Card, mut rng: Rng) -> Result<BaroModel, String> {
        let b = &card.baro;
        self.motion = Some(Motion::new(
            need(&b.motion_error_per_deg, "baro.motion_error_per_deg")?,
            need(&b.motion_band_lo_hz, "baro.motion_band_lo_hz")?,
            need(&b.motion_band_hi_hz, "baro.motion_band_hi_hz")?,
            &mut rng,
        ));
        Ok(self)
    }

    pub fn isa_pa(&self, height_m: f64) -> f64 {
        let t = self.t0 - self.lapse * height_m;
        self.p0 * (t / self.t0).powf(self.exponent)
    }

    pub fn isa_k(&self, height_m: f64) -> f64 {
        self.t0 - self.lapse * height_m
    }

    pub fn sample(&mut self, t_us: u64, past: &Snapshot) -> BaroSample {
        self.drift_m += self.drift_step_m * self.rng.gaussian_norm();
        let airborne = self.airborne_sd_m * self.rng.gaussian_norm();
        let white = self.noise_pa * self.rng.gaussian_norm();
        let height = self.origin_alt_m - past.position_m[2];
        let motion = match &self.motion {
            Some(m) if !past.on_ground => m.error_m(t_us as f64 * 1e-6, past),
            _ => 0.0,
        };
        let error_m = self.drift_m + if past.on_ground { 0.0 } else { airborne } + motion;
        let p = self.isa_pa(height + error_m);
        let kelvin = self.isa_k(height);
        let s = BaroSample {
            reading: BaroReading { pressure_pa: (p + self.bias_pa + white) as f32, temperature_c: (kelvin - 273.15) as f32 },
            t_us,
            seq: self.seq,
        };
        self.seq = self.seq.wrapping_add(1);
        s
    }

    pub fn drift_m(&self) -> f64 {
        self.drift_m
    }
}


#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Calibration {
    pub hard_iron_ut: Vec3,
    pub correction_any: Mat3,
}

impl Calibration {
    pub const NONE: Calibration =
        Calibration { hard_iron_ut: [0.0; 3], correction_any: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]] };
}

pub struct MagModel {
    field_ned_ut: Vec3,
    soft_iron: Mat3,
    hard_iron_ut: Vec3,
    noise_ut: Vec3,
    calibration: Calibration,
    temperature_c: f32,
    expected: Option<MagExpected>,
    pub latency_ticks: usize,
    rng: Rng,
    seq: u32,
}

fn expected_of(field_ned_ut: Vec3) -> MagExpected {
    let [n, e, d] = field_ned_ut;
    MagExpected {
        strength_ut: (n * n + e * e + d * d).sqrt() as f32,
        inclination_rad: d.atan2(n.hypot(e)) as f32,
        tol_strength_frac: MAG_HLT_STR_PCT / 100.0,
        tol_inclination_rad: MAG_HLT_INC_DEG.to_radians(),
    }
}

impl MagModel {
    pub fn new(card: &Card, env: &Env, calibration: Calibration, rng: Rng) -> Result<MagModel, String> {
        let c = &card.compass;
        let field_ned_ut = need(&env.magnetic_field_ned, "magnetic_field.ned")?;
        Ok(MagModel {
            field_ned_ut,
            soft_iron: need(&c.soft_iron, "compass.soft_iron")?,
            hard_iron_ut: need(&c.hard_iron_bias, "compass.hard_iron_bias")?,
            noise_ut: need(&c.field_noise_sd, "compass.field_noise_sd")?,
            calibration,
            temperature_c: (need(&env.sea_level_temperature, "atmosphere.sea_level_temperature")? - 273.15) as f32,
            expected: Some(expected_of(field_ned_ut)),
            latency_ticks: ticks(need(&c.latency, "compass.latency")?),
            rng,
            seq: 0,
        })
    }

    pub fn without_noise(mut self) -> MagModel {
        self.noise_ut = [0.0; 3];
        self
    }

    pub fn without_expected(mut self) -> MagModel {
        self.expected = None;
        self
    }

    pub fn sample(&mut self, t_us: u64, past: &Snapshot) -> MagSample {
        let body = mat_t_vec_any(&rot_matrix_norm(past.attitude_quat), self.field_ned_ut);
        let distorted = mat_vec_any(&self.soft_iron, body);
        let mut raw = [0.0; 3];
        for i in 0..3 {
            raw[i] = distorted[i] + self.hard_iron_ut[i] + self.noise_ut[i] * self.rng.gaussian_norm();
        }
        let cal = &self.calibration;
        let field = mat_vec_any(&cal.correction_any, [0, 1, 2].map(|i| raw[i] - cal.hard_iron_ut[i]));
        let s = MagSample {
            reading: MagReading { field_ut: field.map(|x| x as f32), temperature_c: self.temperature_c },
            t_us,
            seq: self.seq,
            expected: self.expected,
        };
        self.seq = self.seq.wrapping_add(1);
        s
    }
}


#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Origin {
    pub lat_e7: i32,
    pub lon_e7: i32,
    pub alt_mm: i32,
}

impl Origin {
    pub fn from_env(env: &Env) -> Result<Origin, String> {
        let lat = need(&env.origin_latitude, "origin.latitude")?;
        let lon = need(&env.origin_longitude, "origin.longitude")?;
        let alt = need(&env.origin_altitude, "origin.altitude")?;
        Ok(Origin { lat_e7: (lat * 1e7).round() as i32, lon_e7: (lon * 1e7).round() as i32, alt_mm: (alt * 1e3).round() as i32 })
    }

    fn radii(&self) -> (f64, f64) {
        let e2 = WGS84_F * (2.0 - WGS84_F);
        let s = (self.lat_e7 as f64 * 1e-7).to_radians().sin();
        let w = 1.0 - e2 * s * s;
        (WGS84_A * (1.0 - e2) / (w * w.sqrt()), WGS84_A / w.sqrt())
    }
}

const E7_TURN: i64 = 3_600_000_000;

pub fn geo_from_ned(o: &Origin, ned_m: Vec3) -> (i32, i32, i32) {
    let (rm, rn) = o.radii();
    let lat0 = (o.lat_e7 as f64 * 1e-7).to_radians();
    let dlat_e7 = (ned_m[0] / rm).to_degrees() * 1e7;
    let dlon_e7 = (ned_m[1] / (rn * lat0.cos())).to_degrees() * 1e7;
    let lat = o.lat_e7 as i64 + dlat_e7.round() as i64;
    let lon = (o.lon_e7 as i64 + dlon_e7.round() as i64 + E7_TURN / 2).rem_euclid(E7_TURN) - E7_TURN / 2;
    let alt = o.alt_mm as i64 - (ned_m[2] * 1e3).round() as i64;
    (lat as i32, lon as i32, alt as i32)
}

pub fn ned_from_geo_m(o: &Origin, lat_e7: i32, lon_e7: i32, alt_mm: i32) -> Vec3 {
    let (rm, rn) = o.radii();
    let lat0 = (o.lat_e7 as f64 * 1e-7).to_radians();
    let dlat = lat_e7 as i64 - o.lat_e7 as i64;
    let dlon = (lon_e7 as i64 - o.lon_e7 as i64 + E7_TURN / 2).rem_euclid(E7_TURN) - E7_TURN / 2;
    let rad = |e7: i64| (e7 as f64 * 1e-7).to_radians();
    [rad(dlat) * rm, rad(dlon) * rn * lat0.cos(), -((alt_mm as i64 - o.alt_mm as i64) as f64) * 1e-3]
}

pub struct GnssModel {
    origin: Origin,
    white_h_m: f64,
    velocity_sd_mps: f64,
    slow_sd_m: Vec3,
    decay: f64,
    slow_m: Vec3,
    std_mm: [u32; 3],
    course_cdeg: Option<u16>,
    velocity: bool,
    pub period_us: u64,
    pub latency_ticks: usize,
    rng: Rng,
    vel_rng: Rng,
    seq: u32,
}

impl GnssModel {
    pub fn new(card: &Card, env: &Env, rate_hz: u32, mut rng: Rng) -> Result<GnssModel, String> {
        if !GNSS_RATES_HZ.contains(&rate_hz) {
            return Err(format!("GNSS rate {rate_hz} Hz: must be 1, 5 or 10"));
        }
        let g = &card.gnss;
        let h = need(&g.slow_horizontal_sd, "gnss.slow_horizontal_sd")?;
        let v = need(&g.slow_vertical_sd, "gnss.slow_vertical_sd")?;
        let tau = need(&g.slow_time_constant, "gnss.slow_time_constant")?;
        let horizontal_sd = need(&g.horizontal_sd, "gnss.horizontal_sd")?;
        let vertical_sd = need(&g.vertical_sd, "gnss.vertical_sd")?;
        let period_us = 1_000_000 / u64::from(rate_hz);
        let slow_sd_m = [h, h, v];
        let slow_m = slow_sd_m.map(|sd| sd * rng.gaussian_norm());
        let mm = |m: f64| (m * 1e3).round() as u32;
        Ok(GnssModel {
            origin: Origin::from_env(env)?,
            white_h_m: horizontal_sd,
            velocity_sd_mps: need(&g.velocity_sd, "gnss.velocity_sd")?,
            slow_sd_m,
            decay: (-(period_us as f64 * 1e-6) / tau).exp(),
            slow_m,
            std_mm: [mm(horizontal_sd), mm(horizontal_sd), mm(vertical_sd)],
            course_cdeg: None,
            velocity: true,
            period_us,
            latency_ticks: ticks(need(&g.latency, "gnss.latency")?),
            rng,
            vel_rng: Rng::new(0, STREAM_GNSS_VEL),
            seq: 0,
        })
    }

    pub fn with_velocity_rng(mut self, rng: Rng) -> GnssModel {
        self.vel_rng = rng;
        self
    }

    pub fn without_velocity(mut self) -> GnssModel {
        self.velocity = false;
        self
    }

    pub fn origin(&self) -> Origin {
        self.origin
    }

    pub fn slow_m(&self) -> Vec3 {
        self.slow_m
    }

    pub fn sample(&mut self, t_us: u64, past: &Snapshot) -> GnssSample {
        let keep = (1.0 - self.decay * self.decay).sqrt();
        for i in 0..3 {
            self.slow_m[i] = self.decay * self.slow_m[i] + keep * self.slow_sd_m[i] * self.rng.gaussian_norm();
        }
        let p = past.position_m;
        let north = p[0] + self.slow_m[0] + self.white_h_m * self.rng.gaussian_norm();
        let east = p[1] + self.slow_m[1] + self.white_h_m * self.rng.gaussian_norm();
        let down = p[2] + self.slow_m[2];
        let vn = past.velocity_mps[0] + self.velocity_sd_mps * self.rng.gaussian_norm();
        let ve = past.velocity_mps[1] + self.velocity_sd_mps * self.rng.gaussian_norm();
        let vel_noise = [0, 1, 2].map(|_| self.velocity_sd_mps * self.vel_rng.gaussian_norm());
        let vel_ned_mm_s = self
            .velocity
            .then(|| [0, 1, 2].map(|i| ((past.velocity_mps[i] + vel_noise[i]) * 1e3).round() as i32));
        let speed = vn.hypot(ve);
        if speed >= COURSE_HOLD_MPS {
            let cdeg = (ve.atan2(vn).to_degrees().rem_euclid(360.0) * 100.0).round() as u32 % 36_000;
            self.course_cdeg = Some(cdeg as u16);
        }
        let (lat, lon, alt) = geo_from_ned(&self.origin, [north, east, down]);
        let s = GnssSample {
            reading: GnssReading {
                fix_type: 3,
                lat_e7: Some(lat),
                lon_e7: Some(lon),
                alt_mm: Some(alt),
                speed_mm_s: Some((speed * 1e3).round() as u32),
                course_cdeg: self.course_cdeg,
                sats_used: None,
                hdop_x100: None,
                vdop_x100: None,
                time: None,
                date: None,
                lat_std_mm: Some(self.std_mm[0]),
                lon_std_mm: Some(self.std_mm[1]),
                alt_std_mm: Some(self.std_mm[2]),
                vel_ned_mm_s,
            },
            t_us,
            seq: self.seq,
        };
        self.seq = self.seq.wrapping_add(1);
        s
    }
}


pub struct SlowSensors {
    history: TruthDelay,
    pub baro: BaroModel,
    pub mag: MagModel,
    pub gnss: GnssModel,
    pending: (Option<BaroSample>, Option<MagSample>, Option<GnssSample>),
}

impl SlowSensors {
    pub fn new(card: &Card, env: &Env, gnss_rate_hz: u32, seed: u64) -> Result<SlowSensors, String> {
        let baro = BaroModel::new(card, env, Rng::new(seed, STREAM_BARO))?.with_motion(card, Rng::new(seed, STREAM_BARO_MOTION))?;
        let mag = MagModel::new(card, env, Calibration::NONE, Rng::new(seed, STREAM_MAG))?;
        let gnss = GnssModel::new(card, env, gnss_rate_hz, Rng::new(seed, STREAM_GNSS))?
            .with_velocity_rng(Rng::new(seed, STREAM_GNSS_VEL));
        let depth = baro.latency_ticks.max(mag.latency_ticks).max(gnss.latency_ticks);
        Ok(SlowSensors { history: TruthDelay::new(depth), baro, mag, gnss, pending: (None, None, None) })
    }

    pub fn with_outputs(mut self, mag_expected: bool, gnss_velocity: bool, baro_motion: bool) -> SlowSensors {
        if !baro_motion {
            self.baro.motion = None;
        }
        if !mag_expected {
            self.mag.expected = None;
        }
        if !gnss_velocity {
            self.gnss.velocity = false;
        }
        self
    }

    pub fn with_gnss_latency_s(mut self, latency_s: f64) -> SlowSensors {
        self.gnss.latency_ticks = ticks(latency_s);
        let depth = self.baro.latency_ticks.max(self.mag.latency_ticks).max(self.gnss.latency_ticks);
        self.history = TruthDelay::new(depth);
        self
    }

    pub fn tick(&mut self, truth: &Truth) {
        self.history.push(Snapshot::of(truth));
        let t = truth.t_us;
        if t.is_multiple_of(BARO_PERIOD_US) {
            self.pending.0 = Some(self.baro.sample(t, &self.history.ago(self.baro.latency_ticks)));
        }
        if t.is_multiple_of(MAG_PERIOD_US) {
            self.pending.1 = Some(self.mag.sample(t, &self.history.ago(self.mag.latency_ticks)));
        }
        if t.is_multiple_of(self.gnss.period_us) {
            self.pending.2 = Some(self.gnss.sample(t, &self.history.ago(self.gnss.latency_ticks)));
        }
    }

    pub fn take(&mut self) -> (Option<BaroSample>, Option<MagSample>, Option<GnssSample>) {
        (self.pending.0.take(), self.pending.1.take(), self.pending.2.take())
    }
}
