use crate::rng::Rng;
use std::collections::VecDeque;
use toml::{Table, Value};

pub const STREAM_GUST: u64 = 21;
pub const STREAM_VERTICAL: u64 = 22;
pub const STREAM_FORCE: u64 = 23;
pub const STREAM_BARO_REST: u64 = 24;
const TAGS: [&str; 6] = ["measured", "derived", "datasheet", "cad", "placeholder", "proposed"];
const RECORD_KEYS: [&str; 5] = ["v", "unit", "tag", "src", "range"];

#[derive(Debug, Clone, PartialEq)]
pub struct Gust {
    pub sd_ne_mps: [f64; 2],
    pub time_constant_ne_s: [f64; 2],
    pub mean_ned_mps: [f64; 3],
}

#[derive(Debug, Clone, PartialEq)]
pub struct Vertical {
    pub sd_mps2: Vec<f64>,
    pub time_constant_s: Vec<f64>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Force {
    pub mean_ne_mps2: [f64; 2],
    pub sd_n_mps2: Vec<f64>,
    pub time_constant_n_s: Vec<f64>,
    pub sd_e_mps2: Vec<f64>,
    pub time_constant_e_s: Vec<f64>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct BaroAir {
    pub coefficient_s: f64,
    pub mean_window_s: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct BaroForce {
    pub coefficient_s: f64,
    pub speed_per_accel_s: f64,
    pub mean_window_s: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct BaroRest {
    pub band_lo_hz: Vec<f64>,
    pub band_hi_hz: Vec<f64>,
    pub sd_m: Vec<f64>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct DisturbCard {
    pub name: String,
    pub gust: Option<Gust>,
    pub vertical: Option<Vertical>,
    pub force: Option<Force>,
    pub baro_air: Option<BaroAir>,
    pub baro_force: Option<BaroForce>,
    pub baro_rest: Option<BaroRest>,
}

fn record<'a>(t: &'a Table, sec: &str, key: &str, unit: &str) -> Result<&'a Value, String> {
    let r = t.get(key).and_then(Value::as_table).ok_or(format!("{sec}.{key}: missing record {{ v, unit, tag, src }}"))?;
    if let Some(k) = r.keys().find(|k| !RECORD_KEYS.contains(&k.as_str())) {
        return Err(format!("{sec}.{key}: unknown field {k}"));
    }
    let u = r.get("unit").and_then(Value::as_str).ok_or(format!("{sec}.{key}: unit missing"))?;
    if u != unit {
        return Err(format!("{sec}.{key}: unit {u}, must be {unit}"));
    }
    let tag = r.get("tag").and_then(Value::as_str).ok_or(format!("{sec}.{key}: tag missing"))?;
    if !TAGS.contains(&tag) {
        return Err(format!("{sec}.{key}: tag {tag} is not one of {}", TAGS.join(", ")));
    }
    if r.get("src").and_then(Value::as_str).is_none_or(|s| s.trim().is_empty()) {
        return Err(format!("{sec}.{key}: src missing or empty"));
    }
    r.get("v").ok_or(format!("{sec}.{key}: v missing"))
}

fn number(v: &Value) -> Option<f64> {
    v.as_float().or_else(|| v.as_integer().map(|i| i as f64)).filter(|x| x.is_finite())
}

fn scalar(t: &Table, sec: &str, key: &str, unit: &str) -> Result<f64, String> {
    number(record(t, sec, key, unit)?).ok_or(format!("{sec}.{key}: v is not a finite number"))
}

fn vector<const N: usize>(t: &Table, sec: &str, key: &str, unit: &str) -> Result<[f64; N], String> {
    let bad = || format!("{sec}.{key}: v is not a list of {N} finite numbers");
    let a = record(t, sec, key, unit)?.as_array().ok_or_else(bad)?;
    let x: Vec<f64> = a.iter().filter_map(number).collect();
    if x.len() != N || a.len() != N {
        return Err(bad());
    }
    let mut out = [0.0; N];
    out.copy_from_slice(&x);
    Ok(out)
}

fn section<'a>(root: &'a Table, sec: &str, keys: &[&str]) -> Result<Option<&'a Table>, String> {
    let Some(v) = root.get(sec) else { return Ok(None) };
    let t = v.as_table().ok_or(format!("[{sec}] must be a table"))?;
    if let Some(k) = t.keys().find(|k| !keys.contains(&k.as_str())) {
        return Err(format!("{sec}.{k} is unknown (known: {})", keys.join(", ")));
    }
    Ok(Some(t))
}

fn positive(x: f64, what: &str) -> Result<f64, String> {
    if x > 0.0 { Ok(x) } else { Err(format!("{what} must be > 0")) }
}

fn not_negative(x: f64, what: &str) -> Result<f64, String> {
    if x >= 0.0 { Ok(x) } else { Err(format!("{what} must be >= 0")) }
}

fn list(t: &Table, sec: &str, key: &str, unit: &str) -> Result<Vec<f64>, String> {
    let v = record(t, sec, key, unit)?;
    if let Some(x) = number(v) {
        return Ok(vec![x]);
    }
    let bad = || format!("{sec}.{key}: v is not a finite number or a list of them");
    let a = v.as_array().ok_or_else(bad)?;
    let x: Vec<f64> = a.iter().filter_map(number).collect();
    if x.len() != a.len() || x.is_empty() {
        return Err(bad());
    }
    Ok(x)
}

fn components(t: &Table, sec: &str, sd: &str, tau: &str, unit: &str) -> Result<(Vec<f64>, Vec<f64>), String> {
    let s = list(t, sec, sd, unit)?;
    let k = list(t, sec, tau, "s")?;
    if s.len() != k.len() {
        return Err(format!("{sec}.{sd} and {sec}.{tau}: not the same length"));
    }
    for (a, b) in s.iter().zip(&k) {
        not_negative(*a, &format!("{sec}.{sd}"))?;
        positive(*b, &format!("{sec}.{tau}"))?;
    }
    Ok((s, k))
}

const SECTIONS: [&str; 7] = ["disturb", "gust", "vertical", "force", "baro_air", "baro_force", "baro_rest"];

impl DisturbCard {
    pub fn parse(text: &str) -> Result<DisturbCard, String> {
        let root: Table = text.parse().map_err(|e| format!("disturbance file: {e}"))?;
        if let Some(k) = root.keys().find(|k| !SECTIONS.contains(&k.as_str())) {
            return Err(format!("disturbance file: [{k}] is unknown (known: {})", SECTIONS.join(", ")));
        }
        let head = section(&root, "disturb", &["name", "schema"])?.ok_or("disturbance file: [disturb] name and schema missing")?;
        let name = head.get("name").and_then(Value::as_str).ok_or("disturb.name missing")?.to_string();
        if head.get("schema").and_then(Value::as_integer) != Some(1) {
            return Err("disturb.schema must be 1".into());
        }
        let gust = match section(&root, "gust", &["sd_ne", "time_constant_ne", "mean_ned"])? {
            None => None,
            Some(t) => {
                let sd = vector::<2>(t, "gust", "sd_ne", "m/s")?;
                let tau = vector::<2>(t, "gust", "time_constant_ne", "s")?;
                for k in 0..2 {
                    not_negative(sd[k], "gust.sd_ne")?;
                    positive(tau[k], "gust.time_constant_ne")?;
                }
                Some(Gust { sd_ne_mps: sd, time_constant_ne_s: tau, mean_ned_mps: vector::<3>(t, "gust", "mean_ned", "m/s")? })
            }
        };
        let vertical = match section(&root, "vertical", &["sd", "time_constant"])? {
            None => None,
            Some(t) => {
                let (sd, tau) = components(t, "vertical", "sd", "time_constant", "m/s^2")?;
                Some(Vertical { sd_mps2: sd, time_constant_s: tau })
            }
        };
        let force = match section(&root, "force", &["mean_ne", "sd_n", "time_constant_n", "sd_e", "time_constant_e"])? {
            None => None,
            Some(t) => {
                let (sd_n, tau_n) = components(t, "force", "sd_n", "time_constant_n", "m/s^2")?;
                let (sd_e, tau_e) = components(t, "force", "sd_e", "time_constant_e", "m/s^2")?;
                Some(Force { mean_ne_mps2: vector::<2>(t, "force", "mean_ne", "m/s^2")?, sd_n_mps2: sd_n, time_constant_n_s: tau_n, sd_e_mps2: sd_e, time_constant_e_s: tau_e })
            }
        };
        let baro_air = match section(&root, "baro_air", &["coefficient", "mean_window"])? {
            None => None,
            Some(t) => Some(BaroAir {
                coefficient_s: scalar(t, "baro_air", "coefficient", "m/(m/s)")?,
                mean_window_s: positive(scalar(t, "baro_air", "mean_window", "s")?, "baro_air.mean_window")?,
            }),
        };
        let baro_force = match section(&root, "baro_force", &["coefficient", "speed_per_accel", "mean_window"])? {
            None => None,
            Some(t) => Some(BaroForce {
                coefficient_s: scalar(t, "baro_force", "coefficient", "m/(m/s)")?,
                speed_per_accel_s: positive(scalar(t, "baro_force", "speed_per_accel", "(m/s)/(m/s^2)")?, "baro_force.speed_per_accel")?,
                mean_window_s: positive(scalar(t, "baro_force", "mean_window", "s")?, "baro_force.mean_window")?,
            }),
        };
        let baro_rest = match section(&root, "baro_rest", &["band_lo", "band_hi", "sd"])? {
            None => None,
            Some(t) => {
                let lo = list(t, "baro_rest", "band_lo", "Hz")?;
                let hi = list(t, "baro_rest", "band_hi", "Hz")?;
                let sd = list(t, "baro_rest", "sd", "m")?;
                if lo.len() != hi.len() || lo.len() != sd.len() {
                    return Err("baro_rest: band_lo, band_hi and sd are not the same length".into());
                }
                for k in 0..lo.len() {
                    positive(lo[k], "baro_rest.band_lo")?;
                    positive(hi[k] - lo[k], "baro_rest.band_hi - band_lo")?;
                    not_negative(sd[k], "baro_rest.sd")?;
                }
                Some(BaroRest { band_lo_hz: lo, band_hi_hz: hi, sd_m: sd })
            }
        };
        Ok(DisturbCard { name, gust, vertical, force, baro_air, baro_force, baro_rest })
    }
}

struct Markov {
    value: f64,
    sd: f64,
    tau_s: f64,
}

impl Markov {
    fn new(sd: f64, tau_s: f64, rng: &mut Rng) -> Markov {
        Markov { value: sd * rng.gaussian_norm(), sd, tau_s }
    }

    fn step(&mut self, dt_s: f64, rng: &mut Rng) -> f64 {
        let a = (-dt_s / self.tau_s).exp();
        self.value = a * self.value + (1.0 - a * a).sqrt() * self.sd * rng.gaussian_norm();
        self.value
    }
}

fn markovs(sd: &[f64], tau_s: &[f64], rng: &mut Rng) -> Vec<Markov> {
    sd.iter().zip(tau_s).map(|(s, t)| Markov::new(*s, *t, rng)).collect()
}

fn step_all(m: &mut [Markov], dt_s: f64, rng: &mut Rng) -> f64 {
    m.iter_mut().map(|x| x.step(dt_s, rng)).sum()
}

struct RunMean {
    coefficient_s: f64,
    scale_s: f64,
    window: usize,
    held: VecDeque<f64>,
    sum: f64,
}

impl RunMean {
    fn new(coefficient_s: f64, scale_s: f64, window_s: f64, period_s: f64) -> RunMean {
        RunMean { coefficient_s, scale_s, window: ((window_s / period_s).round() as usize).max(1), held: VecDeque::new(), sum: 0.0 }
    }

    fn error_m(&mut self, x: f64, airborne: bool) -> f64 {
        self.held.push_back(x);
        self.sum += x;
        if self.held.len() > self.window {
            self.sum -= self.held.pop_front().unwrap_or(0.0);
        }
        if airborne { self.coefficient_s * self.scale_s * (x - self.sum / self.held.len() as f64) } else { 0.0 }
    }
}

const REST_TONES: usize = 32;

pub struct Disturb {
    pub name: String,
    gust: Option<([Markov; 2], [f64; 3], Rng)>,
    vertical: Option<(Vec<Markov>, Rng)>,
    force: Option<([Vec<Markov>; 2], [f64; 2], Rng)>,
    air: Option<RunMean>,
    by_force: Option<RunMean>,
    rest: Vec<(f64, f64, f64)>,
    replay: Option<Vec<(u64, f64)>>,
}

impl Disturb {
    pub fn new(card: &DisturbCard, seed: u64, baro_period_s: f64) -> Disturb {
        let gust = card.gust.as_ref().map(|g| {
            let mut rng = Rng::new(seed, STREAM_GUST);
            let m = [0, 1].map(|k| Markov::new(g.sd_ne_mps[k], g.time_constant_ne_s[k], &mut rng));
            (m, g.mean_ned_mps, rng)
        });
        let vertical = card.vertical.as_ref().map(|v| {
            let mut rng = Rng::new(seed, STREAM_VERTICAL);
            (markovs(&v.sd_mps2, &v.time_constant_s, &mut rng), rng)
        });
        let force = card.force.as_ref().map(|f| {
            let mut rng = Rng::new(seed, STREAM_FORCE);
            let n = markovs(&f.sd_n_mps2, &f.time_constant_n_s, &mut rng);
            let e = markovs(&f.sd_e_mps2, &f.time_constant_e_s, &mut rng);
            ([n, e], f.mean_ne_mps2, rng)
        });
        let air = card.baro_air.as_ref().map(|b| RunMean::new(b.coefficient_s, 1.0, b.mean_window_s, baro_period_s));
        let by_force =
            card.baro_force.as_ref().map(|b| RunMean::new(b.coefficient_s, b.speed_per_accel_s, b.mean_window_s, baro_period_s));
        let mut rest = Vec::new();
        if let Some(r) = &card.baro_rest {
            let mut rng = Rng::new(seed, STREAM_BARO_REST);
            for k in 0..r.sd_m.len() {
                let amp = r.sd_m[k] * (2.0 / REST_TONES as f64).sqrt();
                for _ in 0..REST_TONES {
                    let f = r.band_lo_hz[k] + (r.band_hi_hz[k] - r.band_lo_hz[k]) * rng.uniform_frac();
                    rest.push((std::f64::consts::TAU * f, std::f64::consts::TAU * rng.uniform_frac(), amp));
                }
            }
        }
        Disturb { name: card.name.clone(), gust, vertical, force, air, by_force, rest, replay: None }
    }

    pub fn with_replay(mut self, text: &str) -> Result<Disturb, String> {
        let mut rows = Vec::new();
        for (i, line) in text.lines().enumerate().skip(1) {
            let bad = || format!("baro replay line {}: not <t_us>,<error_m>", i + 1);
            let (t, e) = line.split_once(',').ok_or_else(bad)?;
            let t = t.trim().parse::<u64>().map_err(|_| bad())?;
            let e = e.trim().split(',').next().unwrap_or("").parse::<f64>().ok().filter(|x| x.is_finite()).ok_or_else(bad)?;
            if rows.last().is_some_and(|&(p, _)| p >= t) {
                return Err(format!("baro replay line {}: time not increasing", i + 1));
            }
            rows.push((t, e));
        }
        if rows.is_empty() {
            return Err("baro replay: no rows".into());
        }
        self.replay = Some(rows);
        Ok(self)
    }

    pub fn wind_ned_mps(&mut self, base_ned_mps: [f64; 3], dt_s: f64) -> [f64; 3] {
        match &mut self.gust {
            None => base_ned_mps,
            Some((m, mean, rng)) => {
                let n = m[0].step(dt_s, rng);
                let e = m[1].step(dt_s, rng);
                [base_ned_mps[0] + mean[0] + n, base_ned_mps[1] + mean[1] + e, base_ned_mps[2] + mean[2]]
            }
        }
    }

    pub fn accel_ned_mps2(&mut self, dt_s: f64) -> [f64; 3] {
        let mut a = [0.0; 3];
        if let Some((m, mean, rng)) = &mut self.force {
            a[0] = mean[0] + step_all(&mut m[0], dt_s, rng);
            a[1] = mean[1] + step_all(&mut m[1], dt_s, rng);
        }
        if let Some((m, rng)) = &mut self.vertical {
            a[2] = step_all(m, dt_s, rng);
        }
        a
    }

    pub fn baro_active(&self) -> bool {
        self.air.is_some() || self.by_force.is_some() || !self.rest.is_empty() || self.replay.is_some()
    }

    pub fn baro_error_m(&mut self, airspeed_mps: f64, force_mps2: f64, airborne: bool) -> f64 {
        let mut e = 0.0;
        if let Some(a) = &mut self.air {
            e += a.error_m(airspeed_mps, airborne);
        }
        if let Some(a) = &mut self.by_force {
            e += a.error_m(force_mps2, airborne);
        }
        e
    }

    pub fn baro_extra_m(&self, t_us: u64, airborne: bool) -> f64 {
        let mut e = 0.0;
        if airborne {
            let t = t_us as f64 * 1e-6;
            e += self.rest.iter().map(|&(w, p, a)| a * (w * t + p).cos()).sum::<f64>();
        }
        if let Some(rows) = &self.replay {
            let i = rows.partition_point(|&(t, _)| t <= t_us);
            if i > 0 {
                e += rows[i - 1].1;
            }
        }
        e
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const FILE: &str = r#"
[disturb]
name = "t"
schema = 1
[gust]
sd_ne = { v = [1.0, 0.5], unit = "m/s", tag = "measured", src = "test" }
time_constant_ne = { v = [2.0, 1.0], unit = "s", tag = "measured", src = "test" }
mean_ned = { v = [2.0, -1.0, 0.0], unit = "m/s", tag = "measured", src = "test" }
[vertical]
sd = { v = 0.4, unit = "m/s^2", tag = "measured", src = "test" }
time_constant = { v = 0.5, unit = "s", tag = "measured", src = "test" }
[force]
mean_ne = { v = [0.5, -0.25], unit = "m/s^2", tag = "measured", src = "test" }
sd_n = { v = [0.3, 0.4], unit = "m/s^2", tag = "measured", src = "test" }
time_constant_n = { v = [2.0, 0.2], unit = "s", tag = "measured", src = "test" }
sd_e = { v = 0.2, unit = "m/s^2", tag = "measured", src = "test" }
time_constant_e = { v = 1.0, unit = "s", tag = "measured", src = "test" }
[baro_air]
coefficient = { v = 0.2, unit = "m/(m/s)", tag = "measured", src = "test" }
mean_window = { v = 20.0, unit = "s", tag = "measured", src = "test" }
[baro_force]
coefficient = { v = 0.2, unit = "m/(m/s)", tag = "measured", src = "test" }
speed_per_accel = { v = 5.0, unit = "(m/s)/(m/s^2)", tag = "derived", src = "test" }
mean_window = { v = 20.0, unit = "s", tag = "measured", src = "test" }
[baro_rest]
band_lo = { v = [0.05, 0.5], unit = "Hz", tag = "measured", src = "test" }
band_hi = { v = [0.2, 2.0], unit = "Hz", tag = "measured", src = "test" }
sd = { v = [0.2, 0.1], unit = "m", tag = "measured", src = "test" }
"#;

    fn stats(n: usize, mut f: impl FnMut(usize) -> f64) -> (f64, f64) {
        let (mut s, mut s2) = (0.0, 0.0);
        for k in 0..n {
            let x = f(k);
            s += x;
            s2 += x * x;
        }
        let m = s / n as f64;
        (m, (s2 / n as f64 - m * m).sqrt())
    }

    #[test]
    fn parses_every_section_and_refuses_a_wrong_unit_or_tag_or_key_or_length() {
        let c = DisturbCard::parse(FILE).unwrap();
        assert_eq!(c.gust.as_ref().unwrap().sd_ne_mps, [1.0, 0.5]);
        assert_eq!(c.vertical.as_ref().unwrap().time_constant_s, vec![0.5]);
        assert_eq!(c.force.as_ref().unwrap().sd_n_mps2, vec![0.3, 0.4]);
        assert_eq!(c.baro_force.as_ref().unwrap().speed_per_accel_s, 5.0);
        assert_eq!(c.baro_rest.as_ref().unwrap().sd_m, vec![0.2, 0.1]);
        assert!(DisturbCard::parse(&FILE.replace("{ v = 0.4, unit = \"m/s^2\"", "{ v = 0.4, unit = \"m/s\"")).unwrap_err().contains("unit"));
        assert!(DisturbCard::parse(&FILE.replace("tag = \"derived\"", "tag = \"guess\"")).unwrap_err().contains("tag"));
        assert!(DisturbCard::parse(&(FILE.to_string() + "[extra]\n")).unwrap_err().contains("extra"));
        assert!(DisturbCard::parse(&FILE.replace("v = [2.0, 0.2]", "v = [2.0]")).unwrap_err().contains("same length"));
        assert!(DisturbCard::parse("[disturb]\nname = \"x\"\nschema = 1\n").unwrap().gust.is_none());
    }

    #[test]
    fn gauss_markov_gust_and_force_have_the_given_mean_and_sd() {
        let mut d = Disturb::new(&DisturbCard::parse(FILE).unwrap(), 7, 0.02);
        let n = 400_000;
        let mut w = Vec::with_capacity(n);
        let mut a = Vec::with_capacity(n);
        for _ in 0..n {
            w.push(d.wind_ned_mps([0.0; 3], 0.01));
            a.push(d.accel_ned_mps2(0.01));
        }
        let (m, sd) = stats(n, |k| w[k][0]);
        assert!((m - 2.0).abs() < 0.1 && (sd - 1.0).abs() < 0.08, "{m} {sd}");
        let (m, sd) = stats(n, |k| a[k][0]);
        assert!((m - 0.5).abs() < 0.05 && (sd - 0.5).abs() < 0.04, "{m} {sd}");
        let (m, sd) = stats(n, |k| a[k][1]);
        assert!((m + 0.25).abs() < 0.03 && (sd - 0.2).abs() < 0.02, "{m} {sd}");
        let (m, sd) = stats(n, |k| a[k][2]);
        assert!(m.abs() < 0.03 && (sd - 0.4).abs() < 0.03, "{m} {sd}");
    }

    #[test]
    fn airspeed_and_force_terms_are_zero_when_steady_and_follow_a_step() {
        let mut d = Disturb::new(&DisturbCard::parse(FILE).unwrap(), 1, 0.02);
        for _ in 0..2000 {
            assert!(d.baro_error_m(4.0, 0.6, true).abs() < 1e-12);
        }
        let step = 0.2 * (1.0 - 1.0 / 1000.0) + 0.2 * 5.0 * 0.1 * (1.0 - 1.0 / 1000.0);
        assert!((d.baro_error_m(5.0, 0.7, true) - step).abs() < 1e-9);
        assert_eq!(d.baro_error_m(9.0, 2.0, false), 0.0);
    }

    #[test]
    fn rest_has_the_sum_of_the_band_variances_and_is_off_on_the_ground() {
        let d = Disturb::new(&DisturbCard::parse(FILE).unwrap(), 3, 0.02);
        let (m, sd) = stats(300_000, |k| d.baro_extra_m(k as u64 * 20_000, true));
        assert!(m.abs() < 0.02 && (sd - (0.2f64 * 0.2 + 0.1 * 0.1).sqrt()).abs() < 0.03, "{m} {sd}");
        assert_eq!(d.baro_extra_m(1_000_000, false), 0.0);
    }

    #[test]
    fn replay_adds_the_last_row_at_or_before_the_time() {
        let d = Disturb::new(&DisturbCard::parse("[disturb]\nname = \"x\"\nschema = 1\n").unwrap(), 1, 0.02);
        let d = d.with_replay("t_us,error_m\n20000,0.5\n40000,-0.25\n").unwrap();
        assert_eq!(d.baro_extra_m(10_000, true), 0.0);
        assert_eq!(d.baro_extra_m(20_000, true), 0.5);
        assert_eq!(d.baro_extra_m(50_000, false), -0.25);
    }
}
