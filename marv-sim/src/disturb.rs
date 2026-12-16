use crate::rng::Rng;
use std::collections::VecDeque;
use toml::{Table, Value};

pub const STREAM_GUST: u64 = 21;
pub const STREAM_VERTICAL: u64 = 22;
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
    pub sd_mps2: f64,
    pub time_constant_s: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct BaroAir {
    pub coefficient_s: f64,
    pub mean_window_s: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct DisturbCard {
    pub name: String,
    pub gust: Option<Gust>,
    pub vertical: Option<Vertical>,
    pub baro_air: Option<BaroAir>,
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

impl DisturbCard {
    pub fn parse(text: &str) -> Result<DisturbCard, String> {
        let root: Table = text.parse().map_err(|e| format!("disturbance file: {e}"))?;
        if let Some(k) = root.keys().find(|k| !["disturb", "gust", "vertical", "baro_air"].contains(&k.as_str())) {
            return Err(format!("disturbance file: [{k}] is unknown (known: disturb, gust, vertical, baro_air)"));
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
            Some(t) => Some(Vertical {
                sd_mps2: not_negative(scalar(t, "vertical", "sd", "m/s^2")?, "vertical.sd")?,
                time_constant_s: positive(scalar(t, "vertical", "time_constant", "s")?, "vertical.time_constant")?,
            }),
        };
        let baro_air = match section(&root, "baro_air", &["coefficient", "mean_window"])? {
            None => None,
            Some(t) => Some(BaroAir {
                coefficient_s: scalar(t, "baro_air", "coefficient", "m/(m/s)")?,
                mean_window_s: positive(scalar(t, "baro_air", "mean_window", "s")?, "baro_air.mean_window")?,
            }),
        };
        Ok(DisturbCard { name, gust, vertical, baro_air })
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

struct AirMean {
    coefficient_s: f64,
    window: usize,
    held: VecDeque<f64>,
    sum: f64,
}

pub struct Disturb {
    pub name: String,
    gust: Option<([Markov; 2], [f64; 3], Rng)>,
    vertical: Option<(Markov, Rng)>,
    air: Option<AirMean>,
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
            (Markov::new(v.sd_mps2, v.time_constant_s, &mut rng), rng)
        });
        let air = card.baro_air.as_ref().map(|b| AirMean {
            coefficient_s: b.coefficient_s,
            window: ((b.mean_window_s / baro_period_s).round() as usize).max(1),
            held: VecDeque::new(),
            sum: 0.0,
        });
        Disturb { name: card.name.clone(), gust, vertical, air, replay: None }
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

    pub fn down_accel_mps2(&mut self, dt_s: f64) -> f64 {
        match &mut self.vertical {
            None => 0.0,
            Some((m, rng)) => m.step(dt_s, rng),
        }
    }

    pub fn baro_active(&self) -> bool {
        self.air.is_some() || self.replay.is_some()
    }

    pub fn baro_error_m(&mut self, t_us: u64, airspeed_mps: f64, airborne: bool) -> f64 {
        let mut e = 0.0;
        if let Some(a) = &mut self.air {
            a.held.push_back(airspeed_mps);
            a.sum += airspeed_mps;
            if a.held.len() > a.window {
                a.sum -= a.held.pop_front().unwrap_or(0.0);
            }
            if airborne {
                e += a.coefficient_s * (airspeed_mps - a.sum / a.held.len() as f64);
            }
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
[baro_air]
coefficient = { v = 0.2, unit = "m/(m/s)", tag = "measured", src = "test" }
mean_window = { v = 20.0, unit = "s", tag = "measured", src = "test" }
"#;

    #[test]
    fn parses_every_section_and_refuses_a_wrong_unit_or_tag_or_key() {
        let c = DisturbCard::parse(FILE).unwrap();
        assert_eq!(c.gust.as_ref().unwrap().sd_ne_mps, [1.0, 0.5]);
        assert_eq!(c.vertical.as_ref().unwrap().time_constant_s, 0.5);
        assert_eq!(c.baro_air.as_ref().unwrap().coefficient_s, 0.2);
        assert!(DisturbCard::parse(&FILE.replace("\"m/s^2\"", "\"m/s\"")).unwrap_err().contains("unit"));
        assert!(DisturbCard::parse(&FILE.replace("tag = \"measured\", src = \"test\" }\ntime_constant = { v = 0.5", "tag = \"guess\", src = \"test\" }\ntime_constant = { v = 0.5")).unwrap_err().contains("tag"));
        assert!(DisturbCard::parse(&(FILE.to_string() + "[extra]\n")).unwrap_err().contains("extra"));
        assert!(DisturbCard::parse("[disturb]\nname = \"x\"\nschema = 1\n").unwrap().gust.is_none());
    }

    #[test]
    fn gauss_markov_gust_has_the_given_mean_and_sd() {
        let mut d = Disturb::new(&DisturbCard::parse(FILE).unwrap(), 7, 0.02);
        let dt = 0.01;
        let n = 400_000;
        let (mut s, mut s2) = ([0.0; 2], [0.0; 2]);
        for _ in 0..n {
            let w = d.wind_ned_mps([0.0; 3], dt);
            for k in 0..2 {
                s[k] += w[k];
                s2[k] += w[k] * w[k];
            }
        }
        let mean = s.map(|x| x / n as f64);
        let sd = [0, 1].map(|k| (s2[k] / n as f64 - mean[k] * mean[k]).sqrt());
        assert!((mean[0] - 2.0).abs() < 0.1 && (mean[1] + 1.0).abs() < 0.05, "{mean:?}");
        assert!((sd[0] - 1.0).abs() < 0.08 && (sd[1] - 0.5).abs() < 0.03, "{sd:?}");
    }

    #[test]
    fn airspeed_term_is_zero_for_a_steady_airspeed_and_follows_a_step() {
        let mut d = Disturb::new(&DisturbCard::parse(FILE).unwrap(), 1, 0.02);
        for k in 0..2000 {
            assert!(d.baro_error_m(k * 20_000, 4.0, true).abs() < 1e-12);
        }
        assert!((d.baro_error_m(40_000_000, 5.0, true) - 0.2 * (1.0 - 1.0 / 1000.0)).abs() < 1e-9);
        assert_eq!(d.baro_error_m(40_020_000, 9.0, false), 0.0);
    }

    #[test]
    fn replay_adds_the_last_row_at_or_before_the_time() {
        let d = Disturb::new(&DisturbCard::parse("[disturb]\nname = \"x\"\nschema = 1\n").unwrap(), 1, 0.02);
        let mut d = d.with_replay("t_us,error_m\n20000,0.5\n40000,-0.25\n").unwrap();
        assert_eq!(d.baro_error_m(10_000, 0.0, true), 0.0);
        assert_eq!(d.baro_error_m(20_000, 0.0, true), 0.5);
        assert_eq!(d.baro_error_m(50_000, 0.0, true), -0.25);
    }
}
