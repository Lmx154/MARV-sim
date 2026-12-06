//! `marv-learn`: runs the firmware's offline motor-map learner (`fw_flight::motor_learn`, design perf-learn-20261127 M1)
//! over flown `.BIN` logs. Per log: the learner's knot tables, coverage and plateau events; residuals of omega against
//! V * theta(L) by voltage band; then a pooled least-squares map over all logs, with the alternative model
//! theta0 + theta1 * (V - 15) for comparison. Read-only: nothing is written.

use fw_flight::motor_learn::{HatWeight, Inputs, KNOT_STEP, KNOTS, Learner, PlateauEvent, Prior, hat};
use marv_sim::replay::Log;
use std::path::PathBuf;

const HELP: &str = "marv-learn [--detail] [--max-mib N] <log.BIN>...
Runs the motor-map learner over the logs (MOT.C, ESC E0..E3 with 14 poles, BAT pack volts, an in-air flag from the log).
--detail     print every log's per-motor knot table, residuals and plateau events
--max-mib N  skip files larger than N MiB (default: none)
--skip TEXT  skip files whose path contains TEXT (repeatable; e.g. props-off bench logs)";

const POLES: f32 = 14.0;
const PRED_BANDS: [(f32, f32); 3] = [(14.0, 15.0), (15.0, 16.0), (16.0, 16.6)];
const V_VALID: (f32, f32) = (10.0, 17.5);
/// Knots with less pooled weight than this are not fitted.
const POOL_MIN_W: f64 = 50.0;

fn omega_of(erpm: u32) -> f32 {
    erpm as f32 * 2.0 / POLES * core::f32::consts::TAU / 60.0
}

#[derive(Clone, Copy)]
struct Sample {
    motor: u8,
    level: u16,
    volts: f32,
    omega: f32,
}

#[derive(Default, Clone, Copy)]
struct Band {
    n: u64,
    sum: f64,
    sum2: f64,
}
impl Band {
    fn add(&mut self, r: f64) {
        self.n += 1;
        self.sum += r;
        self.sum2 += r * r;
    }
    fn rms(&self) -> f64 {
        if self.n == 0 { f64::NAN } else { (self.sum2 / self.n as f64).sqrt() }
    }
    fn mean(&self) -> f64 {
        if self.n == 0 { f64::NAN } else { self.sum / self.n as f64 }
    }
}

fn band_of(v: f32) -> Option<usize> {
    PRED_BANDS.iter().position(|&(lo, hi)| v >= lo && v < hi || (hi == 16.6 && v >= lo && v <= hi))
}

struct LogResult {
    name: String,
    mib: f64,
    armed_s: f64,
    lifted_s: f64,
    learner: Learner,
    samples: Vec<Sample>,
    plateaus: Vec<(f64, PlateauEvent, f32)>,
    kf_hat: f32,
}

fn run_log(path: &PathBuf, prior: Prior) -> Result<LogResult, String> {
    let bytes = std::fs::read(path).map_err(|e| e.to_string())?;
    let mib = bytes.len() as f64 / 1048576.0;
    let log = Log::parse(&bytes)?;
    drop(bytes);
    let mot = log.table("MOT")?;
    let esc = log.table("ESC")?;
    let bat = log.table("BAT")?;
    let nav = log.table("NAV")?;
    let (c_arm, c_c) = (mot.col("Arm")?, [mot.col("C0")?, mot.col("C1")?, mot.col("C2")?, mot.col("C3")?]);
    let c_e = [esc.col("E0")?, esc.col("E1")?, esc.col("E2")?, esc.col("E3")?];
    let c_fl = esc.col("Fl")?;
    let (c_volt, c_inst) = (bat.col("Volt")?, bat.col("Inst")?);
    let c_q = [nav.col("Q1")?, nav.col("Q2")?, nav.col("Q3")?, nav.col("Q4")?];

    let kf_card = marv_card::K_F;
    let mg = marv_card::MASS * fw_core::calib::GRAVITY_MPS2;
    let mut l = Learner::new(prior, kf_card, mg);
    let (a0, b0) = {
        let (l0, l1) = (f32::from(marv_card::LEVEL_MIN), f32::from(marv_card::LEVEL_MAX));
        let b = (marv_card::MAX_ROTOR_SPEED - marv_card::SPEED_AT_LEVEL_MIN) / (l1 - l0);
        (marv_card::SPEED_AT_LEVEL_MIN - b * l0, b)
    };
    let airborne_n = fw_flight::step::EVER_AIRBORNE_G * mg;

    let (mut ei, mut bi, mut ni) = (0usize, 0usize, 0usize);
    let mut omega = [0.0f32; 4];
    let mut omega_t = [0u64; 4];
    let mut new_omega = [false; 4];
    let mut volts = f32::NAN;
    let mut tilt_ok = false;
    let mut lifted = false;
    let (mut ref_c, mut ref_t) = ([0u16; 4], 0u64);
    let mut samples = Vec::new();
    let mut plateaus = Vec::new();
    let (mut armed_us, mut lifted_us) = (0u64, 0u64);
    let mut prev_t: Option<u64> = None;
    let t_first = if mot.rows() > 0 { mot.time(0) } else { 0 };

    for r in 0..mot.rows() {
        let t = mot.time(r);
        while ei < esc.rows() && esc.time(ei) <= t {
            let fl = esc.u8(ei, c_fl);
            for m in 0..4 {
                if fl & (1 << m) != 0 {
                    omega[m] = omega_of(esc.u32(ei, c_e[m]));
                    omega_t[m] = esc.time(ei);
                    new_omega[m] = true;
                }
            }
            ei += 1;
        }
        while bi < bat.rows() && bat.time(bi) <= t {
            if bat.u8(bi, c_inst) == 0 {
                volts = bat.f32(bi, c_volt);
            }
            bi += 1;
        }
        while ni < nav.rows() && nav.time(ni) <= t {
            let q = [nav.f32(ni, c_q[0]), nav.f32(ni, c_q[1]), nav.f32(ni, c_q[2]), nav.f32(ni, c_q[3])];
            let roll = (2.0 * (q[0] * q[1] + q[2] * q[3])).atan2(1.0 - 2.0 * (q[1] * q[1] + q[2] * q[2]));
            let pitch = (2.0 * (q[0] * q[2] - q[3] * q[1])).clamp(-1.0, 1.0).asin();
            tilt_ok = roll.abs().max(pitch.abs()) < 5.0f32.to_radians();
            ni += 1;
        }
        let armed = mot.u8(r, c_arm) != 0;
        let cmd = [mot.u16(r, c_c[0]), mot.u16(r, c_c[1]), mot.u16(r, c_c[2]), mot.u16(r, c_c[3])];
        if !armed {
            lifted = false;
        } else if !lifted {
            let thrust: f32 = cmd.iter().map(|&c| if c == 0 { 0.0 } else { let w = a0 + b0 * f32::from(c); marv_card::K_F * w * w }).sum();
            lifted = thrust >= airborne_n;
        }
        if let Some(p) = prev_t {
            let dt = t.saturating_sub(p).min(100_000);
            if armed {
                armed_us += dt;
            }
            if lifted {
                lifted_us += dt;
            }
        }
        prev_t = Some(t);
        if cmd.iter().zip(ref_c).any(|(&c, rc)| c.abs_diff(rc) > 20) {
            ref_c = cmd;
            ref_t = t;
        }
        let hover_ok = tilt_ok && t.saturating_sub(ref_t) >= 500_000;
        let volts_valid = volts.is_finite() && volts > V_VALID.0 && volts < V_VALID.1;
        let inp = Inputs {
            t_us: t - t_first,
            cmd,
            omega_rads: omega,
            omega_t_us: omega_t.map(|x| x.saturating_sub(t_first)),
            new_omega,
            pack_v: volts,
            volts_valid,
            lifted,
            blind: false,
            touchdown: false,
            hover_ok,
        };
        let before = l.learned;
        let ev = l.update(&inp);
        for m in 0..4 {
            if l.learned[m] != before[m] {
                samples.push(Sample { motor: m as u8, level: cmd[m], volts, omega: omega[m] });
            }
            if let Some(e) = ev[m] {
                plateaus.push(((t - t_first) as f64 * 1e-6, e, volts));
            }
        }
        new_omega = [false; 4];
    }
    Ok(LogResult {
        name: path.parent().and_then(|p| p.file_name()).map_or(String::new(), |s| s.to_string_lossy().into_owned())
            + "/"
            + &path.file_name().map_or(String::new(), |s| s.to_string_lossy().into_owned()),
        mib,
        armed_s: armed_us as f64 * 1e-6,
        lifted_s: lifted_us as f64 * 1e-6,
        kf_hat: l.kf_hat_n_per_rads2(),
        learner: l,
        samples,
        plateaus,
    })
}

/// Residual stats by voltage band (rad/s) of `pred(sample)`; `None` predictions are skipped.
fn residuals(samples: &[Sample], motor: Option<usize>, pred: impl Fn(&Sample) -> Option<f32>) -> ([Band; 3], Band) {
    let mut bands = [Band::default(); 3];
    let mut all = Band::default();
    for s in samples.iter().filter(|s| motor.is_none_or(|m| usize::from(s.motor) == m)) {
        let Some(p) = pred(s) else { continue };
        let r = f64::from(s.omega - p);
        all.add(r);
        if let Some(b) = band_of(s.volts) {
            bands[b].add(r);
        }
    }
    (bands, all)
}

fn fmt_bands(b: &([Band; 3], Band)) -> String {
    let f = |x: &Band| format!("{:6.1}({:+5.1},n{})", x.rms(), x.mean(), x.n);
    format!("all {} | 14-15 {} | 15-16 {} | 16-16.6 {}", f(&b.1), f(&b.0[0]), f(&b.0[1]), f(&b.0[2]))
}

/// Pooled normal equations per motor: columns 0..17 are V*phi_k (theta), 17..34 are V*(V-15)*phi_k (theta1).
struct Pool {
    ata: Vec<Vec<f64>>,
    atb: Vec<f64>,
    wk: [f64; KNOTS],
}
impl Pool {
    fn new() -> Pool {
        Pool { ata: vec![vec![0.0; 2 * KNOTS]; 2 * KNOTS], atb: vec![0.0; 2 * KNOTS], wk: [0.0; KNOTS] }
    }
    fn add(&mut self, s: &Sample) {
        let HatWeight { knot: k, weight_frac: a } = hat(s.level);
        let v = f64::from(s.volts);
        let phi = [(k, 1.0 - f64::from(a)), (k + 1, f64::from(a))];
        let mut cols = [(0usize, 0.0f64); 4];
        for (i, &(kk, p)) in phi.iter().enumerate() {
            cols[i] = (kk, v * p);
            cols[2 + i] = (KNOTS + kk, v * (v - 15.0) * p);
            self.wk[kk] += p;
        }
        for &(i, xi) in &cols {
            self.atb[i] += xi * f64::from(s.omega);
            for &(j, xj) in &cols {
                self.ata[i][j] += xi * xj;
            }
        }
    }
    /// Solves for the columns `idx`; returns their values.
    fn solve(&self, idx: &[usize]) -> Vec<f64> {
        let n = idx.len();
        let mut a: Vec<Vec<f64>> = idx.iter().map(|&i| idx.iter().map(|&j| self.ata[i][j]).collect()).collect();
        let mut b: Vec<f64> = idx.iter().map(|&i| self.atb[i]).collect();
        for i in 0..n {
            a[i][i] *= 1.0 + 1e-12;
        }
        for c in 0..n {
            let p = (c..n).max_by(|&x, &y| a[x][c].abs().total_cmp(&a[y][c].abs())).unwrap_or(c);
            a.swap(c, p);
            b.swap(c, p);
            let d = a[c][c];
            for r in c + 1..n {
                let f = a[r][c] / d;
                for k in c..n {
                    a[r][k] -= f * a[c][k];
                }
                b[r] -= f * b[c];
            }
        }
        let mut x = vec![0.0; n];
        for r in (0..n).rev() {
            let s: f64 = (r + 1..n).map(|k| a[r][k] * x[k]).sum();
            x[r] = (b[r] - s) / a[r][r];
        }
        x
    }
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mut detail = false;
    let mut max_mib = f64::INFINITY;
    let mut files = Vec::new();
    let mut skip: Vec<String> = Vec::new();
    let mut it = args.iter();
    while let Some(a) = it.next() {
        match a.as_str() {
            "--detail" => detail = true,
            "--max-mib" => max_mib = it.next().and_then(|v| v.parse().ok()).unwrap_or(f64::INFINITY),
            "--skip" => skip.extend(it.next().cloned()),
            "-h" | "--help" => {
                println!("{HELP}");
                return;
            }
            f if skip.iter().any(|k| f.contains(k.as_str())) => println!("SKIPPED by --skip: {f}"),
            f => files.push(PathBuf::from(f)),
        }
    }
    if files.is_empty() {
        println!("{HELP}");
        std::process::exit(2);
    }
    let prior = {
        let (l0, l1) = (f32::from(marv_card::LEVEL_MIN), f32::from(marv_card::LEVEL_MAX));
        let b = (marv_card::MAX_ROTOR_SPEED - marv_card::SPEED_AT_LEVEL_MIN) / (l1 - l0);
        Prior::from_line(marv_card::SPEED_AT_LEVEL_MIN - b * l0, b)
    };

    let mut pooled: Vec<Sample> = Vec::new();
    let mut skipped = Vec::new();
    println!("PER LOG (residual rms rad/s (mean bias, n) of omega - V*theta_final(L), the log's own learner map, gated samples)");
    println!("{:<34} {:>6} {:>6} {:>6} {:>9} {:>20} {:>9} {:>9} {:>7}", "log", "MiB", "arm_s", "lift_s", "samples", "top covered level m0..m3", "plat all/L>=300", "V min-max", "KF_hat");
    let mut results = Vec::new();
    for f in &files {
        let size = std::fs::metadata(f).map_or(0.0, |m| m.len() as f64 / 1048576.0);
        if size > max_mib {
            skipped.push((f.clone(), size));
            continue;
        }
        let r = match run_log(f, prior) {
            Ok(r) => r,
            Err(e) => {
                println!("{:<34} ERROR {e}", f.display());
                continue;
            }
        };
        let top: Vec<String> = (0..4).map(|m| r.learner.highest_covered_level(m).map_or("-".into(), |v| v.to_string())).collect();
        let (vmin, vmax) = r.samples.iter().fold((f32::MAX, f32::MIN), |(a, b), s| (a.min(s.volts), b.max(s.volts)));
        println!(
            "{:<34} {:>6.1} {:>6.0} {:>6.0} {:>9} {:>20} {:>6} {:>5} {:>7.3e}",
            r.name,
            r.mib,
            r.armed_s,
            r.lifted_s,
            r.samples.len(),
            top.join("/"),
            format!("{}/{}", r.plateaus.len(), r.plateaus.iter().filter(|p| p.1.level >= 300).count()),
            if r.samples.is_empty() { "-".to_string() } else { format!("{vmin:.1}-{vmax:.1}") },
            r.kf_hat
        );
        if detail {
            for m in 0..4 {
                let th = r.learner.theta_rads_per_v(m);
                let w = r.learner.weights_count(m);
                let kn: Vec<String> = (0..KNOTS)
                    .map(|k| format!("{}:{:.1}{}", k as u16 * KNOT_STEP, th[k], if r.learner.covered(m, k) { "*" } else { "" }))
                    .collect();
                println!("   m{m} theta (*=covered W>=200, W max {:.0}): {}", w.iter().fold(0.0f32, |a, &b| a.max(b)), kn.join(" "));
                let res = residuals(&r.samples, Some(m), |s| Some(s.volts * r.learner.theta_at_rads_per_v(m, s.level)));
                println!("   m{m} resid {}", fmt_bands(&res));
            }
            for (t, e, v) in r.plateaus.iter().take(8) {
                println!("   plateau t={t:.1}s m{} level {} omega {:.0} pred {:.0} V {v:.2}", e.motor, e.level, e.omega_rads, e.predicted_rads);
            }
        }
        let own = residuals(&r.samples, None, |s| Some(s.volts * r.learner.theta_at_rads_per_v(usize::from(s.motor), s.level)));
        println!("   resid {}", fmt_bands(&own));
        pooled.extend_from_slice(&r.samples);
        results.push((r.name.clone(), own, r.plateaus.len()));
        // Drop the heavy parts before the next log.
        drop(r);
    }
    for (f, s) in &skipped {
        println!("SKIPPED (> {max_mib} MiB): {} ({s:.0} MiB)", f.display());
    }

    println!("\nPOOLED: {} gated samples over {} logs", pooled.len(), results.len());
    let mut pools: Vec<Pool> = (0..4).map(|_| Pool::new()).collect();
    for s in &pooled {
        pools[usize::from(s.motor)].add(s);
    }
    let mut fitted: Vec<([Option<f64>; KNOTS], BMap)> = Vec::new();
    for (m, p) in pools.iter().enumerate() {
        let ks: Vec<usize> = (0..KNOTS).filter(|&k| p.wk[k] >= POOL_MIN_W).collect();
        let xa = p.solve(&ks);
        let idx_b: Vec<usize> = ks.iter().copied().chain(ks.iter().map(|k| k + KNOTS)).collect();
        let xb = p.solve(&idx_b);
        let (mut ta, mut t0, mut t1) = ([None; KNOTS], [None; KNOTS], [None; KNOTS]);
        let mut bm: BMap = [None; KNOTS];
        for (i, &k) in ks.iter().enumerate() {
            ta[k] = Some(xa[i]);
            t0[k] = Some(xb[i]);
            t1[k] = Some(xb[ks.len() + i]);
            bm[k] = Some((xb[i], xb[ks.len() + i]));
        }
        println!("motor {m} pooled map, theta (rad/s/V) [weight Σφ]  (model A: theta const; model B: theta0, theta1 per V):");
        for k in 0..KNOTS {
            if let Some(a) = ta[k] {
                println!(
                    "   L{:>4}  A {:7.3}   B {:7.3} {:+7.3}/V   prior {:7.3}   W {:9.0}",
                    k as u16 * KNOT_STEP,
                    a,
                    t0[k].unwrap_or(f64::NAN),
                    t1[k].unwrap_or(f64::NAN),
                    prior.theta_rads_per_v[k],
                    p.wk[k]
                );
            }
        }
        fitted.push((ta, bm));
    }
    // Residuals of the models over the pooled samples.
    let mk = |model: u8, m: Option<usize>| {
        residuals(&pooled, m, |s| {
            let HatWeight { knot: k, weight_frac: a } = hat(s.level);
            let a = f64::from(a);
            let (ta, b) = &fitted[usize::from(s.motor)];
            let v = f64::from(s.volts);
            match model {
                0 => Some((v * ((1.0 - a) * ta[k]? + a * ta[k + 1]?)) as f32),
                _ => {
                    let (t0, t1) = (
                        (1.0 - a) * b[k]?.0 + a * b[k + 1]?.0,
                        (1.0 - a) * b[k]?.1 + a * b[k + 1]?.1,
                    );
                    Some((v * (t0 + t1 * (v - 15.0))) as f32)
                }
            }
        })
    };
    println!("\nRESIDUAL rms rad/s (mean bias, n) over the pooled samples; samples at unfitted knots skipped");
    for m in (0..4).map(Some).chain([None]) {
        let tag = m.map_or("all motors".to_string(), |m| format!("motor {m}"));
        println!("{tag}:");
        println!("  card prior    {}", fmt_bands(&residuals(&pooled, m, |s| Some(s.volts * interp(&prior.theta_rads_per_v, s.level)))));
        println!("  A  omega/V    {}", fmt_bands(&mk(0, m)));
        println!("  B  th0+th1(V) {}", fmt_bands(&mk(1, m)));
    }
}

fn interp(t: &[f32; KNOTS], level: u16) -> f32 {
    let HatWeight { knot: k, weight_frac: a } = hat(level);
    (1.0 - a) * t[k] + a * t[k + 1]
}

type BMap = [Option<(f64, f64)>; KNOTS];
