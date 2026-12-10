
use fw_core::sample::{GnssReading, GnssSample};
use marv_card::{Card, Env};
use marv_sim::math::{mat_inv_any, mat_t_vec_any, rot_matrix_norm};
use marv_sim::rng::Rng;
use marv_sim::slow_sensors::*;
use marv_sim::{Reaction, Truth};

fn card() -> Card {
    Card::load(concat!(env!("CARGO_MANIFEST_DIR"), "/../marv-card/marv.toml")).unwrap()
}

fn env() -> Env {
    Env::load(concat!(env!("CARGO_MANIFEST_DIR"), "/../env/default.toml")).unwrap()
}

fn still(down: f64, on_ground: bool) -> Snapshot {
    Snapshot { position_m: [0.0, 0.0, down], velocity_mps: [0.0; 3], attitude_quat: [1.0, 0.0, 0.0, 0.0], on_ground }
}

fn truth(t_us: u64, position_m: [f64; 3], velocity_mps: [f64; 3]) -> Truth {
    Truth {
        t_us,
        position_m,
        velocity_mps,
        attitude_quat: [1.0, 0.0, 0.0, 0.0],
        rates_rads: [0.0; 3],
        accel_mps2: [0.0; 3],
        ang_accel_rad_per_s2: [0.0; 3],
        on_ground: false,
        settling: false,
        reaction: Reaction::default(),
    }
}

fn mean_sd(x: &[f64]) -> (f64, f64) {
    let m = x.iter().sum::<f64>() / x.len() as f64;
    (m, (x.iter().map(|v| (v - m).powi(2)).sum::<f64>() / (x.len() - 1) as f64).sqrt())
}

fn autocorr(x: &[f64], k: usize) -> f64 {
    let (m, sd) = mean_sd(x);
    let n = x.len() - k;
    (0..n).map(|i| (x[i] - m) * (x[i + k] - m)).sum::<f64>() / (n as f64 * sd * sd)
}

#[test]
fn baro_white_noise_bias_and_isa() {
    let (card, env) = (card(), env());
    let mut b = BaroModel::new(&card, &env, Rng::new(7, STREAM_BARO)).unwrap();
    let alt0 = env.origin_altitude.v.unwrap();
    let n = 20_000;
    let mut white = Vec::new();
    for k in 0..n {
        let s = b.sample(k * BARO_PERIOD_US, &still(-2.0, true));
        let isa = b.isa_pa(alt0 + 2.0 + b.drift_m());
        white.push(f64::from(s.reading.pressure_pa) - isa);
    }
    let (m, sd) = mean_sd(&white);
    let want = card.baro.pressure_noise_sd.v.unwrap();
    assert!((sd / want - 1.0).abs() < 0.05, "white sd {sd} want {want}");
    assert!(m.abs() < 4.0 * want / (n as f64).sqrt() + 0.004, "mean {m}");
    assert!((b.isa_pa(0.0) - 101_325.0).abs() < 1e-6);
    assert!((b.isa_pa(1000.0) - 89_874.6).abs() < 0.5, "{}", b.isa_pa(1000.0));
}

#[test]
fn baro_airborne_noise_and_drift_size() {
    let (card, env) = (card(), env());
    let air_sd = card.baro.airborne_height_noise_sd.v.unwrap();
    let mut b = BaroModel::new(&card, &env, Rng::new(8, STREAM_BARO)).unwrap();
    let alt0 = env.origin_altitude.v.unwrap();
    let mut err = Vec::new();
    for k in 0..20_000u64 {
        let s = b.sample(k * BARO_PERIOD_US, &still(-5.0, false));
        let p = f64::from(s.reading.pressure_pa);
        let (p_true, t) = (b.isa_pa(alt0 + 5.0), b.isa_k(alt0 + 5.0));
        let rho_g = p_true / (287.05287 * t) * env.gravity.v.unwrap();
        err.push(-(p - p_true) / rho_g - b.drift_m());
    }
    let (_, sd) = mean_sd(&err);
    let white_m = card.baro.pressure_noise_sd.v.unwrap() / 11.9;
    let want = (air_sd * air_sd + white_m * white_m).sqrt();
    assert!((sd / want - 1.0).abs() < 0.05, "airborne sd {sd} want {want}");
    let (drift_sd, drift_time) = (card.baro.drift_sd.v.unwrap(), card.baro.drift_time.v.unwrap());
    let steps = (drift_time * 1e6 / BARO_PERIOD_US as f64) as u64;
    let ends: Vec<f64> = (0..400)
        .map(|seed| {
            let mut b = BaroModel::new(&card, &env, Rng::new(seed, STREAM_BARO)).unwrap();
            for k in 0..steps {
                b.sample(k * BARO_PERIOD_US, &still(0.0, true));
            }
            b.drift_m()
        })
        .collect();
    let rms = (ends.iter().map(|x| x * x).sum::<f64>() / ends.len() as f64).sqrt();
    assert!((rms / drift_sd - 1.0).abs() < 0.10, "drift rms {rms} want {drift_sd}");
}

#[test]
fn compass_perfect_calibration_gives_the_body_field() {
    let (mut card, env) = (card(), env());
    let soft = [[1.10, 0.05, -0.02], [0.03, 0.92, 0.04], [-0.01, 0.02, 0.81]];
    let hard = [12.0, -7.5, 30.0];
    card.compass.soft_iron.v = Some(soft);
    card.compass.hard_iron_bias.v = Some(hard);
    let perfect = Calibration { hard_iron_ut: hard, correction_any: mat_inv_any(&soft) };
    let mut m = MagModel::new(&card, &env, perfect, Rng::new(1, STREAM_MAG)).unwrap().without_noise();
    let field = env.magnetic_field_ned.v.unwrap();
    let (y, p) = (30f64.to_radians() / 2.0, 10f64.to_radians() / 2.0);
    let q = [y.cos() * p.cos(), -y.sin() * p.sin(), y.cos() * p.sin(), y.sin() * p.cos()];
    let snap = Snapshot { position_m: [0.0; 3], velocity_mps: [0.0; 3], attitude_quat: q, on_ground: false };
    let s = m.sample(0, &snap);
    let body = mat_t_vec_any(&rot_matrix_norm(q), field);
    for i in 0..3 {
        assert!((f64::from(s.reading.field_ut[i]) - body[i]).abs() < 1e-4, "{:?} vs {body:?}", s.reading.field_ut);
    }
    let mut raw = MagModel::new(&card, &env, Calibration::NONE, Rng::new(1, STREAM_MAG)).unwrap().without_noise();
    let r = raw.sample(0, &snap);
    assert!((f64::from(r.reading.field_ut[2]) - (marv_sim::math::mat_vec_any(&soft, body)[2] + hard[2])).abs() < 1e-4);
}

#[test]
fn compass_noise_matches_the_card() {
    let (card, env) = (card(), env());
    let mut m = MagModel::new(&card, &env, Calibration::NONE, Rng::new(2, STREAM_MAG)).unwrap();
    let field = env.magnetic_field_ned.v.unwrap();
    let samples: Vec<[f32; 3]> = (0..20_000).map(|k| m.sample(k * MAG_PERIOD_US, &still(0.0, true)).reading.field_ut).collect();
    let want = card.compass.field_noise_sd.v.unwrap();
    for i in 0..3 {
        let x: Vec<f64> = samples.iter().map(|s| f64::from(s[i]) - field[i]).collect();
        let (mean, sd) = mean_sd(&x);
        assert!((sd / want[i] - 1.0).abs() < 0.05, "axis {i} sd {sd} want {}", want[i]);
        assert!(mean.abs() < 4.0 * want[i] / 141.0, "axis {i} mean {mean}");
    }
}

#[test]
fn gnss_slow_error_sigma_and_time_constant() {
    let (card, env) = (card(), env());
    let g = &card.gnss;
    let (h, v, tau) = (g.slow_horizontal_sd.v.unwrap(), g.slow_vertical_sd.v.unwrap(), g.slow_time_constant.v.unwrap());
    let mut m = GnssModel::new(&card, &env, 1, Rng::new(3, STREAM_GNSS)).unwrap();
    let (mut n, mut d) = (Vec::new(), Vec::new());
    for k in 0..200_000u64 {
        m.sample(k * 1_000_000, &still(0.0, false));
        n.push(m.slow_m()[0]);
        d.push(m.slow_m()[2]);
    }
    let (_, sn) = mean_sd(&n);
    let (_, sd) = mean_sd(&d);
    assert!((sn / h - 1.0).abs() < 0.08, "north slow sd {sn} want {h}");
    assert!((sd / v - 1.0).abs() < 0.08, "down slow sd {sd} want {v}");
    let r = autocorr(&n, tau as usize);
    assert!((r - (-1f64).exp()).abs() < 0.06, "lag-tau autocorrelation {r}");
}

#[test]
fn gnss_white_noise_velocity_course_hold_and_sigmas() {
    let (card, env) = (card(), env());
    let g = &card.gnss;
    let mut m = GnssModel::new(&card, &env, 5, Rng::new(4, STREAM_GNSS)).unwrap();
    let o = m.origin();
    let mut white = Vec::new();
    let mut speed = Vec::new();
    for k in 0..20_000u64 {
        let snap = Snapshot { position_m: [0.0; 3], velocity_mps: [0.0, 2.0, 0.0], attitude_quat: [1.0, 0.0, 0.0, 0.0], on_ground: false };
        let s = m.sample(k * 200_000, &snap);
        let r = s.reading;
        let ned = ned_from_geo_m(&o, r.lat_e7.unwrap(), r.lon_e7.unwrap(), r.alt_mm.unwrap());
        white.push(ned[0] - m.slow_m()[0]);
        speed.push(f64::from(r.speed_mm_s.unwrap()) * 1e-3);
        assert_eq!(r.fix_type, 3);
        assert_eq!((r.lat_std_mm, r.lon_std_mm, r.alt_std_mm), (Some(180), Some(180), Some(410)));
    }
    let (_, sd) = mean_sd(&white);
    let want = g.horizontal_sd.v.unwrap();
    assert!((sd / want - 1.0).abs() < 0.05, "white north sd {sd} want {want}");
    let (ms, ss) = mean_sd(&speed);
    assert!((ms - 2.0).abs() < 0.01 && (ss / g.velocity_sd.v.unwrap() - 1.0).abs() < 0.05, "speed {ms} sd {ss}");

    let mut m = GnssModel::new(&card, &env, 5, Rng::new(5, STREAM_GNSS)).unwrap();
    let rest = still(0.0, false);
    let first = m.sample(0, &rest).reading;
    if f64::from(first.speed_mm_s.unwrap()) < 300.0 {
        assert_eq!(first.course_cdeg, None, "no course before the first motion");
    }
    let moving = Snapshot { velocity_mps: [0.0, 2.0, 0.0], ..rest };
    let c = m.sample(200_000, &moving).reading.course_cdeg.unwrap();
    assert!((8000..=10000).contains(&c), "course {c}");
    let mut held = c;
    let mut checked = 0;
    for k in 2..2000u64 {
        let r = m.sample(k * 200_000, &rest).reading;
        if r.speed_mm_s.unwrap() < 300 {
            assert_eq!(r.course_cdeg, Some(held));
            checked += 1;
        } else {
            held = r.course_cdeg.unwrap();
        }
    }
    assert!(checked > 1000);
}

#[test]
fn gnss_position_round_trip_and_wrap() {
    let env = env();
    let o = Origin::from_env(&env).unwrap();
    for ned in [[0.0, 0.0, 0.0], [123.456, -78.9, -12.345], [-2500.0, 4000.0, 3.0], [0.004, -0.004, 0.0]] {
        let (lat, lon, alt) = geo_from_ned(&o, ned);
        let back = ned_from_geo_m(&o, lat, lon, alt);
        assert!((back[0] - ned[0]).abs() < 0.006 && (back[1] - ned[1]).abs() < 0.006 && (back[2] - ned[2]).abs() < 0.0006,
            "{ned:?} -> {back:?}");
    }
    let (lat, _, _) = geo_from_ned(&o, [1000.0, 0.0, 0.0]);
    assert!((lat - o.lat_e7 - 89_882).abs() <= 2, "{}", lat - o.lat_e7);
    let w = Origin { lat_e7: 100_000_000, lon_e7: 1_799_999_000, alt_mm: 0 };
    let (_, lon, _) = geo_from_ned(&w, [0.0, 50.0, 0.0]);
    assert!(lon < -1_799_990_000, "wrapped longitude {lon}");
    let back = ned_from_geo_m(&w, 100_000_000, lon, 0);
    assert!((back[1] - 50.0).abs() < 0.006, "{back:?}");
}

#[test]
fn rates_latency_and_fresh_once() {
    let (card, env) = (card(), env());
    for rate in GNSS_RATES_HZ {
        let mut s = SlowSensors::new(&card, &env, rate, 1).unwrap();
        let mut seen = (Vec::new(), Vec::new(), Vec::new());
        let mut t = 0;
        while t < 3_000_000 {
            t += TICK_US;
            let x = if t > 1_000_000 { (t - 1_000_000) as f64 * 1e-6 } else { 0.0 };
            s.tick(&truth(t, [x, 0.0, -x], [if t > 1_000_000 { 1.0 } else { 0.0 }, 0.0, 0.0]));
            if t.is_multiple_of(1250) {
                let (b, m, g) = s.take();
                assert_eq!(s.take(), (None, None, None), "a second take gives nothing");
                if let Some(b) = b { seen.0.push((t, b)); }
                if let Some(m) = m { seen.1.push((t, m)); }
                if let Some(g) = g { seen.2.push((t, g)); }
            }
        }
        for (n, period, stamps) in [
            (seen.0.len(), BARO_PERIOD_US, seen.0.iter().map(|(t, b)| (*t, b.t_us, b.seq)).collect::<Vec<_>>()),
            (seen.1.len(), MAG_PERIOD_US, seen.1.iter().map(|(t, m)| (*t, m.t_us, m.seq)).collect()),
            (seen.2.len(), 1_000_000 / u64::from(rate), seen.2.iter().map(|(t, g)| (*t, g.t_us, g.seq)).collect()),
        ] {
            assert_eq!(n as u64, 3_000_000 / period);
            for (i, (step_t, t_us, seq)) in stamps.into_iter().enumerate() {
                assert_eq!((seq, t_us, step_t), (i as u32, (i as u64 + 1) * period, (i as u64 + 1) * period));
            }
        }
        let first_fast = seen.2.iter().find(|(_, g)| g.reading.speed_mm_s.unwrap() > 600).unwrap().1.t_us;
        let lat_us = (card.gnss.latency.v.unwrap() * 1e6) as u64;
        let period = 1_000_000 / u64::from(rate);
        assert!(first_fast > 1_000_000 + lat_us - period && first_fast <= 1_000_000 + lat_us + period, "rate {rate}: {first_fast}");
    }
}

#[test]
fn latency_in_ticks_is_the_cards() {
    let (card, env) = (card(), env());
    let s = SlowSensors::new(&card, &env, 5, 1).unwrap();
    assert_eq!((s.baro.latency_ticks, s.mag.latency_ticks, s.gnss.latency_ticks), (92, 40, 560));
    let mut d = TruthDelay::new(3440);
    for k in 0..5000 {
        d.push(still(k as f64, false));
    }
    assert_eq!(d.ago(3440).position_m[2], (4999 - 3440) as f64);
    assert_eq!(d.ago(92).position_m[2], (4999 - 92) as f64);
}


#[test]
fn compass_expected_is_the_env_field_and_the_default_tolerances() {
    let (card, env) = (card(), env());
    let field = env.magnetic_field_ned.v.unwrap();
    let strength = field.iter().map(|x| x * x).sum::<f64>().sqrt();
    let inclination = field[2].atan2(field[0].hypot(field[1]));
    let mut m = MagModel::new(&card, &env, Calibration::NONE, Rng::new(1, STREAM_MAG)).unwrap();
    for k in 0..3 {
        let e = m.sample(k * MAG_PERIOD_US, &still(0.0, true)).expected.expect("filled by default");
        assert!((f64::from(e.strength_ut) / strength - 1.0).abs() < 1e-6, "{} want {strength}", e.strength_ut);
        assert!((f64::from(e.inclination_rad) - inclination).abs() < 1e-6, "{} want {inclination}", e.inclination_rad);
        assert_eq!(e.tol_strength_frac, 10.0f32 / 100.0);
        assert_eq!(e.tol_inclination_rad, 10.0f32.to_radians());
    }
    let e = m.sample(0, &still(0.0, true)).expected.unwrap();
    assert!((f64::from(e.strength_ut) - 49.131).abs() < 0.005, "{}", e.strength_ut);
    assert!((f64::from(e.inclination_rad).to_degrees() - 66.532).abs() < 0.005, "{}", e.inclination_rad.to_degrees());
    let mut on = MagModel::new(&card, &env, Calibration::NONE, Rng::new(1, STREAM_MAG)).unwrap();
    let mut off = MagModel::new(&card, &env, Calibration::NONE, Rng::new(1, STREAM_MAG)).unwrap().without_expected();
    let (a, b) = (on.sample(0, &still(0.0, true)), off.sample(0, &still(0.0, true)));
    assert!(a.expected.is_some() && b.expected.is_none());
    assert_eq!((a.reading, a.t_us, a.seq), (b.reading, b.t_us, b.seq));
    let mut s = SlowSensors::new(&card, &env, 5, 1).unwrap().with_outputs(false, true, true);
    let mut seen = (0, 0);
    for t in (1..=2000u64).map(|k| k * TICK_US) {
        s.tick(&truth(t, [0.0; 3], [0.0; 3]));
        if let (_, Some(m), g) = s.take() {
            seen.0 += 1;
            assert!(m.expected.is_none());
            if let Some(g) = g {
                seen.1 += 1;
                assert!(g.reading.vel_ned_mm_s.is_some());
            }
        }
    }
    assert!(seen.0 > 20);
}

#[test]
fn gnss_velocity_is_the_delayed_truth_with_the_cards_noise_on_each_component() {
    let (card, env) = (card(), env());
    let want = card.gnss.velocity_sd.v.unwrap();
    let truth_v = [3.0, -1.5, 0.5];
    let mut m = GnssModel::new(&card, &env, 5, Rng::new(6, STREAM_GNSS)).unwrap().with_velocity_rng(Rng::new(6, STREAM_GNSS_VEL));
    let snap = Snapshot { position_m: [0.0; 3], velocity_mps: truth_v, attitude_quat: [1.0, 0.0, 0.0, 0.0], on_ground: false };
    let v: Vec<[i32; 3]> = (0..20_000u64).map(|k| m.sample(k * 200_000, &snap).reading.vel_ned_mm_s.unwrap()).collect();
    for i in 0..3 {
        let e: Vec<f64> = v.iter().map(|s| f64::from(s[i]) * 1e-3 - truth_v[i]).collect();
        let (mean, sd) = mean_sd(&e);
        assert!((sd / want - 1.0).abs() < 0.05, "component {i} sd {sd} want {want}");
        assert!(mean.abs() < 4.0 * want / 141.0, "component {i} mean {mean}");
    }
    let (n, e): (Vec<f64>, Vec<f64>) = v.iter().map(|s| (f64::from(s[0]) * 1e-3 - truth_v[0], f64::from(s[1]) * 1e-3 - truth_v[1])).unzip();
    let cross = n.iter().zip(&e).map(|(a, b)| a * b).sum::<f64>() / (n.len() as f64 * want * want);
    assert!(cross.abs() < 0.05, "north-east correlation {cross}");
    let mut off = GnssModel::new(&card, &env, 5, Rng::new(6, STREAM_GNSS)).unwrap().without_velocity();
    assert_eq!(off.sample(0, &snap).reading.vel_ned_mm_s, None);
}

#[test]
fn gnss_velocity_has_the_gnss_latency() {
    let (card, env) = (card(), env());
    for rate in GNSS_RATES_HZ {
        let mut s = SlowSensors::new(&card, &env, rate, 1).unwrap();
        let mut stamps = Vec::new();
        let mut t = 0;
        while t < 3_000_000 {
            t += TICK_US;
            let v = if t > 1_000_000 { [1.0, 0.0, -1.0] } else { [0.0; 3] };
            s.tick(&truth(t, [0.0; 3], v));
            if let (_, _, Some(g)) = s.take() {
                stamps.push((g.t_us, g.reading.vel_ned_mm_s.unwrap()));
            }
        }
        let lat_us = (card.gnss.latency.v.unwrap() * 1e6) as u64;
        let period = 1_000_000 / u64::from(rate);
        let first_n = stamps.iter().find(|(_, v)| v[0] > 600).unwrap().0;
        let first_d = stamps.iter().find(|(_, v)| v[2] < -600).unwrap().0;
        for first in [first_n, first_d] {
            assert!(first > 1_000_000 + lat_us - period && first <= 1_000_000 + lat_us + period, "rate {rate}: {first}");
        }
    }
}

#[test]
fn gnss_velocity_agrees_with_speed_and_course_above_the_hold_speed() {
    let (card, env) = (card(), env());
    let sd = card.gnss.velocity_sd.v.unwrap();
    let mut m = GnssModel::new(&card, &env, 5, Rng::new(8, STREAM_GNSS)).unwrap().with_velocity_rng(Rng::new(8, STREAM_GNSS_VEL));
    let snap = Snapshot { position_m: [0.0; 3], velocity_mps: [1.5, 1.0, 0.0], attitude_quat: [1.0, 0.0, 0.0, 0.0], on_ground: false };
    let (mut dn, mut de) = (Vec::new(), Vec::new());
    for k in 0..20_000u64 {
        let r = m.sample(k * 200_000, &snap).reading;
        let speed = f64::from(r.speed_mm_s.unwrap()) * 1e-3;
        if speed < COURSE_HOLD_MPS {
            continue;
        }
        let course = (f64::from(r.course_cdeg.unwrap()) * 0.01).to_radians();
        let [vn, ve, _] = r.vel_ned_mm_s.unwrap();
        dn.push(f64::from(vn) * 1e-3 - speed * course.cos());
        de.push(f64::from(ve) * 1e-3 - speed * course.sin());
    }
    assert!(dn.len() > 19_000);
    for (name, x) in [("north", &dn), ("east", &de)] {
        let (mean, s) = mean_sd(x);
        assert!((s / (sd * 2f64.sqrt()) - 1.0).abs() < 0.05, "{name} difference sd {s}");
        assert!(mean.abs() < 4.0 * sd * 2f64.sqrt() / (x.len() as f64).sqrt(), "{name} difference mean {mean}");
        assert!(x.iter().all(|d| d.abs() < 6.0 * sd * 2f64.sqrt()), "{name} difference outlier");
    }
}

#[test]
fn the_velocity_draws_leave_the_old_fields_unchanged() {
    let (card, env) = (card(), env());
    let new = |vel: Option<u64>| {
        let m = GnssModel::new(&card, &env, 5, Rng::new(9, STREAM_GNSS)).unwrap();
        match vel {
            Some(seed) => m.with_velocity_rng(Rng::new(seed, STREAM_GNSS_VEL)),
            None => m.without_velocity(),
        }
    };
    let (mut a, mut b, mut c) = (new(Some(1)), new(Some(2)), new(None));
    for k in 0..2000u64 {
        let snap = Snapshot { position_m: [k as f64 * 0.1, 0.0, 0.0], velocity_mps: [if k % 50 < 25 { 2.0 } else { 0.0 }, 1.0, 0.0], attitude_quat: [1.0, 0.0, 0.0, 0.0], on_ground: false };
        let (x, y, z) = (a.sample(k * 200_000, &snap), b.sample(k * 200_000, &snap), c.sample(k * 200_000, &snap));
        let old = |g: &GnssSample| GnssReading { vel_ned_mm_s: None, ..g.reading };
        assert_eq!((old(&x), old(&y)), (old(&z), old(&z)), "sample {k}");
        assert_ne!(x.reading.vel_ned_mm_s, y.reading.vel_ned_mm_s);
    }
}

#[test]
fn baro_motion_error_scales_with_tilt_and_stays_in_the_band() {
    let (card, env) = (card(), env());
    let per_deg = card.baro.motion_error_per_deg.v.unwrap();
    let tilted = |deg: f64, on_ground: bool| {
        let h = deg.to_radians() / 2.0;
        Snapshot { position_m: [0.0, 0.0, -5.0], velocity_mps: [0.0; 3], attitude_quat: [h.cos(), h.sin(), 0.0, 0.0], on_ground }
    };
    let height_of = |p: f32, b: &BaroModel| {
        let (p_true, t) = (b.isa_pa(env.origin_altitude.v.unwrap() + 5.0), b.isa_k(env.origin_altitude.v.unwrap() + 5.0));
        -(f64::from(p) - p_true) / (p_true / (287.05287 * t) * env.gravity.v.unwrap())
    };
    let series = |seed: u64, deg: f64, on_ground: bool, n: u64| -> Vec<f64> {
        let mut with = BaroModel::new(&card, &env, Rng::new(seed, STREAM_BARO)).unwrap().with_motion(&card, Rng::new(seed, STREAM_BARO_MOTION)).unwrap();
        let mut without = BaroModel::new(&card, &env, Rng::new(seed, STREAM_BARO)).unwrap();
        (0..n)
            .map(|k| {
                let (a, b) = (with.sample(k * BARO_PERIOD_US, &tilted(deg, on_ground)), without.sample(k * BARO_PERIOD_US, &tilted(deg, on_ground)));
                height_of(a.reading.pressure_pa, &with) - height_of(b.reading.pressure_pa, &without)
            })
            .collect()
    };
    let n = 30_000;
    let (mut ms10, mut ms5, mut inband) = (0.0, 0.0, 0.0);
    for seed in 0..400 {
        let x10 = series(seed, 10.0, false, n);
        ms10 += x10.iter().map(|v| v * v).sum::<f64>() / n as f64;
        ms5 += series(seed, 5.0, false, n).iter().map(|v| v * v).sum::<f64>() / n as f64;
        if seed < 20 {
            let w = &x10[..1250];
            let m = w.iter().sum::<f64>() / 1250.0;
            let mut p = 0.0;
            for kk in 2..=12 {
                let f = kk as f64 * 0.04;
                let (c, s) = w.iter().enumerate().fold((0.0, 0.0), |(c, s), (i, v)| {
                    let a = std::f64::consts::TAU * f * i as f64 / 50.0;
                    (c + (v - m) * a.cos(), s + (v - m) * a.sin())
                });
                p += 2.0 * (c * c + s * s) / (1250.0 * 1250.0);
            }
            let tot = w.iter().map(|v| (v - m) * (v - m)).sum::<f64>() / 1250.0;
            inband += p / tot;
        }
    }
    let rms10 = (ms10 / 400.0).sqrt();
    let rms5 = (ms5 / 400.0).sqrt();
    assert!((rms10 / (per_deg * 10.0) - 1.0).abs() < 0.05, "rms {rms10} want {}", per_deg * 10.0);
    assert!((rms5 / rms10 - 0.5).abs() < 0.01, "5 deg / 10 deg {}", rms5 / rms10);
    assert!(series(1, 10.0, true, 2000).iter().all(|v| v.abs() < 0.01));
    assert!(series(1, 0.0, false, 2000).iter().all(|v| v.abs() < 0.01));
    assert!(inband / 20.0 > 0.9, "in-band share {}", inband / 20.0);
}
