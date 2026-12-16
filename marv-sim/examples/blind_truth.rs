use marv_card::{Card, Env, Spin};
use marv_sim::backend::Backend;
use marv_sim::rng::Rng;
use marv_sim::scenario::{Point, Scenario};
use marv_sim::sensors::{IMU_PERIOD_US, ImuModel};
use marv_sim::{MotorModel, NativeBackend, Plant, Reaction, TopEnd, Truth};

static TOPEND: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

const TICK_US: u64 = 125;
const ESC_TICKS: u64 = 8;
const BASE_LEVEL: u16 = 540;
const SETTLE_US: u64 = 200_000;
const RUN_US: u64 = 1_300_000;
const WINDOW_FROM_US: u64 = 650_000;
const WINDOW_TO_US: u64 = 900_000;
const PHASES: u64 = 4;

struct Setup {
    nominal: Card,
    plant_card: Card,
    env: Env,
    scenario: Scenario,
}

struct Sample {
    t_us: u64,
    gyro: [f64; 3],
    accel: [f64; 3],
}

fn die(text: &str) -> ! {
    eprintln!("blind_truth: {text}");
    std::process::exit(2)
}

fn setup(args: &[String]) -> Setup {
    let value = |key: &str| args.iter().position(|a| a == key).and_then(|i| args.get(i + 1)).cloned();
    let root = value("--root").unwrap_or_else(|| ".".to_string());
    let card_path = value("--card").unwrap_or_else(|| format!("{root}/marv-card/marv.toml"));
    let env_path = value("--env").unwrap_or_else(|| format!("{root}/env/default.toml"));
    let scenario_path = value("--scenario").unwrap_or_else(|| die("--scenario <file> is required"));
    let nominal = Card::load(&card_path).unwrap_or_else(|e| die(&format!("{card_path}: {e:?}")));
    let env = Env::load(&env_path).unwrap_or_else(|e| die(&format!("{env_path}: {e:?}")));
    let scenario = Scenario::load(&scenario_path).unwrap_or_else(|e| die(&e));
    let mut plant_card = match value("--plant-card") {
        Some(p) => Card::load_with_plant(&card_path, &p).unwrap_or_else(|e| die(&format!("{p}: {e:?}"))),
        None => nominal.clone(),
    };
    if let Some(p) = &plant_card.plant {
        println!("plant card {} sha256 {}", p.name, p.sha256);
    }
    scenario.payload.apply(&mut plant_card).unwrap_or_else(|e| die(&e));
    if let Some(text) = value("--point") {
        Point::parse(&text).unwrap_or_else(|e| die(&e)).apply(&mut plant_card);
    }
    Setup { nominal, plant_card, env, scenario }
}

fn need<T: Copy>(r: &marv_card::Record<T>, key: &str) -> T {
    r.v.unwrap_or_else(|| die(&format!("{key} is ask")))
}

fn level_speed(card: &Card, level: u16) -> f64 {
    let p = &card.propulsion;
    let (lo, hi) = (need(&p.level_min, "level_min"), need(&p.level_max, "level_max"));
    let w0 = need(&p.speed_at_level_min, "speed_at_level_min");
    w0 + (f64::from(level) - lo) / (hi - lo) * (need(&p.max_rotor_speed, "max_rotor_speed") - w0)
}

fn lines(card: &Card) -> ([[f64; 3]; 4], [f64; 4]) {
    let (m, r) = (&card.motors, &card.rotor_position);
    let mut position = [[0.0; 3]; 4];
    let mut spin = [0.0; 4];
    for (motor, at) in [(m.front_right, &r.front_right), (m.rear_right, &r.rear_right), (m.front_left, &r.front_left), (m.rear_left, &r.rear_left)] {
        let line = usize::from(motor.dshot_line);
        position[line] = need(at, "rotor_position");
        spin[line] = if motor.spin == Spin::Ccw { 1.0 } else { -1.0 };
    }
    (position, spin)
}

fn demand_card(card: &Card, levels: [u16; 4]) -> ([f64; 3], f64) {
    let k = need(&card.propulsion.thrust_coefficient, "thrust_coefficient");
    let km = need(&card.propulsion.moment_coefficient, "moment_coefficient");
    let (position, spin) = lines(card);
    let (mut torque, mut thrust) = ([0.0; 3], 0.0);
    for i in 0..4 {
        let w = level_speed(card, levels[i]);
        let t = k * w * w;
        thrust += t;
        torque[0] += -position[i][1] * t;
        torque[1] += position[i][0] * t;
        torque[2] += spin[i] * km * t;
    }
    (torque, thrust)
}

fn truth_at_rest() -> Truth {
    Truth {
        t_us: 0,
        position_m: [0.0, 0.0, -1000.0],
        velocity_mps: [0.0; 3],
        attitude_quat: [1.0, 0.0, 0.0, 0.0],
        rates_rads: [0.0; 3],
        accel_mps2: [0.0; 3],
        ang_accel_rad_per_s2: [0.0; 3],
        on_ground: false,
        settling: false,
        reaction: Reaction::default(),
    }
}

fn quiet_imu(s: &Setup) -> ImuModel {
    let mut profile = s.plant_card.imu1.clone();
    profile.gyro_noise_sd.v = Some([0.0; 3]);
    profile.accel_noise_sd.v = Some([0.0; 3]);
    profile.gyro_bias.v = Some([0.0; 3]);
    profile.accel_bias.v = Some([0.0; 3]);
    ImuModel::new("imu1", &profile, &s.env, Rng::new(1, 1)).unwrap_or_else(|e| die(&e))
}

struct Packs {
    at_t0_v: f64,
    window_mean_v: f64,
}

fn open_loop(s: &Setup, base: [u16; 4], step: [u16; 4], t0_us: u64) -> (Vec<Sample>, f64, Packs) {
    let mut plant = Plant::new(&s.plant_card, &s.env).unwrap_or_else(|e| die(&e));
    let topend = TOPEND.load(std::sync::atomic::Ordering::Relaxed);
    if topend {
        plant.set_motor_model(MotorModel::of_card(&s.plant_card).unwrap_or_else(|e| die(&e)));
        plant.set_rest_voltage(Some(16.0));
    }
    let volts = if topend { plant.pack_v() } else { None };
    let mut speeds = [0.0; 4];
    for (w, level) in speeds.iter_mut().zip(base) {
        *w = plant.speed_for_rads(level, volts);
    }
    let mut ratio = 1.0;
    let mut packs = Packs { at_t0_v: f64::NAN, window_mean_v: 0.0 };
    let mut window_n = 0u32;
    plant.set_rotor_speeds(speeds);
    let mut backend = NativeBackend::new(&s.plant_card, truth_at_rest()).unwrap_or_else(|e| die(&e));
    let mut imu = quiet_imu(s);
    let hold = plant.step(base, backend.truth(), [0.0; 3], TICK_US);
    plant.set_rotor_speeds(speeds);
    let counter = hold.torque_nm.map(|x| -x);
    let (mut newest, mut levels) = (base, base);
    let mut out = Vec::new();
    for k in 0..RUN_US / TICK_US {
        if k % ESC_TICKS == 0 {
            levels = newest;
        }
        let mut wrench = plant.step(levels, backend.truth(), [0.0; 3], TICK_US);
        for (t, c) in wrench.torque_nm.iter_mut().zip(counter) {
            *t += c;
        }
        let truth = backend.step(&wrench, TICK_US).clone();
        if truth.t_us == t0_us - t0_us % TICK_US {
            ratio = plant.rotor_speeds_rads()[0] / level_speed(&s.nominal, base[0]);
            packs.at_t0_v = plant.pack_v().unwrap_or(f64::NAN);
        }
        if truth.t_us >= t0_us + WINDOW_FROM_US && truth.t_us <= t0_us + WINDOW_TO_US {
            packs.window_mean_v += plant.pack_v().unwrap_or(f64::NAN);
            window_n += 1;
        }
        if truth.t_us.is_multiple_of(IMU_PERIOD_US) {
            let sample = imu.sample(&truth);
            out.push(Sample {
                t_us: truth.t_us,
                gyro: sample.reading.gyro_rads.map(f64::from),
                accel: sample.reading.accel_mps2.map(f64::from),
            });
            newest = if truth.t_us >= t0_us { step } else { base };
        }
    }
    packs.window_mean_v /= f64::from(window_n.max(1));
    (out, ratio, packs)
}

fn line_speed(card: &Card, level: f64) -> f64 {
    let p = &card.propulsion;
    let (lo, hi) = (need(&p.level_min, "level_min"), need(&p.level_max, "level_max"));
    let w0 = need(&p.speed_at_level_min, "speed_at_level_min");
    w0 + (level - lo) / (hi - lo) * (need(&p.max_rotor_speed, "max_rotor_speed") - w0)
}

fn motor_speed(card: &Card, level: f64, volts_v: f64) -> f64 {
    if let MotorModel::Balance(b) = MotorModel::of_card(card).unwrap_or_else(|e| die(&e)) {
        let drive = 1.0 + 4.0 * b.speed_square_meas * (b.level_volt_gain_meas * level * volts_v.max(0.0) - b.offset_rads);
        return ((drive.max(0.0).sqrt() - 1.0) / (2.0 * b.speed_square_meas)).max(0.0);
    }
    let t = TopEnd::default();
    let w = if level <= t.knee_level_count {
        line_speed(card, level)
    } else {
        let d = level - t.knee_level_count;
        line_speed(card, t.knee_level_count) + t.slope_meas * d - t.curvature_meas * d * d
    };
    w * (volts_v.max(0.0) / t.ref_v).powf(t.volt_exponent_ratio)
}

fn gain_ratio(card: &Card, nominal: &Card, level: f64, delta: f64, volts_v: f64, volts_after_v: f64) -> f64 {
    let sq = |x: f64| x * x;
    (sq(motor_speed(card, level + delta, volts_after_v)) - sq(motor_speed(card, level, volts_v)))
        / (sq(line_speed(nominal, level + delta)) - sq(line_speed(nominal, level)))
}

fn list(args: &[String], key: &str) -> Vec<f64> {
    let text = args.iter().position(|a| a == key).and_then(|i| args.get(i + 1)).unwrap_or_else(|| die(&format!("{key} a,b,c,d is required")));
    text.split(',').map(|x| x.parse::<f64>().unwrap_or_else(|_| die(&format!("{key}: {x} is not a number")))).collect()
}

fn response(s: &Setup, args: &[String]) {
    let (base, step, volts) = (list(args, "--base"), list(args, "--step"), list(args, "--volts"));
    if base.len() != 4 || step.len() != 4 || !(1..=2).contains(&volts.len()) {
        die("--base and --step need four numbers, --volts one or two (base, after the step)");
    }
    let after_v = volts.get(1).copied().unwrap_or(volts[0]);
    let mut plant = Plant::new(&s.plant_card, &s.env).unwrap_or_else(|e| die(&e));
    plant.set_motor_model(MotorModel::of_card(&s.plant_card).unwrap_or_else(|e| die(&e)));
    let mut worst = 0.0f64;
    for level in (50u16..1400).step_by(7) {
        let (a, b) = (plant.speed_for_rads(level, Some(volts[0])), motor_speed(&s.plant_card, f64::from(level), volts[0]));
        worst = worst.max((a - b).abs() / a);
    }
    println!("formula_vs_plant_max_rel_diff {worst:.3e}");
    for i in 0..4 {
        let up = gain_ratio(&s.plant_card, &s.nominal, base[i], step[i], volts[0], after_v);
        let dn = gain_ratio(&s.plant_card, &s.nominal, base[i], -step[i], volts[0], after_v);
        println!("r {i} {up:.9} {dn:.9}");
    }
}

fn steps(s: &Setup, args: &[String]) {
    let base_level = list(args, "--base")[0] as u16;
    let amount = list(args, "--amount")[0] as i32;
    TOPEND.store(true, std::sync::atomic::Ordering::Relaxed);
    let names = ["roll", "pitch", "yaw", "thrust"];
    let t0_us = SETTLE_US;
    let window = |x: &Sample| x.t_us >= t0_us + WINDOW_FROM_US && x.t_us <= t0_us + WINDOW_TO_US;
    let (hold, _, hold_packs) = open_loop(s, [base_level; 4], [base_level; 4], t0_us);
    println!("base {base_level} amount {amount} hold_v_t0 {:.4} hold_v_window {:.4}", hold_packs.at_t0_v, hold_packs.window_mean_v);
    let (tq_base, th_base) = demand_card(&s.nominal, [base_level; 4]);
    for (axis, name) in names.iter().enumerate() {
        let sign = pattern(&s.nominal, axis);
        for dir in [1, -1] {
            let step = if axis < 3 {
                sign.map(|x| if x > 0 { (i32::from(base_level) + dir * amount) as u16 } else { base_level })
            } else {
                [(i32::from(base_level) + dir * amount) as u16; 4]
            };
            let (run, _, packs) = open_loop(s, [base_level; 4], step, t0_us);
            let (tq, th) = demand_card(&s.nominal, step);
            let measured = if axis < 3 {
                let pts: Vec<(f64, f64)> = run.iter().zip(&hold).filter(|(x, _)| window(x)).map(|(x, y)| (x.t_us as f64 * 1e-6, x.gyro[axis] - y.gyro[axis])).collect();
                fit(&pts).0 / (tq[axis] - tq_base[axis])
            } else {
                let mean = |v: &[Sample]| {
                    let w: Vec<f64> = v.iter().filter(|x| window(x)).map(|x| x.accel[2]).collect();
                    w.iter().sum::<f64>() / w.len() as f64
                };
                -(mean(&run) - mean(&hold)) / (th - th_base)
            };
            let torque = [tq[0] - tq_base[0], tq[1] - tq_base[1], tq[2] - tq_base[2]];
            println!(
                "step {name} {} {measured:.9e} {:.4} {:.4} {:.9e} {:.9e} {:.9e}",
                if dir > 0 { "up" } else { "down" },
                packs.at_t0_v,
                packs.window_mean_v,
                torque[0],
                torque[1],
                torque[2]
            );
        }
        if axis < 3 {
            let (up, down) = (sign.map(|x| (i32::from(base_level) + x * amount) as u16), sign.map(|x| (i32::from(base_level) - x * amount) as u16));
            let ((a, _, pa), (b, _, pb)) = (open_loop(s, [base_level; 4], up, t0_us), open_loop(s, [base_level; 4], down, t0_us));
            let pts: Vec<(f64, f64)> = a.iter().zip(&b).filter(|(x, _)| window(x)).map(|(x, y)| (x.t_us as f64 * 1e-6, x.gyro[axis] - y.gyro[axis])).collect();
            let delta = demand_card(&s.nominal, up).0[axis] - demand_card(&s.nominal, down).0[axis];
            println!("bal {name} {:.9e} {:.4} {:.4}", fit(&pts).0 / delta, pa.window_mean_v, pb.window_mean_v);
        }
    }
}

fn fit(points: &[(f64, f64)]) -> (f64, f64) {
    let n = points.len() as f64;
    let (sx, sy) = points.iter().fold((0.0, 0.0), |a, p| (a.0 + p.0, a.1 + p.1));
    let (mx, my) = (sx / n, sy / n);
    let sxx: f64 = points.iter().map(|p| (p.0 - mx) * (p.0 - mx)).sum();
    let sxy: f64 = points.iter().map(|p| (p.0 - mx) * (p.1 - my)).sum();
    let slope = sxy / sxx;
    (slope, my - slope * mx)
}

fn pattern(card: &Card, axis: usize) -> [i32; 4] {
    let (position, spin) = lines(card);
    let mut sign = [0; 4];
    for i in 0..4 {
        let lever = match axis {
            0 => -position[i][1],
            1 => position[i][0],
            2 => spin[i],
            _ => 1.0,
        };
        sign[i] = if lever > 0.0 { 1 } else { -1 };
    }
    sign
}

fn shifted(base: u16, sign: [i32; 4], amount: i32) -> [u16; 4] {
    sign.map(|x| (i32::from(base) + x * amount) as u16)
}

fn pulse(s: &Setup, amount: i32) {
    let names = ["roll", "pitch", "yaw", "thrust"];
    for (axis, name) in names.iter().enumerate() {
        let sign = pattern(&s.nominal, axis);
        let (up, down) = (shifted(BASE_LEVEL, sign, amount), shifted(BASE_LEVEL, sign, -amount));
        let (tq_up, th_up) = demand_card(&s.nominal, up);
        let (tq_down, th_down) = demand_card(&s.nominal, down);
        for phase in 0..PHASES {
            let t0_us = SETTLE_US + phase * IMU_PERIOD_US;
            let ((a, ratio, _), (b, _, _)) = (open_loop(s, [BASE_LEVEL; 4], up, t0_us), open_loop(s, [BASE_LEVEL; 4], down, t0_us));
            let window = |x: &Sample| x.t_us >= t0_us + WINDOW_FROM_US && x.t_us <= t0_us + WINDOW_TO_US;
            if axis < 3 {
                let pts: Vec<(f64, f64)> =
                    a.iter().zip(&b).filter(|(x, _)| window(x)).map(|(x, y)| (x.t_us as f64 * 1e-6, x.gyro[axis] - y.gyro[axis])).collect();
                let (slope, intercept) = fit(&pts);
                let crossing_s = -intercept / slope;
                let delta = tq_up[axis] - tq_down[axis];
                if phase == 0 {
                    println!("c {ratio:.6}");
                    println!("b {name} {:.9e} {}", slope / delta, pts.len());
                }
                println!("moment {name} {phase} {:.9e}", crossing_s - t0_us as f64 * 1e-6);
            } else if phase == 0 {
                let mean = |v: &[Sample]| {
                    let w: Vec<f64> = v.iter().filter(|x| window(x)).map(|x| x.accel[2]).collect();
                    w.iter().sum::<f64>() / w.len() as f64
                };
                let measured = -(mean(&a) - mean(&b));
                println!("g {:.9e} {}", measured / (th_up - th_down), a.iter().filter(|x| window(x)).count());
            }
        }
    }
}

fn volts_at(s: &Setup, t_us: u64) -> f64 {
    let rows = &s.scenario.battery.volts;
    let i = rows.partition_point(|r| r.t_us <= t_us);
    if i == 0 {
        return rows[0].volts_v;
    }
    if i == rows.len() {
        return rows[i - 1].volts_v;
    }
    let (a, b) = (&rows[i - 1], &rows[i]);
    a.volts_v + (b.volts_v - a.volts_v) * (t_us - a.t_us) as f64 / (b.t_us - a.t_us) as f64
}

fn hover_at(s: &Setup, level: u16, from_us: u64, to_us: u64) -> [f64; 5] {
    let mass = need(&s.plant_card.mass.mass, "mass");
    let gravity = need(&s.env.gravity, "gravity");
    let k_true = need(&s.plant_card.propulsion.thrust_coefficient, "thrust_coefficient");
    let mid_us = (from_us + to_us) / 2;
    let truth = truth_at_rest();
    let mut plant = Plant::new(&s.plant_card, &s.env).unwrap_or_else(|e| die(&e));
    plant.set_motor_model(MotorModel::of_card(&s.plant_card).unwrap_or_else(|e| die(&e)));
    plant.set_rotor_speeds([(mass * gravity / (4.0 * k_true)).sqrt(); 4]);
    let mut at = [0.0; 5];
    for k in 0..to_us / TICK_US {
        let now = k * TICK_US;
        plant.set_rest_voltage(Some(volts_at(s, now)));
        let _ = plant.step([level; 4], &truth, [0.0; 3], TICK_US);
        let t = now + TICK_US;
        let ratio = plant.rotor_speeds_rads().iter().map(|w| k_true * w * w).sum::<f64>() / (mass * gravity);
        if t == from_us {
            at[0] = ratio;
        }
        if t == mid_us {
            at[1] = ratio;
            at[2] = plant.pack_v().unwrap_or(f64::NAN);
            at[3] = plant.rotor_speeds_rads()[0] / level_speed(&s.nominal, level);
        }
        if t == to_us {
            at[4] = ratio;
        }
    }
    at
}

fn hover(s: &Setup, from_s: f64, to_s: f64, level: Option<u16>) {
    let (from_us, to_us) = ((from_s * 1e6) as u64, (to_s * 1e6) as u64);
    let mut best: Option<(f64, u16, [f64; 5])> = None;
    let candidates: Vec<u16> = level.map_or_else(|| (300u16..1400).collect(), |l| vec![l]);
    for l in candidates {
        let at = hover_at(s, l, from_us, to_us);
        if best.as_ref().is_none_or(|b| (at[1] - 1.0).abs() < b.0) {
            best = Some(((at[1] - 1.0).abs(), l, at));
        }
        if at[1] > 1.02 {
            break;
        }
    }
    let (_, l, at) = best.unwrap_or_else(|| die("no level found"));
    println!("hover level {l} ratio_from {:.6} ratio_mid {:.6} ratio_to {:.6} pack_v_mid {:.4} speed_ratio_mid {:.6}", at[0], at[1], at[4], at[2], at[3]);
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let s = setup(&args);
    match args.first().map(String::as_str) {
        Some("pulse") => {
            TOPEND.store(args.iter().any(|a| a == "--topend"), std::sync::atomic::Ordering::Relaxed);
            let amount = args.iter().position(|a| a == "--levels").and_then(|i| args.get(i + 1)).and_then(|v| v.parse::<i32>().ok()).unwrap_or(1);
            pulse(&s, amount);
        }
        Some("response") => response(&s, &args),
        Some("steps") => steps(&s, &args),
        Some("hover") => {
            let num = |key: &str| {
                args.iter().position(|a| a == key).and_then(|i| args.get(i + 1)).and_then(|v| v.parse::<f64>().ok()).unwrap_or_else(|| die(&format!("{key} <seconds> is required")))
            };
            let level = args.iter().position(|a| a == "--level").and_then(|i| args.get(i + 1)).and_then(|v| v.parse::<u16>().ok());
            hover(&s, num("--from-s"), num("--to-s"), level);
        }
        _ => die("usage: blind_truth pulse|hover|response|steps --scenario <file> [--point kf,inertia,lag] [--plant-card <file>] [--from-s a --to-s b]"),
    }
}
