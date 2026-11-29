//! The plant knobs of the M4 harness (`Knobs`): each moves the plant the way it says, and the default is today's plant.

use marv_card::{Card, Env};
use marv_sim::{Backend, Knobs, NativeBackend, Plant, Reaction, Start, Truth};

const TICK_US: u64 = 125;
const NO_WIND: [f64; 3] = [0.0; 3];

fn load() -> (Card, Env) {
    let root = env!("CARGO_MANIFEST_DIR");
    let card = Card::load(format!("{root}/../marv-card/marv.toml")).expect("card");
    let env = Env::load(format!("{root}/../env/default.toml")).expect("env");
    (card, env)
}

fn at_rest() -> Truth {
    Truth {
        t_us: 0,
        position_m: [0.0; 3],
        velocity_ms: [0.0; 3],
        attitude: [1.0, 0.0, 0.0, 0.0],
        rates_rads: [0.0; 3],
        accel_ms2: [0.0; 3],
        ang_accel_rads2: [0.0; 3],
        on_ground: false,
        settling: false,
        reaction: Reaction::default(),
    }
}

/// The DShot level whose commanded speed carries the weight of four equal rotors (bisection on the Linear model).
fn hover_level(plant: &Plant, card: &Card, env: &Env) -> f64 {
    let (m, g) = (card.mass.mass.v.unwrap(), env.gravity.v.unwrap());
    let w = (m * g / (4.0 * card.propulsion.thrust_coefficient.v.unwrap())).sqrt();
    let (mut lo, mut hi) = (1.0_f64, 2000.0_f64);
    for _ in 0..60 {
        let mid = 0.5 * (lo + hi);
        if plant.speed_for(mid as u16, None) < w { lo = mid } else { hi = mid }
    }
    // speed_for takes whole levels: interpolate between the two neighbours for a smooth number.
    let (a, b) = (plant.speed_for(lo as u16, None), plant.speed_for(lo as u16 + 1, None));
    lo.floor() + (w - a) / (b - a)
}

/// Rotor speeds after `seconds` at the same level on every line.
fn settle(plant: &mut Plant, level: u16, seconds: f64) -> [f64; 4] {
    for _ in 0..(seconds * 1e6 / TICK_US as f64) as u64 {
        plant.step([level; 4], &at_rest(), NO_WIND, TICK_US);
    }
    plant.rotor_speeds()
}

#[test]
fn default_knobs_are_the_plain_plant() {
    let (card, env) = load();
    let mut a = Plant::new(&card, &env).unwrap();
    let mut b = Plant::new(&Knobs::default().scale_card(&card), &env).unwrap();
    b.set_knobs(Knobs::default());
    for _ in 0..4000 {
        let wa = a.step([900, 800, 700, 600], &at_rest(), NO_WIND, TICK_US);
        let wb = b.step([900, 800, 700, 600], &at_rest(), NO_WIND, TICK_US);
        assert_eq!(wa, wb);
    }
}

#[test]
fn mass_scale_raises_the_hover_command() {
    let (card, env) = load();
    let knobs = Knobs { mass_scale: 1.3, ..Knobs::default() };
    let heavy = knobs.scale_card(&card);
    let (p1, p13) = (Plant::new(&card, &env).unwrap(), Plant::new(&heavy, &env).unwrap());
    let (l1, l13) = (hover_level(&p1, &card, &env), hover_level(&p13, &heavy, &env));
    assert!(l13 > l1 + 50.0, "hover level {l1} at 1.0, {l13} at 1.3");
    // And the physics agree: at the 1.0 hover speed the heavy vehicle sinks, the plain one holds.
    let w = (card.mass.mass.v.unwrap() * env.gravity.v.unwrap() / (4.0 * card.propulsion.thrust_coefficient.v.unwrap())).sqrt();
    for (c, expect_sink) in [(&card, false), (&heavy, true)] {
        let mut plant = Plant::new(c, &env).unwrap();
        let mut backend = NativeBackend::with_start(c, at_rest(), Start::Air).unwrap();
        plant.set_rotor_speeds([w; 4]);
        for _ in 0..8000 {
            // dt = TICK with the speeds re-pinned: the command is not the point, the weight is.
            plant.set_rotor_speeds([w; 4]);
            let wrench = plant.step([0; 4], backend.truth(), NO_WIND, 0);
            backend.step(&wrench, TICK_US);
        }
        let vd = backend.truth().velocity_ms[2];
        assert_eq!(vd > 0.5, expect_sink, "down speed {vd} m/s");
    }
}

#[test]
fn speed_scale_lowers_that_rotor_only() {
    let (card, env) = load();
    let mut plant = Plant::new(&card, &env).unwrap();
    plant.set_knobs(Knobs { speed_scale: [1.0, 1.0, 0.9, 1.0], ..Knobs::default() });
    let w = settle(&mut plant, 800, 2.0);
    assert!((w[2] / w[0] - 0.9).abs() < 1e-6, "{w:?}");
    assert!((w[1] / w[0] - 1.0).abs() < 1e-12 && (w[3] / w[0] - 1.0).abs() < 1e-12, "{w:?}");
}

#[test]
fn top_speed_caps_omega() {
    let (card, env) = load();
    let mut plant = Plant::new(&card, &env).unwrap();
    plant.set_knobs(Knobs { top_speed_rads: [None, Some(1500.0), None, None], ..Knobs::default() });
    let w = settle(&mut plant, 2000, 2.0);
    assert!(w[0] > 2000.0, "uncapped line: {w:?}");
    assert!((w[1] - 1500.0).abs() < 1.0, "capped line: {w:?}");
    // A level below the cap is untouched.
    let mut plant2 = Plant::new(&card, &env).unwrap();
    plant2.set_knobs(Knobs { top_speed_rads: [None, Some(1500.0), None, None], ..Knobs::default() });
    let w2 = settle(&mut plant2, 600, 2.0);
    assert!((w2[1] / w2[0] - 1.0).abs() < 1e-12, "{w2:?}");
}

#[test]
fn cog_offset_gives_a_steady_trim_torque() {
    let (card, env) = load();
    let t_per_rotor = |plant: &mut Plant| {
        let w = 1000.0;
        plant.set_rotor_speeds([w; 4]);
        let wrench = plant.step([0; 4], &at_rest(), NO_WIND, 0);
        (wrench, card.propulsion.thrust_coefficient.v.unwrap() * w * w)
    };
    let mut plain = Plant::new(&card, &env).unwrap();
    let (w0, t) = t_per_rotor(&mut plain);
    assert!(w0.torque_nm[0].abs() < 1e-4 && w0.torque_nm[1].abs() < 1e-4, "the card is not balanced: {:?}", w0.torque_nm);
    let mut off = Plant::new(&card, &env).unwrap();
    off.set_knobs(Knobs { cog_xy_m: [0.015, -0.010], ..Knobs::default() });
    let (w1, _) = t_per_rotor(&mut off);
    // Centre of mass 15 mm forward: the thrust acts behind it, nose down (tau_y < 0); 10 mm left: tau_x = 4 T cy.
    assert!((w1.torque_nm[1] - w0.torque_nm[1] - (-4.0 * t * 0.015)).abs() < 1e-9, "{:?}", w1.torque_nm);
    assert!((w1.torque_nm[0] - w0.torque_nm[0] - (4.0 * t * -0.010)).abs() < 1e-9, "{:?}", w1.torque_nm);
    assert_eq!(w1.force_n, w0.force_n);
}
