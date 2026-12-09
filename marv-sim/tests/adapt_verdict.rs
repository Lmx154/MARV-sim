//! The adapt verdict and its scenario keys on synthetic traces: two arms, Altitude entered in each, one adoption at the
//! first disarm; each check is shown to fail on a trace that breaks it.

use marv_sim::Reaction;
use marv_sim::scenario::{Scenario, Verdict};
use marv_sim::verdict::{Sample, Trace, adapt};

const STEP_US: u64 = 1250;
const WEIGHT_N: f64 = 9.728;

/// What the synthetic flight does: arm 1 over [5, 50) s, arm 2 over [55, 100) s, Altitude from 20 s and 70 s, the truth
/// at 3.5 m except for a dip of `dip1_m` / `dip2_m` (positive: down) 1 s after each entry; the target at 3.5 m in arm 1
/// and `target2_h_m` in arm 2 (the estimate's frame moved by the barometer's drift).
struct Flight {
    dip1_m: f64,
    dip2_m: f64,
    /// Steps with a saturation bit, from 30 s.
    saturated_steps: u64,
    /// Truth height offset from the target over [40, 41) s.
    hold_offset_m: f64,
    target2_h_m: f64,
    /// The demanded collective in arm 1 and arm 2, N.
    thrust1_n: f64,
    thrust2_n: f64,
    /// Arm-2 hold steps from 80 s climbing at 0.5 m/s, and from 85 s with a saturation bit; both demand 30 N.
    fast2_steps: u64,
    sat2_steps: u64,
    adoptions: Vec<(u64, f64, f64)>,
    thrust_scale: f64,
}

impl Default for Flight {
    fn default() -> Self {
        Flight {
            dip1_m: 0.20,
            dip2_m: 0.02,
            saturated_steps: 0,
            hold_offset_m: 0.05,
            target2_h_m: 3.5,
            thrust1_n: WEIGHT_N,
            thrust2_n: WEIGHT_N,
            fast2_steps: 0,
            sat2_steps: 0,
            adoptions: vec![(50_000_000, 8.963, 9.70)],
            thrust_scale: 1.0,
        }
    }
}

fn trace(f: &Flight) -> Trace {
    let steps = (0..=100_000_000 / STEP_US)
        .map(|k| {
            let t_us = k * STEP_US;
            let t = t_us as f64 / 1e6;
            let armed = (5.0..50.0).contains(&t) || t >= 55.0;
            let altitude = (20.0..42.0).contains(&t) || t >= 70.0;
            let dip = if (21.0..21.5).contains(&t) { f.dip1_m } else if (71.0..71.5).contains(&t) { f.dip2_m } else { 0.0 };
            let offset = if (40.0..41.0).contains(&t) { f.hold_offset_m } else { 0.0 };
            let first_sat = 30_000_000 / STEP_US;
            let (fast0, sat0) = (80_000_000 / STEP_US, 85_000_000 / STEP_US);
            let fast = k >= fast0 && k < fast0 + f.fast2_steps;
            let sat2 = k >= sat0 && k < sat0 + f.sat2_steps;
            Sample {
                t_us,
                truth_q: [1.0, 0.0, 0.0, 0.0],
                truth_rates: [0.0; 3],
                truth_accel: [0.0; 3],
                nav_q: [1.0, 0.0, 0.0, 0.0],
                sp_q: [1.0, 0.0, 0.0, 0.0],
                sp_heading_rate: 0.0,
                armed,
                flags: Some(if sat2 || k >= first_sat && k < first_sat + f.saturated_steps { 16 } else { 0 }),
                truth_pos: [0.0, 0.0, -3.5 + dip + offset],
                truth_vel: [0.0, 0.0, if fast { -0.5 } else { 0.0 }],
                on_ground: !armed,
                settling: false,
                reaction: Reaction::default(),
                selected: if altitude { 2 } else { 1 },
                mode: if altitude { 2 } else { 1 },
                vel_d_valid: true,
                pos_d_valid: true,
                nav_d: -3.5,
                target_d: if !altitude { f64::NAN } else if t >= 55.0 { -f.target2_h_m } else { -3.5 },
                thrust_n: if fast || sat2 { 30.0 } else if t >= 55.0 { f.thrust2_n } else { f.thrust1_n },
                finite: true,
                baro_drift_m: 0.0,
                nav_ne: [0.0; 2],
                pos_target_ne: [f64::NAN; 2],
                position_covered: false,
                attitude_sp: [0.0; 4],
                rate_sp: [0.0; 3],
                rate_i_nm: [0.0; 3],
            }
        })
        .collect();
    Trace { steps, weight_n: WEIGHT_N, adoptions: f.adoptions.clone(), thrust_scale: f.thrust_scale, ..Trace::default() }
}

fn verdict() -> Verdict {
    adapt_verdict(1, true)
}

fn adapt_verdict(adoptions: usize, entry_compare: bool) -> Verdict {
    Verdict::Adapt {
        adoptions,
        entry_compare,
        adopt_bound_s: 0.01,
        max_ref_error_pct: 5.0,
        entry_window_s: 3.0,
        max_saturated_pct: 1.0,
        max_height_error_m: 0.5,
    }
}

fn failing(f: &Flight) -> Vec<String> {
    let (checks, _) = adapt(&verdict(), &trace(f));
    checks.into_iter().filter(|c| !c.pass).map(|c| c.name).collect()
}

#[test]
fn a_learned_reference_adopted_at_the_first_disarm_passes_every_check() {
    assert_eq!(failing(&Flight::default()), Vec::<String>::new());
}

#[test]
fn the_excursions_and_the_true_weight_are_what_the_trace_holds() {
    let (_, notes) = adapt(&verdict(), &trace(&Flight::default()));
    let all = notes.join("\n");
    assert!(all.contains("hover command (arm 2 hold) 9.7280 N; true weight in command N 9.7280"), "{all}");
    assert!(all.contains("arm 1: Altitude from 20.0000 s; over 3 s drop 0.2000 m"), "{all}");
    assert!(all.contains("arm 2: Altitude from 70.0000 s; over 3 s drop 0.0200 m"), "{all}");
}

#[test]
fn a_wrong_adoption_count_fails() {
    let f = Flight { adoptions: vec![(50_000_000, 8.963, 9.70), (100_000_000, 9.70, 9.71)], ..Flight::default() };
    assert_eq!(failing(&f), vec!["adapt_adoptions".to_string()]);
    let f = Flight { adoptions: Vec::new(), ..Flight::default() };
    let got = failing(&f);
    assert!(got.contains(&"adapt_adoptions".to_string()) && got.contains(&"adapt_ref_error_pct".to_string()), "{got:?}");
}

#[test]
fn an_adoption_away_from_the_first_disarm_fails() {
    let f = Flight { adoptions: vec![(50_020_000, 8.963, 9.70)], ..Flight::default() };
    assert_eq!(failing(&f), vec!["adapt_adoption_from_first_disarm_s".to_string()]);
    let f = Flight { adoptions: vec![(49_980_000, 8.963, 9.70)], ..Flight::default() };
    assert_eq!(failing(&f), vec!["adapt_adoption_from_first_disarm_s".to_string()]);
}

#[test]
fn a_reference_more_than_5_pct_off_fails() {
    let f = Flight { adoptions: vec![(50_000_000, 8.963, 10.30)], ..Flight::default() };
    assert_eq!(failing(&f), vec!["adapt_ref_error_pct".to_string()]);
}

#[test]
fn the_reference_is_judged_against_arm_2s_hover_command_not_m_g() {
    // The plant needs 10.8 command N in arm 2's hold (a motor curve below k_F): 10.6 passes though m g is 9.728 N.
    let f = Flight { thrust2_n: 10.8, adoptions: vec![(50_000_000, 8.963, 10.6)], ..Flight::default() };
    assert_eq!(failing(&f), Vec::<String>::new());
    let f = Flight { thrust2_n: 10.8, ..Flight::default() };
    assert_eq!(failing(&f), vec!["adapt_ref_error_pct".to_string()]);
    // The k_F scale and arm 1's demand (the learning window) are not judged.
    for f in [
        Flight { thrust_scale: 0.85, ..Flight::default() },
        Flight { thrust_scale: f64::NAN, ..Flight::default() },
        Flight { thrust1_n: 5.0, ..Flight::default() },
    ] {
        assert_eq!(failing(&f), Vec::<String>::new());
    }
}

#[test]
fn the_hover_command_leaves_out_climbing_and_saturated_steps() {
    // 2 s climbing and 0.5 s saturated, both at 30 N: left out, the command stays 9.728 N.
    let f = Flight { fast2_steps: 1600, sat2_steps: 400, ..Flight::default() };
    let (checks, notes) = adapt(&verdict(), &trace(&f));
    assert!(checks.iter().all(|c| c.pass), "{:?}", checks.iter().filter(|c| !c.pass).map(|c| &c.name).collect::<Vec<_>>());
    assert!(notes[0].contains("hover command (arm 2 hold) 9.7280 N"), "{}", notes[0]);
    // A hover command taken over them would be about 11.6 N and fail the 9.70 N adoption.
    let mut t = trace(&f);
    for s in &mut t.steps {
        s.truth_vel[2] = 0.0;
        s.flags = Some(0);
    }
    let (checks, _) = adapt(&verdict(), &t);
    assert!(checks.iter().any(|c| c.name == "adapt_ref_error_pct" && !c.pass));
}

#[test]
fn with_no_adoption_expected_only_the_count_saturation_and_holds_are_judged() {
    let close = adapt_verdict(0, false);
    let names = |f: &Flight| -> (Vec<String>, Vec<String>) {
        let (checks, _) = adapt(&close, &trace(f));
        (checks.iter().map(|c| c.name.clone()).collect(), checks.into_iter().filter(|c| !c.pass).map(|c| c.name).collect())
    };
    let none = Flight { adoptions: Vec::new(), dip2_m: 0.20, ..Flight::default() };
    let (all, failed) = names(&none);
    assert_eq!(all, ["adapt_adoptions", "adapt_saturated_pct", "adapt_hold_height_error_m"]);
    assert_eq!(failed, Vec::<String>::new());
    assert_eq!(names(&Flight::default()).1, vec!["adapt_adoptions".to_string()]);
    assert_eq!(names(&Flight { adoptions: Vec::new(), saturated_steps: 740, ..Flight::default() }).1, vec!["adapt_saturated_pct".to_string()]);
    assert_eq!(names(&Flight { adoptions: Vec::new(), hold_offset_m: 0.6, ..Flight::default() }).1, vec!["adapt_hold_height_error_m".to_string()]);
}

#[test]
fn an_arm_2_entry_no_better_than_arm_1_fails() {
    let f = Flight { dip2_m: 0.20, ..Flight::default() };
    assert_eq!(failing(&f), vec!["adapt_entry_excursion_arm2_m".to_string()]);
}

#[test]
fn a_climb_at_entry_counts_as_an_excursion() {
    // A seed above the weight climbs at entry: arm 1 rises 0.15 m, arm 2 sinks 0.02 m.
    let f = Flight { dip1_m: -0.15, ..Flight::default() };
    assert_eq!(failing(&f), Vec::<String>::new());
    let f = Flight { dip1_m: -0.01, ..Flight::default() };
    assert_eq!(failing(&f), vec!["adapt_entry_excursion_arm2_m".to_string()]);
}

#[test]
fn saturation_above_1_pct_of_airborne_time_fails() {
    // Airborne 45 + 45 s = 72 000 steps; 1 % is 720 steps.
    assert_eq!(failing(&Flight { saturated_steps: 700, ..Flight::default() }), Vec::<String>::new());
    assert_eq!(failing(&Flight { saturated_steps: 740, ..Flight::default() }), vec!["adapt_saturated_pct".to_string()]);
}

#[test]
fn a_hold_off_its_target_fails() {
    assert_eq!(failing(&Flight { hold_offset_m: 0.6, ..Flight::default() }), vec!["adapt_hold_height_error_m".to_string()]);
}

#[test]
fn a_target_offset_from_the_truth_since_the_entry_is_not_a_hold_error() {
    let (checks, notes) = adapt(&verdict(), &trace(&Flight { target2_h_m: 2.8, ..Flight::default() }));
    assert!(checks.iter().all(|c| c.pass), "{:?}", checks.iter().filter(|c| !c.pass).map(|c| &c.name).collect::<Vec<_>>());
    assert!(notes.iter().any(|n| n.contains("arm 2:") && n.contains("raw |truth D - target D| up to 0.7000 m")), "{notes:?}");
}

#[test]
fn a_run_without_a_second_arm_fails() {
    let mut t = trace(&Flight::default());
    t.steps.retain(|s| s.t_us < 52_000_000);
    let (checks, _) = adapt(&verdict(), &t);
    let got: Vec<String> = checks.into_iter().filter(|c| !c.pass).map(|c| c.name).collect();
    assert!(got.contains(&"adapt_entry_excursion_arm2_m".to_string()), "{got:?}");
    assert!(got.contains(&"adapt_hold_height_error_m".to_string()), "{got:?}");
    assert!(got.contains(&"adapt_ref_error_pct".to_string()), "{got:?}");
}

fn light() -> String {
    std::fs::read_to_string("../scenarios/adapt-light.toml").expect("scenarios/adapt-light.toml")
}

#[test]
fn the_four_scenarios_load_with_their_seed_and_verdict() {
    let close = adapt_verdict(0, false);
    for (file, seed, v) in [
        ("adapt-light", None, verdict()),
        ("adapt-heavy-seeded", Some(14.30), verdict()),
        ("adapt-heavy-seeded-close", Some(15.69), close),
        ("adapt-props", None, verdict()),
    ] {
        let s = Scenario::load(format!("../scenarios/{file}.toml")).unwrap_or_else(|e| panic!("{file}: {e}"));
        assert_eq!(s.hover_ref_n, seed, "{file}");
        assert_eq!(s.verdict, v, "{file}");
    }
}

#[test]
fn the_hover_table_and_the_adapt_keys_are_checked() {
    let with = |extra: &str| Scenario::parse(&light().replace("[pilot]", &format!("{extra}\n[pilot]")));
    assert_eq!(with("[hover]\nref_n = 12.5\n").unwrap().hover_ref_n, Some(12.5));
    assert_eq!(with("[hover]\n").unwrap().hover_ref_n, None);
    assert_eq!(with("[hover]\nref_n = 0.0\n").unwrap_err(), "hover.ref_n: must be > 0");
    assert_eq!(with("[hover]\nlearn = false\n").unwrap_err(), "hover.learn: unknown key");
    let verdict_with = |old: &str, new: &str| Scenario::parse(&light().replace(old, new));
    assert_eq!(verdict_with("adoptions = 1 ", "adoptions = 1.5 ").unwrap_err(), "verdict.adoptions: must be a whole number >= 0");
    assert_eq!(verdict_with("entry_window_s = 3.0", "entry_window_s = 0.0").unwrap_err(), "verdict.entry_window_s: must be > 0");
    assert_eq!(verdict_with("max_saturated_pct = 1.0", "").unwrap_err(), "verdict.max_saturated_pct: missing");
    assert_eq!(verdict_with("adopt_bound_s", "adopt_bound").unwrap_err(), "verdict.adopt_bound: unknown key");
    let compare = |v: &str| verdict_with("check = \"adapt\"", &format!("check = \"adapt\"\nentry_compare = {v}")).map(|s| s.verdict);
    assert_eq!(compare("false").unwrap(), adapt_verdict(1, false));
    assert_eq!(compare("1").unwrap_err(), "verdict.entry_compare: must be true or false");
}
