use fw_settings::TABLE;
use marv_sim::replay::Log;
use mavlink_device::ParamValue;
use std::process::Command;

const MOTOR_POLES: f64 = 14.0;
const CHANGED: &str = "ATC_RAT_RLL_P";

fn root() -> String {
    format!("{}/..", env!("CARGO_MANIFEST_DIR"))
}

fn run(tag: &str, extra: &[&str]) -> (String, Vec<u8>) {
    let path = format!("{}/log-records-{tag}.BIN", env!("CARGO_TARGET_TMPDIR"));
    let out = Command::new(env!("CARGO_BIN_EXE_marv-run"))
        .current_dir(root())
        .args(["--card", "marv-card/marv.toml", "--env", "env/default.toml", "--seed", "1", "--scenario", "scenarios/excite.toml"])
        .args(["--estimator", "eskf3", "--preroll", "2.0", "--out", &path])
        .args(extra)
        .output()
        .expect("marv-run");
    assert!(out.status.success(), "{}", String::from_utf8_lossy(&out.stderr));
    let bytes = std::fs::read(&path).expect("log");
    (path, bytes)
}

fn default_of(v: ParamValue) -> f32 {
    match v {
        ParamValue::I32(v) => v as f32,
        ParamValue::F32(v) => v,
    }
}

#[test]
fn esc_rows_are_the_erpm_the_flight_step_was_given_at_the_boards_rates() {
    let (_, bytes) = run("esc", &[]);
    let log = Log::parse(&bytes).expect("parse");
    assert_eq!(log.bad_bytes, 0);
    let (esc, rot, mot) = (log.table("ESC").unwrap(), log.table("ROT").unwrap(), log.table("MOT").unwrap());
    let e: Vec<usize> = (0..4).map(|i| esc.col(&format!("E{i}")).unwrap()).collect();
    let w: Vec<usize> = (0..4).map(|i| rot.col(&format!("W{i}")).unwrap()).collect();
    let (fl, dly, arm) = (esc.col("Fl").unwrap(), esc.col("XDly").unwrap(), mot.col("Arm").unwrap());
    let rot_at: std::collections::HashMap<u64, usize> = (0..rot.rows()).map(|r| (rot.time(r), r)).collect();
    let armed_at: std::collections::HashMap<u64, bool> = (0..mot.rows()).map(|r| (mot.time(r), mot.u8(r, arm) != 0)).collect();
    assert!(esc.rows() > 12_000, "{} ESC rows", esc.rows());
    let (mut armed_steps, mut worst) = (0, 0.0f64);
    for r in 0..esc.rows() {
        let t = esc.time(r);
        let rr = *rot_at.get(&t).unwrap_or_else(|| panic!("ESC at {t} has no ROT row"));
        for i in 0..4 {
            let truth = (f64::from(rot.f32_any(rr, w[i])).abs() * 60.0 / std::f64::consts::TAU * MOTOR_POLES / 2.0).round();
            worst = worst.max((f64::from(esc.u32(r, e[i])) - truth).abs());
        }
        assert_eq!(esc.u16(r, dly), 0);
        assert_eq!(esc.u8(r, fl) & 0x0F, 0x0F, "every line fresh at {t}");
        if r > 0 {
            let gap = t - esc.time(r - 1);
            let both_armed = armed_at.get(&t) == Some(&true) && armed_at.get(&esc.time(r - 1)) == Some(&true);
            assert!(if both_armed { gap == 1250 } else { gap == 1250 || gap == 10_000 }, "gap {gap} at {t}");
            armed_steps += usize::from(both_armed);
        }
    }
    assert!(worst <= 1.0, "eRPM differs from the truth rotor speed by {worst}");
    assert!(armed_steps > 10_000);
    let armed_rows = (0..mot.rows()).filter(|&r| mot.u8(r, arm) != 0).count();
    assert_eq!(armed_steps + 1, armed_rows);
}

#[test]
fn bat_rows_are_ten_hertz_pack_volts() {
    let (_, bytes) = run("bat", &[]);
    let log = Log::parse(&bytes).expect("parse");
    let bat = log.table("BAT").unwrap();
    let (volt, inst) = (bat.col("Volt").unwrap(), bat.col("Inst").unwrap());
    assert!(bat.rows() >= 160);
    for r in 0..bat.rows() {
        assert_eq!(bat.u8(r, inst), 0);
        let v = bat.f32_any(r, volt);
        assert!((10.0..=17.0).contains(&v), "{v} V");
        if r > 0 {
            assert_eq!(bat.time(r) - bat.time(r - 1), 100_000);
        }
    }
}

#[test]
fn parm_rows_are_every_table_row_with_the_value_in_force() {
    let dir = format!("{}/log-records-params", env!("CARGO_TARGET_TMPDIR"));
    std::fs::create_dir_all(&dir).unwrap();
    let file = format!("{dir}/gains.param");
    let default = TABLE.iter().find(|d| d.name == CHANGED).map(|d| default_of(d.default)).unwrap();
    let changed = default * 1.1;
    std::fs::write(&file, format!("{CHANGED},{changed}\n")).unwrap();
    let (path, bytes) = run("parm", &["--params", &file]);
    let log = Log::parse(&bytes).expect("parse");
    let parm = log.table("PARM").unwrap();
    let (name, value, dflt) = (parm.col("Name").unwrap(), parm.col("Value").unwrap(), parm.col("Default").unwrap());
    assert_eq!(parm.rows(), TABLE.len());
    let mut differing = Vec::new();
    for (r, def) in TABLE.iter().enumerate() {
        assert_eq!(parm.text(r, name), def.name);
        assert_eq!(parm.time(r), 0);
        assert_eq!(parm.f32_any(r, dflt).to_bits(), default_of(def.default).to_bits(), "{}", def.name);
        if parm.f32_any(r, value).to_bits() != default_of(def.default).to_bits() {
            differing.push((def.name, parm.f32_any(r, value)));
        }
    }
    assert_eq!(differing, [(CHANGED, changed), ("EXC_AXIS", 5.0)]);
    assert_eq!(log.param_any(CHANGED), Some(changed));
    std::fs::remove_file(path).ok();
}

#[test]
fn the_identification_gate_passes_on_the_excitation_scenario_log() {
    let (path, _) = run("gate", &[]);
    let out = Command::new("python3").current_dir(root()).args(["-I", "tools/fit/exc_gate.py", &path]).output().expect("python3");
    let text = String::from_utf8_lossy(&out.stdout);
    assert!(out.status.success(), "{text}");
    assert!(text.contains("GATE PASS"), "{text}");
}
