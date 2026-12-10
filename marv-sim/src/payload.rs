
use crate::math::{Mat3, Vec3};
use crate::scenario::{known_keys, optional_scalar_any, optional_vec3_any, rows, scalar_any, vec3_any};
use marv_card::Card;
use toml::{Table, Value};

#[derive(Debug, Clone, PartialEq)]
pub struct Item {
    pub name: String,
    pub mass_meas: f64,
    pub position_frd_m: Vec3,
    pub inertia_meas: Option<Mat3>,
}

#[derive(Debug, Clone, PartialEq, Default)]
pub struct Payload {
    pub items: Vec<Item>,
    pub mass_scale_ratio: Option<f64>,
    pub com_offset_m: Option<Vec3>,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Composite {
    pub mass_meas: f64,
    pub com_m: Vec3,
    pub inertia_meas: Mat3,
}

fn shift(d: Vec3) -> Mat3 {
    let n = d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
    let mut s = [[0.0; 3]; 3];
    for (r, row) in s.iter_mut().enumerate() {
        for (c, x) in row.iter_mut().enumerate() {
            *x = if r == c { n } else { 0.0 } - d[r] * d[c];
        }
    }
    s
}

fn matrix(t: &Table, table: &str, key: &str) -> Result<Option<Mat3>, String> {
    let Some(v) = t.get(key) else { return Ok(None) };
    let bad = || format!("{table}.{key}: must be a 3x3 list of numbers");
    let rows = v.as_array().ok_or_else(bad)?;
    if rows.len() != 3 {
        return Err(bad());
    }
    let mut m = [[0.0; 3]; 3];
    for (r, row) in rows.iter().enumerate() {
        let row = row.as_array().ok_or_else(bad)?;
        if row.len() != 3 {
            return Err(bad());
        }
        for (c, x) in row.iter().enumerate() {
            m[r][c] = match x {
                Value::Float(f) if f.is_finite() => *f,
                Value::Integer(i) => *i as f64,
                _ => return Err(bad()),
            };
        }
    }
    Ok(Some(m))
}

impl Payload {
    pub fn is_empty(&self) -> bool {
        self.items.is_empty() && self.mass_scale_ratio.is_none() && self.com_offset_m.is_none()
    }

    pub fn from_table(t: &Table) -> Result<Payload, String> {
        known_keys(t, "plant", &["item", "mass_scale", "com_offset_m"])?;
        let mut items = Vec::new();
        for (i, row) in rows(t, "plant", "item", &["name", "mass_kg", "position_frd_m", "inertia_kg_m2"])?.into_iter().enumerate() {
            let at = format!("plant.item[{i}]");
            let name = match row.get("name") {
                Some(Value::String(n)) if !n.is_empty() => n.clone(),
                _ => return Err(format!("{at}.name: must be a non-empty string")),
            };
            let mass_meas = scalar_any(row, &at, "mass_kg")?;
            if mass_meas <= 0.0 {
                return Err(format!("{at}.mass_kg: must be > 0"));
            }
            items.push(Item {
                name,
                mass_meas,
                position_frd_m: vec3_any(row, &at, "position_frd_m")?,
                inertia_meas: matrix(row, &at, "inertia_kg_m2")?,
            });
        }
        let mass_scale_ratio = optional_scalar_any(t, "plant", "mass_scale")?;
        if mass_scale_ratio.is_some_and(|s| s <= 0.0) {
            return Err("plant.mass_scale: must be > 0".to_string());
        }
        Ok(Payload { items, mass_scale_ratio, com_offset_m: optional_vec3_any(t, "plant", "com_offset_m")? })
    }

    pub fn compose(&self, mass_meas: f64, inertia_meas: &Mat3) -> Composite {
        let s = self.mass_scale_ratio.unwrap_or(1.0);
        let c0 = self.com_offset_m.unwrap_or([0.0; 3]);
        let base = mass_meas * s;
        let total = base + self.items.iter().map(|i| i.mass_meas).sum::<f64>();
        let mut moment = c0.map(|x| base * x);
        for item in &self.items {
            for (k, m) in moment.iter_mut().enumerate() {
                *m += item.mass_meas * item.position_frd_m[k];
            }
        }
        let com = moment.map(|m| m / total);
        let mut j = inertia_meas.map(|row| row.map(|x| x * s));
        let mut add = |m: f64, d: Vec3, own: Option<&Mat3>| {
            let sd = shift(d);
            for r in 0..3 {
                for c in 0..3 {
                    j[r][c] += m * sd[r][c] + own.map_or(0.0, |o| o[r][c]);
                }
            }
        };
        add(base, [c0[0] - com[0], c0[1] - com[1], c0[2] - com[2]], None);
        for item in &self.items {
            let p = item.position_frd_m;
            add(item.mass_meas, [p[0] - com[0], p[1] - com[1], p[2] - com[2]], item.inertia_meas.as_ref());
        }
        Composite { mass_meas: total, com_m: com, inertia_meas: j }
    }

    pub fn apply(&self, card: &mut Card) -> Result<(), String> {
        if self.is_empty() {
            return Ok(());
        }
        let mass = card.mass.mass.v.ok_or("plant: mass.mass is \"ask\", the payload needs a value")?;
        let inertia = card.mass.inertia.v.ok_or("plant: mass.inertia is \"ask\", the payload needs a value")?;
        let c = self.compose(mass, &inertia);
        card.mass.mass.v = Some(c.mass_meas);
        card.mass.inertia.v = Some(c.inertia_meas);
        let r = &mut card.rotor_position;
        for position in [
            &mut r.front_right.v,
            &mut r.rear_right.v,
            &mut r.front_left.v,
            &mut r.rear_left.v,
            &mut card.imu1.position.v,
            &mut card.imu2.position.v,
        ]
        .into_iter()
        .flatten()
        {
            for (pk, ck) in position.iter_mut().zip(c.com_m) {
                *pk -= ck;
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Plant, Reaction, Truth};
    use marv_card::Env;

    fn load() -> (Card, Env) {
        let root = env!("CARGO_MANIFEST_DIR");
        (
            Card::load(format!("{root}/../marv-card/marv.toml")).expect("card"),
            Env::load(format!("{root}/../env/default.toml")).expect("env"),
        )
    }

    fn item(mass_meas: f64, position_frd_m: Vec3) -> Item {
        Item { name: "x".into(), mass_meas, position_frd_m, inertia_meas: None }
    }

    #[test]
    fn empty_payload_leaves_the_card_identical() {
        let (card, _) = load();
        assert!(Payload::default().is_empty());
        let mut c = card.clone();
        Payload::default().apply(&mut c).unwrap();
        assert_eq!(c, card);
        let t: Table = "".parse().unwrap();
        assert_eq!(Payload::from_table(&t).unwrap(), Payload::default());
    }

    #[test]
    fn point_mass_moves_the_centre_and_adds_the_parallel_axis_term() {
        let (card, _) = load();
        let (m, j) = (card.mass.mass.v.unwrap(), card.mass.inertia.v.unwrap());
        let (mi, d) = (0.07, [0.02, -0.03, 0.07]);
        let p = Payload { items: vec![item(mi, d)], ..Payload::default() };
        let c = p.compose(m, &j);
        assert!((c.mass_meas - (m + mi)).abs() < 1e-9);
        let n = d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
        for (com, dk) in c.com_m.iter().zip(d) {
            assert!((com - mi * dk / (m + mi)).abs() < 1e-9, "com {:?}", c.com_m);
        }
        for r in 0..3 {
            for q in 0..3 {
                let e = if r == q { n } else { 0.0 } - d[r] * d[q];
                let want = j[r][q] + e * m * mi / (m + mi);
                assert!((c.inertia_meas[r][q] - want).abs() < 1e-9, "[{r}][{q}] {} vs {want}", c.inertia_meas[r][q]);
            }
        }
    }

    #[test]
    fn item_inertia_and_scale_enter_the_composite() {
        let (card, _) = load();
        let (m, j) = (card.mass.mass.v.unwrap(), card.mass.inertia.v.unwrap());
        let own = [[1e-4, 0.0, 0.0], [0.0, 2e-4, 0.0], [0.0, 0.0, 3e-4]];
        let p = Payload {
            items: vec![Item { inertia_meas: Some(own), ..item(0.1, [0.0; 3]) }],
            mass_scale_ratio: Some(1.1),
            com_offset_m: None,
        };
        let c = p.compose(m, &j);
        assert!((c.mass_meas - (1.1 * m + 0.1)).abs() < 1e-12);
        assert_eq!(c.com_m, [0.0; 3]);
        for r in 0..3 {
            assert!((c.inertia_meas[r][r] - (1.1 * j[r][r] + own[r][r])).abs() < 1e-12);
        }
    }

    #[test]
    fn off_centre_item_needs_the_hover_torque_of_its_weight() {
        let (card, env) = load();
        let g = env.gravity.v.unwrap();
        let k = card.propulsion.thrust_coefficient.v.unwrap();
        let (mi, lever) = (0.2, [0.03, -0.02, 0.0]);
        let p = Payload { items: vec![item(mi, lever)], ..Payload::default() };
        let mut pc = card.clone();
        p.apply(&mut pc).unwrap();
        let mass = pc.mass.mass.v.unwrap();
        let mut plant = Plant::new(&pc, &env).unwrap();
        let truth = Truth {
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
        let w = (mass * g / (4.0 * k)).sqrt();
        plant.set_rotor_speeds([w; 4]);
        let wrench = plant.step([0; 4], &truth, [0.0; 3], 0);
        assert!(wrench.force_n[2].abs() < 1e-9, "{:?}", wrench.force_n);
        let r = &card.rotor_position;
        let sum = |i: usize| [&r.front_right, &r.rear_right, &r.front_left, &r.rear_left].iter().map(|x| x.v.unwrap()[i]).sum::<f64>();
        let thrust = mass * g;
        let base = [-thrust * sum(1) / 4.0, thrust * sum(0) / 4.0];
        let added = [mi * g * lever[1], -mi * g * lever[0]];
        for k in 0..2 {
            let got = wrench.torque_nm[k] - base[k];
            assert!((got - added[k]).abs() <= 0.02 * added[k].abs(), "axis {k}: {got} vs {}", added[k]);
            assert!((wrench.torque_nm[k] - base[k] - added[k]).abs() < 1e-9);
        }
    }
}
