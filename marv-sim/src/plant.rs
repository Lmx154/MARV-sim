//! The plant: motor levels in, one wrench on the body out. It never integrates the body state.

use crate::backend::Truth;
use crate::math::{Vec3, cross, mat_t_vec, rot_matrix};
use crate::pack::{Pack, PackParams};
use marv_card::{Card, Env, Record, Spin};

/// Force and torque on the body, body frame FRD, at the centre of mass. N and N.m.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Wrench {
    pub force_n: [f64; 3],
    pub torque_nm: [f64; 3],
}

/// How a DShot level becomes a rotor speed command.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum MotorModel {
    /// The card's line from (level_min, speed_at_level_min) to (level_max, max_rotor_speed); no voltage dependence.
    Linear,
    /// The card's line up to the knee, a flattening curve above it, both scaled by (pack volts / ref volts)^exponent.
    TopEnd(TopEnd),
}

/// The top-end curve (fitted to logs 314, 316, 344, 349 with the vendor point 2126 rad/s at 16.8 V and level 2000;
/// `tools/fit/fit_curve.py`, `docs/vehicle-model.md`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TopEnd {
    /// Level where the card line ends and the curve starts.
    pub knee_level: f64,
    /// Slope at the knee, rad/s per level, and the quadratic fall of the slope: w = w_knee + slope d - curvature d^2.
    pub slope: f64,
    pub curvature: f64,
    /// Pack volts the card line was measured at, and the exponent of the speed on pack volts.
    pub ref_volts: f64,
    pub volt_exponent: f64,
}

impl Default for TopEnd {
    fn default() -> Self {
        TopEnd { knee_level: 615.0, slope: 0.9927, curvature: 1.209e-4, ref_volts: 15.4, volt_exponent: 0.826 }
    }
}

/// Plant knobs for robustness runs (M4 harness). `Default` is today's plant exactly.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Knobs {
    /// Multiplies the card's mass (weight and acceleration; the inertia is left as it is). See [`Knobs::scale_card`].
    pub mass_scale: f64,
    /// Centre of mass offset from the card's reference point, body x (forward) and y (right), m; the rotor arms and
    /// so the thrust torques are measured from it.
    pub cog_xy_m: [f64; 2],
    /// Multiplies the commanded rotor speed of the rotor on this DShot line.
    pub speed_scale: [f64; 4],
    /// Caps the commanded rotor speed (after `speed_scale`) of this DShot line, rad/s.
    pub top_speed_rads: [Option<f64>; 4],
}

impl Default for Knobs {
    fn default() -> Self {
        Knobs { mass_scale: 1.0, cog_xy_m: [0.0; 2], speed_scale: [1.0; 4], top_speed_rads: [None; 4] }
    }
}

impl Knobs {
    /// The card with the mass scaled: the plant (weight) and the backend (acceleration) both read the card's mass, so
    /// both are built from the card this returns.
    pub fn scale_card(&self, card: &Card) -> Card {
        let mut c = card.clone();
        c.mass.mass.v = c.mass.mass.v.map(|m| m * self.mass_scale);
        c
    }
}

/// The numbers are copied out of the card and the environment once; rotor arrays are by DShot line.
pub struct Plant {
    mass: f64,
    gravity: f64,
    drag_body: Vec3,
    drag_rotor_linear: f64,
    thrust_coefficient: f64,
    moment_coefficient: f64,
    max_rotor_speed: f64,
    speed_at_level_min: f64,
    level_min: f64,
    level_max: f64,
    time_constant_up: f64,
    time_constant_down: f64,
    rotor_position: [Vec3; 4],
    /// +1 for a CCW rotor, -1 for a CW rotor, seen from above.
    spin_sign: [f64; 4],
    rotor_speed: [f64; 4],
    /// Thrust scale by DShot line (1.0 = the card; hands-off campaign `motor_thrust`).
    thrust_scale: [f64; 4],
    knobs: Knobs,
    model: MotorModel,
    /// The pack under the rotors; None leaves the voltage at the model's reference (the Linear model never reads it).
    pack: Option<Pack>,
    rest_override: Option<f64>,
}

/// The value of a record, or an error naming the key when the card says "ask".
fn need<T: Copy>(record: &Record<T>, key: &str) -> Result<T, String> {
    record
        .v
        .ok_or_else(|| format!("{key} is \"ask\", the plant needs a value"))
}

impl Plant {
    /// Refuses if a number the plant reads is "ask". Numbers it does not read are not looked at.
    pub fn new(card: &Card, env: &Env) -> Result<Self, String> {
        let p = &card.propulsion;
        let m = &card.motors;
        let r = &card.rotor_position;
        let mut rotor_position = [[0.0; 3]; 4];
        let mut spin_sign = [0.0; 4];
        let rotors = [
            (m.front_right, &r.front_right, "rotor_position.front_right"),
            (m.rear_right, &r.rear_right, "rotor_position.rear_right"),
            (m.front_left, &r.front_left, "rotor_position.front_left"),
            (m.rear_left, &r.rear_left, "rotor_position.rear_left"),
        ];
        for (motor, position, key) in rotors {
            let line = motor.dshot_line as usize;
            rotor_position[line] = need(position, key)?;
            spin_sign[line] = match motor.spin {
                Spin::Ccw => 1.0,
                Spin::Cw => -1.0,
            };
        }
        Ok(Plant {
            mass: need(&card.mass.mass, "mass.mass")?,
            gravity: need(&env.gravity, "gravity.g")?,
            drag_body: need(&card.drag_body, "drag.body")?,
            drag_rotor_linear: need(&card.drag_rotor_linear, "drag.rotor_linear")?,
            thrust_coefficient: need(&p.thrust_coefficient, "propulsion.thrust_coefficient")?,
            moment_coefficient: need(&p.moment_coefficient, "propulsion.moment_coefficient")?,
            max_rotor_speed: need(&p.max_rotor_speed, "propulsion.max_rotor_speed")?,
            speed_at_level_min: need(&p.speed_at_level_min, "propulsion.speed_at_level_min")?,
            level_min: need(&p.level_min, "propulsion.level_min")?,
            level_max: need(&p.level_max, "propulsion.level_max")?,
            time_constant_up: need(&p.time_constant_up, "propulsion.time_constant_up")?,
            time_constant_down: need(&p.time_constant_down, "propulsion.time_constant_down")?,
            rotor_position,
            spin_sign,
            rotor_speed: [0.0; 4],
            thrust_scale: [1.0; 4],
            knobs: Knobs::default(),
            model: MotorModel::Linear,
            pack: None,
            rest_override: None,
        })
    }

    /// Chooses the level-to-speed model. `TopEnd` also puts a full pack under the rotors (use `set_pack` to replace it).
    pub fn set_motor_model(&mut self, model: MotorModel) {
        self.model = model;
        if matches!(model, MotorModel::TopEnd(_)) && self.pack.is_none() {
            self.pack = Some(Pack::new(PackParams::default(), 1.0));
        }
    }

    /// Sets the plant knobs (the mass scale is not read here: [`Knobs::scale_card`] puts it in the card).
    pub fn set_knobs(&mut self, knobs: Knobs) {
        self.knobs = knobs;
    }

    pub fn set_pack(&mut self, pack: Pack) {
        self.pack = Some(pack);
    }

    /// A scripted rest (open-circuit) voltage for the pack, from now on; None goes back to the state-of-charge curve.
    pub fn set_rest_voltage(&mut self, volts: Option<f64>) {
        self.rest_override = volts;
    }

    /// Terminal volts of the pack under load, None without a pack.
    pub fn pack_volts(&self) -> Option<f64> {
        self.pack.as_ref().map(Pack::volts)
    }

    pub fn pack_current_a(&self) -> Option<f64> {
        self.pack.as_ref().map(Pack::current_a)
    }

    /// One tick: moves the rotor speeds toward the commanded speeds, then returns the wrench for this tick.
    /// `levels` are DShot levels by DShot line, 1..=2000, and 0 means Stop.
    pub fn step(&mut self, levels: [u16; 4], truth: &Truth, wind_ned_ms: [f64; 3], dt_us: u64) -> Wrench {
        let dt = dt_us as f64 * 1e-6;
        let volts = self.pack.as_ref().map(Pack::volts);
        let mut commands = levels.map(|level| self.speed_command(level, volts));
        for (i, c) in commands.iter_mut().enumerate() {
            *c *= self.knobs.speed_scale[i];
            if let Some(top) = self.knobs.top_speed_rads[i] {
                *c = c.min(top);
            }
        }
        for (w, command) in self.rotor_speed.iter_mut().zip(commands) {
            let tau = if command > *w { self.time_constant_up } else { self.time_constant_down };
            // Exact for a first-order lag whose command is constant over the tick.
            *w += (command - *w) * (1.0 - (-dt / tau).exp());
        }

        if let Some(pack) = self.pack.as_mut() {
            // The rotors' electrical power draws the pack; the sagged volts reach the next tick's speed command.
            let power = pack.demand_w(self.rotor_speed);
            pack.step_power(power, dt, self.rest_override);
        }

        let mut force = [0.0, 0.0, 0.0];
        let mut torque = [0.0, 0.0, 0.0];
        for i in 0..4 {
            let thrust = self.thrust_scale[i] * self.thrust_coefficient * self.rotor_speed[i] * self.rotor_speed[i];
            let push = [0.0, 0.0, -thrust];
            // Thrust torque from the arm, plus the reaction torque of the spinning rotor about z.
            let r = self.rotor_position[i];
            let arm = cross([r[0] - self.knobs.cog_xy_m[0], r[1] - self.knobs.cog_xy_m[1], r[2]], push);
            let reaction = self.spin_sign[i] * self.moment_coefficient * thrust;
            for k in 0..3 {
                force[k] += push[k];
                torque[k] += arm[k];
            }
            torque[2] += reaction;
        }

        let rot = rot_matrix(truth.attitude);
        let weight = mat_t_vec(&rot, [0.0, 0.0, self.mass * self.gravity]);
        let air = mat_t_vec(
            &rot,
            [
                truth.velocity_ms[0] - wind_ned_ms[0],
                truth.velocity_ms[1] - wind_ned_ms[1],
                truth.velocity_ms[2] - wind_ned_ms[2],
            ],
        );
        for k in 0..3 {
            force[k] += weight[k] - self.drag_body[k] * air[k] * air[k].abs();
        }
        // Linear rotor drag in body x and y only.
        for k in 0..2 {
            force[k] -= self.drag_rotor_linear * air[k];
        }
        Wrench { force_n: force, torque_nm: torque }
    }

    /// Scales the thrust (and the reaction torque) of the rotor on DShot line `line` (hands-off campaign `motor_thrust`).
    pub fn set_thrust_scale(&mut self, line: usize, scale: f64) {
        self.thrust_scale[line] = scale;
    }

    pub fn rotor_speeds(&self) -> [f64; 4] {
        self.rotor_speed
    }

    /// For the invariant tests and for scenario initial conditions: sets the rotor speeds directly.
    pub fn set_rotor_speeds(&mut self, speeds_rads: [f64; 4]) {
        self.rotor_speed = speeds_rads;
    }

    /// The commanded speed at the given pack volts (None = the model's reference volts).
    /// Level 0 is Stop. `Linear`: linear from (level_min, speed_at_level_min) to (level_max, max_rotor_speed), no voltage.
    /// `TopEnd`: the same line up to the knee, then `w_knee + slope d - curvature d^2`, times (volts / ref)^exponent.
    pub fn speed_for(&self, level: u16, volts: Option<f64>) -> f64 {
        self.speed_command(level, volts)
    }

    fn speed_command(&self, level: u16, volts: Option<f64>) -> f64 {
        if level == 0 {
            return 0.0;
        }
        let level = level as f64;
        let line = |l: f64| {
            let span = (l - self.level_min) / (self.level_max - self.level_min);
            self.speed_at_level_min + span * (self.max_rotor_speed - self.speed_at_level_min)
        };
        match self.model {
            MotorModel::Linear => line(level),
            MotorModel::TopEnd(t) => {
                let w = if level <= t.knee_level {
                    line(level)
                } else {
                    let d = level - t.knee_level;
                    line(t.knee_level) + t.slope * d - t.curvature * d * d
                };
                let scale = volts.map_or(1.0, |v| (v.max(0.0) / t.ref_volts).powf(t.volt_exponent));
                w * scale
            }
        }
    }
}
