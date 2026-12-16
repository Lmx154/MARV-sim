
use crate::backend::Truth;
use crate::math::{Vec3, cross_any, mat_t_vec_any, rot_matrix_norm};
use crate::pack::{Pack, PackParams};
use marv_card::{Card, Env, Record, Spin};

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Wrench {
    pub force_n: [f64; 3],
    pub torque_nm: [f64; 3],
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum MotorModel {
    Linear,
    TopEnd(TopEnd),
    Balance(Balance),
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TopEnd {
    pub knee_level_count: f64,
    pub slope_meas: f64,
    pub curvature_meas: f64,
    pub ref_v: f64,
    pub volt_exponent_ratio: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Balance {
    pub level_volt_gain_meas: f64,
    pub speed_square_meas: f64,
    pub offset_rads: f64,
    pub unloaded_v: f64,
}

impl MotorModel {
    pub fn of_card(card: &Card) -> Result<MotorModel, String> {
        let Some(c) = &card.motor_curve else {
            return Ok(MotorModel::TopEnd(TopEnd::default()));
        };
        Ok(MotorModel::Balance(Balance {
            level_volt_gain_meas: need(&c.level_volt_gain, "motor_curve.level_volt_gain")?,
            speed_square_meas: need(&c.speed_square, "motor_curve.speed_square")?,
            offset_rads: need(&c.offset, "motor_curve.offset")?,
            unloaded_v: need(&card.battery_voltage, "battery.voltage")?,
        }))
    }
}

impl Default for TopEnd {
    fn default() -> Self {
        TopEnd { knee_level_count: 615.0, slope_meas: 0.9927, curvature_meas: 1.209e-4, ref_v: 15.4, volt_exponent_ratio: 0.826 }
    }
}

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
    spin_sign: [f64; 4],
    rotor_speed: [f64; 4],
    thrust_scale_ratio: [f64; 4],
    model: MotorModel,
    pack: Option<Pack>,
    rest_override: Option<f64>,
}

fn need<T: Copy>(record: &Record<T>, key: &str) -> Result<T, String> {
    record
        .v
        .ok_or_else(|| format!("{key} is \"ask\", the plant needs a value"))
}

impl Plant {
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
            thrust_scale_ratio: [1.0; 4],
            model: MotorModel::Linear,
            pack: None,
            rest_override: None,
        })
    }

    pub fn set_motor_model(&mut self, model: MotorModel) {
        self.model = model;
        if matches!(model, MotorModel::TopEnd(_) | MotorModel::Balance(_)) && self.pack.is_none() {
            self.pack = Some(Pack::new(PackParams::default(), 1.0));
        }
    }

    pub fn set_rest_voltage(&mut self, volts_v: Option<f64>) {
        self.rest_override = volts_v;
    }

    pub fn pack_v(&self) -> Option<f64> {
        self.pack.as_ref().map(Pack::terminal_v)
    }

    pub fn pack_current_a(&self) -> Option<f64> {
        self.pack.as_ref().map(Pack::current_a)
    }

    pub fn step(&mut self, levels: [u16; 4], truth: &Truth, wind_ned_mps: [f64; 3], dt_us: u64) -> Wrench {
        let dt = dt_us as f64 * 1e-6;
        let volts = self.pack.as_ref().map(Pack::terminal_v);
        let commands = levels.map(|level| self.speed_command(level, volts));
        for (w, command) in self.rotor_speed.iter_mut().zip(commands) {
            let tau = if command > *w { self.time_constant_up } else { self.time_constant_down };
            *w += (command - *w) * (1.0 - (-dt / tau).exp());
        }

        if let Some(pack) = self.pack.as_mut() {
            let power = pack.demand_meas(self.rotor_speed);
            pack.step_power_v(power, dt, self.rest_override);
        }

        let mut force = [0.0, 0.0, 0.0];
        let mut torque = [0.0, 0.0, 0.0];
        for i in 0..4 {
            let thrust = self.thrust_scale_ratio[i] * self.thrust_coefficient * self.rotor_speed[i] * self.rotor_speed[i];
            let push = [0.0, 0.0, -thrust];
            let arm = cross_any(self.rotor_position[i], push);
            let reaction = self.spin_sign[i] * self.moment_coefficient * thrust;
            for k in 0..3 {
                force[k] += push[k];
                torque[k] += arm[k];
            }
            torque[2] += reaction;
        }

        let rot = rot_matrix_norm(truth.attitude_quat);
        let weight = mat_t_vec_any(&rot, [0.0, 0.0, self.mass * self.gravity]);
        let air = mat_t_vec_any(
            &rot,
            [
                truth.velocity_mps[0] - wind_ned_mps[0],
                truth.velocity_mps[1] - wind_ned_mps[1],
                truth.velocity_mps[2] - wind_ned_mps[2],
            ],
        );
        for k in 0..3 {
            force[k] += weight[k] - self.drag_body[k] * air[k] * air[k].abs();
        }
        for k in 0..2 {
            force[k] -= self.drag_rotor_linear * air[k];
        }
        Wrench { force_n: force, torque_nm: torque }
    }

    pub fn set_thrust_scale(&mut self, line: usize, scale_ratio: f64) {
        self.thrust_scale_ratio[line] = scale_ratio;
    }

    pub fn set_mass(&mut self, mass_meas: f64) {
        self.mass = mass_meas;
    }

    pub fn set_rotor_drag_linear(&mut self, n_per_mps: f64) {
        self.drag_rotor_linear = n_per_mps;
    }

    pub fn rotor_speeds_rads(&self) -> [f64; 4] {
        self.rotor_speed
    }

    pub fn set_rotor_speeds(&mut self, speeds_rads: [f64; 4]) {
        self.rotor_speed = speeds_rads;
    }

    pub fn speed_for_rads(&self, level: u16, volts_v: Option<f64>) -> f64 {
        self.speed_command(level, volts_v)
    }

    fn speed_command(&self, level: u16, volts_v: Option<f64>) -> f64 {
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
                let w = if level <= t.knee_level_count {
                    line(level)
                } else {
                    let d = level - t.knee_level_count;
                    line(t.knee_level_count) + t.slope_meas * d - t.curvature_meas * d * d
                };
                let scale = volts_v.map_or(1.0, |v| (v.max(0.0) / t.ref_v).powf(t.volt_exponent_ratio));
                w * scale
            }
            MotorModel::Balance(b) => {
                let volts = volts_v.map_or(b.unloaded_v, |v| v.max(0.0));
                let drive = 1.0 + 4.0 * b.speed_square_meas * (b.level_volt_gain_meas * level * volts - b.offset_rads);
                ((drive.max(0.0).sqrt() - 1.0) / (2.0 * b.speed_square_meas)).max(0.0)
            }
        }
    }
}
