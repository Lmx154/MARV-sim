
use crate::math::{Mat3, Vec3, cross_any, mat_inv_any, mat_vec_any, quat_mul_quat, quat_length_ratio, rot_matrix_norm};
use crate::plant::Wrench;
use marv_card::Card;

#[derive(Debug, Clone, PartialEq)]
pub struct Truth {
    pub t_us: u64,
    pub position_m: [f64; 3],
    pub velocity_mps: [f64; 3],
    pub attitude_quat: [f64; 4],
    pub rates_rads: [f64; 3],
    pub accel_mps2: [f64; 3],
    pub ang_accel_rad_per_s2: [f64; 3],
    pub on_ground: bool,
    pub settling: bool,
    pub reaction: Reaction,
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Reaction {
    pub normal_n: f64,
    pub torque_xy_nm: [f64; 2],
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Touchdown {
    pub t_us: u64,
    pub velocity_mps: [f64; 3],
    pub tilt_rad: f64,
    pub rates_rads: [f64; 3],
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Start {
    Air,
    AirOverGround,
    Ground { roll_pitch_rad: [f64; 2], yaw_rad: f64 },
}

pub trait Backend {
    fn truth(&self) -> &Truth;
    fn step(&mut self, wrench: &Wrench, dt_us: u64) -> &Truth;
}

pub struct NativeBackend {
    mass: f64,
    inertia: Mat3,
    inertia_inv: Mat3,
    truth: Truth,
    plane: bool,
    plane_roll_pitch: [f64; 2],
    touchdown: Option<Touchdown>,
    settle_us: u64,
    settle: Option<Settle>,
}

#[derive(Debug, Clone, Copy)]
struct Settle {
    from: [f64; 4],
    axis: Vec3,
    angle: f64,
    elapsed_us: u64,
}

fn quat_zyx(roll: f64, pitch: f64, yaw: f64) -> [f64; 4] {
    let [roll, pitch, yaw] = [roll, pitch, yaw].map(|a| a * 0.5);
    let qx = [roll.cos(), roll.sin(), 0.0, 0.0];
    let qy = [pitch.cos(), 0.0, pitch.sin(), 0.0];
    let qz = [yaw.cos(), 0.0, 0.0, yaw.sin()];
    let q = quat_mul_quat(qz, quat_mul_quat(qy, qx));
    let sign = if q[0] < 0.0 { -1.0 } else { 1.0 };
    q.map(|x| sign * x)
}

fn rotate_body(q: [f64; 4], axis: Vec3, angle: f64) -> [f64; 4] {
    let (s, c) = (0.5 * angle).sin_cos();
    let r = quat_mul_quat(q, [c, s * axis[0], s * axis[1], s * axis[2]]);
    let len = quat_length_ratio(r);
    let sign = if r[0] < 0.0 { -1.0 } else { 1.0 };
    r.map(|x| sign * x / len)
}

type State = [f64; 13];

impl NativeBackend {
    pub fn new(card: &Card, initial: Truth) -> Result<Self, String> {
        Self::with_start(card, initial, Start::Air)
    }

    pub fn with_start(card: &Card, mut initial: Truth, start: Start) -> Result<Self, String> {
        let mut plane_roll_pitch = [0.0; 2];
        if let Start::Ground { roll_pitch_rad, yaw_rad } = start {
            initial.attitude_quat = quat_zyx(roll_pitch_rad[0], roll_pitch_rad[1], yaw_rad);
            plane_roll_pitch = roll_pitch_rad;
            initial.position_m[2] = 0.0;
            initial.velocity_mps = [0.0; 3];
            initial.rates_rads = [0.0; 3];
            initial.accel_mps2 = [0.0; 3];
            initial.ang_accel_rad_per_s2 = [0.0; 3];
            initial.on_ground = true;
            initial.settling = false;
        }
        let mass = card.mass.mass.v.ok_or("mass.mass is \"ask\", the backend needs a value")?;
        let inertia = card.mass.inertia.v.ok_or("mass.inertia is \"ask\", the backend needs a value")?;
        if (quat_length_ratio(initial.attitude_quat) - 1.0).abs() > 1e-9 {
            return Err(format!("initial attitude {:?} is not a unit quaternion", initial.attitude_quat));
        }
        Ok(NativeBackend {
            mass,
            inertia,
            inertia_inv: mat_inv_any(&inertia),
            truth: initial,
            plane: start != Start::Air,
            plane_roll_pitch,
            touchdown: None,
            settle_us: 0,
            settle: None,
        })
    }

    pub fn with_settle(mut self, settle_s: f64) -> Self {
        self.settle_us = (settle_s * 1e6).round() as u64;
        self
    }

    pub fn set_mass(&mut self, mass_meas: f64) {
        self.mass = mass_meas;
    }

    pub fn touchdown(&self) -> Option<&Touchdown> {
        self.touchdown.as_ref()
    }

    fn settle_from(&self, q: [f64; 4]) -> Option<Settle> {
        if self.settle_us == 0 {
            return None;
        }
        let [w, x, y, z] = q;
        let yaw = (2.0 * (w * z + x * y)).atan2(1.0 - 2.0 * (y * y + z * z));
        let target = quat_zyx(self.plane_roll_pitch[0], self.plane_roll_pitch[1], yaw);
        let mut d = quat_mul_quat([w, -x, -y, -z], target);
        if d[0] < 0.0 {
            d = d.map(|v| -v);
        }
        let s = (d[1] * d[1] + d[2] * d[2] + d[3] * d[3]).sqrt();
        if s == 0.0 {
            return None;
        }
        let angle = 2.0 * s.atan2(d[0]);
        Some(Settle { from: q, axis: [d[1] / s, d[2] / s, d[3] / s], angle, elapsed_us: 0 })
    }

    fn ang_accel(&self, rates: Vec3, torque: Vec3) -> Vec3 {
        let spin = cross_any(rates, mat_vec_any(&self.inertia, rates));
        mat_vec_any(&self.inertia_inv, [torque[0] - spin[0], torque[1] - spin[1], torque[2] - spin[2]])
    }

    fn accel(&self, q: [f64; 4], force: Vec3) -> Vec3 {
        let a = mat_vec_any(&rot_matrix_norm(q), force);
        [a[0] / self.mass, a[1] / self.mass, a[2] / self.mass]
    }

    fn derivative(&self, s: &State, wrench: &Wrench) -> State {
        let q = [s[6], s[7], s[8], s[9]];
        let rates = [s[10], s[11], s[12]];
        let dq = quat_mul_quat(q, [0.0, rates[0], rates[1], rates[2]]);
        let dv = self.accel(q, wrench.force_n);
        let dw = self.ang_accel(rates, wrench.torque_nm);
        [
            s[3], s[4], s[5],
            dv[0], dv[1], dv[2],
            0.5 * dq[0], 0.5 * dq[1], 0.5 * dq[2], 0.5 * dq[3],
            dw[0], dw[1], dw[2],
        ]
    }
}

fn advance(s: &State, k: &State, h: f64) -> State {
    let mut out = *s;
    for i in 0..13 {
        out[i] += k[i] * h;
    }
    out
}

fn hold_reaction(force_ned: Vec3, wrench: &Wrench) -> Reaction {
    Reaction {
        normal_n: force_ned[2],
        torque_xy_nm: [-wrench.torque_nm[0], -wrench.torque_nm[1]],
    }
}

impl Backend for NativeBackend {
    fn truth(&self) -> &Truth {
        &self.truth
    }

    fn step(&mut self, wrench: &Wrench, dt_us: u64) -> &Truth {
        if self.truth.on_ground {
            let force_ned = mat_vec_any(&rot_matrix_norm(self.truth.attitude_quat), wrench.force_n);
            if force_ned[2] >= 0.0 {
                self.truth.t_us += dt_us;
                self.truth.velocity_mps = [0.0; 3];
                self.truth.rates_rads = [0.0; 3];
                self.truth.accel_mps2 = [0.0; 3];
                self.truth.ang_accel_rad_per_s2 = [0.0; 3];
                self.truth.reaction = hold_reaction(force_ned, wrench);
                if let Some(mut st) = self.settle {
                    st.elapsed_us = (st.elapsed_us + dt_us).min(self.settle_us);
                    let fraction = st.elapsed_us as f64 / self.settle_us as f64;
                    self.truth.attitude_quat = rotate_body(st.from, st.axis, st.angle * fraction);
                    if st.elapsed_us < self.settle_us {
                        let rate = st.angle / (self.settle_us as f64 * 1e-6);
                        self.truth.rates_rads = st.axis.map(|a| a * rate);
                        self.settle = Some(st);
                    } else {
                        self.settle = None;
                    }
                }
                self.truth.settling = self.settle.is_some();
                return &self.truth;
            }
            self.settle = None;
            self.truth.on_ground = false;
            self.truth.reaction = Reaction::default();
        }
        let t = &self.truth;
        let s: State = [
            t.position_m[0], t.position_m[1], t.position_m[2],
            t.velocity_mps[0], t.velocity_mps[1], t.velocity_mps[2],
            t.attitude_quat[0], t.attitude_quat[1], t.attitude_quat[2], t.attitude_quat[3],
            t.rates_rads[0], t.rates_rads[1], t.rates_rads[2],
        ];

        let h = dt_us as f64 * 1e-6;
        let k1 = self.derivative(&s, wrench);
        let k2 = self.derivative(&advance(&s, &k1, 0.5 * h), wrench);
        let k3 = self.derivative(&advance(&s, &k2, 0.5 * h), wrench);
        let k4 = self.derivative(&advance(&s, &k3, h), wrench);
        let mut n = s;
        for i in 0..13 {
            n[i] += h / 6.0 * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]);
        }

        let len = quat_length_ratio([n[6], n[7], n[8], n[9]]);
        let sign = if n[6] < 0.0 { -1.0 } else { 1.0 };
        let q = [sign * n[6] / len, sign * n[7] / len, sign * n[8] / len, sign * n[9] / len];
        let rates = [n[10], n[11], n[12]];

        if self.plane && n[2] >= 0.0 {
            let rot = rot_matrix_norm(q);
            self.touchdown = Some(Touchdown {
                t_us: self.truth.t_us + dt_us,
                velocity_mps: [n[3], n[4], n[5]],
                tilt_rad: rot[2][2].clamp(-1.0, 1.0).acos(),
                rates_rads: rates,
            });
            let force_ned = mat_vec_any(&rot, wrench.force_n);
            self.settle = self.settle_from(q);
            let settling = self.settle.is_some();
            self.truth = Truth {
                t_us: self.truth.t_us + dt_us,
                position_m: [n[0], n[1], 0.0],
                velocity_mps: [0.0; 3],
                attitude_quat: q,
                rates_rads: [0.0; 3],
                accel_mps2: [0.0; 3],
                ang_accel_rad_per_s2: [0.0; 3],
                on_ground: true,
                settling,
                reaction: if force_ned[2] >= 0.0 { hold_reaction(force_ned, wrench) } else { Reaction::default() },
            };
            return &self.truth;
        }

        let accel_mps2 = self.accel(q, wrench.force_n);
        let ang_accel_rad_per_s2 = self.ang_accel(rates, wrench.torque_nm);
        self.truth = Truth {
            t_us: self.truth.t_us + dt_us,
            position_m: [n[0], n[1], n[2]],
            velocity_mps: [n[3], n[4], n[5]],
            attitude_quat: q,
            rates_rads: rates,
            accel_mps2,
            ang_accel_rad_per_s2,
            on_ground: false,
            settling: false,
            reaction: Reaction::default(),
        };
        &self.truth
    }
}
