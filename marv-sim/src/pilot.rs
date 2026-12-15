
use crate::backend::Truth;
use crate::scenario::{Phase, PhaseEnd, PilotParams, RcRow, Throttle};
use marv_card::{Card, Env};
use std::collections::VecDeque;

pub const REPORT_US: u64 = 4000;

const ANGLE_MAX_RAD: f64 = 30.0 * std::f64::consts::PI / 180.0;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PilotView {
    pub height_m: f64,
    pub climb_mps: f64,
    pub v_heading_mps: [f64; 2],
    pub on_ground: bool,
    pub touched: bool,
    pub heading_rad: f64,
}

impl PilotView {
    pub fn see(truth: &Truth, touched_since: bool) -> PilotView {
        let [w, x, y, z] = truth.attitude_quat;
        let yaw = (2.0 * (w * z + x * y)).atan2(1.0 - 2.0 * (y * y + z * z));
        let [vn, ve, vd] = truth.velocity_mps;
        PilotView {
            height_m: -truth.position_m[2],
            climb_mps: -vd,
            v_heading_mps: [vn * yaw.cos() + ve * yaw.sin(), -vn * yaw.sin() + ve * yaw.cos()],
            on_ground: truth.on_ground,
            touched: touched_since || truth.on_ground,
            heading_rad: yaw,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Ending {
    Time,
    Event,
    Timeout,
}

#[derive(Debug, Clone, PartialEq)]
pub struct PhaseRun {
    pub name: String,
    pub start_us: u64,
    pub end: Option<(u64, Ending)>,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Report {
    pub row: RcRow,
    pub phase: usize,
    pub mode: u8,
    pub reference_meas: f64,
    pub integrator_mps2: f64,
    pub xy_norm: [f64; 2],
    pub xy_trim_norm: [f64; 2],
    pub thrust_ratio: f64,
}

const SWITCH_I_MAX_G: f64 = 0.5;

pub fn ratio_to_stick_norm(c_ratio: f64, full_ratio: f64) -> f64 {
    if c_ratio <= 1.0 { c_ratio / 2.0 } else { 0.5 + (c_ratio - 1.0) / (2.0 * (full_ratio - 1.0)) }
}

pub fn stick_to_ratio(u_norm: f64, full_ratio: f64) -> f64 {
    if u_norm <= 0.5 { 2.0 * u_norm } else { 1.0 + (2.0 * u_norm - 1.0) * (full_ratio - 1.0) }
}

pub struct Pilot {
    p: PilotParams,
    phases: Vec<Phase>,
    gravity: f64,
    full: f64,
    delay_reports: usize,
    seen: VecDeque<PilotView>,
    index: usize,
    start_us: u64,
    arm: bool,
    mode: fw_core::rc::Switch3,
    mission: bool,
    sticks: [f64; 4],
    integrator: f64,
    xy_int: [f64; 2],
    last_heading: Option<f64>,
    c_lift: Option<f64>,
    switch_ratio: Option<f64>,
    timeline: Vec<PhaseRun>,
}

impl Pilot {
    pub fn new(card: &Card, env: &Env, p: PilotParams, phases: Vec<Phase>) -> Result<Pilot, String> {
        let mass = card.mass.mass.v.ok_or("mass.mass is \"ask\"")?;
        let g = env.gravity.v.ok_or("gravity.g is \"ask\"")?;
        let k = card.propulsion.thrust_coefficient.v.ok_or("propulsion.thrust_coefficient is \"ask\"")?;
        let w_max = card.propulsion.max_rotor_speed.v.ok_or("propulsion.max_rotor_speed is \"ask\"")?;
        let full = p.stick_thrust_max_g.min(4.0 * k * w_max * w_max / (mass * g));
        if full <= 1.0 {
            return Err(format!("pilot: the stick's full collective {full} x m g must be above m g"));
        }
        let first = phases.first().ok_or("pilot: no phases")?;
        let timeline = vec![PhaseRun { name: first.name.clone(), start_us: 0, end: None }];
        let arm = first.arm.unwrap_or(false);
        let mode = first.mode.unwrap_or(fw_core::rc::Switch3::Low);
        let mission = first.mission.unwrap_or(false);
        Ok(Pilot {
            delay_reports: (p.delay_s * 1e6 / REPORT_US as f64).round() as usize,
            p,
            phases,
            gravity: g,
            full,
            seen: VecDeque::new(),
            index: 0,
            start_us: 0,
            arm,
            mode,
            mission,
            sticks: [0.0; 4],
            integrator: 0.0,
            xy_int: [0.0; 2],
            last_heading: None,
            c_lift: None,
            switch_ratio: None,
            timeline,
        })
    }

    pub fn full_ratio(&self) -> f64 {
        self.full
    }

    pub fn c_lift_ratio(&self) -> Option<f64> {
        self.c_lift
    }

    pub fn at_switch_ratio(&self) -> Option<f64> {
        self.switch_ratio
    }

    pub fn timeline(&self) -> &[PhaseRun] {
        &self.timeline
    }

    fn v_ref(&self, throttle: Throttle, v: &PilotView) -> f64 {
        match throttle {
            Throttle::Height { height_m: h } => (self.p.k_h_per_s * (h - v.height_m)).clamp(-self.p.v_dn_mps, self.p.v_up_mps),
            Throttle::Descend { descend_mps: s } => -s,
            Throttle::Zero | Throttle::Ramp | Throttle::Fixed { .. } => 0.0,
        }
    }

    fn accel_max(&self) -> f64 {
        self.p.accel_max_g * self.gravity
    }

    fn enter(&mut self, i: usize, now_us: u64) {
        let was = self.phases[self.index].throttle;
        self.index = i;
        self.start_us = now_us;
        let Some(ph) = self.phases.get(i) else { return };
        self.timeline.push(PhaseRun { name: ph.name.clone(), start_us: now_us, end: None });
        self.arm = ph.arm.unwrap_or(self.arm);
        self.mode = ph.mode.unwrap_or(self.mode);
        self.mission = ph.mission.unwrap_or(self.mission);
        if was == Throttle::Ramp && matches!(ph.throttle, Throttle::Height { .. } | Throttle::Descend { .. }) {
            let now = stick_to_ratio(self.sticks[2], self.full);
            self.switch_ratio = Some(now);
            let c_lift = self.c_lift.unwrap_or(now);
            let bound = SWITCH_I_MAX_G * self.gravity;
            self.integrator = (self.gravity * (c_lift - 1.0)).clamp(-bound, bound);
        }
    }

    pub fn index(&self) -> usize {
        self.index
    }

    pub fn end_phase(&mut self, now_us: u64) {
        if self.index < self.phases.len() {
            self.timeline[self.index].end = Some((now_us, Ending::Event));
            self.enter(self.index + 1, now_us);
        }
    }

    pub fn report(&mut self, now_us: u64, view: PilotView) -> Option<Report> {
        self.seen.push_back(view);
        if self.seen.len() > self.delay_reports + 1 {
            self.seen.pop_front();
        }
        let v = self.seen[0];
        while let Some(ph) = self.phases.get(self.index) {
            let elapsed = now_us - self.start_us;
            let event = |timeout_us: u64, seen: bool| {
                if seen {
                    Some(Ending::Event)
                } else if elapsed >= timeout_us {
                    Some(Ending::Timeout)
                } else {
                    None
                }
            };
            let ending = match ph.end {
                PhaseEnd::After { us } => (elapsed >= us).then_some(Ending::Time),
                PhaseEnd::Airborne { timeout_us } => event(timeout_us, v.height_m >= self.p.airborne_m),
                PhaseEnd::Below { below_m, timeout_us } => event(timeout_us, v.height_m < below_m),
                PhaseEnd::Landed { timeout_us } => event(timeout_us, v.touched),
            };
            let Some(ending) = ending else { break };
            self.timeline[self.index].end = Some((now_us, ending));
            self.enter(self.index + 1, now_us);
        }
        let ph = self.phases.get(self.index)?.clone();

        let dt = REPORT_US as f64 * 1e-6;
        let elapsed_s = (now_us - self.start_us) as f64 * 1e-6;
        let (mode, reference_meas, target) = match ph.throttle {
            Throttle::Zero => (0, 0.0, 0.0),
            Throttle::Fixed { throttle_norm: u } => (0, 0.0, u),
            Throttle::Ramp => (1, 0.0, self.p.ramp_stick_per_s * elapsed_s),
            Throttle::Height { .. } | Throttle::Descend { .. } => {
                let v_ref = self.v_ref(ph.throttle, &v);
                let e = v_ref - v.climb_mps;
                let a = (self.p.k_v * e).clamp(-self.accel_max(), self.accel_max()) + self.integrator;
                if self.sticks[2] > 0.0 && self.sticks[2] < 1.0 {
                    self.integrator += self.p.k_i_per_s * e * dt;
                }
                let reference = if let Throttle::Height { height_m: h } = ph.throttle { (2, h) } else { (3, v_ref) };
                (reference.0, reference.1, ratio_to_stick_norm(1.0 + a / self.gravity, self.full))
            }
        };
        let d = self.last_heading.map_or(0.0, |h| v.heading_rad - h);
        self.last_heading = Some(v.heading_rad);
        let [right, fwd] = self.xy_int;
        let (sd, cd) = d.sin_cos();
        self.xy_int = [-fwd * sd + right * cd, fwd * cd + right * sd];
        let k = self.gravity * ANGLE_MAX_RAD;
        let xy_trim_norm = self.xy_int.map(|i| -self.p.xy_ki_per_s * i / k);
        let xy_norm = if ph.xy_hold {
            let [fwd, right] = v.v_heading_mps;
            let c = [-self.p.xy_k * right / k + xy_trim_norm[0], -self.p.xy_k * fwd / k + xy_trim_norm[1]];
            let n = (c[0] * c[0] + c[1] * c[1]).sqrt();
            if n > self.p.xy_stick_max_norm {
                c.map(|x| x * self.p.xy_stick_max_norm / n)
            } else {
                self.xy_int[0] += right * dt;
                self.xy_int[1] += fwd * dt;
                c
            }
        } else {
            [0.0; 2]
        };
        let targets = [f64::from(ph.roll_norm) + xy_norm[0], f64::from(ph.pitch_norm) + xy_norm[1], target, f64::from(ph.yaw_norm)];
        let step = self.p.stick_rate_per_s * dt;
        for (i, t) in targets.into_iter().enumerate() {
            let lo = if i == 2 { 0.0 } else { -1.0 };
            self.sticks[i] = (self.sticks[i] + (t - self.sticks[i]).clamp(-step, step)).clamp(lo, 1.0);
        }
        if self.c_lift.is_none() && !v.on_ground {
            self.c_lift = Some(stick_to_ratio(self.sticks[2], self.full));
        }
        let [roll, pitch, throttle, yaw] = self.sticks.map(|x| x as f32);
        Some(Report {
            row: RcRow { t_us: now_us, roll_norm: roll, pitch_norm: pitch, yaw_norm: yaw, throttle_norm: throttle, arm: self.arm, mode: self.mode, mission: self.mission, excite: false },
            phase: self.index,
            mode,
            reference_meas,
            integrator_mps2: self.integrator,
            xy_norm,
            xy_trim_norm,
            thrust_ratio: stick_to_ratio(self.sticks[2], self.full),
        })
    }
}
