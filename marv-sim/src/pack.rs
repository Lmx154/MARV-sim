//! The battery pack: open-circuit voltage against state of charge, an ohmic resistance and one slow RC pair.
//! Fitted to the BAT volts and amps of flight logs 314, 316, 344, 349, 281 and 355 (`tools/fit/fit_motor_pack.py pack`); numbers and the data
//! behind them are in `docs/vehicle-model.md`.

/// State-of-charge knots of the per-cell open-circuit table.
const SOC: [f64; 12] = [0.0, 0.05, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0];
/// Open-circuit volts per cell at each knot. The top is the logged rest voltage of a full pack (16.6 V / 4); the knots at
/// 0.05..0.9 are fitted (log 355 runs to the end-of-pack knee; SOC 0 is never reached and stays 3.30).
const CELL_V: [f64; 12] = [3.30, 3.395, 3.672, 3.733, 3.766, 3.796, 3.82, 3.865, 3.925, 3.992, 4.094, 4.15];

/// Pack parameters (4S).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PackParams {
    pub cells: f64,
    /// Effective capacity, A.h (fitted to the integrated BAT current; the real pack may be larger if the current sensor reads low).
    pub capacity_ah: f64,
    /// Ohmic resistance, ohm.
    pub r0: f64,
    /// Slow polarisation resistance, ohm, and its time constant, s.
    pub r1: f64,
    pub tau_s: f64,
    /// Electrical power that is not the rotors (flight computer, sensors), W; and rotor power per sum of w^3, W/(rad/s)^3.
    pub base_power_w: f64,
    pub power_per_w3: f64,
    /// Floor on the terminal voltage in the current solve, V (keeps the sim finite if the demand exceeds the pack).
    pub v_floor: f64,
}

impl Default for PackParams {
    fn default() -> Self {
        PackParams {
            cells: 4.0,
            capacity_ah: 2.106,
            r0: 0.0230,
            r1: 0.0179,
            tau_s: 49.4,
            base_power_w: 37.97,
            power_per_w3: 9.567e-8,
            v_floor: 6.0,
        }
    }
}

/// The pack state. `step_power` is for the plant; `step_current` replays a logged current.
#[derive(Debug, Clone)]
pub struct Pack {
    p: PackParams,
    soc: f64,
    v_rc: f64,
    current_a: f64,
    volts: f64,
}

/// Open-circuit volts of the whole pack at state of charge `soc` (0..1).
pub fn open_circuit_volts(p: &PackParams, soc: f64) -> f64 {
    let s = soc.clamp(0.0, 1.0);
    let i = SOC.partition_point(|k| *k <= s).clamp(1, SOC.len() - 1);
    let f = (s - SOC[i - 1]) / (SOC[i] - SOC[i - 1]);
    p.cells * (CELL_V[i - 1] + f * (CELL_V[i] - CELL_V[i - 1]))
}

impl Pack {
    /// A pack at state of charge `soc`, at rest.
    pub fn new(p: PackParams, soc: f64) -> Self {
        let volts = open_circuit_volts(&p, soc);
        Pack { p, soc, v_rc: 0.0, current_a: 0.0, volts }
    }

    pub fn params(&self) -> &PackParams {
        &self.p
    }

    /// Terminal volts after the last step.
    pub fn volts(&self) -> f64 {
        self.volts
    }

    pub fn current_a(&self) -> f64 {
        self.current_a
    }

    pub fn soc(&self) -> f64 {
        self.soc
    }

    /// Electrical power the rotors and the electronics draw, W.
    pub fn demand_w(&self, rotor_speeds_rads: [f64; 4]) -> f64 {
        self.p.base_power_w + self.p.power_per_w3 * rotor_speeds_rads.iter().map(|w| w * w * w).sum::<f64>()
    }

    /// One step drawing `power_w`. The current is solved against the terminal voltage of the previous step (one tick of lag;
    /// the rotors' own lag is 45 ms). `ocv_override` replaces the state-of-charge curve with a scripted rest voltage (a
    /// scenario's `battery.volts`); the state of charge still integrates.
    pub fn step_power(&mut self, power_w: f64, dt_s: f64, ocv_override: Option<f64>) -> f64 {
        let i = power_w / self.volts.max(self.p.v_floor);
        self.step_current(i, dt_s, ocv_override)
    }

    /// One step drawing `current_a`; returns the terminal volts.
    pub fn step_current(&mut self, current_a: f64, dt_s: f64, ocv_override: Option<f64>) -> f64 {
        let a = (-dt_s / self.p.tau_s).exp();
        self.v_rc = self.v_rc * a + self.p.r1 * current_a * (1.0 - a);
        self.soc = (self.soc - current_a * dt_s / 3600.0 / self.p.capacity_ah).max(0.0);
        let ocv = ocv_override.unwrap_or_else(|| open_circuit_volts(&self.p, self.soc));
        self.current_a = current_a;
        self.volts = ocv - self.p.r0 * current_a - self.v_rc;
        self.volts
    }
}
