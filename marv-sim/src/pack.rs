
const SOC: [f64; 12] = [0.0, 0.05, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0];
const CELL_V: [f64; 12] = [3.30, 3.395, 3.672, 3.733, 3.766, 3.796, 3.82, 3.865, 3.925, 3.992, 4.094, 4.15];

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PackParams {
    pub cells_count: f64,
    pub capacity_meas: f64,
    pub r0_meas: f64,
    pub r1_meas: f64,
    pub tau_s: f64,
    pub base_power_meas: f64,
    pub power_coefficient_meas: f64,
    pub v_floor_v: f64,
}

impl Default for PackParams {
    fn default() -> Self {
        PackParams {
            cells_count: 4.0,
            capacity_meas: 2.106,
            r0_meas: 0.0230,
            r1_meas: 0.0179,
            tau_s: 49.4,
            base_power_meas: 37.97,
            power_coefficient_meas: 9.567e-8,
            v_floor_v: 6.0,
        }
    }
}

#[derive(Debug, Clone)]
pub struct Pack {
    p: PackParams,
    soc_frac: f64,
    v_rc: f64,
    current_a: f64,
    terminal_v: f64,
}

pub fn open_circuit_v(p: &PackParams, soc_frac: f64) -> f64 {
    let s = soc_frac.clamp(0.0, 1.0);
    let i = SOC.partition_point(|k| *k <= s).clamp(1, SOC.len() - 1);
    let f = (s - SOC[i - 1]) / (SOC[i] - SOC[i - 1]);
    p.cells_count * (CELL_V[i - 1] + f * (CELL_V[i] - CELL_V[i - 1]))
}

impl Pack {
    pub fn new(p: PackParams, soc_frac: f64) -> Self {
        let terminal_v = open_circuit_v(&p, soc_frac);
        Pack { p, soc_frac, v_rc: 0.0, current_a: 0.0, terminal_v }
    }

    pub fn params(&self) -> &PackParams {
        &self.p
    }

    pub fn terminal_v(&self) -> f64 {
        self.terminal_v
    }

    pub fn current_a(&self) -> f64 {
        self.current_a
    }

    pub fn soc_frac(&self) -> f64 {
        self.soc_frac
    }

    pub fn demand_meas(&self, rotor_speeds_rads: [f64; 4]) -> f64 {
        self.p.base_power_meas + self.p.power_coefficient_meas * rotor_speeds_rads.iter().map(|w| w * w * w).sum::<f64>()
    }

    pub fn step_power_v(&mut self, power_meas: f64, dt_s: f64, ocv_override_v: Option<f64>) -> f64 {
        let i = power_meas / self.terminal_v.max(self.p.v_floor_v);
        self.step_current_v(i, dt_s, ocv_override_v)
    }

    pub fn step_current_v(&mut self, current_a: f64, dt_s: f64, ocv_override_v: Option<f64>) -> f64 {
        let a = (-dt_s / self.p.tau_s).exp();
        self.v_rc = self.v_rc * a + self.p.r1_meas * current_a * (1.0 - a);
        self.soc_frac = (self.soc_frac - current_a * dt_s / 3600.0 / self.p.capacity_meas).max(0.0);
        let ocv = ocv_override_v.unwrap_or_else(|| open_circuit_v(&self.p, self.soc_frac));
        self.current_a = current_a;
        self.terminal_v = ocv - self.p.r0_meas * current_a - self.v_rc;
        self.terminal_v
    }
}
