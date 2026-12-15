
use crate::backend::Truth;
use crate::pilot::Report;
use fw_core::dflog::{self, HEAD1, HEAD2, RecordDef};
use fw_flight::imu::ImuReading;
use fw_flight::step::{StepOut, encode_mode, encode_spn, encode_step};
use std::path::Path;

const ID_TRU: u8 = 200;
const ID_ROT: u8 = 201;
const ID_GND: u8 = 203;
const ID_PIL: u8 = 204;

fn char_size(c: char) -> usize {
    match c {
        'Q' => 8,
        'H' => 2,
        'B' => 1,
        'f' => 4,
        _ => panic!("sim-only record: unknown format character {c}"),
    }
}

fn sim_def(type_id: u8, name: &'static str, format: &'static str, columns: &'static str) -> RecordDef {
    let length = 3 + format.chars().map(char_size).sum::<usize>();
    RecordDef { type_id, name, format, columns, length: length as u8 }
}

fn tru_def() -> RecordDef {
    sim_def(ID_TRU, "TRU", "Qfffffffffffff", "TimeUS,PN,PE,PD,VN,VE,VD,Q1,Q2,Q3,Q4,P,Q,R")
}

fn rot_def() -> RecordDef {
    sim_def(ID_ROT, "ROT", "QHHHHffff", "TimeUS,L0,L1,L2,L3,W0,W1,W2,W3")
}

fn gnd_def() -> RecordDef {
    sim_def(ID_GND, "GND", "QBfff", "TimeUS,Gnd,N,TX,TY")
}

fn pil_def() -> RecordDef {
    sim_def(ID_PIL, "PIL", "QBBfffffff", "TimeUS,Ph,Mode,Ref,Thr,I,XR,XP,XIR,XIP")
}

enum Field {
    Q(u64),
    H(u16),
    B(u8),
    F(f32),
}

fn put(out: &mut Vec<u8>, def: &RecordDef, fields: &[Field]) {
    let start = out.len();
    out.extend_from_slice(&[HEAD1, HEAD2, def.type_id]);
    let mut letters = String::new();
    for f in fields {
        match f {
            Field::Q(v) => {
                letters.push('Q');
                out.extend_from_slice(&v.to_le_bytes());
            }
            Field::H(v) => {
                letters.push('H');
                out.extend_from_slice(&v.to_le_bytes());
            }
            Field::B(v) => {
                letters.push('B');
                out.push(*v);
            }
            Field::F(v) => {
                letters.push('f');
                out.extend_from_slice(&v.to_le_bytes());
            }
        }
    }
    assert_eq!(letters, def.format, "{}: fields do not match the format", def.name);
    assert_eq!(out.len() - start, def.length as usize, "{}: length does not match the format", def.name);
}

#[derive(Debug, Default, Clone, Copy)]
pub struct Counts {
    pub msg: u64,
    pub imu: u64,
    pub tru: u64,
    pub rot: u64,
    pub step: u64,
    pub rcs: u64,
    pub gnd: u64,
    pub pil: u64,
    pub nki: u64,
    pub exc: u64,
}

pub struct Log {
    bytes: Vec<u8>,
    pub counts: Counts,
}

impl Log {
    pub fn with_header() -> Log {
        let mut bytes = vec![0u8; dflog::HEADER_SEQUENCE_LEN];
        let n = dflog::write_header(&mut bytes);
        assert_eq!(n, dflog::HEADER_SEQUENCE_LEN);
        for def in [tru_def(), rot_def()] {
            let mut fmt = [0u8; 128];
            let n = dflog::fmt_record(&def, &mut fmt);
            assert!(n > 0, "FMT does not fit its buffer");
            bytes.extend_from_slice(&fmt[..n]);
        }
        Log { bytes, counts: Counts::default() }
    }

    pub fn declare_phase_records(&mut self) {
        for def in [gnd_def(), pil_def()] {
            let mut fmt = [0u8; 128];
            let n = dflog::fmt_record(&def, &mut fmt);
            assert!(n > 0, "FMT does not fit its buffer");
            self.bytes.extend_from_slice(&fmt[..n]);
        }
    }

    fn append(&mut self, buf: &[u8], n: usize) {
        assert!(n > 0, "record does not fit its buffer");
        self.bytes.extend_from_slice(&buf[..n]);
    }

    pub fn msg(&mut self, t_us: u64, text: &str) {
        let mut buf = [0u8; 128];
        let n = dflog::encode_msg(&mut buf, t_us, text.as_bytes());
        self.append(&buf, n);
        self.counts.msg += 1;
    }

    pub fn imu(&mut self, t_us: u64, inst: u8, r: &ImuReading) {
        let mut buf = [0u8; 128];
        let n = dflog::encode_imu(&mut buf, t_us, inst, r.gyro_rads, r.accel_mps2, r.temperature_c, 0, 0);
        self.append(&buf, n);
        self.counts.imu += 1;
    }

    pub fn truth(&mut self, truth: &Truth) {
        let mut fields = vec![Field::Q(truth.t_us)];
        let values = truth
            .position_m
            .into_iter()
            .chain(truth.velocity_mps)
            .chain(truth.attitude_quat)
            .chain(truth.rates_rads);
        fields.extend(values.map(|x| Field::F(x as f32)));
        put(&mut self.bytes, &tru_def(), &fields);
        self.counts.tru += 1;
    }

    pub fn rotors(&mut self, t_us: u64, levels: [u16; 4], speeds_rads: [f64; 4]) {
        let mut fields = vec![Field::Q(t_us)];
        fields.extend(levels.map(Field::H));
        fields.extend(speeds_rads.map(|w| Field::F(w as f32)));
        put(&mut self.bytes, &rot_def(), &fields);
        self.counts.rot += 1;
    }

    pub fn step(&mut self, out: &StepOut) {
        let mut buf = [0u8; 256];
        let n = encode_step(out, &mut buf);
        self.append(&buf, n);
        self.counts.step += 1;
    }

    pub fn mode(&mut self, out: &StepOut) {
        let mut buf = [0u8; 64];
        let n = encode_mode(out, &mut buf);
        self.append(&buf, n);
    }

    pub fn spn(&mut self, out: &StepOut) {
        let mut buf = [0u8; 64];
        let n = encode_spn(out, &mut buf);
        self.append(&buf, n);
    }

    pub fn rc(&mut self, t_us: u64, roll_pitch_throttle_yaw_norm: [f32; 4], arm: bool) {
        let mut buf = [0u8; 128];
        let n = dflog::encode_rcs(&mut buf, t_us, roll_pitch_throttle_yaw_norm, arm);
        self.append(&buf, n);
        self.counts.rcs += 1;
    }

    pub fn exc(&mut self, t_us: u64, l: &fw_flight::excite::ExcLog) {
        let mut buf = [0u8; 64];
        let n = dflog::encode_exc(&mut buf, t_us, l.ax, l.st, l.val_any);
        self.append(&buf, n);
        self.counts.exc += 1;
    }

    pub fn nki(&mut self, t_us: u64, inst: u8, src: u8, inn_meas: f32, var_meas2: f32, ok: u8) {
        let mut buf = [0u8; 64];
        let n = dflog::encode_nki(&mut buf, t_us, inst, src, inn_meas, var_meas2, ok);
        self.append(&buf, n);
        self.counts.nki += 1;
    }

    pub fn ground(&mut self, truth: &Truth) {
        let r = &truth.reaction;
        let fields = [
            Field::Q(truth.t_us),
            Field::B(u8::from(truth.on_ground)),
            Field::F(r.normal_n as f32),
            Field::F(r.torque_xy_nm[0] as f32),
            Field::F(r.torque_xy_nm[1] as f32),
        ];
        put(&mut self.bytes, &gnd_def(), &fields);
        self.counts.gnd += 1;
    }

    pub fn pilot(&mut self, r: &Report) {
        let fields = [
            Field::Q(r.row.t_us),
            Field::B(r.phase as u8),
            Field::B(r.mode),
            Field::F(r.reference_meas as f32),
            Field::F(r.row.throttle_norm),
            Field::F(r.integrator_mps2 as f32),
            Field::F(r.xy_norm[0] as f32),
            Field::F(r.xy_norm[1] as f32),
            Field::F(r.xy_trim_norm[0] as f32),
            Field::F(r.xy_trim_norm[1] as f32),
        ];
        put(&mut self.bytes, &pil_def(), &fields);
        self.counts.pil += 1;
    }

    pub fn write(&self, path: &Path) -> Result<(), String> {
        if let Some(dir) = path.parent().filter(|d| !d.as_os_str().is_empty()) {
            std::fs::create_dir_all(dir).map_err(|e| format!("{}: cannot create: {e}", dir.display()))?;
        }
        std::fs::write(path, &self.bytes).map_err(|e| format!("{}: cannot write: {e}", path.display()))
    }
}
