"""Phase 3 synthesis (P3-B): the 21 gains of the firmware's CascadedPid from a vehicle model and a short spec.

  python3 -I tools/fit/synthesize.py (--card marv-card/marv.toml | --model <identify.json>) [--spec <spec.toml>]
                                     [--out <params.txt>] [--report <file>] [--firmware <MARV-V2-firmware>] [--no-notch]
                                     [--derive]
  python3 -I tools/fit/synthesize.py --self-test

Model per torque axis (PN-1b, tools/fit/identify.py): torque demand -> held one step -> delay Td -> lag 1/(tau s + 1) ->
angular acceleration b; vertically the same with the thrust gain g [1/kg] times the controller's mass reference. --card derives
it from the card: b = 1/J, tau = mean of the up and down time constants, Td = the card's IMU latency plus the measured command
delay CMD_DELAY_S, g = 1/mass. --model reads the identifier's JSON (axes.<roll|pitch|yaw>.{b,tau,Td}, axes.thrust.g and its
tau and Td or tau_td_from, step_s).

Loops, in this order, each on the closed loop below it, with the firmware's structure (crates/fw-flight/src/flight_critical/
control/pid.rs): rate PID per axis (P and I on the error, D on the measured rate through the ATC_RAT_FLTD PT1, the measured rate
is the estimator's ins_gyro_lpf_hz PT1 then the rotor notch), attitude P (roll-pitch and yaw), vertical velocity PI then
altitude P, horizontal velocity PI then position P. Every element is the firmware's discrete form at the step; the plant is
discretised exactly (zero-order hold, fractional delay). Margins come from the loop broken at that loop's output with the loops
below closed and those above open; stability from the eigenvalues of the closed loop.

The spec (SPEC and SPEC_TEXT below, or --spec, a TOML file with some of the same keys) is eleven numbers; synthesize() turns
it into gains. --derive re-derives its six bandwidths on the given model: each is the value at which its loops have the phase
margin a 10 % step overshoot allows (steps.toml) plus PN-1's 5 deg. The file (NAME,VALUE lines, the ground station's and
marv-run --params' format) is written only when every loop on the given model, and each axis with all its loops closed, has at
least 30 deg and 6 dB and is stable, every gain is inside the firmware's range and the ratio rule holds (Gains::in_range,
Gains::ratios_ok, numbers read from the firmware's tuning.rs); otherwise the tool says which spec to change and exits 1. The
ATC_RAT_*_IMAX and PSC_VELZ_IMAX rows are authority limits and keep the firmware's defaults. Exit 2: usage or input error.
"""
import argparse
import json
import os
import re
import sys
import tomllib

import numpy as np
from scipy.linalg import expm

G = 9.80665
PM_MIN_DEG, GM_MIN_DB = 30.0, 6.0
CMD_DELAY_S = 0.40e-3
STEP_S = 1.25e-3
HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))

SPEC = {
    'rate_bw': 1.7,
    'yaw_bw': 0.43,
    'rate_lead': 1.0,
    'fltd_hz': 20.0,
    'rate_i': 0.032,
    'yaw_i': 0.011,
    'att_bw': 0.20,
    'vel_bw': 0.37,
    'pos_bw': 0.45,
    'velz_bw': 0.37,
    'vel_i': 0.10,
}
SPEC_TEXT = {
    'rate_bw': 'roll and pitch rate crossover x (tau + Td)',
    'yaw_bw': 'yaw rate crossover x (tau + Td)',
    'rate_lead': '(D/P + 1/(2 pi FLTD)) / tau: 1 puts the PD zero on the motor-lag pole',
    'fltd_hz': 'ATC_RAT_FLTD [Hz]',
    'rate_i': 'roll and pitch rate I/P / rate crossover',
    'yaw_i': 'yaw rate I/P / yaw rate crossover',
    'att_bw': 'attitude crossover / rate crossover (roll-pitch and yaw)',
    'vel_bw': 'horizontal velocity crossover / attitude crossover',
    'pos_bw': 'position crossover / velocity crossover (horizontal and vertical)',
    'velz_bw': 'vertical velocity crossover x (tau + Td) of the thrust path',
    'vel_i': 'velocity I/P / velocity crossover (horizontal and vertical)',
}
OVERSHOOT_PCT = 10.0
PHASE_TOL_DEG = 5.0


def firmware_tables(fw):
    """GAIN_NAMES, Tuning::DEFAULT's 21 gains, Gains::MIN and MAX, the two ratios and the filter settings, read from the
    firmware's tuning.rs (and GRAVITY_MPS2 from fw-core), so the checks are the firmware's numbers."""
    src = open(os.path.join(fw, 'crates/fw-flight/src/flight_critical/control/tuning.rs')).read()
    calib = open(os.path.join(fw, 'crates/fw-core/src/calib.rs')).read()
    grav = float(re.search(r'pub const GRAVITY_MPS2: f32 = ([0-9.e_]+);', calib).group(1).replace('_', ''))
    names = re.findall(r'"([A-Z_]+)"', re.search(r'pub const GAIN_NAMES: \[&str; GAIN_COUNT\] = \[(.*?)\];', src, re.S).group(1))

    def arr(which):
        body = re.search(r'pub const %s: Gains = Gains \{ values_any: \[(.*?)\] \};' % which, src, re.S).group(1)
        return [float(v) for v in re.findall(r'-?[0-9][0-9._e-]*', body)]

    dflt = re.search(r'pub const DEFAULT: Tuning = Tuning \{(.*?)\n    \};', src, re.S).group(1)

    def field(name):
        v = re.search(r'\b%s: (.*?),\n' % name, dflt).group(1).strip()
        if v == 'GRAVITY_MPS2':
            return grav
        if v.startswith('['):
            return [float(x) for x in v.strip('[]').split(',')]
        m = re.fullmatch(r'([0-9.e_-]+)_f32\.to_radians\(\)', v)
        if m:
            return np.radians(float(m.group(1)))
        return float(v.replace('_', ''))

    p, i, d, m = (field(n) for n in ('atc_rat_p_nm_per_rads', 'atc_rat_i_nm_per_rad', 'atc_rat_d_nm_per_rads2', 'atc_rat_imax_nm'))
    default = [field('atc_ang_rp_p_per_s'), field('atc_ang_yaw_p_per_s'), *p, *i, d[0], d[1], *m, field('atc_rat_fltd_hz'),
               field('psc_posz_p_per_s'), field('psc_velz_p_per_s'), field('psc_velz_i_per_s2'), field('psc_velz_imax_mps2'),
               field('psc_posxy_p_per_s'), field('psc_velxy_p_per_s'), field('psc_velxy_i_per_s2')]
    ratio = {k: float(re.search(r'pub const %s: f32 = ([0-9.]+);' % k, src).group(1))
             for k in ('POS_P_TO_VEL_P_MAX_RATIO', 'VEL_I_TO_VEL_P_MAX_RATIO')}
    tables = {'names': names, 'default': default, 'min': arr('MIN'), 'max': arr('MAX'), 'ratio': ratio, 'gravity': grav,
              'yaw_d': d[2]}
    for k in ('ins_gyro_lpf_hz', 'notch_harmonics', 'notch_q_ratio', 'notch_min_hz', 'notch_fade_hz', 'notch_max_fs_frac',
              'rate_p_lpf_hz', 'angle_max_rad'):
        tables[k] = field(k)
    if not (len(names) == len(tables['default']) == len(tables['min']) == len(tables['max']) == 21):
        raise ValueError('tuning.rs: expected 21 gains, read %d names, %d defaults, %d MIN, %d MAX'
                         % (len(names), len(tables['default']), len(tables['min']), len(tables['max'])))
    return tables


def f32(v):
    return float(np.float32(v))


def range_and_ratio(fw, values):
    """Gains::in_range and Gains::ratios_ok of tuning.rs on the values as f32 (the firmware's comparisons, in its order)."""
    v = [np.float32(x) for x in values]
    lo = [np.float32(x) for x in fw['min']]
    hi = [np.float32(x) for x in fw['max']]
    out = [fw['names'][k] for k in range(21) if not (lo[k] <= v[k] <= hi[k])]
    rp, ri = np.float32(fw['ratio']['POS_P_TO_VEL_P_MAX_RATIO']), np.float32(fw['ratio']['VEL_I_TO_VEL_P_MAX_RATIO'])
    posz_p, velz_p, velz_i, _, posxy_p, velxy_p, velxy_i = v[14:]
    rules = [('PSC_POSZ_P <= %g x PSC_VELZ_P' % rp, posz_p <= np.float32(rp * velz_p)),
             ('PSC_VELZ_I <= %g x PSC_VELZ_P' % ri, velz_i <= np.float32(ri * velz_p)),
             ('PSC_POSXY_P <= %g x PSC_VELXY_P' % rp, posxy_p <= np.float32(rp * velxy_p)),
             ('PSC_VELXY_I <= %g x PSC_VELXY_P' % ri, velxy_i <= np.float32(ri * velxy_p))]
    return out, [r for r, ok in rules if not ok]


def card_model(path):
    c = tomllib.load(open(path, 'rb'))
    j = np.diag(np.array(c['mass']['inertia']['v']))
    pr = c['propulsion']
    tau = (pr['time_constant_up']['v'] + pr['time_constant_down']['v']) / 2
    td = c['imu1']['latency']['v'] + CMD_DELAY_S
    m = c['mass']['mass']['v']
    ax = {n: {'b': (1 / j[k], 0.0), 'tau': (tau, 0.0), 'Td': (td, 0.0)} for k, n in enumerate(('roll', 'pitch', 'yaw'))}
    ax['thrust'] = {'g': (1 / m, 0.0), 'tau': (tau, 0.0), 'Td': (td, 0.0)}
    return {'axes': ax, 'step_s': STEP_S, 'mass_ref': m, 'kf': pr['thrust_coefficient']['v'], 'source': 'card ' + path}


def json_model(path, card):
    doc = json.load(open(path))
    axes = doc.get('axes', doc)

    def q(entry, key):
        v = entry[key]
        return (float(v['value']), float(v.get('se', 0.0))) if isinstance(v, dict) else (float(v), 0.0)

    ax = {}
    for n in ('roll', 'pitch', 'yaw'):
        e = axes[n]
        if e.get('cannot_estimate'):
            raise ValueError('%s: the identifier could not estimate %s' % (n, e['cannot_estimate']))
        ax[n] = {'b': q(e, 'b'), 'tau': q(e, 'tau'), 'Td': q(e, 'Td')}
    t = axes['thrust'] if 'thrust' in axes else {'g': doc['g']}
    th = {'g': q(t, 'g')}
    if 'tau' in t and 'Td' in t:
        th.update(tau=q(t, 'tau'), Td=q(t, 'Td'))
    elif 'tau_td_from' in t:
        th.update(tau=(float(t['tau_td_from']['tau']), 0.0), Td=(float(t['tau_td_from']['Td']), 0.0))
    else:
        th.update(tau=tuple(np.mean([ax['roll']['tau'], ax['pitch']['tau']], 0)), Td=tuple(np.mean([ax['roll']['Td'], ax['pitch']['Td']], 0)))
    base = card_model(card)
    return {'axes': {**ax, 'thrust': th}, 'step_s': float(doc.get('step_s', STEP_S)), 'mass_ref': base['mass_ref'],
            'kf': base['kf'], 'source': 'model ' + path}


def plant_value(model, axis, scale=None):
    """(b or g, tau, Td) of one axis; scale = {'b': x, 'tau': s, 'Td': s} in standard errors, or a 'perturb' tuple."""
    a = model['axes'][axis]
    k = 'g' if axis == 'thrust' else 'b'
    out = [a[k][0], a['tau'][0], a['Td'][0]]
    if scale:
        for i, n in enumerate((k, 'tau', 'Td')):
            out[i] += scale.get(n, 0.0) * a[n][1]
    return out


def zoh(a, b, t):
    n = a.shape[0]
    m = np.zeros((n + 1, n + 1))
    m[:n, :n], m[:n, n] = a * t, b * t
    e = expm(m)
    return e[:n, :n], e[:n, n]


class Plant:
    """Continuous chain lag -> integrators, sampled every T with the input held and delayed by Td (exact)."""

    def __init__(self, gain, tau, td, n, T, horizontal=False):
        a = np.zeros((n, n))
        a[0, 0] = -1 / tau
        b = np.zeros(n)
        b[0] = gain / tau
        for k in range(1, n):
            a[k, k - 1] = G if (horizontal and k == 3) else 1.0
        td = max(td, 0.0)
        self.d = int(np.floor(td / T + 1e-12))
        delta = td - self.d * T
        self.phi, _ = zoh(a, b, T)
        phi_b, self.gam_b = zoh(a, b, T - delta)
        _, gam_d = zoh(a, b, delta) if delta > 0 else (None, np.zeros(n))
        self.gam_a = phi_b @ gam_d
        self.n = n
        self.a, self.b = a, b


def pt1_alpha(hz, T):
    return T / (T + 1 / (2 * np.pi * hz))


def notch_stages(fw, f1_hz, fs):
    """(b0, b1, a2, w) of every stage the firmware runs on one axis (notch.rs: harmonics x four lines, one rotor speed)."""
    if f1_hz is None:
        return []
    out = []
    max_hz = fw['notch_max_fs_frac'] * fs
    for h in range(1, int(fw['notch_harmonics']) + 1):
        fc = h * f1_hz
        w = min(max((fc - fw['notch_min_hz']) / fw['notch_fade_hz'], 0.0), 1.0)
        f = min(max(fc, fw['notch_min_hz']), max_hz)
        if fc >= max_hz:
            f = max_hz
        w0 = 2 * np.pi * f / fs
        alpha = np.sin(w0) / (2 * fw['notch_q_ratio'])
        inv = 1 / (1 + alpha)
        out += [(inv, -2 * np.cos(w0) * inv, (1 - alpha) * inv, w)] * 4
    return out


class Loop:
    """One axis family as a linear discrete system. kind 'rp' (roll or pitch with the horizontal loops), 'yaw', 'z'.
    level: how many loops are closed (rp: 1 rate, 2 +attitude, 3 +velocity, 4 +position; yaw: 1, 2; z: 1 velocity, 2 +altitude).
    brk: the signal the loop is broken at (None: closed)."""

    def __init__(self, kind, g, plant_par, T, fw, stages, level, brk):
        self.kind, self.g, self.T, self.level, self.brk = kind, g, T, level, brk
        gain, tau, td = plant_par
        n = {'rp': 1 + level, 'yaw': 1 + level, 'z': 1 + level}[kind]
        self.p = Plant(gain, tau, td, n, T, horizontal=(kind == 'rp'))
        self.stages = stages if kind != 'z' else []
        self.a60 = pt1_alpha(fw['ins_gyro_lpf_hz'], T)
        self.ad = pt1_alpha(g['fltd'], T) if kind != 'z' else 0.0
        self.lay = {}
        k = 0
        for name, size in (('x', n), ('buf', self.p.d + 1), ('y60', 1 if kind != 'z' else 0), ('notch', 4 * len(self.stages)),
                           ('m', 1 if kind != 'z' else 0), ('ir', 1 if kind != 'z' else 0),
                           ('iv', 1 if (kind == 'rp' and level >= 3) or kind == 'z' else 0)):
            self.lay[name] = slice(k, k + size)
            k += size
        self.size = k

    def step(self, s, w):
        g, T, L = self.g, self.T, self.lay
        s2 = np.array(s, dtype=float)
        x = s[L['x']]
        y = 0.0
        if self.kind == 'z':
            v = x[1]
            vsp = -g['posz'] * x[2] if self.level >= 2 else 0.0
            if self.brk == 'vsp':
                y, vsp = vsp, w
            e = vsp - v
            iv = s[L['iv']][0]
            u = g['velz'] * e + iv
            s2[L['iv']] = iv + g['velz_i'] * e * T
            if self.brk == 'ad':
                y, u = u, w
        else:
            w_rate = x[1]
            r = 0.0
            if self.level >= 2:
                thsp = 0.0
                if self.kind == 'rp' and self.level >= 3:
                    vsp = -g['posxy'] * x[4] if self.level >= 4 else 0.0
                    if self.brk == 'vsp':
                        y, vsp = vsp, w
                    e = vsp - x[3]
                    iv = s[L['iv']][0]
                    thsp = (g['velxy'] * e + iv) / G
                    s2[L['iv']] = iv + g['velxy_i'] * e * T
                    if self.brk == 'thsp':
                        y, thsp = thsp, w
                r = g['ang'] * (thsp - x[2])
                if self.brk == 'r':
                    y, r = r, w
            y60 = s[L['y60']][0] + self.a60 * (w_rate - s[L['y60']][0])
            s2[L['y60']] = y60
            v = y60
            ns = s[L['notch']].reshape(-1, 4) if self.stages else []
            nn = s2[L['notch']].reshape(-1, 4) if self.stages else []
            for k, (b0, b1, a2, wf) in enumerate(self.stages):
                x1, x2, y1, y2 = ns[k]
                yy = b0 * v + b1 * x1 + b0 * x2 - b1 * y1 - a2 * y2
                nn[k] = (v, x1, yy, y1)
                v = v + wf * (yy - v)
            if self.stages:
                s2[L['notch']] = nn.ravel()
            m_old = s[L['m']][0]
            m = m_old + self.ad * (v - m_old)
            s2[L['m']] = m
            dterm = -g['kd'] * (m - m_old) / T
            err = r - v
            ir = s[L['ir']][0] + g['ki'] * err * T
            s2[L['ir']] = ir
            u = g['kp'] * err + ir + dterm
            if self.brk == 'u':
                y, u = u, w
        buf = s[L['buf']]
        d = self.p.d
        now = u if d == 0 else buf[d - 1]
        s2[L['x']] = self.p.phi @ x + self.p.gam_b * now + self.p.gam_a * buf[d]
        s2[L['buf']] = np.r_[u, buf[:d]]
        return s2, y

    def matrices(self):
        n = self.size
        a, c = np.zeros((n, n)), np.zeros(n)
        for k in range(n):
            e = np.zeros(n)
            e[k] = 1.0
            a[:, k], c[k] = self.step(e, 0.0)
        b, dd = self.step(np.zeros(n), 1.0)
        return a, b, c, dd


def loop_response(loop, w):
    """L(e^{jwT}) = -(c (zI - A)^-1 b + d), the return ratio at the break (positive for negative feedback)."""
    a, b, c, d = loop.matrices()
    lam, vec = np.linalg.eig(a)
    z = np.exp(1j * np.asarray(w) * loop.T)
    if np.linalg.cond(vec) < 1e8:
        cb, vb = c @ vec, np.linalg.solve(vec, b)
        return -((cb * vb)[None, :] / (z[:, None] - lam[None, :])).sum(1) - d
    eye = np.eye(a.shape[0])
    out = []
    for k in range(0, len(z), 500):
        m = z[k:k + 500, None, None] * eye[None] - a[None]
        out.append(-(np.linalg.solve(m, np.broadcast_to(b, (len(m), len(b)))[..., None])[..., 0] @ c) - d)
    return np.concatenate(out)


def closed_radius(loop):
    a, b, c, d = loop.matrices()
    acl = a + np.outer(b, c) / (1 - d)
    return float(np.max(np.abs(np.linalg.eigvals(acl))))


def margins(w, l):
    """Crossover (last |L| = 1 crossing), phase margin (smallest over the crossings), gain margin (smallest over the -180
    crossings with |L| < 1), and the frequency of that gain margin."""
    mag = np.abs(l)
    ph = np.degrees(np.unwrap(np.angle(l)))
    cross = np.flatnonzero((mag[:-1] >= 1) & (mag[1:] < 1) | (mag[:-1] < 1) & (mag[1:] >= 1))
    pm, wc = np.inf, np.nan
    for i in cross:
        f = np.log(mag[i]) / (np.log(mag[i]) - np.log(mag[i + 1]))
        p = ph[i] + f * (ph[i + 1] - ph[i])
        wi = np.exp(np.log(w[i]) + f * (np.log(w[i + 1]) - np.log(w[i])))
        pm_i = (p + 180.0) % 360.0
        pm_i = pm_i - 360.0 if pm_i > 180 else pm_i
        if pm_i < pm:
            pm = pm_i
        if mag[i] >= 1:
            wc = wi
    gm, wg = np.inf, np.nan
    lvl = (ph + 180.0) / 360.0
    for i in np.flatnonzero(np.floor(lvl[:-1]) != np.floor(lvl[1:])):
        t = np.floor(max(lvl[i], lvl[i + 1]))
        f = (t - lvl[i]) / (lvl[i + 1] - lvl[i])
        m = np.exp(np.log(mag[i]) + f * (np.log(mag[i + 1]) - np.log(mag[i])))
        if m < 1 and -20 * np.log10(m) < gm:
            gm = -20 * np.log10(m)
            wg = np.exp(np.log(w[i]) + f * (np.log(w[i + 1]) - np.log(w[i])))
    return {'wc': float(wc), 'pm': float(pm), 'gm': float(gm), 'wg': float(wg)}


AXES = ('roll', 'pitch', 'yaw')
W_GRID = 1500


def rotor_hz(model, kf_scale=1.0):
    """Hover rotor speed [Hz] for the notch: per-motor thrust W/4 = kF w^2 with g = (kF/kF_card)/m, so w^2 = G/(4 kF_card g)."""
    g = model['axes']['thrust']['g'][0] * kf_scale
    return float(np.sqrt(G / (4 * model['kf'] * g)) / (2 * np.pi))


def axis_gains(v, axis):
    k = AXES.index(axis) if axis in AXES else None
    if axis == 'thrust':
        return {'velz': v[15], 'velz_i': v[16], 'posz': v[14]}
    return {'kp': v[2 + k], 'ki': v[5 + k], 'kd': v[8 + k] if k < 2 else 0.0, 'fltd': v[13], 'ang': v[0] if k < 2 else v[1],
            'velxy': v[19], 'velxy_i': v[20], 'posxy': v[18]}


class Ctx:
    """A model with the firmware's filters, and the plant of each axis (optionally perturbed)."""

    def __init__(self, model, fw, notch=True, perturb=None, se=None):
        self.model, self.fw, self.T = model, fw, model['step_s']
        kf, ji, lag = perturb or (1.0, 1.0, None)
        self.par = {}
        for ax in (*AXES, 'thrust'):
            gain, tau, td = plant_value(model, ax, se)
            gain *= kf if ax == 'thrust' else kf / ji
            if ax == 'thrust':
                gain *= model['mass_ref']
            self.par[ax] = (gain, lag if lag is not None else tau, td)
        self.stages = notch_stages(fw, rotor_hz(model, kf), 1 / self.T) if notch else []
        self.w = np.geomspace(0.01, np.pi / self.T * 0.999, W_GRID)

    def loop(self, axis, g, level, brk):
        kind = 'z' if axis == 'thrust' else ('yaw' if axis == 'yaw' else 'rp')
        return Loop(kind, g, self.par[axis], self.T, self.fw, self.stages, level, brk)

    def at(self, axis, g, level, brk, w):
        return loop_response(self.loop(axis, g, level, brk), np.atleast_1d(w))

    def tau_td(self, axis):
        return self.par[axis][1] + self.par[axis][2]


LOOPS = [('rate', ax, 1, 'u') for ax in AXES] + [('attitude', ax, 2, 'r') for ax in AXES] + \
    [('velocity xy', ax, 3, 'thsp') for ax in ('roll', 'pitch')] + [('position xy', ax, 4, 'vsp') for ax in ('roll', 'pitch')] + \
    [('velocity z', 'thrust', 1, 'ad'), ('altitude', 'thrust', 2, 'vsp')] + \
    [('all, at torque', ax, 4 if ax != 'yaw' else 2, 'u') for ax in AXES] + [('all, at thrust', 'thrust', 2, 'ad')]
LOOP_SPEC = {'rate': {'roll': 'rate_bw', 'pitch': 'rate_bw', 'yaw': 'yaw_bw'}, 'attitude': 'att_bw', 'velocity xy': 'vel_bw',
             'position xy': 'pos_bw', 'velocity z': 'velz_bw', 'altitude': 'pos_bw',
             'all, at torque': {'roll': 'rate_bw', 'pitch': 'rate_bw', 'yaw': 'yaw_bw'}, 'all, at thrust': 'velz_bw'}
GAIN_SPEC = {0: 'att_bw', 1: 'att_bw', 2: 'rate_bw', 3: 'rate_bw', 4: 'yaw_bw', 5: 'rate_i', 6: 'rate_i', 7: 'yaw_i',
             8: 'rate_lead or fltd_hz', 9: 'rate_lead or fltd_hz', 13: 'fltd_hz', 14: 'pos_bw', 15: 'velz_bw', 16: 'vel_i',
             18: 'pos_bw', 19: 'vel_bw', 20: 'vel_i'}


def sig3(v):
    return float('%.3g' % v)


def solve_gain(ctx, axis, g, key, level, brk, wc):
    """The gain `key` (and the gains tied to it in g['tie']) that puts |L| = 1 at wc; L is linear in that loop's gain."""
    unit = dict(g)
    unit[key] = 1.0
    for k, r in g.get('tie', {}).items():
        unit[k] = r
    mag = abs(ctx.at(axis, unit, level, brk, wc)[0])
    return 1.0 / mag


def synthesize(ctx, spec, fw):
    """Spec -> the 21 gains, loop by loop: rate, attitude, altitude, position. IMAX rows keep the firmware's defaults."""
    v = list(fw['default'])
    fltd = spec['fltd_hz']
    v[13] = sig3(fltd)
    wr = {}
    for k, ax in enumerate(AXES):
        tau, td = ctx.par[ax][1], ctx.par[ax][2]
        bw = spec['rate_bw'] if ax != 'yaw' else spec['yaw_bw']
        wr[ax] = bw / (tau + td)
        ki_r = (spec['rate_i'] if ax != 'yaw' else spec['yaw_i']) * wr[ax]
        kd_r = spec['rate_lead'] * tau - 1 / (2 * np.pi * v[13]) if ax != 'yaw' else 0.0
        if ax != 'yaw' and kd_r <= 0:
            raise ValueError('rate_lead x tau = %.4f s is not above 1/(2 pi FLTD) = %.4f s: raise rate_lead or fltd_hz'
                             % (spec['rate_lead'] * tau, 1 / (2 * np.pi * v[13])))
        g = {'kp': 1.0, 'ki': ki_r, 'kd': kd_r, 'fltd': v[13], 'ang': 0.0, 'velxy': 0.0, 'velxy_i': 0.0, 'posxy': 0.0}
        kp = solve_gain(ctx, ax, g, 'kp', 1, 'u', wr[ax])
        v[2 + k], v[5 + k] = sig3(kp), sig3(kp * ki_r)
        if ax != 'yaw':
            v[8 + k] = sig3(kp * kd_r)
    wa = {}
    for idx, axes in ((0, ('roll', 'pitch')), (1, ('yaw',))):
        cands = []
        for ax in axes:
            w = spec['att_bw'] * wr[ax]
            cands.append((solve_gain(ctx, ax, axis_gains(v, ax), 'ang', 2, 'r', w), ax))
        v[idx] = sig3(min(cands)[0])
        for ax in axes:
            wa[ax] = margins(ctx.w, ctx.at(ax, axis_gains(v, ax), 2, 'r', ctx.w))['wc']
    wz = spec['velz_bw'] / ctx.tau_td('thrust')
    gz = {'velz': 1.0, 'velz_i': 0.0, 'posz': 0.0, 'tie': {'velz_i': spec['vel_i'] * wz}}
    kv = solve_gain(ctx, 'thrust', gz, 'velz', 1, 'ad', wz)
    v[15], v[16] = sig3(kv), sig3(kv * spec['vel_i'] * wz)
    wz_got = margins(ctx.w, ctx.at('thrust', axis_gains(v, 'thrust'), 1, 'ad', ctx.w))['wc']
    v[14] = sig3(solve_gain(ctx, 'thrust', dict(axis_gains(v, 'thrust')), 'posz', 2, 'vsp', spec['pos_bw'] * wz_got))
    cands = []
    for ax in ('roll', 'pitch'):
        w = spec['vel_bw'] * wa[ax]
        g = dict(axis_gains(v, ax), tie={'velxy_i': spec['vel_i'] * w})
        cands.append((solve_gain(ctx, ax, g, 'velxy', 3, 'thsp', w), spec['vel_i'] * w))
    kv, ratio = min(cands)
    v[19], v[20] = sig3(kv), sig3(kv * ratio)
    cands = []
    for ax in ('roll', 'pitch'):
        wv = margins(ctx.w, ctx.at(ax, axis_gains(v, ax), 3, 'thsp', ctx.w))['wc']
        cands.append(solve_gain(ctx, ax, axis_gains(v, ax), 'posxy', 4, 'vsp', spec['pos_bw'] * wv))
    v[18] = sig3(min(cands))
    return [f32(x) for x in v]


def evaluate(ctx, v):
    out = []
    for name, ax, level, brk in LOOPS:
        lp = ctx.loop(ax, axis_gains(v, ax), level, brk)
        m = margins(ctx.w, loop_response(lp, ctx.w))
        m['radius'] = closed_radius(lp)
        m['stable'] = m['radius'] < 1.0
        out.append((name, ax, m))
    return out


def passes(m):
    return m['stable'] and m['pm'] >= PM_MIN_DEG and m['gm'] >= GM_MIN_DB


def spec_of(ctx, v):
    """The spec values a gain set corresponds to on this model (crossovers measured on the loops as synthesize() builds them)."""
    wc = {(n, ax): m['wc'] for n, ax, m in evaluate(ctx, v)}
    tau = {ax: ctx.par[ax][1] for ax in AXES}
    return {
        'rate_bw': np.mean([wc[('rate', a)] * ctx.tau_td(a) for a in ('roll', 'pitch')]),
        'yaw_bw': wc[('rate', 'yaw')] * ctx.tau_td('yaw'),
        'rate_lead': np.mean([(v[8 + k] / v[2 + k] + 1 / (2 * np.pi * v[13])) / tau[a] for k, a in enumerate(('roll', 'pitch'))]),
        'fltd_hz': v[13],
        'rate_i': np.mean([v[5 + k] / v[2 + k] / wc[('rate', a)] for k, a in enumerate(('roll', 'pitch'))]),
        'yaw_i': v[7] / v[4] / wc[('rate', 'yaw')],
        'att_bw': np.mean([wc[('attitude', a)] / wc[('rate', a)] for a in AXES]),
        'vel_bw': np.mean([wc[('velocity xy', a)] / wc[('attitude', a)] for a in ('roll', 'pitch')]),
        'pos_bw': np.mean([wc[('position xy', a)] / wc[('velocity xy', a)] for a in ('roll', 'pitch')]
                          + [wc[('altitude', 'thrust')] / wc[('velocity z', 'thrust')]]),
        'velz_bw': wc[('velocity z', 'thrust')] * ctx.tau_td('thrust'),
        'vel_i': np.mean([v[20] / v[19] / wc[('velocity xy', 'roll')], v[16] / v[15] / wc[('velocity z', 'thrust')]]),
    }


def pm_of_overshoot(pct):
    """Second-order loop: overshoot -> damping ratio -> phase margin (the standard relation)."""
    l = np.log(pct / 100.0)
    z = -l / np.sqrt(np.pi ** 2 + l ** 2)
    return z, float(np.degrees(np.arctan(2 * z / np.sqrt(np.sqrt(1 + 4 * z ** 4) - 2 * z ** 2))))


DERIVE = [('rate_bw', [('rate', 'roll'), ('rate', 'pitch')], (0.2, 6.0)), ('yaw_bw', [('rate', 'yaw')], (0.05, 3.0)),
          ('att_bw', [('attitude', a) for a in AXES], (0.01, 1.0)), ('velz_bw', [('velocity z', 'thrust')], (0.01, 2.0)),
          ('vel_bw', [('velocity xy', 'roll'), ('velocity xy', 'pitch')], (0.02, 1.5)),
          ('pos_bw', [('position xy', 'roll'), ('position xy', 'pitch'), ('altitude', 'thrust')], (0.02, 1.5))]


def derive(ctx, fw, spec, pm_target):
    """Each bandwidth in turn (inner loops first): the value at which the smallest phase margin of its loops on this model is
    pm_target, by bisection (the phase margin falls as the bandwidth rises); the value kept has two significant figures,
    rounded down. Outer bandwidths not yet derived are held at a small value; they do not change the inner loops."""
    spec = dict(spec)
    for key, _, (lo, _) in DERIVE:
        if spec[key] is None:
            spec[key] = lo
    rows = []
    for key, loops, (lo, hi) in DERIVE:
        def pm(x):
            sp = dict(spec)
            sp[key] = x
            v = synthesize(ctx, sp, fw)
            res = {(n, a): m for n, a, m in evaluate_some(ctx, v, loops)}
            return min(res[k]['pm'] if res[k]['stable'] else -180.0 for k in loops)
        a, b = np.log(lo), np.log(hi)
        if pm(hi) >= pm_target:
            raise ValueError('%s: the phase margin stays above %.1f deg up to %g' % (key, pm_target, hi))
        for _ in range(16):
            c = (a + b) / 2
            a, b = (c, b) if pm(np.exp(c)) >= pm_target else (a, c)
        exact = float(np.exp(a))
        kept = float(np.floor(exact * 10 ** (1 - np.floor(np.log10(exact)))) / 10 ** (1 - np.floor(np.log10(exact))))
        spec[key] = kept
        rows.append((key, exact, kept, pm(kept)))
    return spec, rows


def evaluate_some(ctx, v, loops):
    out = []
    for name, ax, level, brk in LOOPS:
        if (name, ax) in loops:
            lp = ctx.loop(ax, axis_gains(v, ax), level, brk)
            m = margins(ctx.w, loop_response(lp, ctx.w))
            m['radius'] = closed_radius(lp)
            m['stable'] = m['radius'] < 1.0
            out.append((name, ax, m))
    return out


PERTURB = [(kf, ji, lag) for kf in (0.7, 1.3) for ji in (0.75, 1.25) for lag in (0.030, 0.060)]


def se_corners(model):
    return [{'b': sb, 'g': sb, 'tau': st, 'Td': sd} for sb in (-2, 2) for st in (-2, 2) for sd in (-2, 2)]


def check(fw, ctx, v):
    """Refusals: (loop, axis, metric) under 30 deg or 6 dB or unstable, gains outside the range, failed ratio rules."""
    bad = [(n, a, m) for n, a, m in evaluate(ctx, v) if not passes(m)]
    out_of_range, ratios = range_and_ratio(fw, v)
    return bad, out_of_range, ratios


def fmt_m(m):
    if not m['stable']:
        return 'UNSTABLE (radius %.4f)' % m['radius']
    return 'wc %6.2f  PM %5.1f  GM %5.1f' % (m['wc'], m['pm'], m['gm'])


def report(fw, model, spec, v, notch, lines):
    ctx = Ctx(model, fw, notch)
    old = [f32(x) for x in fw['default']]
    p = lines.append
    p('model: %s; step %.6f s; notch %s' % (model['source'], ctx.T, ('on, rotor %.1f Hz' % rotor_hz(model)) if notch else 'off'))
    for ax in (*AXES, 'thrust'):
        a = model['axes'][ax]
        k = 'g' if ax == 'thrust' else 'b'
        p('  %-6s %s %.5g +- %.3g  tau %.5f +- %.2g s  Td %.6f +- %.2g s  tau+Td %.5f s' % (
            ax, k, a[k][0], a[k][1], a['tau'][0], a['tau'][1], a['Td'][0], a['Td'][1], a['tau'][0] + a['Td'][0]))
    p('spec:')
    for k in SPEC:
        p('  %-9s %-7g %s' % (k, spec[k], SPEC_TEXT[k]))
    p('today\'s gains correspond to: ' + ', '.join('%s %.3g' % (k, x) for k, x in spec_of(ctx, old).items()))
    p('')
    p('%-18s %12s %12s' % ('gain', 'old', 'new'))
    for k, n in enumerate(fw['names']):
        p('%-18s %12.6g %12.6g%s' % (n, old[k], v[k], '' if k not in (10, 11, 12, 17) else '   (authority limit, kept)'))
    p('')
    new_m, old_m = evaluate(ctx, v), evaluate(ctx, old)
    p('margins on the given model (crossover rad/s, phase margin deg, gain margin dB; loop broken at its output, loops below closed)')
    p('%-16s %-6s | %-31s | %-31s' % ('loop', 'axis', 'new', 'old'))
    for (n, a, m), (_, _, mo) in zip(new_m, old_m):
        p('%-16s %-6s | %-31s | %-31s%s' % (n, a, fmt_m(m), fmt_m(mo), '' if passes(m) else '   <- under 30 deg / 6 dB'))
    p('')
    if all(q[1] == 0 for a in model['axes'].values() for q in a.values()):
        p('standard-error corners: every standard error is 0 (%s), the corners are the model' % model['source'])
    else:
        p('worst over the model\'s standard-error corners (b, g, tau, Td each +-2 se, 8 corners; information)')
        worst_table(p, [(' '.join('%s%+d' % kv for kv in c.items() if kv[0] != 'g'), Ctx(model, fw, notch, se=c))
                        for c in se_corners(model)], v, old)
    p('worst over the perturbed plants (kF x0.7/1.3, inertia x0.75/1.25, lag 0.030/0.060 s, 8 corners; information)')
    worst_table(p, [('kF %.1f J %.2f lag %.3f' % c, Ctx(model, fw, notch, perturb=c)) for c in PERTURB], v, old)


def worst_table(p, ctxs, v, old):
    res = [(name, evaluate(c, v), evaluate(c, old)) for name, c in ctxs]
    for i, (n, a, _) in enumerate(evaluate(ctxs[0][1], v)):
        def worst(k):
            rows = [((rn, ro)[k][i][2], name) for name, rn, ro in res]
            m, name = min(rows, key=lambda x: (x[0]['stable'], min(x[0]['pm'] - PM_MIN_DEG, (x[0]['gm'] - GM_MIN_DB) * 5)))
            return '%s PM %5.1f GM %5.1f [%s]' % ('UNSTABLE' if not m['stable'] else '', m['pm'], m['gm'], name)
        p('  %-16s %-6s new %s | old %s' % (n, a, worst(0), worst(1)))
    p('')


def param_text(fw, v, header):
    out = ['# MARV GCS parameters'] + ['# ' + h for h in header]
    out += ['%s,%s' % (n, np.format_float_positional(np.float32(x), unique=True, trim='0')) for n, x in zip(fw['names'], v)]
    return '\n'.join(out) + '\n'


def parse_param_text(text):
    """MARV-GCS param_file.rs parse and marv-run's parse_param_file (the same rules): NAME,VALUE or NAME VALUE, # comments."""
    entries = []
    text = text[1:] if text.startswith('﻿') else text
    for number, line in enumerate(text.splitlines(), 1):
        line = line.strip()
        if not line or line.startswith('#'):
            continue
        end = next((i for i, ch in enumerate(line) if ch == ',' or ch.isspace()), len(line))
        name, rest = line[:end], line[end:].lstrip()
        if not name or len(name) > 16:
            raise ValueError('line %d: bad name' % number)
        rest = (rest[1:] if rest.startswith(',') else rest).strip()
        value = float(rest)
        if not np.isfinite(value):
            raise ValueError('line %d: not finite' % number)
        entries.append((name, value))
    return entries


def gains_from_text(fw, text):
    """marv-run's gains_from_param_file: start from the defaults, each named gain as f32, range checked."""
    g = [f32(x) for x in fw['default']]
    for name, value in parse_param_text(text):
        if name in fw['names']:
            g[fw['names'].index(name)] = f32(value)
    return g


def hybrid(par, T, td, gains, kind, fw, stages, k_gain=1.0, extra_s=0.0, dur=4.0, sub=50):
    """Independent check: the loop flown in time, the plant integrated (RK4) between samples on a grid of T/sub, the delay a
    buffer on that grid, the controller written out per step. Returns log(peak |y| in the last second / in the second before)."""
    gain, tau, _ = par
    h = T / sub
    nd = int(round((td + extra_s) / h))
    queue = [0.0] * (nd + 1)
    m, y = 0.0, 0.1
    lpf = notch_x = None
    a60 = T / (T + 1 / (2 * np.pi * fw['ins_gyro_lpf_hz']))
    ad = T / (T + 1 / (2 * np.pi * gains['fltd'])) if kind == 'rate' else 0.0
    mem = [[0.0] * 4 for _ in stages]
    md = integ = 0.0
    hist = []
    u = 0.0
    for k in range(int(dur / T)):
        if kind == 'rate':
            lpf = y if lpf is None else lpf + a60 * (y - lpf)
            x = lpf
            for st, (b0, b1, a2, wf) in zip(mem, stages):
                out = b0 * x + b1 * st[0] + b0 * st[1] - b1 * st[2] - a2 * st[3]
                st[1], st[0], st[3], st[2] = st[0], x, st[2], out
                x = x + wf * (out - x)
            md_new = md + ad * (x - md)
            dterm = -gains['kd'] * (md_new - md) / T
            md = md_new
            integ += gains['ki'] * (-x) * T
            u = k_gain * (gains['kp'] * (-x) + integ + dterm)
        else:
            e = -y
            u = k_gain * (gains['velz'] * e + integ)
            integ += gains['velz_i'] * e * T
        for _ in range(sub):
            queue.append(u)
            ud = queue.pop(0)

            def f(mm):
                return (gain * ud - mm) / tau
            k1 = f(m)
            k2 = f(m + h / 2 * k1)
            k3 = f(m + h / 2 * k2)
            k4 = f(m + h * k3)
            m_new = m + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
            y += h / 6 * (m + 2 * (m + h / 2 * k1) + 2 * (m + h / 2 * k2) + (m + h * k3)) * 1.0
            m = m_new
        hist.append(y)
    hist = np.abs(np.array(hist))
    n = int(1 / T)
    return float(np.log(hist[-n:].max() / hist[-2 * n:-n].max()))


def critical(fn, lo, hi, it=14):
    """Bisection on a parameter where the loop goes from decaying (lo) to growing (hi)."""
    for _ in range(it):
        mid = np.sqrt(lo * hi) if lo > 0 else (lo + hi) / 2
        lo, hi = (mid, hi) if fn(mid) < 0 else (lo, mid)
    return np.sqrt(lo * hi) if lo > 0 else (lo + hi) / 2


def self_test(fw, card):
    fails = []

    def ok(cond, text):
        print(('PASS  ' if cond else 'FAIL  ') + text)
        if not cond:
            fails.append(text)

    model = card_model(card)
    ctx = Ctx(model, fw)
    v = synthesize(ctx, SPEC, fw)
    print('1. margins against the loop flown in time (RK4 plant on T/50, delay on that grid, controller per step)')
    for kind, ax, level, brk in (('rate', 'roll', 1, 'u'), ('rate', 'yaw', 1, 'u'), ('velz', 'thrust', 1, 'ad')):
        g = axis_gains(v, ax)
        mm = margins(ctx.w, ctx.at(ax, g, level, brk, ctx.w))
        par = ctx.par[ax]
        st = ctx.stages if kind == 'rate' else []
        kc = critical(lambda k: hybrid(par, ctx.T, par[2], g, kind, fw, st, k_gain=k), 1.0, 1000.0, it=20)
        gm_t = 20 * np.log10(kc)
        ok(abs(gm_t - mm['gm']) <= 0.25, '%s %s: gain margin %.2f dB from the response, %.2f dB flown (critical gain x%.3f)'
           % (kind, ax, mm['gm'], gm_t, kc))
        dc = critical(lambda dt: hybrid(par, ctx.T, par[2], g, kind, fw, st, extra_s=dt, dur=6.0), 0.0, 0.2)
        pm_t = np.degrees(dc * mm['wc'])
        ok(abs(pm_t - mm['pm']) <= 1.5, '%s %s: phase margin %.2f deg from the response, %.2f deg flown (critical extra delay '
           '%.2f ms at the crossover %.2f rad/s)' % (kind, ax, mm['pm'], pm_t, dc * 1e3, mm['wc']))
    print('2. models on which the tool must refuse')
    bad = json.loads(json.dumps({'axes': {a: {'b': {'value': 1 / 0.005, 'se': 0}, 'tau': {'value': 0.010, 'se': 0},
                                              'Td': {'value': 0.030, 'se': 0}} for a in AXES}}))
    bad['axes']['thrust'] = {'g': {'value': 1.094, 'se': 0}, 'tau': {'value': 0.010, 'se': 0}, 'Td': {'value': 0.030, 'se': 0}}
    for label, doc, want in (('delay-dominated, tau 0.010 s and Td 0.030 s (identify.py TD_LIM top)', bad, 'rate_bw'),
                             ('ten times the torque effectiveness (rate P under the firmware range)', None, 'rate_bw')):
        if doc is None:
            m2 = card_model(card)
            for a in AXES:
                m2['axes'][a]['b'] = (m2['axes'][a]['b'][0] * 10, 0.0)
        else:
            path = os.path.join(os.environ.get('TMPDIR', '/tmp'), 'synthesize-self-test.json')
            json.dump(doc, open(path, 'w'))
            m2 = json_model(path, card)
            os.remove(path)
        c2 = Ctx(m2, fw)
        try:
            v2 = synthesize(c2, SPEC, fw)
            b2, r2, q2 = check(fw, c2, v2)
            names = sorted({spec_name(n, a) for n, a, _ in b2} | {GAIN_SPEC.get(fw['names'].index(x), x) for x in r2}
                           | {'pos_bw or vel_i' for _ in q2})
            refused = bool(b2 or r2 or q2)
        except ValueError as e:
            refused, names = True, [str(e)]
        ok(refused and any(want in x for x in names), '%s: refused, change %s' % (label, ', '.join(names) or '-'))
    print('3. the file through the ground station / marv-run parse and the firmware\'s range and ratio checks')
    text = param_text(fw, v, ['self-test'])
    back = gains_from_text(fw, text)
    ok(all(np.float32(a).tobytes() == np.float32(b).tobytes() for a, b in zip(back, v)), 'the 21 gains read back bit for bit')
    ok(range_and_ratio(fw, back) == ([], []), 'Gains::in_range and Gains::ratios_ok hold on the file')
    ok(range_and_ratio(fw, fw['default']) == ([], []), 'they hold on the firmware defaults (as tuning.rs asserts)')
    hi = list(back)
    hi[2] = float(np.nextafter(np.float32(fw['max'][2]), np.float32(np.inf)))
    ok(range_and_ratio(fw, hi)[0] == ['ATC_RAT_RLL_P'], 'ATC_RAT_RLL_P one f32 step above MAX is out of range')
    rr = list(back)
    rr[14] = float(np.nextafter(np.float32(np.float32(0.6) * np.float32(rr[15])), np.float32(np.inf)))
    ok(range_and_ratio(fw, rr)[1] == ['PSC_POSZ_P <= 0.6 x PSC_VELZ_P'], 'PSC_POSZ_P one step above 0.6 x PSC_VELZ_P fails the rule')
    print('self-test: %s' % ('PASS' if not fails else 'FAIL (%d)' % len(fails)))
    return 0 if not fails else 1


def spec_name(loop, axis):
    s = LOOP_SPEC[loop]
    return s[axis] if isinstance(s, dict) else s


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    src = ap.add_mutually_exclusive_group()
    src.add_argument('--card', default=None)
    src.add_argument('--model')
    ap.add_argument('--spec')
    ap.add_argument('--out')
    ap.add_argument('--report')
    ap.add_argument('--firmware', default=os.path.join(os.path.dirname(REPO), 'MARV-V2-firmware'))
    ap.add_argument('--no-notch', action='store_true')
    ap.add_argument('--derive', action='store_true', help='re-derive the bandwidth values of the spec on this model and print them')
    ap.add_argument('--self-test', action='store_true')
    a = ap.parse_args()
    card = os.path.join(REPO, 'marv-card/marv.toml')
    try:
        fw = firmware_tables(a.firmware)
        if a.self_test:
            return self_test(fw, card)
        model = json_model(a.model, card) if a.model else card_model(a.card or card)
        spec = dict(SPEC)
        if a.spec:
            given = tomllib.load(open(a.spec, 'rb'))
            unknown = set(given) - set(SPEC)
            if unknown:
                raise ValueError('unknown spec keys: %s' % ', '.join(sorted(unknown)))
            spec.update({k: float(x) for k, x in given.items()})
    except (OSError, ValueError, KeyError, AttributeError, tomllib.TOMLDecodeError) as e:
        print('synthesize: %s' % e, file=sys.stderr)
        return 2
    notch = not a.no_notch
    ctx = Ctx(model, fw, notch)
    lines = []
    if a.derive:
        z, pm = pm_of_overshoot(OVERSHOOT_PCT)
        target = pm + PHASE_TOL_DEG
        lines.append('derivation: overshoot %.0f %% (scenarios/steps.toml max_overshoot_rp_pct) -> damping ratio %.4f -> phase margin '
                     '%.2f deg; + %.0f deg (PN-1 phase tolerance) -> target %.2f deg'
                     % (OVERSHOOT_PCT, z, pm, PHASE_TOL_DEG, target))
        spec, rows = derive(ctx, fw, spec, target)
        for key, exact, kept, pm_k in rows:
            lines.append('  %-8s %.4f at %.2f deg exactly; kept %.2g (smallest phase margin of its loops %.2f deg)' % (key, exact, target, kept, pm_k))
    try:
        v = synthesize(ctx, spec, fw)
    except ValueError as e:
        print('\n'.join(lines + ['REFUSED: %s' % e]))
        return 1
    report(fw, model, spec, v, notch, lines)
    bad, rng, rat = check(fw, ctx, v)
    for n, ax, m in bad:
        lines.append('REFUSED: %s %s %s: lower %s' % (n, ax, fmt_m(m), spec_name(n, ax)))
    for name in rng:
        k = fw['names'].index(name)
        lines.append('REFUSED: %s = %g outside %g..%g: change %s' % (name, v[k], fw['min'][k], fw['max'][k], GAIN_SPEC.get(k, '-')))
    for r in rat:
        lines.append('REFUSED: ratio rule %s fails: lower pos_bw (position) or vel_i (velocity I)' % r)
    refused = bool(bad or rng or rat)
    if not refused and a.out:
        open(a.out, 'w').write(param_text(fw, v, ['synthesize.py, ' + model['source'], 'spec: ' + ', '.join('%s %g' % (k, spec[k]) for k in SPEC)]))
        lines.append('written: %s' % a.out)
    elif refused:
        lines.append('no file written')
    text = '\n'.join(lines)
    print(text)
    if a.report:
        open(a.report, 'w').write(text + '\n')
    return 1 if refused else 0


if __name__ == '__main__':
    sys.exit(main())
