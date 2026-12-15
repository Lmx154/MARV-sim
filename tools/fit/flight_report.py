"""P7-B: one command from a flight log to the identified model, its comparison with the card, and a prediction check.

  python3 -I tools/fit/flight_report.py <log.BIN> --out <folder> [--card marv-card/marv.toml] [--debug]
  python3 -I tools/fit/flight_report.py --self-test

Input: the board's log (.BIN) and the card. Only these records are read: EXC, DMD, IMU, MOT, ESC, BAT, PARM, MSG, RCS (stick; PIDT, NAV or SETP when RCS holds no movement). The simulator's own records
(ROT, TRU, GND, PIL) are never decoded, even when the file holds them. The folder must lie outside any git repository; the log is copied
into it when it is not there yet; report.txt, model.json and SHA256SUMS are written there.

Sections of report.txt:
 1 log check (messages, gains in force, every excitation run with its end in words, refusals, which runs were used)
 2 identified model: tools/fit/identify.py called unchanged, per wave and together
 3 conditions per run (motor levels, pack voltage, hover thrust): the result holds only there
 4 comparison with the card, raw and corrected for the motors' local response measured in this log from ESC speed (not from the identifier)
 5 motor response going up and going down, from ESC speed against commanded level
 6 predicted against measured on pilot stick steps outside every excitation window, the identified model and the card's side by side
 7 failures give a line and a non-zero exit, never a traceback (--debug shows it)

Exit 0: every section produced. 1: something could not be produced (an axis not estimated, no step, motor response not resolved). 2: refused or
unusable (folder in a repository, record missing, no completed excitation run); sections that can still be produced are written anyway.
"""
import argparse
import hashlib
import json
import math
import os
import shutil
import sys
import tomllib

import numpy as np
from scipy.optimize import least_squares

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import dflog
import identify

RECORDS = {'EXC', 'DMD', 'IMU', 'MOT', 'ESC', 'BAT', 'PARM', 'MSG', 'RCS', 'PIDT', 'NAV', 'SETP'}
AXN = {1: 'roll', 2: 'pitch', 3: 'yaw', 4: 'thrust'}
END_WORDS = {1: 'running at the end of the log', 2: 'completed', 3: 'stick moved', 4: 'tilt over 10 deg', 5: 'motor limit', 6: 'not Angle mode',
             7: 'hands-off or RC', 8: 'battery low', 9: 'attitude invalid', 10: 'demand refused', 11: 'switch off', 12: 'not airborne',
             13: 'step time stuck', 20: 'EXC_AXIS 0', 21: 'not airborne', 22: 'not Angle mode', 23: 'hands-off or RC', 24: 'sticks not centred',
             25: 'not level', 26: 'attitude invalid', 27: 'motor limit', 28: 'battery low or unknown', 29: 'latched by an earlier abort'}
G = 9.80665
BASE_S = 0.2               # PN-5: the base point of a run is the last 0.2 s before it starts
AIRBORNE_FRAC = 0.8        # CHOICE: a row is airborne when the thrust from ESC speed (card kF) is at least this share of the card's weight
H_MIN, H_MAX = 40.0, 150.0  # CHOICE: bounds of the level half-width D of the local response; D itself is the 99th percentile of the flown excursion
N_CHUNKS = 4               # the spread of a motor quantity: the log's airborne rows split in this many parts in time, each fitted alone
MIN_SAMPLES_PER_TAU = 2.0  # CHOICE: fewer ESC updates per shortest time constant than this and no up/down number is given
CHANGED_FRAC = 0.2         # CHOICE: when at least this share of ESC rows differs from the row before the ESC speed is taken as new on every row (seen: 49..77 % in the simulator and the real log 261), below it only the rows that differ count, the rest are held values (seen: 4..7 % in HIL)
STEP_MIN, STEP_QUIET = 0.2, 0.1   # CHOICE: stick level that is a step, and the level below which a stick is centred
STEP_DUR = (0.5, 2.0)      # CHOICE: the card asks 1 s
STEP_LEAD_S, STEP_TAIL_S = 0.5, 1.5  # CHOICE: quiet time before the step, and the window after the stick returns
PARM_SHOW = ('ATC_', 'PSC_', 'EXC_')


def sha256(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for blk in iter(lambda: f.read(1 << 20), b''):
            h.update(blk)
    return h.hexdigest()


def in_git(path):
    p = os.path.abspath(path)
    while True:
        if os.path.exists(os.path.join(p, '.git')):
            return p
        q = os.path.dirname(p)
        if q == p:
            return None
        p = q


def load_card(path):
    c = tomllib.load(open(path, 'rb'))
    pr = c['propulsion']
    j = np.diag(np.array(c['mass']['inertia']['v']))
    out = {'J': j, 'm': c['mass']['mass']['v'], 'kF': pr['thrust_coefficient']['v'], 'kF_range_pct': pr['thrust_coefficient'].get('range_pct'),
           'w1': pr['speed_at_level_min']['v'], 'wmax': pr['max_rotor_speed']['v'], 'lmin': pr['level_min']['v'], 'lmax': pr['level_max']['v'],
           'tau_up': pr['time_constant_up']['v'], 'tau_dn': pr['time_constant_down']['v'], 'km': pr['moment_coefficient']['v']}
    out['slope'] = (out['wmax'] - out['w1']) / (out['lmax'] - out['lmin'])
    return out


def card_speed(card, level):
    return card['w1'] + (np.asarray(level, float) - card['lmin']) * card['slope']


def parm_in_force(parm, name, t_us):
    """The value of PARM `name` in force at t_us: the last row at or before it, else the first row after it, else None."""
    if parm is None:
        return None
    nm = np.array([n.decode() if isinstance(n, bytes) else str(n) for n in parm['Name']])
    ix = np.where(nm == name)[0]
    if not len(ix):
        return None
    tt = parm['TimeUS'][ix]
    k = np.searchsorted(tt, t_us, side='right') - 1
    return float(parm['Value'][ix[max(k, 0)]])


def section(lines, title):
    lines.append('')
    lines.append('== ' + title)


# ---------------------------------------------------------------------------------------------------------------- section 1 and 3

def run_table(log, runs, sig_t):
    """Per run: times, end, scale and wave in force (PARM), the window identify.py used (None when it did not use it)."""
    exc, parm = log['EXC'], log.get('PARM')
    out = []
    for r in runs:
        rows = r['rows']
        t0, tl = int(exc['TimeUS'][rows[0]]), int(exc['TimeUS'][rows[-1]])
        j = rows[-1] + 1
        t_end = int(exc['TimeUS'][j]) if r['end'] is not None and j < len(exc) else tl
        out.append({'axis': r['axis'], 'wave': r['wave'], 'end': r['end'], 't0_us': t0, 't_end_us': t_end, 'steps': len(rows),
                    'val_peak': float(np.max(np.abs(exc['Val'][rows]))), 'skip': r.get('skip'),
                    'parm_scale': parm_in_force(parm, 'EXC_SCALE', t0), 'parm_wave': parm_in_force(parm, 'EXC_WAVE', t0),
                    'win_us': (t0 - int(identify.PRE_S * 1e6), tl + int(identify.POST_S * 1e6))})
    return out


def refusals(exc):
    out, last = [], None
    for t, ax, st in zip(exc['TimeUS'], exc['Ax'], exc['St']):
        if st >= 20:
            if last and last[1] == (int(ax), int(st)) and t - last[0] < 500_000:
                last[0] = t
                continue
            last = [t, (int(ax), int(st))]
            out.append((int(t), int(ax), int(st)))
    return out


def esc_series(log, poles):
    e = log['ESC']
    k = 2 * np.pi / 60 / (poles / 2)
    te = e['TimeUS'].astype(float) * 1e-6
    return te, np.stack([e['E%d' % i] for i in range(4)], 1).astype(float) * k


def grid(log, card, poles):
    """The MOT stamps as the common grid: commanded levels, ESC speed held at the stamp, pack voltage, thrust from ESC speed, armed and airborne."""
    m, b = log['MOT'], log['BAT']
    tm = m['TimeUS'].astype(float) * 1e-6
    lev = np.stack([m['C%d' % i] for i in range(4)], 1).astype(float)
    te, w = esc_series(log, poles)
    j = np.searchsorted(te, tm, side='right') - 1
    ok = j >= 0
    wh = w[np.clip(j, 0, None)]
    bi = b['Inst'] == 0 if 'Inst' in b.dtype.names else np.ones(len(b), bool)
    v = np.interp(tm, b['TimeUS'][bi].astype(float) * 1e-6, b['Volt'][bi].astype(float))
    thrust = card['kF'] * np.sum(wh ** 2, 1)
    arm = (m['Arm'] == 1) & ok & np.all(wh > 0, 1)
    air = arm & (thrust >= AIRBORNE_FRAC * card['m'] * G)
    return {'t': tm, 'C': lev, 'W': wh, 'V': v, 'thrust': thrust, 'arm': arm, 'air': air, 'te': te, 'E': w}


def conditions(gr, rt, log):
    """Per run, PN-5's base point: per motor the median commanded level in the last 0.2 s before the run, the pack voltage, hover thrust."""
    dmd = log['DMD']
    out = []
    for r in rt:
        t0 = r['t0_us'] * 1e-6
        s = (gr['t'] >= t0 - BASE_S) & (gr['t'] < t0)
        if s.sum() < 10:
            out.append(None)
            continue
        sd = (dmd['TimeUS'] >= r['t0_us'] - BASE_S * 1e6) & (dmd['TimeUS'] < r['t0_us'])
        out.append({'levels': np.median(gr['C'][s], 0), 'volt': float(gr['V'][s].mean()), 'thrust_esc_n': float(np.median(gr['thrust'][s])),
                    'thrust_dmd_n': float(np.median(dmd['Thr'][sd])) if sd.any() else None})
    return out


# ---------------------------------------------------------------------------------------------------------------- section 5 (and the motor part of 4)

def lag_loop(T, start, au, ad):
    out = [0.0] * len(T)
    w = 0.0
    for i in range(len(T)):
        if start[i]:
            w = T[i]
        out[i] = w
        d = T[i] - w
        w += (au if d > 0 else ad) * d
    return out


def motor_model_fit(tm, c, v, te, e, rows, L0, V0, dt, warm, p0=None):
    """One motor: w = a + s dL + q dL^2 + cv dV at the lagged, delayed level: dw/dt = (target - w) / tau_up (rising) or tau_dn (falling).
    `rows` are the grid rows in use (sorted, the lag state restarts after a gap and the next `warm` seconds give no residual); (te, e) are the ESC speed
    rows where the value changed. Returns the parameters, their formal standard errors and the residual rms."""
    tr = tm[rows]
    start = np.r_[True, np.diff(rows) > 1]
    seg = np.cumsum(start) - 1
    tstart = tr[np.where(start)[0]][seg]
    pos = np.searchsorted(tr, te, side='right') - 1
    good = (pos >= 0) & (te - tr[np.clip(pos, 0, None)] <= 2 * dt)
    pos, ee = pos[good], e[good]
    good = (tr[pos] - tstart[pos]) >= warm
    pos, ee = pos[good], ee[good]
    if len(ee) < 200:
        raise ValueError('only %d ESC updates in the rows used' % len(ee))
    dv = v[rows] - V0
    startl = start.tolist()

    def sim(z):
        a, s, q, cv, tu, td, tdl = z[0] * 100, z[1], z[2] * 1e-4, z[3] * 10, z[4] * 0.01, z[5] * 0.01, z[6] * 0.001
        d = np.interp(tr - tdl, tm, c) - L0
        T = a + s * d + q * d * d + cv * dv
        return np.array(lag_loop(T.tolist(), startl, 1 - math.exp(-dt / tu), 1 - math.exp(-dt / td)))

    a0 = float(np.median(ee))
    z0 = np.array([a0 / 100, 1.2, 0.0, 0.0, 4.5, 6.0, 1.0]) if p0 is None else np.asarray(p0, float)
    lo = [0, 0, -50, -20, 0.5, 0.5, -5]
    hi = [30, 3, 50, 20, 30, 30, 50]

    def res(z):
        return sim(z)[pos] - ee

    r = least_squares(res, z0, bounds=(lo, hi), x_scale=[1, .1, 1, 1, 1, 1, 1], diff_step=1e-3)
    rms = float(np.sqrt(np.mean(r.fun ** 2)))
    try:
        cov = np.linalg.inv(r.jac.T @ r.jac) * rms ** 2
        se = np.sqrt(np.maximum(np.diag(cov), 0))
    except np.linalg.LinAlgError:
        se = np.full(7, np.nan)
    z = r.x
    conv = {'a': z[0] * 100, 's': z[1], 'q': z[2] * 1e-4, 'cv': z[3] * 10, 'tau_up': z[4] * 0.01, 'tau_dn': z[5] * 0.01, 'Td': z[6] * 0.001}
    sec = dict(zip(conv, (se[0] * 100, se[1], se[2] * 1e-4, se[3] * 10, se[4] * 0.01, se[5] * 0.01, se[6] * 0.001)))
    at_bound = [n for n, zz, l, h in zip(conv, z, lo, hi) if zz <= l + 1e-6 or zz >= h - 1e-6]
    return conv, sec, rms, at_bound, len(ee), r.x


def secant_ratios(par, card, L0, D):
    """PN-5: r(D) = [w(L0 + D)^2 - w(L0)^2] / [wc(L0 + D)^2 - wc(L0)^2], up with +D and down with -D (w at the base voltage)."""
    w = lambda L: par['a'] + par['s'] * (L - L0) + par['q'] * (L - L0) ** 2
    wc = lambda L: float(card_speed(card, L))
    up = (w(L0 + D) ** 2 - w(L0) ** 2) / (wc(L0 + D) ** 2 - wc(L0) ** 2)
    dn = (w(L0) ** 2 - w(L0 - D) ** 2) / (wc(L0) ** 2 - wc(L0 - D) ** 2)
    gain_up, gain_dn = (w(L0 + D) - w(L0)) / D, (w(L0) - w(L0 - D)) / D
    return up, dn, gain_up, gain_dn


def motor_response(gr, rt, cond, card, log, dt):
    """The local response of each motor in this log. Returns (per-motor results, summary dict) or raises ValueError with the reason."""
    air = gr['air']
    if air.sum() * dt < 5.0:
        raise ValueError('fewer than 5 s of airborne rows (thrust from ESC speed at least %.0f %% of the card weight)' % (100 * AIRBORNE_FRAC))
    used = [c for r, c in zip(rt, cond) if c is not None and r['end'] == 2 and not r['skip']]
    if used:
        L0s = np.median([c['levels'] for c in used], 0)
        V0 = float(np.mean([c['volt'] for c in used]))
        inrun = np.zeros(len(gr['t']), bool)
        for r in rt:
            inrun |= (gr['t'] >= r['t0_us'] * 1e-6) & (gr['t'] <= r['t_end_us'] * 1e-6)
        exc_sel = inrun & air
        basis = 'the %d used runs: base level and voltage of each run (section 3), excursion measured inside the runs' % len(used)
    else:
        L0s = np.median(gr['C'][air], 0)
        V0 = float(gr['V'][air].mean())
        exc_sel = air
        basis = 'no used run: the median airborne level and mean voltage, excursion over all airborne rows'
    ex = np.abs(gr['C'][exc_sel] - L0s)
    D = float(np.clip(np.ceil(np.percentile(ex, 99) / 10) * 10, H_MIN, H_MAX))
    warm = 3 * max(card['tau_up'], card['tau_dn'])
    poles = parm_in_force(log.get('PARM'), 'MOT_POLES', 0) or 14.0
    te_all, e_all = esc_series(log, poles)
    res = []
    for k in range(4):
        rows_k = np.where(air & (np.abs(gr['C'][:, k] - L0s[k]) <= D))[0]
        ek = e_all[:, k]
        pos_e = ek > 0
        chg = np.r_[True, np.diff(ek) != 0] & pos_e
        frac = float(chg.sum() / max(pos_e.sum(), 1))
        use = pos_e if frac >= CHANGED_FRAC else chg
        te, e = te_all[use], ek[use]
        span = te[(te >= gr['t'][rows_k[0]]) & (te <= gr['t'][rows_k[-1]])] if len(rows_k) else te[:0]
        rate = len(span) / max(span[-1] - span[0], 1e-9) if len(span) > 2 else 0.0
        par, se, rms, bound, n, z = motor_model_fit(gr['t'], gr['C'][:, k], gr['V'], te, e, rows_k, L0s[k], V0, dt, warm)
        # the spread: the same fit on N_CHUNKS consecutive parts of the rows
        parts = np.array_split(rows_k, N_CHUNKS)
        pc = []
        for part in parts:
            if len(part) * dt < 2.0:
                continue
            try:
                pp, _, _, _, _, _ = motor_model_fit(gr['t'], gr['C'][:, k], gr['V'], te, e, part, L0s[k], V0, dt, warm, p0=z)
            except ValueError:
                continue
            pc.append(pp)
        ratios = secant_ratios(par, card, L0s[k], D)
        rc = [secant_ratios(pp, card, L0s[k], D) for pp in pc]
        spread = {}
        for key in ('s', 'q', 'tau_up', 'tau_dn', 'Td', 'a'):
            spread[key] = float(np.std([pp[key] for pp in pc], ddof=1)) if len(pc) >= 2 else float('nan')
        rsp = [float(np.std([x[i] for x in rc], ddof=1)) if len(rc) >= 2 else float('nan') for i in range(4)]
        res.append({'motor': k, 'changed_frac': frac, 'all_rows': bool(frac >= CHANGED_FRAC), 'L0': float(L0s[k]), 'par': par, 'formal_se': se, 'rms': rms, 'at_bound': bound, 'n_esc': n, 'esc_hz': rate,
                    'r_up': ratios[0], 'r_dn': ratios[1], 'gain_up': ratios[2], 'gain_dn': ratios[3], 'chunks': len(pc), 'spread': spread,
                    'r_spread': rsp, 'rows_s': len(rows_k) * dt,
                    'r_bar_chunks': [0.5 * (x[0] + x[1]) for x in rc]})
    return res, {'D': D, 'V0': V0, 'L0': L0s, 'basis': basis, 'poles': poles}


def separation(res):
    """Per motor: the number or the reason there is none. Up and down time constants are separated when they differ by 2 combined standard errors
    (the larger of the fit's formal error and the spread of the chunk fits over the square root of their number) and the ESC updates are fast enough."""
    out = []
    for m in res:
        p = m['par']
        su = max(m['formal_se']['tau_up'], m['spread']['tau_up'] / math.sqrt(max(m['chunks'], 1)) if m['chunks'] >= 2 else 0.0)
        sd = max(m['formal_se']['tau_dn'], m['spread']['tau_dn'] / math.sqrt(max(m['chunks'], 1)) if m['chunks'] >= 2 else 0.0)
        tmin = min(p['tau_up'], p['tau_dn'])
        why = []
        if m['esc_hz'] * tmin < MIN_SAMPLES_PER_TAU:
            why.append('ESC updates %.0f Hz give %.1f per time constant (need %.0f)' % (m['esc_hz'], m['esc_hz'] * tmin, MIN_SAMPLES_PER_TAU))
        if any(b in ('tau_up', 'tau_dn') for b in m['at_bound']):
            why.append('a time constant at its bound')
        if not (np.isfinite(su) and np.isfinite(sd)):
            why.append('no spread (too few parts)')
        sepr = abs(p['tau_up'] - p['tau_dn']) > 2 * math.hypot(su, sd) if np.isfinite(su) and np.isfinite(sd) else False
        out.append({'su': su, 'sd': sd, 'why': why, 'separated': sepr and not why})
    return out


# ---------------------------------------------------------------------------------------------------------------- section 6

ANGLE_MAX_DEG = 30.0  # tuning.rs:101 angle_max_rad = 30 deg: the Angle-mode target at full stick; the sim log shows 30.00 deg per unit stick


def _euler(q):
    w, x, y, z = q
    return np.degrees(np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))), np.degrees(np.arcsin(np.clip(2 * (w * y - z * x), -1, 1)))


def stick_source(log, force=None):
    """The pilot's roll and pitch stick as (time s, roll, pitch, armed, mode, source text). First choice RCS when it carries any roll or pitch movement.
    Otherwise the Angle-mode target tilt divided by ANGLE_MAX_DEG, from PIDT (the target the rate loop was given: tilt estimate from NAV + TarX/ATC_ANG_RP_P,
    which is exact on the simulator's step log and present in every mode) or from SETP (its quaternion; it is all zero in Altitude mode). Pitch sign as the
    stick: forward stick is a negative pitch target. `force` names one source (tests)."""
    m = log.get('MOT')
    mot = (lambda ts: (np.zeros(len(ts), bool), np.zeros(len(ts), int))) if m is None else (
        lambda ts: (lambda k: (m['Arm'][k] == 1, m['Mode'][k]))(np.clip(np.searchsorted(m['TimeUS'], ts), 0, len(m) - 1)))
    rcs = log.get('RCS')
    if force in (None, 'RCS') and rcs is not None and (np.any(rcs['R'] != 0) or np.any(rcs['P'] != 0)):
        ts = rcs['TimeUS']
        return ts.astype(float) * 1e-6, rcs['R'].astype(float), rcs['P'].astype(float), rcs['Arm'] == 1, mot(ts)[1], 'RCS (the stick as logged)'
    why = 'RCS holds no roll or pitch movement' if force is None else 'forced'
    pi, nav = log.get('PIDT'), log.get('NAV')
    kp = parm_in_force(log.get('PARM'), 'ATC_ANG_RP_P', 0) if pi is not None else None
    if force in (None, 'PIDT') and pi is not None and nav is not None and kp:
        k = np.clip(np.searchsorted(nav['TimeUS'], pi['TimeUS']), 0, len(nav) - 1)
        q = np.stack([nav['Q%d' % i] for i in (1, 2, 3, 4)], 1)[k].astype(float).T
        roll, pit = _euler(q)
        r = (roll + np.degrees(pi['TarX']) / kp) / ANGLE_MAX_DEG
        pt = -(pit + np.degrees(pi['TarY']) / kp) / ANGLE_MAX_DEG
        ts = pi['TimeUS']
        return ts.astype(float) * 1e-6, r, pt, *mot(ts), 'PIDT + NAV (%s): tilt estimate + rate target / ATC_ANG_RP_P %.3g, / %.0f deg; in position hold it is the controller\'s target, not the pilot\'s' % (why, kp, ANGLE_MAX_DEG)
    sp = log.get('SETP')
    if force in (None, 'SETP') and sp is not None:
        roll, pit = _euler(np.stack([sp['Q%d' % i] for i in (1, 2, 3, 4)], 1).astype(float).T)
        ts = sp['TimeUS']
        return ts.astype(float) * 1e-6, roll / ANGLE_MAX_DEG, -pit / ANGLE_MAX_DEG, *mot(ts), 'SETP (%s): target tilt / %.0f deg (zero in Altitude mode)' % (why, ANGLE_MAX_DEG)
    return None, None, None, None, None, 'RCS holds no roll or pitch movement and neither PIDT+NAV (with ATC_ANG_RP_P) nor SETP is in the log'


def find_steps(log, force=None):
    """Pilot stick steps in roll and pitch (source: stick_source). Returns (steps, rejected lines, source text)."""
    t, R, P, arm, mode, src = stick_source(log, force)
    if t is None:
        return [], [src], src
    sticks = {'roll': R, 'pitch': P}
    steps, why = [], []
    for name, x in sticks.items():
        other = sticks['pitch' if name == 'roll' else 'roll']
        act = np.abs(x) >= STEP_MIN
        rise = np.where(act & ~np.r_[False, act[:-1]])[0]
        for i0 in rise:
            n = np.where(~act[i0:])[0]
            if not len(n):
                why.append('%s at %.2f s: no end in the log' % (name, t[i0]))
                continue
            i1 = i0 + n[0]
            ton, toff = t[i0], t[i1]
            tag = '%s step at %.2f s' % (name, ton)
            if not STEP_DUR[0] <= toff - ton <= STEP_DUR[1]:
                why.append('%s: %.2f s long, outside %.1f..%.1f s' % (tag, toff - ton, *STEP_DUR))
                continue
            lead = (t >= ton - STEP_LEAD_S) & (t < ton)
            tail = (t > toff) & (t <= toff + STEP_TAIL_S)
            if lead.sum() < 3 or t[-1] < toff + STEP_TAIL_S:
                why.append('%s: not enough log before or after' % tag)
                continue
            win = (t >= ton - STEP_LEAD_S) & (t <= toff + STEP_TAIL_S)
            if np.max(np.abs(x[lead])) >= STEP_QUIET or np.max(np.abs(x[tail])) >= STEP_QUIET:
                why.append('%s: the stick is not centred (below %.2f) for %.1f s before and %.1f s after' % (tag, STEP_QUIET, STEP_LEAD_S, STEP_TAIL_S))
                continue
            if np.max(np.abs(other[win])) >= STEP_MIN:
                why.append('%s: the other stick moved' % tag)
                continue
            if not arm[win].all():
                why.append('%s: not armed throughout' % tag)
                continue
            steps.append({'axis': name, 'ton': float(ton), 'toff': float(toff), 'amp': float(np.median(x[i0:i1])), 'win': (float(ton - STEP_LEAD_S), float(toff + STEP_TAIL_S)), 'mode': int(mode[i0])})
    return steps, why, src


def disjoint(steps, rt):
    """Keep the steps whose whole window (lead-in to tail) is clear of every excitation run's window as identify.py used it (PRE_S before the first
    row to POST_S after the last), skipped runs included. Returns kept steps with the gap to the nearest window, and the rejected lines."""
    keep, why = [], []
    for s in steps:
        a, b = s['win']
        gaps = []
        for r in rt:
            w0, w1 = r['win_us'][0] * 1e-6, r['win_us'][1] * 1e-6
            if a < w1 and b > w0:
                gaps = None
                break
            gaps.append(max(w0 - b, a - w1))
        if gaps is None:
            why.append('%s step at %.2f s overlaps the excitation window of a run' % (s['axis'], s['ton']))
            continue
        s['gap_s'] = float(min(gaps)) if gaps else float('inf')
        keep.append(s)
    for s in keep:
        for r in rt:
            assert not (s['win'][0] < r['win_us'][1] * 1e-6 and s['win'][1] > r['win_us'][0] * 1e-6), 'step window overlaps a run window'
    return keep, why


def imu_rates(log, sig_t):
    """Raw gyro (instance 0) at the DMD stamps, deg/s kept in rad/s."""
    imu = log['IMU'][log['IMU']['I'] == 0]
    k = np.searchsorted(imu['TimeUS'], sig_t)
    return np.stack([imu['GyrX'][k], imu['GyrY'][k], imu['GyrZ'][k]], 1).astype(float)


def predict_step(sig_t, gyr, u, ax, theta, k_on, k_end, k_lead, dt):
    """Free run of one model (b, tau, Td) from the logged demand u over [k_lead, k_end]: the response to u minus its mean over the lead-in (the loop's
    integral term holds the trim, so the lead-in demand is the trim), integrated from the rate measured just before k_on."""
    seg = u[k_lead:k_end + 1] - u[k_lead:k_on].mean()
    y = identify.model(theta, seg, dt, 2)
    w0 = gyr[max(k_on - 20, 0):k_on, ax].mean()
    return w0 + np.cumsum(y[k_on - k_lead:]) * dt


def score(meas, pred):
    err = pred - meas
    ve = 1 - np.sum(err ** 2) / np.sum((meas - meas.mean()) ** 2)
    return float(np.sqrt(np.mean(err ** 2))), float(ve)


def step_checks(steps, models, sig, gyr, dt):
    out = []
    for s in steps:
        ax = 0 if s['axis'] == 'roll' else 1
        t = sig['t'].astype(float) * 1e-6
        k_lead = int(np.searchsorted(t, s['win'][0]))
        k_on = int(np.searchsorted(t, s['ton']))
        k_end = int(np.searchsorted(t, s['win'][1]))
        if k_end >= len(t) or np.max(np.diff(sig['t'][k_lead:k_end + 1])) > 1.5 * dt * 1e6:
            out.append({'step': s, 'error': 'a step is missing in the DMD record over the window'})
            continue
        meas = gyr[k_on:k_end + 1, ax]
        rec = {'step': s, 'peak_meas_dps': float(np.degrees(np.max(np.abs(meas - meas[0])))), 'models': {}}
        for name, th in models.items():
            if th is None:
                continue
            pred = predict_step(sig['t'], gyr, sig['u'][:, ax], ax, th, k_on, k_end, k_lead, dt)
            rms, ve = score(meas, pred)
            rec['models'][name] = {'rms_dps': float(np.degrees(rms)), 've': ve, 'peak_dps': float(np.degrees(np.max(np.abs(pred - pred[0]))))}
        out.append(rec)
    return out


# ---------------------------------------------------------------------------------------------------------------- the report

def fmt_ident(v, key):
    if not v.get('runs'):
        return 'no run'
    if 'error' in v:
        return 'ERROR ' + v['error']
    s = '%s %.4g +- %.2g' % (key, v[key]['value'], v[key]['se'])
    if 'tau_td' in v:
        s += ' | tau %.4f s, Td %.4f s, tau+Td %.4f +- %.4f s' % (v['tau']['value'], v['Td']['value'], v['tau_td']['value'], v['tau_td']['se'])
    if 'tau_td_from' in v:
        s += ' (tau, Td from roll and pitch: %.4f, %.4f s)' % (v['tau_td_from']['tau'], v['tau_td_from']['Td'])
    if 'cannot_estimate' in v:
        s += ' CANNOT ESTIMATE ' + ','.join(v['cannot_estimate'])
    return s


def analyse(path, card_path):
    """Returns (report lines, model dict, exit code)."""
    P = []
    model = {'log': os.path.basename(path)}
    code = 0
    card = load_card(card_path)
    log = dflog.arrays(path, only=RECORDS)
    missing = [n for n in ('DMD', 'IMU', 'MOT', 'ESC', 'BAT') if n not in log]
    no_exc = 'EXC' not in log
    P.append('FLIGHT REPORT  log %s  (card %s)' % (os.path.basename(path), os.path.basename(card_path)))
    P.append('Reads EXC, DMD, IMU (instance 0), MOT, ESC, BAT, PARM, MSG, RCS, and PIDT, NAV, SETP for steps when RCS is empty, only. No simulator record (ROT, TRU, GND, PIL) is decoded. No location data is read or printed.')

    # ---- 1
    section(P, '1. LOG CHECK')
    if missing:
        P.append('MISSING RECORD: %s. The sections that need them are not produced.' % ', '.join(missing))
        code = 2
    if no_exc:
        P.append('NO EXCITATION RUN: the log has no EXC record (the vehicle flew with EXC_AXIS 0 or an image without the generator). Sections 2 and 6 are not produced.')
        code = 2
    msgs = log.get('MSG')
    keep = []
    if msgs is not None:
        for t, m in zip(msgs['TimeUS'], msgs['Message']):
            m = m.decode('latin1') if isinstance(m, bytes) else str(m)
            if any(w in m for w in ('estimator', 'controller', ' fw ', 'firmware', 'EXC', 'marv-sim', 'scenario', 'motor limit', 'battery', 'FAIL', 'PANIC', 'panic')):
                if not keep or keep[-1][1] != m:
                    keep.append((t, m))
    P.append('messages (firmware, estimator, controller, EXC, faults):')
    for t, m in keep[:40]:
        P.append('  %9.3f s  %s' % (t * 1e-6, m))
    if not keep:
        P.append('  none found')
    model['messages'] = [m for _, m in keep]
    runs, rt = [], []
    sig = None
    dt = None
    if not no_exc and 'DMD' in log and 'IMU' in log:
        try:
            sig = identify.signals(log)
        except SystemExit as e:
            P.append('DMD and IMU do not line up: %s' % e)
            missing.append('IMU rows at the DMD stamps')
            code = 2
    if sig is not None:
        dt = float(np.median(np.diff(sig['t']))) * 1e-6
        exc = log['EXC']
        runs = identify.runs_of(exc)
        identify.windows(sig['t'], runs, exc, dt)
        rt = run_table(log, runs, sig['t'])
    parm = log.get('PARM')
    t_first = rt[0]['t0_us'] if rt else (log['DMD']['TimeUS'][-1] if 'DMD' in log else 0)
    gains = {}
    if parm is not None:
        names = sorted({n.decode() if isinstance(n, bytes) else str(n) for n in parm['Name']})
        for n in names:
            if n.startswith(PARM_SHOW):
                gains[n] = parm_in_force(parm, n, t_first)
        P.append('EXC_*, ATC_* and PSC_* in force %s: %s' % ('at the first run' if rt else 'at the end of the log (no run)',
                                                           ', '.join('%s %.5g' % kv for kv in gains.items())))
    else:
        P.append('no PARM record: the gains in force are unknown')
    model['gains_in_force'] = gains
    exc_rows = log['EXC'] if 'EXC' in log else None
    if exc_rows is not None and not rt:
        P.append('EXC rows exist (%d) but no run: no excitation run was flown in this log.' % len(exc_rows))
    ref = refusals(exc_rows) if exc_rows is not None else []
    if rt:
        P.append('runs (%d):' % len(rt))
        for i, r in enumerate(rt):
            used = 'skip' not in runs[i]
            wave_p = {0: 'doublet', 1: 'chirp'}.get(int(r['parm_wave'])) if r['parm_wave'] is not None else None
            P.append('  run %d  %-6s %-7s scale %s  %8.3f s to %8.3f s  %d steps  peak demand %.4g  end %s (%s)  %s' % (
                i + 1, AXN.get(r['axis'], '?'), r['wave'], '%.3g' % r['parm_scale'] if r['parm_scale'] is not None else '?', r['t0_us'] * 1e-6, r['t_end_us'] * 1e-6,
                r['steps'], r['val_peak'], r['end'], END_WORDS.get(r['end'], 'no end row'),
                'USED by identify.py' if used else 'NOT used: ' + r['skip']))
            if wave_p and wave_p != r['wave']:
                P.append('         note: the demand shape reads %s but EXC_WAVE in force says %s' % (r['wave'], wave_p))
    P.append('refusals (%d)%s' % (len(ref), ':' if ref else ''))
    for t, ax, st in ref:
        P.append('  %9.3f s  axis %s  code %d: %s' % (t * 1e-6, AXN.get(ax, 'next' if ax == 5 else str(ax)), st, END_WORDS.get(st, '?')))
    model['runs'] = [{k: v for k, v in dict(r, used='skip' not in runs[i]).items() if k != 'win_us'} for i, r in enumerate(rt)]
    model['refusals'] = ref
    n_used = sum('skip' not in r for r in runs)
    if sig is not None and not rt:
        code = max(code, 2)
    elif rt and not n_used:
        P.append('NO COMPLETED EXCITATION RUN: sections 2 and 6 are not produced.')
        code = max(code, 2)

    # ---- 2
    section(P, '2. IDENTIFIED MODEL (tools/fit/identify.py, unchanged)')
    result = None
    if sig is None or not n_used:
        P.append('not produced: ' + ('no EXC record' if no_exc else 'DMD or IMU missing' if sig is None else 'no completed excitation run in the log'))
    else:
        exc = log['EXC']

        def d_of(r):
            d = np.zeros(len(sig['t']))
            d[r['k0']:r['k1'] + 1] = exc['Val'][r['rows']]
            return d

        waves = sorted({r['wave'] for r in runs if 'skip' not in r})
        sets = [('together', runs)] + ([(w, [r for r in runs if r['wave'] == w]) for w in waves] if len(waves) > 1 else [])
        ident, failed_any = {}, []
        for label, rs in sets:
            try:
                res, failed = identify.identify(sig, rs, d_of, dt)
            except Exception as e:  # identify raised on this subset: say so, keep going
                P.append('%s: identify.py failed: %r' % (label, e))
                code = max(code, 1)
                continue
            ident[label] = res
            failed_any += failed
            P.append('%s (%d runs):' % (label, sum('skip' not in r for r in rs)))
            for nm in ('roll', 'pitch', 'yaw', 'thrust'):
                v = res[nm]
                P.append('  %-6s runs %d  %s' % (nm, v.get('runs', 0), fmt_ident(v, 'g' if nm == 'thrust' else 'b')))
        result = ident.get('together')
        none = [nm for nm in ('roll', 'pitch', 'yaw', 'thrust') if not (result or {}).get(nm, {}).get('runs')]
        if failed_any:
            code = max(code, 1)
            P.append('axes that could not be estimated: ' + ', '.join(sorted(set(failed_any))))
        if none:
            code = max(code, 1)
            P.append('axes with no completed run: ' + ', '.join(none))
        model['identified'] = ident
        P.append('units: b in 1/(kg m^2) (rad/s^2 per N m of demand), g in 1/kg (m/s^2 per N of demand). Standard errors are identify.py\'s own (sandwich, Bartlett 0.3 s).')

    # ---- 3
    section(P, '3. CONDITIONS PER RUN (the result holds only here)')
    poles = parm_in_force(parm, 'MOT_POLES', 0) if parm is not None else None
    gr = cond = None
    if any(n in missing for n in ('MOT', 'ESC', 'BAT')):
        P.append('not produced: MOT, ESC or BAT missing')
        code = max(code, 2)
    else:
        if poles is None:
            P.append('MOT_POLES not in PARM: 14 magnets assumed (the card\'s board setting)')
            poles = 14.0
        gr = grid(log, card, poles)
        cond = conditions(gr, rt, log) if rt else []
        for i, (r, c) in enumerate(zip(rt, cond)):
            if c is None:
                P.append('  run %d %-6s: no MOT rows in the 0.2 s before the run' % (i + 1, AXN.get(r['axis'], '?')))
                continue
            P.append('  run %d %-6s base levels %s, pack %.2f V, hover thrust %.2f N from ESC speed (card kF), %s N demanded (DMD Thr)' % (
                i + 1, AXN.get(r['axis'], '?'), '/'.join('%.0f' % x for x in c['levels']), c['volt'], c['thrust_esc_n'],
                '%.2f' % c['thrust_dmd_n'] if c['thrust_dmd_n'] is not None else '?'))
        if not rt:
            a = gr['air']
            if a.any():
                P.append('  no run: airborne rows (thrust at least %.0f %% of card weight): %.1f s, median levels %s, pack %.2f V, thrust %.2f N' % (
                    100 * AIRBORNE_FRAC, a.sum() * float(np.median(np.diff(gr['t']))), '/'.join('%.0f' % x for x in np.median(gr['C'][a], 0)),
                    float(np.median(gr['V'][a])), float(np.median(gr['thrust'][a]))))
            else:
                P.append('  no airborne rows')
        model['conditions'] = [None if c is None else {k: (v.tolist() if hasattr(v, 'tolist') else v) for k, v in c.items()} for c in (cond or [])]

    # ---- 5 first (4 needs its numbers)
    motor = None
    s5 = []
    if gr is None:
        s5.append('not produced: MOT, ESC or BAT missing')
    else:
        dtm = float(np.median(np.diff(gr['t'])))
        try:
            mres, msum = motor_response(gr, rt, cond, card, log, dtm)
            sep = separation(mres)
            motor = (mres, msum, sep)
        except ValueError as e:
            s5.append('not produced: %s' % e)
            code = max(code, 1)
        except Exception as e:
            s5.append('not produced: the motor fit failed: %r' % e)
            code = max(code, 1)
    if motor:
        mres, msum, sep = motor
        s5.append('Basis: %s.' % msum['basis'])
        s5.append('Model per motor: speed target w = a + s dL + q dL^2 + cv dV (dL from the base level, dV from the base voltage %.2f V) at the commanded level delayed by Td;' % msum['V0'])
        s5.append('the speed follows it as a first-order lag with tau_up when the target is above the speed and tau_dn when below. Fitted to the ESC speed rows (every row, or only those differing from the one before when under %.0f %% do, see below) on airborne rows' % (100 * CHANGED_FRAC))
        s5.append(' with the commanded level within +-%.0f of the base level; the lag restarts after a gap and the next' % msum['D'])
        s5.append('%.2f s (3 x the card\'s larger time constant) gives no residual. D = %.0f levels = the 99th percentile of the flown excursion rounded up to 10, bounded %.0f..%.0f.' % (3 * max(card['tau_up'], card['tau_dn']), msum['D'], H_MIN, H_MAX))
        s5.append('ESC rows: %s. Td here includes the ESC telemetry\'s own delay and quantisation noise is in the residual.' % '; '.join(
            'motor %d %s (%.0f %% of rows differ from the row before)' % (m['motor'], 'every row used' if m['all_rows'] else 'only rows that differ used', 100 * m['changed_frac']) for m in mres))
        s5.append('Spread: the airborne rows split in %d consecutive parts, each fitted alone; +- is the larger of the fit\'s formal error and the spread/sqrt(parts). ESC speed = eRPM x 2 pi/60/%.0f pole pairs.' % (N_CHUNKS, msum['poles'] / 2))
        s5.append('  motor  base L  ESC Hz  parts  tau_up [ms]      tau_dn [ms]      Td [ms]     tangent s [rad/s/level]  gain up   gain dn   r_up    r_dn    rms [rad/s]  verdict')
        for m, sp in zip(mres, sep):
            p = m['par']
            c = m['chunks']
            sq = math.sqrt(max(c, 1))
            fse = m['formal_se']
            rate_no = any(w.startswith('ESC updates') for w in sp['why'])
            tag = 'tau_up and tau_dn %s' % ('SEPARATED' if sp['separated'] else 'NOT separated' + (': ' + '; '.join(sp['why']) if sp['why'] else ' (difference under 2 standard errors)'))
            tcell = ('   not resolved          ' + 'not resolved      ' + ' n/a ') if rate_no else '%5.1f +- %-5.1f   %5.1f +- %-5.1f   %5.2f' % (
                1e3 * p['tau_up'], 1e3 * sp['su'], 1e3 * p['tau_dn'], 1e3 * sp['sd'], 1e3 * p['Td'])
            s5.append('  %d      %5.0f   %6.0f  %d      %s      %.3f +- %.3f            %.3f     %.3f     %.3f   %.3f   %.2f         %s' % (
                m['motor'], m['L0'], m['esc_hz'], c, tcell, p['s'],
                max(fse['s'], m['spread']['s'] / sq if c >= 2 else 0), m['gain_up'], m['gain_dn'], m['r_up'], m['r_dn'], m['rms'], tag))
        ok = [(m, sp) for m, sp in zip(mres, sep) if not sp['why']]
        if ok and len(ok) == 4:
            tu, td = np.mean([m['par']['tau_up'] for m in mres]), np.mean([m['par']['tau_dn'] for m in mres])
            s5.append('mean of the four motors: tau_up %.1f ms, tau_dn %.1f ms (card: %.0f / %.0f ms, a placeholder); local gain going up %.3f, going down %.3f rad/s per level; r_up %.3f, r_dn %.3f.' % (
                1e3 * tu, 1e3 * td, 1e3 * card['tau_up'], 1e3 * card['tau_dn'], np.mean([m['gain_up'] for m in mres]), np.mean([m['gain_dn'] for m in mres]),
                np.mean([m['r_up'] for m in mres]), np.mean([m['r_dn'] for m in mres])))
        else:
            s5.append('Time constants NOT RESOLVED for the motors whose verdict above names a reason (no number is given); the gains and r above hold for the static curve only.')
        s5.append('The curve is a quadratic in the level: a bend inside +-D (a knee) is only approximated, and that error is NOT in the +- shown.')
        s5.append('gain up / down = secant slope of the fitted curve over +D / -D from the base level; r = PN-5\'s ratio of d(speed^2) to the card line\'s, so r is the')
        s5.append('motor\'s effective torque and thrust gain relative to what the allocator asks. The model uses one static curve both ways: a gain that differs by direction other')
        s5.append('than through the curve\'s curvature is not resolved; the up/down difference reported is the time constant.')
        model['motors'] = [{'motor': m['motor'], 'base_level': m['L0'], 'esc_hz': m['esc_hz'], 'parts': m['chunks'], 'params': m['par'], 'formal_se': m['formal_se'],
                            'spread': m['spread'], 'rms': m['rms'], 'at_bound': m['at_bound'], 'r_up': m['r_up'], 'r_dn': m['r_dn'], 'gain_up': m['gain_up'],
                            'gain_dn': m['gain_dn'], 'r_spread': m['r_spread'], 'separated': s['separated'], 'why_not': s['why']} for m, s in zip(mres, sep)]
        model['motor_summary'] = {'D': msum['D'], 'V0': msum['V0'], 'poles': msum['poles'], 'basis': msum['basis']}

    # ---- 4
    section(P, '4. COMPARISON WITH THE CARD')
    jc, mc = card['J'], card['m']
    if result is None and not motor:
        P.append('not produced: no identified model and no motor response')
    else:
        rows = [('roll', 0), ('pitch', 1), ('yaw', 2)]
        r_bar = r_se = None
        if motor:
            mres, msum, sep = motor
            rb = [0.5 * (m['r_up'] + m['r_dn']) for m in mres]
            r_bar = float(np.mean(rb))
            ses = []
            for m in mres:
                c = m['chunks']
                ses.append(np.std(m['r_bar_chunks'], ddof=1) / math.sqrt(c) if c >= 2 else float('nan'))
            r_se = float(math.sqrt(np.nansum(np.square(ses))) / 4) if np.isfinite(ses).any() else float('nan')
            P.append('Motor response of this log (section 5): per motor mean of r_up and r_dn: %s; mean r = %.3f +- %.3f (spread over the four motors %.3f).' % (
                ', '.join('%.3f' % x for x in rb), r_bar, r_se, float(np.std(rb, ddof=1))))
            P.append('r multiplies the card\'s torque and thrust gain: the plant answers a demand with r x the card line\'s change of speed squared, at this base level and voltage %.2f V.' % msum['V0'])
        else:
            P.append('the motors\' local response could not be measured in this log (section 5): only the raw comparison is given.')
        comp = {}
        if result is not None:
            P.append('axis    identified   card (1/J, 1/m)   raw ratio    ratio / r (b or g against card x motor)   implied J or m [x card]   implied J or m')
            for nm, i in rows + [('thrust', 3)]:
                v = result[nm]
                q = 'g' if nm == 'thrust' else 'b'
                if not v.get('runs') or q not in v or 'error' in v:
                    P.append('%-6s  not identified' % nm)
                    continue
                cardv = 1 / mc if nm == 'thrust' else 1 / jc[i]
                x, sx = v[q]['value'], v[q]['se']
                raw = x / cardv
                line = '%-6s  %-10.4g   %-15.4g   %.3f' % (nm, x, cardv, raw)
                rec = {'identified': x, 'se': sx, 'card': cardv, 'raw_ratio': raw}
                if r_bar:
                    corr = raw / r_bar
                    imp = r_bar / x
                    rel = math.hypot(sx / x, r_se / r_bar) if np.isfinite(r_se) else float('nan')
                    ref_v = mc if nm == 'thrust' else jc[i]
                    line += '        %.3f                                    %.3f +- %.3f              %.5g %s' % (corr, imp / ref_v, imp / ref_v * rel, imp, 'kg' if nm == 'thrust' else 'kg m^2')
                    rec.update(ratio_corrected=corr, implied=imp, implied_over_card=imp / ref_v, implied_rel_unc=rel)
                comp[nm] = rec
                P.append(line)
            if r_bar:
                P.append('Implied value = (kF true / kF card) x r / identified, with kF true = the card\'s kF %.3g (propulsion.thrust_coefficient, card range %s %%) ASSUMED;' % (
                    card['kF'], card['kF_range_pct']))
                P.append('+- = identified standard error and the spread of r in quadrature. The implied J and m scale 1:1 with the true kF: they cannot be separated from kF in one flight.')
                if 'roll' in comp and 'thrust' in comp:
                    for nm, i in (('roll', 0), ('pitch', 1)):
                        if nm in comp:
                            P.append('  J/m implied by %s: %.4g m^2 = g/b, independent of kF and of r when they are the same for torque and thrust; card J/m: %.4g m^2 (ratio %.3f)' % (
                                nm, comp['thrust']['identified'] / comp[nm]['identified'], jc[i] / mc, comp['thrust']['identified'] / comp[nm]['identified'] / (jc[i] / mc)))
                P.append('  yaw: the implied J_zz also assumes the card\'s moment coefficient %.4g m (a placeholder, range "ask"); K_M and J_zz cannot be separated.' % card['km'])
                P.append('  A payload or a mass error changes m and J together; the log cannot tell which, and cannot say where the mass sits. Inertia products are not identified.')
        if gr is not None and gr['air'].any() and 'IMU' in log:
            imu = log['IMU'][log['IMU']['I'] == 0]
            ki = np.searchsorted(imu['TimeUS'], (gr['t'] * 1e6).astype(np.int64))
            ki = np.clip(ki, 0, len(imu) - 1)
            ok = gr['air'] & (imu['TimeUS'][ki] == (gr['t'] * 1e6).astype(np.int64))
            if ok.sum() > 1000:
                az = np.abs(imu['AccZ'][ki][ok].astype(float))
                mapp = gr['thrust'][ok] / az
                P.append('Independent hover cross-check: apparent mass = kF(card) x sum(ESC speed^2) / |specific force z| over %.1f s of airborne rows: median %.3f kg (middle half %.3f..%.3f), card %.3f kg.' % (
                    ok.sum() * float(np.median(np.diff(gr['t']))), np.median(mapp), *np.percentile(mapp, [25, 75]), mc))
                P.append('  It carries the same kF assumption as the implied mass above, and no identifier output; both are m x kF(card)/kF(true), so they agree when r and g are right.')
                comp['apparent_mass_kg'] = float(np.median(mapp))
        model['comparison'] = comp
        model['card'] = {'J_diag': jc.tolist(), 'm': mc, 'kF': card['kF'], 'tau_up': card['tau_up'], 'tau_dn': card['tau_dn'], 'file': os.path.basename(card_path)}
        model['r_bar'] = {'value': r_bar, 'se': r_se}

    # ---- 5 text
    section(P, '5. MOTOR RESPONSE GOING UP AND GOING DOWN (ESC speed against commanded level)')
    P.extend(s5)

    # ---- 6
    section(P, '6. PREDICTED AGAINST MEASURED ON STICK STEPS THE MODEL WAS NOT FITTED TO')
    if result is None:
        P.append('not produced: no identified model (section 2)')
    else:
        steps, why, src = find_steps(log)
        P.append('stick source: ' + src)
        model['step_source'] = src
        keep_s, why2 = disjoint(steps, rt)
        for w in why + why2:
            P.append('  not used: ' + w)
        if not keep_s:
            P.append('NO STICK STEP FOUND outside the excitation windows: nothing to predict. The card asks for a half-stick step of 1 s then centre, in roll and in pitch.')
            code = max(code, 1)
        else:
            gyr = imu_rates(log, sig['t'])
            th = {}
            for nm, ax in (('roll', 0), ('pitch', 1)):
                v = result[nm]
                th[nm] = (v['b']['value'], v['tau']['value'], v['Td']['value']) if v.get('runs') and 'b' in v and 'tau' in v and 'cannot_estimate' not in v else None
            cardtau = 0.5 * (card['tau_up'] + card['tau_dn'])
            cm = {'roll': (1 / jc[0], cardtau, 0.0), 'pitch': (1 / jc[1], cardtau, 0.0)}
            cr = {'roll': (r_bar / jc[0], cardtau, 0.0), 'pitch': (r_bar / jc[1], cardtau, 0.0)} if r_bar else {}
            allres = []
            P.append('Open-loop run of each model from the logged demand (DMD torque of the axis, trim = its mean over the %.1f s before the step) over the step window, from the rate measured just before the step; compared with the gyro (instance 0).' % STEP_LEAD_S)
            P.append('Windows: lead-in %.1f s before the stick rises to %.1f s after it returns. Each is proven clear of every excitation run\'s identify.py window (%.1f s before the first row to %.1f s after the last), skipped runs included; the gap is shown.' % (
                STEP_LEAD_S, STEP_TAIL_S, identify.PRE_S, identify.POST_S))
            P.append('  step                         stick mode gap to nearest run  | identified: rms dps, var explained | card: rms dps, var explained | card x r: rms dps, var explained | measured peak [dps]')
            for s in keep_s:
                ax = s['axis']
                recs = step_checks([s], {'identified': th[ax], 'card': cm[ax], 'cardxr': cr.get(ax)}, sig, gyr, dt)[0]
                allres.append(recs)
                if 'error' in recs:
                    P.append('  %-6s at %6.2f s: %s' % (ax, s['ton'], recs['error']))
                    continue
                mm = recs['models']

                def cell(k):
                    return '%6.2f, %6.3f' % (mm[k]['rms_dps'], mm[k]['ve']) if k in mm else '      n/a      '

                P.append('  %-6s %6.2f..%6.2f s (%.2f s)  %+.2f m%d %6s s  | %s | %s | %s | %.1f' % (
                    ax, s['ton'], s['toff'], s['toff'] - s['ton'], s['amp'], s['mode'], '%.2f' % s['gap_s'] if np.isfinite(s['gap_s']) else 'none', cell('identified'), cell('card'), cell('cardxr'),
                    recs['peak_meas_dps']))
            P.append('No pass limit is approved yet for these numbers; they are printed, not judged. Var explained = 1 - sum(err^2)/sum((rate - mean rate)^2) over the window.')
            P.append('The card model is b = 1/J (card), tau = the mean of the card\'s up and down time constants (%.4f s), Td = 0 (the card holds no delay). "card x r" multiplies its b by the mean motor ratio r of section 4.' % cardtau)
            model['steps'] = [{'step': {k: v for k, v in x['step'].items()}, 'models': x.get('models'), 'peak_meas_dps': x.get('peak_meas_dps'), 'error': x.get('error')} for x in allres]
            if all('error' in x for x in allres):
                code = max(code, 1)
    return P, model, code


def write_all(path, out, card_path, debug=False):
    if in_git(out):
        print('refused: %s lies inside the git repository at %s; give a folder outside any repository' % (out, in_git(out)))
        return 2
    if not os.path.isfile(path):
        print('refused: %s is not a file' % path)
        return 2
    os.makedirs(out, exist_ok=True)
    dest = os.path.join(out, os.path.basename(path))
    if os.path.exists(dest) and not os.path.samefile(dest, path):
        if sha256(dest) != sha256(path):
            print('refused: %s exists in the folder and differs from the log given' % dest)
            return 2
    elif not os.path.exists(dest):
        shutil.copy2(path, dest)
    try:
        lines, model, code = analyse(dest, card_path)
    except SystemExit as e:
        lines, model, code = ['FLIGHT REPORT', 'stopped: %s' % e], {}, 2
    except Exception as e:
        if debug:
            raise
        lines, model, code = ['FLIGHT REPORT', 'stopped: internal error %r (use --debug for the traceback)' % e], {}, 2
    lines.append('')
    lines.append('exit code %d (0 all sections produced, 1 a part could not be produced, 2 refused or unusable)' % code)
    lines.append('log sha256 %s' % sha256(dest))
    model['exit_code'] = code
    open(os.path.join(out, 'report.txt'), 'w').write('\n'.join(lines) + '\n')
    json.dump(model, open(os.path.join(out, 'model.json'), 'w'), indent=1, default=lambda o: o.tolist() if hasattr(o, 'tolist') else str(o))
    with open(os.path.join(out, 'SHA256SUMS'), 'w') as f:
        for n in (os.path.basename(dest), 'report.txt', 'model.json'):
            f.write('%s  %s\n' % (sha256(os.path.join(out, n)), n))
    print('\n'.join(lines))
    return code


# ---------------------------------------------------------------------------------------------------------------- self test

def synth_motor(seed, tau_up, tau_dn, td, dt=0.00125, n=60000, rate_hz=None):
    """A motor with known different up and down constants: a piecewise-constant level with steps plus dither, a curved speed law, a sagging
    voltage, speed = exact first-order lag of the target delayed by td; ESC rows every step (or every 1/rate_hz)."""
    rng = np.random.default_rng(seed)
    tm = np.arange(n) * dt
    hold = np.repeat(rng.normal(0, 25, n // 240 + 1), 240)[:n]
    c = 560 + hold + rng.normal(0, 4, n)
    v = 15.6 - 0.002 * (c - 560) + 0.3 * np.sin(2 * np.pi * tm / 17)
    a, s, q, cv = 780.0, 1.15, -2.5e-4, 40.0
    d = np.interp(tm - td, tm, c) - 560
    T = a + s * d + q * d * d + cv * (v - 15.6)
    w, out = T[0], np.empty(n)
    au, ad = 1 - math.exp(-dt / tau_up), 1 - math.exp(-dt / tau_dn)
    for i in range(n):
        out[i] = w
        x = T[i] - w
        w += (au if x > 0 else ad) * x
    e = out + rng.normal(0, 0.3, n)
    te, ee = tm, e
    if rate_hz:
        k = max(int(round(1 / (rate_hz * dt))), 1)
        te, ee = tm[::k], e[::k]
    return tm, c, v, te, ee, dict(a=a, s=s, q=q, cv=cv)


def self_test():
    ok = True
    # section 5: known different up and down constants must be recovered, and the verdict must say so
    card = {'w1': 94.8, 'slope': 1.2064, 'lmin': 1, 'lmax': 2000, 'tau_up': 0.045, 'tau_dn': 0.06}
    tm, c, v, te, e, tr = synth_motor(1, 0.035, 0.075, 0.004)
    dt = 0.00125
    rows = np.arange(len(tm))
    par, se, rms, bound, n, z = motor_model_fit(tm, c, v, te, e, rows, 560.0, 15.6, dt, 0.18)
    print('section 5, full rate: tau_up %.4f (true 0.035), tau_dn %.4f (true 0.075), Td %.4f (true 0.004), s %.3f (true %.3f), q %.2e (true %.1e), rms %.2f' % (
        par['tau_up'], par['tau_dn'], par['Td'], par['s'], tr['s'], par['q'], tr['q'], rms))
    ok &= abs(par['tau_up'] - 0.035) < 0.003 and abs(par['tau_dn'] - 0.075) < 0.004 and abs(par['Td'] - 0.004) < 0.002 and abs(par['s'] - 1.15) < 0.02
    ok &= par['tau_dn'] / par['tau_up'] > 1.8 and not bound
    # the same with ESC updates at 100 Hz: the fit still holds; at 10 Hz the verdict must refuse
    for hz, expect_refuse in ((100, False), (10, True)):
        tm, c, v, te, e, tr = synth_motor(2, 0.035, 0.075, 0.004, rate_hz=hz)
        par, se, rms, bound, n, z = motor_model_fit(tm, c, v, te, e, rows, 560.0, 15.6, dt, 0.18)
        res = {'par': par, 'formal_se': se, 'spread': {'tau_up': 0.0, 'tau_dn': 0.0}, 'chunks': 4, 'at_bound': bound, 'esc_hz': float(hz)}
        sp = separation([res])[0]
        print('  ESC %3d Hz: tau_up %.4f tau_dn %.4f  refused=%s (%s)' % (hz, par['tau_up'], par['tau_dn'], bool(sp['why']), '; '.join(sp['why']) or 'enough updates'))
        ok &= bool(sp['why']) == expect_refuse
        if not expect_refuse:
            ok &= abs(par['tau_up'] - 0.035) < 0.005 and abs(par['tau_dn'] - 0.075) < 0.008
    # r from the fitted curve against a hand value: w = a + s dL, card line slope 1.2064
    r_up, r_dn, g_up, g_dn = secant_ratios({'a': 735.6, 's': 1.2064, 'q': 0.0}, card, 532.0, 100.0)
    ok &= abs(r_up - 1.0) < 0.02 and abs(r_dn - 1.0) < 0.02 and abs(g_up - 1.2064) < 1e-9
    print('  secant ratio check on the card line itself: r_up %.4f r_dn %.4f (expect 1)' % (r_up, r_dn))

    # section 6: a known plant driven by a logged demand; true model near-perfect, a card with b 20 % wrong and no delay must score worse
    rng = np.random.default_rng(3)
    dt = 0.00125
    n = int(8.0 / dt)
    t = np.arange(n) * dt
    b0, tau0, td0 = 190.0, 0.0525, 0.0044
    u = np.zeros(n)
    u[int(3.0 / dt):int(3.4 / dt)] = 0.12
    u[int(3.4 / dt):int(3.9 / dt)] = -0.10
    u += 0.004 * rng.normal(size=n) * 0 + 0.01
    om = identify.model([b0, tau0, td0], u - u[:int(2.5 / dt)].mean(), dt, 2).cumsum() * dt
    gyr = np.zeros((n, 3))
    gyr[:, 0] = om + rng.normal(0, 1.4e-3, n)
    sig_t = (t * 1e6).astype(np.int64)
    stick = np.zeros(n)
    stick[int(3.0 / dt):int(4.0 / dt)] = 0.5
    log = {'RCS': np.array(list(zip((t * 1e6).astype(np.uint64)[::5], stick[::5], np.zeros(len(stick[::5])), np.zeros(len(stick[::5])), np.zeros(len(stick[::5])),
                                    np.ones(len(stick[::5]), int))), dtype=[('TimeUS', '<u8'), ('R', 'f4'), ('P', 'f4'), ('T', 'f4'), ('Y', 'f4'), ('Arm', 'u1')])}
    steps, why, _ = find_steps(log)
    ok &= len(steps) == 1
    far = [{'win_us': (int(7.0e6), int(7.9e6))}]
    over = [{'win_us': (int(3.2e6), int(3.9e6))}]
    k1, w1 = disjoint([dict(s) for s in steps], far)
    k2, w2 = disjoint([dict(s) for s in steps], over)
    print('section 6: step found %d, kept with a distant run window %d (gap %.2f s), rejected with an overlapping one %d' % (len(steps), len(k1), k1[0]['gap_s'] if k1 else -1, len(k2) == 0))
    ok &= len(k1) == 1 and len(k2) == 0
    sig = {'t': sig_t, 'u': np.c_[u, u, u, u]}
    sc = step_checks(k1, {'identified': (b0, tau0, td0), 'card': (b0 * 0.8, 0.0525, 0.0), 'bad': (b0 * 0.5, 0.0525, 0.0)}, sig, gyr, dt)[0]['models']
    for k, vv in sc.items():
        print('  %-10s rms %.2f dps, variance explained %.4f' % (k, vv['rms_dps'], vv['ve']))
    ok &= sc['identified']['ve'] > 0.99 and sc['identified']['ve'] > sc['card']['ve'] > sc['bad']['ve']
    print('self-test', 'PASS' if ok else 'FAIL')
    return 0 if ok else 1


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('log', nargs='?')
    ap.add_argument('--out')
    ap.add_argument('--card', default=os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'marv-card', 'marv.toml'))
    ap.add_argument('--self-test', action='store_true')
    ap.add_argument('--debug', action='store_true')
    a = ap.parse_args()
    if a.self_test:
        return self_test()
    if not a.log or not a.out:
        ap.error('give <log.BIN> and --out <folder>, or --self-test')
    return write_all(a.log, a.out, a.card, a.debug)


if __name__ == '__main__':
    sys.exit(main())
