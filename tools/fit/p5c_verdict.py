#!/usr/bin/env python3
"""Section 1 of after_flight.py: the P5-C verdict for 1, 4 and 8 averaged runs, as PN-8 (docs/plan.md in the firmware repository) defines it.

What is here and what is reused: the simulated flights go through marv-run with the board's exported parameters, the PN-5 truth per run
comes from identify_blind (run_truths, local_truth, true_values, Hover), the real-signal selection starts from signal_check.clean_runs
(Angle mode, airborne, no saturation, pack >= 14.4 V, no missing step), the identifier is identify.identify, unchanged, called in the same
process on the same signal arrays identify.signals builds from the flight's DMD and IMU records.
What is new: hands-off windows (the firmware's stick rule, excite.rs, plus 1 s of quiet before), the 8-run flights, the draws and the verdict.
"""
import json
import math
import os
import pickle
import re
import subprocess
import sys
import tomllib
import concurrent.futures as cf
from pathlib import Path

import numpy as np
from scipy.stats import chi2

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import dflog
import identify
import identify_blind as ib
import signal_check as sc

ROOT = ib.ROOT
STICK_BAND = 0.10          # excite.rs STICK_BAND_NORM
Q_S = 1.0                  # PN-8: 1 s of quiet before the window
MARGIN_S = sc.MARGIN_S     # 0.2 s each side of the identifier's window, as signal_check
PRE_S, POST_S = identify.PRE_S, identify.POST_S
RUN_S = {'doublet': 1.2, 'chirp': 3.0}      # longest run of the wave (torque), excite.rs DOUBLET_TORQUE_* and CHIRP_US
STEP_S = 1.245e-3          # the real log's step
SIM_STEP_S = 1.25e-3
STRIDE = 40                # candidate window starts every 40 steps (50 ms)
SEEDS = list(range(801, 811))
ROUNDS = 8
K_MIN = 8
S_MIN = 5
Z90 = 1.6449
JUDGED = ['b.roll', 'b.pitch', 'b.yaw', 'tau_plus_Td.roll', 'tau_plus_Td.pitch', 'tau_plus_Td.yaw', 'g']
RECORDS = {'IMU', 'DMD', 'MOT', 'BAT', 'RCS', 'FMT'}


# ---- real hands-off windows ---------------------------------------------------------------------------------------------------------

def window_steps(wave):
    """(quiet steps before, total steps) of a window of the wave: 1 s quiet, margin, the identifier's pre, the longest run, post, margin."""
    q = int(round(Q_S / STEP_S))
    return q, q + int(round((MARGIN_S + PRE_S + RUN_S[wave] + POST_S + MARGIN_S) / STEP_S))


def real_windows(path, name, wave):
    """Non-overlapping hands-off windows of one real log: a list of dicts (log, t0_s, gyr (L,3), acc (L,3), u (L,4: Thr TX TY TZ)).
    A window of L steps starting at i, run start at s = i + Q: inside one clean span of signal_check.clean_runs (Angle mode, airborne,
    DMD Sat 0, pack >= 14.4 V, no missing step); roll and pitch within +-0.10 from i to s (excite.rs refusal), and from s to the end
    all four sticks within 0.10 of their value at s (excite.rs abort). Greedy from the start of each span, candidate starts every 50 ms."""
    d = dflog.arrays(str(path), only=RECORDS)
    for need in ('IMU', 'DMD', 'MOT', 'BAT', 'RCS'):
        if need not in d or len(d[need]) == 0:
            raise ValueError(f'{name}: no {need} record')
    runs, good, k = sc.clean_runs(d, sc.MODE_ANGLE)
    q, L = window_steps(wave)
    s_off = q + int(round((MARGIN_S + PRE_S) / STEP_S))     # the run starts here, inside the window (PN-8 amendment 1, point 1)
    t = d['DMD']['TimeUS'].astype(np.int64)
    rc = d['RCS']
    j = np.clip(np.searchsorted(rc['TimeUS'], t, side='right') - 1, 0, len(rc) - 1)
    stk = np.stack([rc[c][j] for c in 'RPTY'], 1).astype(float)
    i0 = d['IMU'][d['IMU']['I'] == 0]
    out = []
    for a, b in runs:
        i = a
        while i + L <= b:
            s = i + s_off
            x = stk[i:i + L]
            ok = np.all(np.abs(x[:s_off, :2]) <= STICK_BAND - 1e-6) and np.all(np.abs(x[s_off:] - stk[s]) <= STICK_BAND - 1e-6)
            if ok:
                rows = i0[k[i:i + L]]
                out.append(dict(log=name, t0_s=float(t[i]) * 1e-6, i0=i, span=(a, b),
                                gyr=np.stack([rows['GyrX'], rows['GyrY'], rows['GyrZ']], 1).astype(float),
                                acc=np.stack([rows['AccX'], rows['AccY'], rows['AccZ']], 1).astype(float),
                                u=np.stack([d['DMD'][c][i:i + L] for c in ('Thr', 'TX', 'TY', 'TZ')], 1).astype(float)))
                i += L
            else:
                i += STRIDE
    mark_stretches(out)
    return out


def mark_stretches(wins):
    """Windows of one clean span with at most Q_S (1 s) between the end of one and the start of the next belong to one hands-off stretch
    (they share their quiet time); `stretch` is a running number per log, `order` the position in time."""
    k, last = -1, None
    _, L = window_steps('doublet')
    for n, w in enumerate(sorted(wins, key=lambda x: x['i0'])):
        L_w = len(w['gyr'])
        if last is None or w['span'] != last['span'] or (w['i0'] - (last['i0'] + len(last['gyr']))) * STEP_S > Q_S:
            k += 1
        w['stretch'], w['order'], last = (w['log'], k), n, w


# ---- the simulated flights ----------------------------------------------------------------------------------------------------------

WAVE_BASE = {'doublet': 'excite', 'chirp': 'excite-chirp'}


def scenario_text8(wave):
    """scenarios/excite[-chirp].toml with 8 rounds of the four axes (EXC_AXIS next): every flick is preceded by 2.5 s in Altitude hold
    (the height is taken back, as in the P5-D rehearsal) and 1 s of Angle mode; a flick holds the switch high through the delay (0.5 s),
    the run and 0.5 s; the sticks stay centred. Chunks of consecutive runs do not overlap (checked by the caller)."""
    text = (ROOT / 'scenarios' / f'{WAVE_BASE[wave]}.toml').read_text()
    run = RUN_S[wave]
    row = '  { t_s = %.3f, roll = 0.0, pitch = 0.0, yaw = 0.0, throttle = 0.487, arm = true, excite = %s, mode = "%s" },'
    m = re.search(r'script = \[\n(.*?)\n\]', text, re.S)
    head = [x for x in m.group(1).split('\n') if re.search(r't_s = (0\.0|0\.020|0\.040),', x)]
    assert len(head) == 3
    body, t = [], 3.0
    for k in range(4 * ROUNDS):
        run_s = 1.0 if (wave == 'doublet' and k % 4 == 3) else run
        body += [row % (t, 'false', 'high'), row % (t + 2.5, 'false', 'low'), row % (t + 3.5, 'true', 'low'), row % (t + 3.5 + 0.5 + run_s + 0.5, 'false', 'low')]
        t += 3.5 + 0.5 + run_s + 0.5 + 0.5
    text = text[:m.start(1)] + '\n'.join(head + body) + text[m.end(1):]
    text, n = re.subn(r'(?m)^duration_s\s*=\s*[0-9.]+', f'duration_s = {t:.1f}', text)
    assert n == 1
    return text


def params_file(board_params, out):
    """The board's export (NAME TAB VALUE TAB type) as marv-run's NAME,VALUE file."""
    rows = []
    for line in Path(board_params).read_text().splitlines():
        f = line.split('\t')
        if len(f) >= 2 and f[0] != 'name':
            rows.append(f'{f[0]},{f[1]}')
    Path(out).write_text('# board export, converted to NAME,VALUE\n' + '\n'.join(rows) + '\n')
    return out


class Flights:
    def __init__(self, ctx):
        self.ctx = ctx
        self.work = Path(ctx['work']) / 'p5c'
        for sub in ('raw', 'flights', 'scen'):
            (self.work / sub).mkdir(parents=True, exist_ok=True)
        self.card = ib.load_card()
        self.bin = ib.tool('target/release/marv-run', 'marv-run')
        self.example = ib.tool('target/release/examples/blind_truth', 'the open-loop truth tool')
        self.params = params_file(ctx['params'], self.work / 'board.params')
        self.plant_card = ctx.get('plant_card')
        self.hover = ib.Hover(self.card, self.example, self.work, self.plant_card)
        self.plants = [p for p in ib.PLANTS if p.get('gated', True)]
        self.truth = {p['name']: ib.true_values(p, self.card, 'step', self.plant_card) for p in ib.PLANTS}
        self.tag = json.dumps(dict(params=sc_sha(self.params), plant_card=ctx.get('plant_card') and sc_sha(ctx['plant_card']), rounds=ROUNDS,
                                   bin=int(os.path.getmtime(self.bin))))
        self.scen = {}
        base = {w: ROOT / 'scenarios' / f'{WAVE_BASE[w]}.toml' for w in WAVE_BASE}
        nominal = self.plants[0]
        for w in WAVE_BASE:
            p = self.work / 'scen' / f'{w}-8.toml'
            p.write_text(scenario_text8(w))
            self.scen[w] = p
            self.hover.factor(nominal, base[w])
        self.base = base
        self.gains = None

    def path(self, wave, plant, seed):
        return self.work / 'flights' / f'{wave}-{plant["name"]}-{seed}.pkl'

    def fly(self, job):
        wave, plant, seed = job
        out = self.path(wave, plant, seed)
        if out.is_file():
            try:
                z = pickle.loads(out.read_bytes())
                if z['tag'] == self.tag:
                    return z['meta']
            except Exception:
                pass
        h = self.hover.factor(plant, self.base[wave])
        scen = self.work / 'scen' / f'{wave}-{plant["name"]}.toml'
        tmp = scen.with_name(f'{scen.stem}.{seed}.tmp')
        tmp.write_text(ib.scenario_text(self.scen[wave], plant, h['factor'] if (plant['name'] != 'nominal' or self.plant_card) else 1.0))
        os.replace(tmp, scen)
        raw = self.work / 'raw' / f'{wave}-{plant["name"]}-{seed}.BIN'
        cmd = [str(self.bin), '--card', str(ROOT / 'marv-card/marv.toml'), '--env', str(ROOT / 'env/default.toml'), '--seed', str(seed), '--scenario', str(scen),
               '--out', str(raw), '--estimator', 'eskf3', '--controller', 'pid', '--preroll', '2.0', '--params', str(self.params)]
        if plant['point']:
            cmd += ['--point', plant['point']]
        if self.ctx.get('plant_card'):
            cmd += ['--plant-card', str(self.ctx['plant_card'])]
        r = subprocess.run(['nice'] + cmd, cwd=ROOT, capture_output=True, text=True)
        text = r.stdout + r.stderr
        info = ib.parse_flight_output(text, 4 * ROUNDS)
        info['flags'] = [f for f in info['flags']]
        if not raw.is_file():
            return dict(job=[wave, plant['name'], seed], flags=['no log written: ' + text[-200:]], gains='')
        g = re.search(r'^gains\s+(.*)$', text, re.M)
        meta = dict(job=[wave, plant['name'], seed], flags=info['flags'], gains=g.group(1) if g else '', verdict=info['verdict'])
        try:
            air = ib.left_air(raw)
            if air and air['min_cos_tilt'] < 0.5:
                meta['flags'].append(f'left the air: min cos tilt {air["min_cos_tilt"]:.2f}')
            data = dflog.arrays(str(raw), only=identify.RECORDS | {'FMT'})
            sig = identify.signals(data)
            dt = float(np.median(np.diff(sig['t']))) * 1e-6
            exc = data['EXC']
            runs = identify.runs_of(exc)
            identify.windows(sig['t'], runs, exc, dt)
            for rr in runs:
                rr['vals'] = np.asarray(exc['Val'][rr['rows']], float)
                rr['rows'] = None
            truths = ib.run_truths(raw, info['runs'], self.card, plant, self.example, scen, 1.0, self.plant_card)
            if len(truths) != len(runs):
                meta['flags'].append(f'{len(runs)} EXC runs, {len(truths)} timed runs')
            out.write_bytes(pickle.dumps(dict(tag=self.tag, meta=meta, t=sig['t'], y=sig['y'], u=sig['u'], dt=dt, runs=runs, truths=truths), protocol=4))
        finally:
            raw.unlink(missing_ok=True)
        return meta


def sc_sha(path):
    import hashlib
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()[:16]


# ---- real windows added to a simulated flight, the identifier, the error ------------------------------------------------------------

AXIS = ['roll', 'pitch', 'yaw', 'thrust']


def add_windows(z, used, wins, scale):
    """The flight's signal arrays (identify.signals layout: y = gyro difference x3 and AccZ, u = TX TY TZ Thr) with, around every used
    run, a real hands-off window added (mean removed, weights as signal_check.inject). `wins[j]` is the window of run j."""
    y, u = z['y'].copy(), z['u'].copy()
    dt = z['dt']
    n = len(y)
    add_g, add_a, add_u = np.zeros((n, 3)), np.zeros(n), np.zeros((n, 4))
    pre, post = int(round(PRE_S / dt)), int(round(POST_S / dt))
    m, q = int(round(MARGIN_S / dt)), int(round(Q_S / dt))
    full = {j: (z['runs'][j]['k0'] - pre - m, z['runs'][j]['k1'] + post + m) for j in used}
    order = sorted(used, key=lambda j: full[j][0])
    for pos, j in enumerate(order):
        r, w = z['runs'][j], wins[j]
        fs, fe = full[j]
        lo = fs - q
        # signal_check.inject's weights: 1 over the identifier's window plus margins, a raised cosine from the previous run's window end
        # (1.5 s before the first run) up to it, and down to the next one's start (2 s after the last); the real data exist over this
        # run's hands-off window only, so nothing is added outside it, and never inside another run's identifier window
        lo_sc = full[order[pos - 1]][1] if pos > 0 else fs - int(round(sc.FADE_IN_S / dt))
        hi_sc = full[order[pos + 1]][0] if pos + 1 < len(order) else fe + int(round(sc.FADE_OUT_S / dt))
        if lo <= lo_sc:
            raise ValueError('injected window reaches into another run\'s window')
        end = min(lo + len(w['gyr']) - 1, hi_sc - 1)      # a window longer than the run (thrust doublet) also gives its tail, faded out as inject does
        length = end - lo + 1
        if lo < 0 or end >= n or length < fe - lo + 1:
            raise ValueError('window does not fit')
        idx = np.arange(lo, end + 1)
        wt = np.ones(length)
        up, dn = idx < fs, idx > fe
        wt[up] = 0.5 - 0.5 * np.cos(np.pi * (idx[up] - lo_sc) / (fs - lo_sc))
        wt[dn] = 0.5 + 0.5 * np.cos(np.pi * (idx[dn] - fe) / (hi_sc - fe))
        g, a, uu = (w['gyr'][:length], w['acc'][:length], w['u'][:length])   # the mean removed is that of the whole window
        add_g[lo:end + 1] += scale * (g - w['gyr'].mean(0)) * wt[:, None]
        add_a[lo:end + 1] += scale * (a[:, 2] - w['acc'][:, 2].mean()) * wt
        add_u[lo:end + 1] += scale * (uu - w['u'].mean(0))[:, [1, 2, 3, 0]] * wt[:, None]
    y[:, :3] += np.diff(add_g, axis=0, prepend=0) / dt
    y[:, 3] += add_a
    u += add_u
    return y, u


def truth_of(plant_truth, runs_truth):
    loc = ib.local_truth(runs_truth, plant_truth)
    t = dict(plant_truth)
    t['b'] = {a: loc[a]['true'] if a in loc else float('nan') for a in ib.AXES}
    t['g'] = loc['thrust']['true'] if 'thrust' in loc else float('nan')
    return t


def evaluate(z, plant_truth, rounds, wins, scale):
    """One identifier call: the runs of `rounds` (4 per round, one per axis), run j of round r with window wins[r]. Returns
    {quantity: error} (None = the identifier gave nothing for it)."""
    used = [j for j, r in enumerate(z['runs']) if j // 4 in rounds and 'skip' not in r]
    if len({z['runs'][j]['axis'] for j in used}) < 4:
        return None
    wmap = {j: wins[j // 4] for j in used}
    y, u = add_windows(z, used, wmap, scale)
    sig = {'t': z['t'], 'y': y, 'u': u}
    sel = [z['runs'][j] for j in used]
    n = len(y)

    def d_of(r):
        d = np.zeros(n)
        d[r['k0']:r['k1'] + 1] = r['vals']
        return d
    res, _ = identify.identify(sig, sel, d_of, z['dt'])
    for a in [a for a, v in res.items() if v.get('cannot_estimate') or 'error' in v]:
        res.pop(a)
    est = ib.read_estimate({'axes': res})
    t = truth_of(plant_truth, [z['truths'][j] for j in used])
    out = {}
    for name in JUDGED:
        e = est.get(name)
        out[name] = ib.error_of(name, e[0], t) if e else None
    return out


# ---- draws and the verdict ----------------------------------------------------------------------------------------------------------

_G = {}


def order_of(K):
    return np.random.default_rng(7).permutation(K)


def window_of(K, s_idx, r):
    return int(order_of(K)[(ROUNDS * s_idx + r) % K])


def single_pairs(K):
    """The (seed index, round) pairs whose single-run result is evaluated: round 0 of every flight (the 10 draws of N = 1), then more until
    every window has been the single run of at least one evaluation."""
    seen = set()
    pairs = [(s, 0) for s in range(len(SEEDS))]
    for s, r in pairs:
        seen.add(window_of(K, s, r))
    for s in range(len(SEEDS)):
        for r in range(1, ROUNDS):
            w = window_of(K, s, r)
            if w not in seen:
                seen.add(w)
                pairs.append((s, r))
    return pairs


def job_flight(job):
    """job = (set, wave, plant name, seed index): every evaluation that flight serves."""
    sname, wave, plant, s_idx = job
    wins, scale = _G['wins'][(sname, wave)]
    K = len(wins)
    z = pickle.loads(Path(_G['flights'][(wave, plant, s_idx)]).read_bytes())
    t = _G['truth'][plant]
    out = {}
    for s, r in single_pairs(K):
        if s == s_idx:
            out[('n1', r)] = evaluate_single(z, t, r, wins, K, s, scale)
    for N in (4, 8):
        rounds = set(range(N))
        wl = [wins[window_of(K, s_idx, r)] for r in range(N)]
        out[('n%d' % N, 0)] = evaluate(z, t, rounds, wl, scale)
    return job, out


def evaluate_single(z, t, r, wins, K, s, scale):
    wl = {r: wins[window_of(K, s, r)]}
    return evaluate(z, t, {r}, wl, scale)


def cell_verdict(draws, singles, tol, N, S):
    n = len(draws)
    hits = sum(1 for e in draws if e is not None and abs(e) <= tol)
    need = math.ceil(0.9 * n) if n else 1
    x = np.array([e for e in singles if e is not None])
    Ke = len(x)
    res = dict(hits=hits, n=n, need=need, K=Ke, tol=tol)
    if n != len(SEEDS):
        res.update(verdict='UNKNOWN', why=f'only {n} of {len(SEEDS)} draws are valid flights')
        return res
    if Ke < K_MIN or S < S_MIN:
        res.update(verdict='UNKNOWN', why=f'{Ke} single-run errors from {S} stretches: {K_MIN} windows from {S_MIN} stretches needed')
        return res
    m, s = float(x.mean()), float(x.std(ddof=1))
    k = S - 1
    s_ub, s_lb = s * math.sqrt(k / chi2.ppf(0.10, k)), s * math.sqrt(k / chi2.ppf(0.90, k))
    reach = lambda sd: abs(m) + Z90 * sd / math.sqrt(N)
    ok_ub, ok_lb = reach(s_ub) <= tol, reach(s_lb) <= tol
    res.update(mean=m, sd=s, sd_ub=s_ub, sd_lb=s_lb, reach_ub=reach(s_ub), reach_lb=reach(s_lb))
    if hits >= need and ok_ub:
        res['verdict'] = 'PASS'
    elif hits < need and not ok_lb:
        res['verdict'] = 'FAIL'
    else:
        res['verdict'] = 'UNKNOWN'
        more = None
        for k2 in range(max(S, 2), 2001):
            if abs(m) + Z90 * s * math.sqrt((k2 - 1) / chi2.ppf(0.10, k2 - 1)) / math.sqrt(N) <= tol:
                more = k2 - S
                break
        res['why'] = (f'{hits} of {n} draws inside' if hits < need else 'draws inside') + (
            f', upper bound {reach(s_ub) * 1e3:.3g} vs tol {tol * 1e3:.3g} (x1e-3), about {more} more windows would settle the bound' if more is not None
            else ', the mean error alone leaves too little room: more windows would not settle it')
    return res


def combine(verdicts):
    if verdicts and all(v == 'PASS' for v in verdicts):
        return 'PASS'
    if any(v == 'FAIL' for v in verdicts):
        return 'FAIL'
    return 'UNKNOWN'


def draw_sets(K, N):
    return [{window_of(K, s, r) for r in range(N)} for s in range(len(SEEDS))]


def disjoint_count(K, N):
    sets = draw_sets(K, N)
    return sum(1 for i, a in enumerate(sets) if all(a.isdisjoint(b) for j, b in enumerate(sets) if j != i))


# ---- windows of the sets and of the controls ----------------------------------------------------------------------------------------

def relaxed_windows(path, name, wave):
    """CONTROLS ONLY: the same windows without the stick rule (clean Angle spans only), so a control has enough of them."""
    global STICK_BAND
    old, STICK_BAND = STICK_BAND, 1e9
    try:
        return real_windows(path, name, wave)
    finally:
        STICK_BAND = old


def zero_windows(wave, k=12):
    q, L = window_steps(wave)
    return [dict(log='zero', t0_s=0.0, i0=n * L, span=(0, 0), stretch=('zero', n), order=n, gyr=np.zeros((L, 3)), acc=np.zeros((L, 3)), u=np.zeros((L, 4))) for n in range(k)]


def build_sets(path, ctx):
    """{set name: {wave: (windows, scale)}}. Normal: 'this log' and 'this log + 197, 207, 254, 261'. Controls: one set."""
    control = ctx.get('p5c_control')
    waves = ('doublet', 'chirp')
    if control:
        sets = {}
        for w in waves:
            if control == 'zero':
                wins, scale = zero_windows(w), 1.0
            elif control == 'x10':
                wins = [x for n, p in __import__('after_flight').OLD_LOGS.items() for x in relaxed_windows(p, n, w)][:14]
                for k, x in enumerate(wins):
                    x['stretch'] = ('control', k)      # a control tests the scaling, not the stretch rule: every window counts as its own stretch
                scale = 10.0
            elif control == 'few':
                wins, scale = [x for n, p in __import__('after_flight').OLD_LOGS.items() for x in relaxed_windows(p, n, w)][:5], 1.0
            else:
                raise Skip_(f'unknown control {control}')
            sets.setdefault(f'control {control}', {})[w] = (wins, scale)
        return sets
    sets = {'this log': {}, 'this log + 197, 207, 254, 261': {}}
    old = __import__('after_flight').OLD_LOGS
    for w in waves:
        a = real_windows(path, 'flight', w)
        b = list(a)
        for n, p in old.items():
            try:
                b += real_windows(p, n, w)
            except Exception:
                pass
        sets['this log'][w] = (a, 1.0)
        sets['this log + 197, 207, 254, 261'][w] = (b, 1.0)
    return sets


class Skip_(Exception):
    pass


def fmt_q(q, v):
    return f'{v * 100:.1f} %' if ib.kind_of(q) == 'rel' else f'{v * 1e3:.2f} ms'


def run(path, ctx):
    import after_flight as af
    need = tomllib.loads((Path(HERE) / 'blind-need.toml').read_text())
    sets = build_sets(path, ctx)
    jobs_n = ctx['jobs']
    F = None
    L = ['1. P5-C VERDICT (PN-8): hands-off windows of the real flight(s) added to simulated flights with the board\'s parameters, 1 / 4 / 8 averaged runs',
         f'  plant: {"the plant of marv-card/marv.toml (--plant-card none)" if not ctx.get("plant_card") else "--plant-card " + str(ctx["plant_card"]) + " sha256 " + sc_sha(ctx["plant_card"])}',
         f'  gains: the board\'s export {Path(ctx["params"]).name} (converted to NAME,VALUE), 8 plants of PN-5, seeds {SEEDS[0]}..{SEEDS[-1]}, {ROUNDS} runs per axis per flight, '
         'doublet and chirp, Hover throttle per plant as PN-5.',
         '  hands-off rule: excite.rs STICK_BAND_NORM 0.10: roll and pitch within 0.10 of centre for the 1 s of quiet before, then all four sticks within 0.10 of '
         'their value at the start of the run, over the whole window; Angle mode, airborne, no saturation, pack >= 14.4 V, no missing step.']
    n_str = lambda wins: len({x['stretch'] for x in wins})
    runnable = {(s, w): len(v[0]) >= K_MIN and n_str(v[0]) >= S_MIN for s, d in sets.items() for w, v in d.items()}
    for s, d in sets.items():
        L.append(f'  windows, set "{s}": ' + ', '.join(f'{w} {len(v[0])} windows in {n_str(v[0])} stretches' + ('' if runnable[(s, w)] else f' (UNKNOWN: {max(0, K_MIN - len(v[0]))} more windows AND {max(0, S_MIN - n_str(v[0]))} more stretches needed)') for w, v in d.items()) +
                 ('' if not any(len(v[0]) for v in d.values()) else '; per log ' + '; '.join(f'{w}: ' + ' '.join(f'{n}={sum(1 for x in v[0] if x["log"] == n)}' for n in dict.fromkeys(x["log"] for x in v[0])) for w, v in d.items())))
    todo_waves = sorted({w for (s, w), ok in runnable.items() if ok})
    results = {}
    if todo_waves:
        F = Flights(ctx)
        jobs = [(w, p, i) for w in todo_waves for p in F.plants for i in range(len(SEEDS))]
        with cf.ThreadPoolExecutor(jobs_n) as ex:
            list(ex.map(lambda j: F.hover.factor(j[1], F.base[j[0]]), [(w, p) for w in todo_waves for p in F.plants]))
        with cf.ThreadPoolExecutor(jobs_n) as ex:
            metas = list(ex.map(lambda j: F.fly((j[0], j[1], SEEDS[j[2]])), jobs))
        void = {(m['job'][0], m['job'][1], SEEDS.index(m['job'][2])) for m in metas if m['flags']}
        gains = next((m['gains'] for m in metas if m['gains']), '')
        L.append(f'  flights: {len(jobs)} simulated ({len(void)} with a flag: aborted run, refusal, tilt over 60 deg; those are not used; the simulator has no ground in these flights, so height drift is not a flag). marv-run reports: {gains}')
        _G['flights'] = {(j[0], j[1]['name'], j[2]): str(F.path(j[0], j[1], SEEDS[j[2]])) for j in jobs}
        _G['truth'] = F.truth
        _G['wins'] = {(s, w): v for s, d in sets.items() for w, v in d.items() if runnable[(s, w)]}
        tasks = [(s, w, p['name'], i) for (s, w) in _G['wins'] for p in F.plants for i in range(len(SEEDS)) if (w, p['name'], i) not in void]
        import multiprocessing as mp
        with cf.ProcessPoolExecutor(jobs_n, mp_context=mp.get_context('fork')) as ex:
            for job, out in ex.map(job_flight, tasks, chunksize=1):
                results[job] = out
    cells, rows_csv, summary, corr = [], [], {}, {}
    plants = [p['name'] for p in F.plants] if F else []
    for sname, d in sets.items():
        for w, (wins, scale) in d.items():
            K = len(wins)
            for N in (1, 4, 8):
                vs = []
                for pl in plants if runnable[(sname, w)] else []:
                    singles = {q: {} for q in JUDGED}
                    for (s, wv, plant, i), out in sorted(results.items(), key=lambda kv: kv[0][3]):
                        if s == sname and wv == w and plant == pl:
                            for (kind, r), errs in out.items():
                                if kind == 'n1' and errs:
                                    for q in JUDGED:
                                        if errs[q] is not None:
                                            singles[q].setdefault(window_of(K, i, r), errs[q])
                    for q in JUDGED:
                        draws = []
                        for i in range(len(SEEDS)):
                            out = results.get((sname, w, pl, i))
                            if out is None:
                                continue
                            e = out.get(('n1', 0) if N == 1 else ('n%d' % N, 0))
                            draws.append(e[q] if e else None)
                        tol = ib.tolerance_of(need, q)
                        sv = singles[q]
                        S = len({wins[k]['stretch'] for k in sv})
                        c = cell_verdict(draws, list(sv.values()), tol, N, S)
                        c['stretches'] = S
                        if N == 1:
                            pairs = [(sv[k], sv[k2]) for k in sv for k2 in sv if k2 != k and wins[k]['stretch'] == wins[k2]['stretch'] and wins[k2]['order'] - wins[k]['order'] == 1
                                     and wins[k2]['log'] == wins[k]['log']]
                            if len(pairs) >= 3 and len(sv) > 2:
                                sd = np.std(list(sv.values())) or 1.0
                                a_, b_ = np.array(pairs).T
                                if a_.std() > 0 and b_.std() > 0:
                                    corr.setdefault((sname, w), []).append(float(np.corrcoef(a_, b_)[0, 1]))
                        c.update(set=sname, wave=w, N=N, plant=pl, quantity=q)
                        if q == 'tau_plus_Td.yaw':
                            c['hits_2p7ms'] = sum(1 for e in draws if e is not None and abs(e) <= 0.0027)
                        cells.append(c)
                        vs.append(c['verdict'])
                        for i, e in enumerate(draws):
                            rows_csv.append([sname, w, N, pl, i, q, '' if e is None else e])
                summary[(sname, w, N)] = combine(vs) if vs else 'UNKNOWN'
    ctx['csv']['p5c_cells.csv'] = [['set', 'wave', 'N', 'plant', 'quantity', 'verdict', 'draws_inside', 'draws', 'single_mean', 'single_sd', 'reach_upper', 'tolerance']] + [
        [c['set'], c['wave'], c['N'], c['plant'], c['quantity'], c['verdict'], c['hits'], c['n'], c.get('mean', ''), c.get('sd', ''), c.get('reach_ub', ''), c['tol']] for c in cells]
    ctx['csv']['p5c_draw_errors.csv'] = [['set', 'wave', 'N', 'plant', 'draw', 'quantity', 'error']] + rows_csv
    final = {}
    for sname in sets:
        for N in (1, 4, 8):
            vs = [summary[(sname, w, N)] for w in sets[sname]]
            final[(sname, N)] = 'PASS' if 'PASS' in vs else ('FAIL' if vs and all(v == 'FAIL' for v in vs) else 'UNKNOWN')
    for sname, d in sets.items():
        L.append('')
        L.append(f'  RESULT, set "{sname}":')
        for N in (1, 4, 8):
            per = ', '.join(f'{w} {summary[(sname, w, N)]}' for w in d)
            L.append(f'    {N} averaged run{"s" if N > 1 else ""}: {final[(sname, N)]}  ({per})')
        for w, (wins, _) in d.items():
            K = len(wins)
            if not runnable[(sname, w)]:
                L.append(f'    {w}: K = {K} windows in {n_str(wins)} stretches: UNKNOWN, {max(0, K_MIN - K)} more windows AND {max(0, S_MIN - n_str(wins))} more stretches needed '
                         f'(at least {K_MIN} windows from at least {S_MIN} separate hands-off stretches).')
                continue
            cc = corr.get((sname, w))
            L.append(f'    {w}: correlation of the single-run errors of neighbouring windows in one stretch: ' + (f'median {np.median(cc):+.2f}, range {min(cc):+.2f}..{max(cc):+.2f} over {len(cc)} cells (degrees of freedom = stretches - 1)' if cc else 'not computable (too few neighbouring pairs)'))
            L.append(f'    {w}: K = {K}; draws that share no window with another: N=4 {disjoint_count(K, 4)} of 10, N=8 {disjoint_count(K, 8)} of 10 '
                     f'(N=1: {min(K, 10)} of 10 differ).')
            for N in (1, 4, 8):
                cs = [c for c in cells if c['set'] == sname and c['wave'] == w and c['N'] == N]
                bad = sorted([c for c in cs if c['verdict'] != 'PASS'], key=lambda c: c['hits'])[:4]
                L.append(f'    {w} N={N}: {sum(1 for c in cs if c["verdict"] == "PASS")} of {len(cs)} cells PASS, {sum(1 for c in cs if c["verdict"] == "FAIL")} FAIL, '
                         f'{sum(1 for c in cs if c["verdict"] == "UNKNOWN")} UNKNOWN' + ('; first not passing: ' + '; '.join(
                             f'{c["plant"]} {c["quantity"]} {c["hits"]}/{c["n"]} inside' + (f', single-run mean {fmt_q(c["quantity"], c["mean"])} sd {fmt_q(c["quantity"], c["sd"])}' if 'mean' in c else '') for c in bad) if bad else ''))
            y27 = [c for c in cells if c['set'] == sname and c['wave'] == w and c['quantity'] == 'tau_plus_Td.yaw' and c['N'] == 8]
            if y27:
                L.append(f'    {w} yaw tau+Td against 2.7 ms as well (printed, N=8): ' + ', '.join(f'{c["plant"]} {c["hits_2p7ms"]}/{c["n"]}' for c in y27[:8]))
    L.append('  Doublet g, known limit: with no disturbance at all these simulated flights already read it 11 to 14 % off on thrust-0.7 and payload-heavy-rig (control zero, 2026-12-16), so a doublet FAIL on g there is not evidence about the vehicle. The chirp has no such error.')
    L.append('  Yesterday\'s P5-C FAIL (real segments with the owner\'s stick moves, all 8 plants) stays on record. Limits are those of PN-8 and PN-5; none was changed.')
    ctx['json']['p5c'] = dict(final={f'{s}|{N}': v for (s, N), v in final.items()}, summary={f'{s}|{w}|{N}': v for (s, w, N), v in summary.items()},
                              windows={s: {w: len(v[0]) for w, v in d.items()} for s, d in sets.items()},
                              cells=[{k: v for k, v in c.items()} for c in cells])
    prim = 'this log' if not ctx.get('p5c_control') else next(iter(sets))
    concl = '; '.join(f'{N} run{"s" if N > 1 else ""} {final[(prim, N)]}' for N in (1, 4, 8)) + f' (windows from {prim}: ' + ', '.join(f'{w} {len(v[0])}' for w, v in sets[prim].items()) + ')'
    if not ctx.get('p5c_control'):
        b = 'this log + 197, 207, 254, 261'
        concl += '; with the four old logs added: ' + ', '.join(f'{N} {final[(b, N)]}' for N in (1, 4, 8))
    return L, concl
