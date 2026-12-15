#!/usr/bin/env python3
"""P5-C (PN-6): the smallest excitation scale that still meets the identification need, with the card's sensor noise and with
real hover signals added to the simulator's log.

  python3 -I tools/fit/signal_check.py --method-check --work <dir> [--seed 101]
  python3 -I tools/fit/signal_check.py --real-spans [--npz <file>]
  python3 -I tools/fit/signal_check.py --run --work <dir> --csv <file> [--seeds 601-610] [--scales 1.0,0.7,0.5,0.35,0.25]
                                       [--plants gated] [--waves doublet,chirp] [--plans single,card]

Run from the repository root (tools/fit/identify_blind.py is imported and used unchanged: scenario copies per plant, hover throttle per
plant, marv-run --point, log stripping, PN-5 truth per run from ROT and BAT, the identifier as a subprocess, the score).

What is added here, per flight (wave, plan, scale, plant, seed):
  - the gains the board stores (--params flown.params) reach the flight step;
  - scenario copies with `[excite] scale` and, for plan "card", the Flight 1 card's sequence (doublet: 3 rounds = 12 flicks; chirp: 2 rounds = 8
    flicks; flick period 3 s for doublets (switch high 2 s), 6 s for chirps (high 4.5 s), as in scenarios/excite.toml and excite-chirp.toml);
  - noise case 1 (card): the stripped log as it is; noise case 2 (real): the same log with real hover signals added, see below. The identifier
    is called twice on the same flight.

Real signals. The identifier reads, per step stamped T of DMD: instance-0 IMU gyro (differenced against the previous row) and AccZ at that
stamp, and DMD Thr, TX, TY, TZ; it then high-passes everything with a zero-phase filter (2 Hz torque, 0.3 Hz thrust) and uses only the
window of each run (0.3 s before to 0.5 s after) in a cross-correlation with the excitation. Real segments are taken from logs 197, 207, 254,
261 (IMU instance 0, DMD, MOT, BAT), Angle mode (MOT Mode 1), airborne (mean commanded motor level >= 400 and no non-airborne or disarmed
step within 3 s), DMD Sat 0 over the whole segment, pack >= 14.4 V (the firmware's 3.6 V per cell refusal level), one mode throughout, no
missing step (consecutive DMD stamps within 1.5 x 1245 us, an IMU-0 row at every DMD stamp). Per excitation run of the simulator's log
the run's chunk of the timeline gets one real segment: gyro (3), accelerometer (3) and DMD (Thr, TX, TY, TZ), each with its own mean removed.
A chunk has weight 1 over the identifier's window of its run (0.3 s before to 0.5 s after) plus 0.2 s each side; between two runs the
chunks cross-fade with a raised cosine over the gap (the weights add to 1); before the first run the first chunk fades in over 1.5 s, after the
last run the last chunk fades out over 2.0 s; nothing is added elsewhere. The signals are added to the log's IMU-0 and DMD records in place (same
record layout; instance 1 and every other record untouched; the identifier is unmodified). Every window of the identifier is entirely inside
one chunk's weight-1 region.
Rate: the real log's steps are 1245 us, the simulator's 1250 us; no resampling: real sample m goes to simulator step n, the real
disturbance appears 0.4 % slower. Gyro and DMD of one real row share one index, so they keep the alignment of the real log (DMD stamp T and the
IMU-0 row of the same stamp), which is also the simulator's convention (DMD stamp = IMU-0 stamp of that step).
The segment of (seed, run number) is drawn by numpy default_rng([seed, run number]): first a log, then a start inside its clean segments, without
overlap with the earlier chunks of the same flight; the same seed uses the same segments on every plant, scale and wave of equal length.
"""
import argparse
import concurrent.futures as cf
import csv
import json
import math
import os
import re
import shutil
import struct
import sys
import time
import tomllib
from pathlib import Path

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import dflog
import identify
import identify_blind as ib

ROOT = ib.ROOT
NOTES = Path('/home/luis/Documents/MARV-V2-firmware-notes')
REAL_LOGS = {'197': NOTES / 'flight-20261210b/00000197.BIN', '207': NOTES / 'flight-20261210c/00000207.BIN',
             '254': NOTES / 'flight-20261211/00000254.BIN', '261': NOTES / 'flight-20261211b/00000261.BIN'}
FLOWN_PARAMS = NOTES / 'hold-compare-20261215/inputs/flown.params'
SCALES = [1.0, 0.7, 0.5, 0.35, 0.25]
STEP_US = 1250
REAL_STEP_US = 1245
MODE_ANGLE = 1
LEVEL_MIN, GUARD_S, VOLT_MIN, GAP_US = 400.0, 3.0, 14.4, 1868
MARGIN_S, FADE_IN_S, FADE_OUT_S = 0.2, 1.5, 2.0
PLAN_FLICKS = {'doublet': dict(period=3.0, high=2.0, rounds=3, tail=2.0), 'chirp': dict(period=6.0, high=4.5, rounds=2, tail=2.5)}
WAVE_FILE = {'doublet': 'excite', 'chirp': 'excite-chirp'}
GATED_PLANTS = [p for p in ib.PLANTS if p.get('gated', True)]


# ---- scenarios ----------------------------------------------------------------------------------------------------------------------

def scenario_for(wave, plan, scale, out_dir):
    """A scratch copy of scenarios/excite[-chirp].toml with `[excite] scale` and, for plan 'card', the card's flick sequence."""
    text = (ROOT / 'scenarios' / f'{WAVE_FILE[wave]}.toml').read_text()
    text, n = re.subn(r'(?m)^(scale\s*=\s*)[0-9.]+', lambda m: f'{m.group(1)}{scale}', text)
    assert n == 1
    if plan == 'card':
        f = PLAN_FLICKS[wave]
        m = re.search(r'script = \[\n(.*?)\n\]', text, re.S)
        lines = m.group(1).split('\n')
        head = [x for x in lines if re.search(r't_s = (0\.0|0\.020|0\.040),', x)]
        assert len(head) == 3
        row = '  { t_s = %s, roll = 0.0, pitch = 0.0, yaw = 0.0, throttle = 0.487, arm = true,  excite = %s },'
        body, t = [], 3.0
        for k in range(4 * f['rounds']):
            body.append(row % (f'{t:.3f}', 'true') + f'    # flick {k + 1}')
            body.append(row % (f'{t + f["high"]:.3f}', 'false'))
            t += f['period']
        last_off = t - f['period'] + f['high']
        text = text[:m.start(1)] + '\n'.join(head + body) + text[m.end(1):]
        text, n = re.subn(r'(?m)^duration_s\s*=\s*[0-9.]+', f'duration_s = {last_off + f["tail"]:.1f}', text)
        assert n == 1
    p = Path(out_dir) / f'{wave}-{plan}-s{scale}.toml'
    p.write_text(text)
    return p


# ---- real segments ------------------------------------------------------------------------------------------------------------------

def clean_runs(d, mode=MODE_ANGLE):
    """The log's steps (DMD rows) that qualify, and the maximal runs of them: [(first, end)) in DMD-row index."""
    mot, dmd, bat, imu = d['MOT'], d['DMD'], d['BAT'], d['IMU']
    t = dmd['TimeUS'].astype(np.int64)
    lv = np.mean([mot['C%d' % i] for i in range(4)], 0)
    volt = np.interp(t, bat['TimeUS'].astype(float), bat['Volt'])
    air = (mot['Arm'] == 1) & (dmd['Ok'] == 1) & (lv >= LEVEL_MIN)
    g, n = int(GUARD_S * 1e6 / REAL_STEP_US), len(t)
    cs = np.cumsum(np.r_[0, (~air).astype(int)])
    idx = np.arange(n)
    near = (cs[np.minimum(idx + g + 1, n)] - cs[np.maximum(idx - g, 0)]) > 0
    i0 = imu[imu['I'] == 0]
    k = np.searchsorted(i0['TimeUS'], t)
    has = (k < len(i0)) & (i0['TimeUS'][np.minimum(k, len(i0) - 1)] == t) & (k > 0)
    dt = np.r_[0, np.diff(t)]
    good = air & ~near & (dmd['Sat'] == 0) & (mot['Mode'] == mode) & (volt >= VOLT_MIN) & has & (dt > 0) & (dt <= GAP_US)
    runs, i = [], 0
    while i < n:
        if good[i]:
            j = i
            while j + 1 < n and good[j + 1]:
                j += 1
            runs.append((i, j + 1))
            i = j + 1
        else:
            i += 1
    return runs, good, k


def load_real(paths=None, npz=None):
    """{log name: dict(gyr (n,3), acc (n,3), u (n,4: Thr TX TY TZ), runs [(a,b)))} concatenated over the clean runs (rows in order);
    cached in `npz` when given."""
    if npz and Path(npz).is_file():
        z = np.load(npz, allow_pickle=False)
        names = [str(x) for x in z['names']]
        return {n: dict(gyr=z[f'gyr_{n}'], acc=z[f'acc_{n}'], u=z[f'u_{n}'], runs=[tuple(r) for r in z[f'runs_{n}']]) for n in names}
    out = {}
    for name, p in (paths or REAL_LOGS).items():
        d = dflog.arrays(str(p), only={'IMU', 'DMD', 'MOT', 'BAT', 'FMT'})
        runs, good, k = clean_runs(d)
        i0 = d['IMU'][d['IMU']['I'] == 0]
        gyr, acc, u, spans, at = [], [], [], [], 0
        for a, b in runs:
            rows = i0[k[a:b]]
            gyr.append(np.stack([rows['GyrX'], rows['GyrY'], rows['GyrZ']], 1).astype(np.float64))
            acc.append(np.stack([rows['AccX'], rows['AccY'], rows['AccZ']], 1).astype(np.float64))
            dm = d['DMD'][a:b]
            u.append(np.stack([dm['Thr'], dm['TX'], dm['TY'], dm['TZ']], 1).astype(np.float64))
            spans.append((at, at + b - a))
            at += b - a
        out[name] = dict(gyr=np.concatenate(gyr), acc=np.concatenate(acc), u=np.concatenate(u), runs=spans)
    if npz:
        arrs = {'names': np.array(list(out))}
        for n, v in out.items():
            arrs.update({f'gyr_{n}': v['gyr'], f'acc_{n}': v['acc'], f'u_{n}': v['u'], f'runs_{n}': np.array(v['runs'])})
        np.savez(npz, **arrs)
    return out


def starts_for(real, length):
    """Every valid start (log, row) of a segment of `length` steps inside one clean run."""
    out = []
    for name, v in real.items():
        for a, b in v['runs']:
            if b - a >= length:
                out += [(name, s) for s in range(a, b - length + 1)]
    return out


class Picker:
    """Per (seed, run number): a real segment, a log first and then a start inside its clean runs, no overlap with the segments the same
    flight has already taken. Deterministic."""

    def __init__(self, real):
        self.real = real

    def pick(self, seed, run_no, length, taken):
        rng = np.random.default_rng([seed, run_no])
        by_log = {n: [(a, b - length) for a, b in v['runs'] if b - a >= length] for n, v in self.real.items()}
        logs = [n for n, v in by_log.items() if v]
        if not logs:
            raise SystemExit(f'no clean real segment of {length} steps')
        for _ in range(200):
            name = logs[int(rng.integers(len(logs)))]
            lo = by_log[name]
            w = np.array([hi - a + 1 for a, hi in lo], float)
            a, hi = lo[int(rng.choice(len(lo), p=w / w.sum()))]
            s = int(rng.integers(a, hi + 1))
            if all(not (name == n and s < s2 + l2 and s2 < s + length) for n, s2, l2 in taken):
                break
        taken.append((name, s, length))
        return name, s


# ---- BIN rewrite --------------------------------------------------------------------------------------------------------------------

def walk(buf):
    """{name: (record length, format, columns, offsets of its records)} of a DataFlash buffer (FMT driven)."""
    d = bytes(buf)
    fmts = {128: (89, 'FMT', 'BBnNZ', 'Type,Length,Name,Format,Columns')}
    at, i = {}, 0
    while i + 3 <= len(d):
        t = d[i + 2]
        if d[i] != 0xA3 or d[i + 1] != 0x95 or t not in fmts or i + fmts[t][0] > len(d):
            i += 1
            continue
        if t == 128:
            fmts[d[i + 3]] = (d[i + 4], d[i + 5:i + 9].rstrip(b'\0').decode(), d[i + 9:i + 25].rstrip(b'\0').decode(),
                              d[i + 25:i + 89].rstrip(b'\0').decode())
        at.setdefault(t, []).append(i)
        i += fmts[t][0]
    return {fmts[t][1]: (fmts[t][0], fmts[t][2], fmts[t][3], np.asarray(o, np.int64)) for t, o in at.items()}


def field_offset(fmt, cols, name):
    off = 3
    for ch, col in zip(fmt, cols.split(',')):
        size = dflog.FM[ch][1]
        if col == name:
            return off, dflog.FM[ch][0]
        off += size
    raise KeyError(name)


def get_field(buf, offs, off, code):
    idx = offs[:, None] + off + np.arange(np.dtype(code).itemsize)
    return np.ascontiguousarray(buf[idx]).view(np.dtype('<' + code)).reshape(-1)


def set_field(buf, offs, off, code, values):
    idx = offs[:, None] + off + np.arange(np.dtype(code).itemsize)
    buf[idx] = np.ascontiguousarray(np.asarray(values, np.dtype('<' + code))).view(np.uint8).reshape(-1, np.dtype(code).itemsize)


def exc_runs(path):
    """Per excitation run of the simulator's log: (axis, first stamp, last stamp, d rms) from the EXC rows, never from the identifier."""
    d = dflog.arrays(str(path), only={'EXC', 'FMT'})
    if 'EXC' not in d:
        return []
    exc = d['EXC']
    out = []
    for r in identify.runs_of(exc):
        rows = r['rows']
        out.append(dict(axis=r['axis'], t0=int(exc['TimeUS'][rows[0]]), t1=int(exc['TimeUS'][rows[-1]]), end=r['end'],
                        drms=float(np.sqrt(np.mean(np.asarray(exc['Val'][rows], float) ** 2)))))
    return out


def inject(src, dst, seed, real, picker, zero=False):
    """Writes `dst` = `src` with real signals added around every excitation run. Returns the list of chunks (for the report)."""
    buf = np.frombuffer(Path(src).read_bytes(), dtype=np.uint8).copy()
    recs = walk(buf)
    runs = exc_runs(src)
    imu_len, imu_fmt, imu_cols, imu_offs = recs['IMU']
    dmd_len, dmd_fmt, dmd_cols, dmd_offs = recs['DMD']
    i_inst = get_field(buf, imu_offs, *field_offset(imu_fmt, imu_cols, 'I'))
    imu_offs = imu_offs[i_inst == 0]
    imu_t = get_field(buf, imu_offs, *field_offset(imu_fmt, imu_cols, 'TimeUS'))
    dmd_t = get_field(buf, dmd_offs, *field_offset(dmd_fmt, dmd_cols, 'TimeUS'))
    n_max = int(max(imu_t[-1], dmd_t[-1]) // STEP_US)
    add_g, add_a, add_u = np.zeros((n_max + 2, 3)), np.zeros((n_max + 2, 3)), np.zeros((n_max + 2, 4))
    step = lambda sec: int(round(sec * 1e6 / STEP_US))
    pre, post, margin = step(identify.PRE_S), step(identify.POST_S), step(MARGIN_S)
    full = [(r['t0'] // STEP_US - pre - margin, r['t1'] // STEP_US + post + margin) for r in runs]
    chunks, taken = [], []
    for j, r in enumerate(runs):
        fs, fe = full[j]
        lo = full[j - 1][1] if j > 0 else fs - step(FADE_IN_S)
        hi = full[j + 1][0] if j + 1 < len(runs) else fe + step(FADE_OUT_S)
        if fs - lo < 4 or hi - fe < 4:
            raise SystemExit('excitation runs closer than the identifier windows plus margins: no room to cross-fade')
        length = hi - lo + 1
        name, sidx = picker.pick(seed, j, length, taken)
        v = real[name]
        n = np.arange(lo, hi + 1)
        w = np.ones(length)
        up, dn = n < fs, n > fe
        w[up] = 0.5 - 0.5 * np.cos(np.pi * (n[up] - lo) / (fs - lo))
        w[dn] = 0.5 + 0.5 * np.cos(np.pi * (n[dn] - fe) / (hi - fe))
        for dst_arr, key in ((add_g, 'gyr'), (add_a, 'acc'), (add_u, 'u')):
            seg = v[key][sidx:sidx + length]
            seg = (seg - seg.mean(0)) * w[:, None]
            k0, k1 = max(lo, 0), min(hi, n_max + 1)
            dst_arr[k0:k1 + 1] += seg[k0 - lo:k1 - lo + 1]
        chunks.append(dict(run=j, axis=r['axis'], log=name, start=sidx, steps=length, n0=lo))
    if zero:
        add_g[:], add_a[:], add_u[:] = 0.0, 0.0, 0.0
    ni = (imu_t // STEP_US).astype(np.int64)
    nd = (dmd_t // STEP_US).astype(np.int64)
    for col, arr, offs, n_idx, fmt, cols in (
            [(c, add_g[:, i], imu_offs, ni, imu_fmt, imu_cols) for i, c in enumerate(('GyrX', 'GyrY', 'GyrZ'))]
            + [(c, add_a[:, i], imu_offs, ni, imu_fmt, imu_cols) for i, c in enumerate(('AccX', 'AccY', 'AccZ'))]
            + [(c, add_u[:, i], dmd_offs, nd, dmd_fmt, dmd_cols) for i, c in enumerate(('Thr', 'TX', 'TY', 'TZ'))]):
        off, code = field_offset(fmt, cols, col)
        cur = get_field(buf, offs, off, code)
        set_field(buf, offs, off, code, (cur.astype(np.float32) + arr[n_idx].astype(np.float32)))
    Path(dst).write_bytes(buf.tobytes())
    return chunks


# ---- the identifier twice -----------------------------------------------------------------------------------------------------------

class DualIdentifier:
    """Called by identify_blind.fly_and_score with the stripped log: runs the identifier on it (noise case card) and on the same log with
    real signals added (noise case real); the second result is kept in `self.real_est` under the run id.

    The identifier exits 1 when an axis "cannot be estimated" (a fitted delay or time constant at its bound, or no standard error) but
    still writes its JSON. Here such an axis is scored as missing in every quantity (b, tau, Td, tau + Td, or g for thrust), the other
    axes of that run keep their values; identify_blind alone would drop the whole run. The axes are kept in `self.cannot`.
    Exit 2 (no usable run), a timeout or an unreadable JSON is an identifier error and every quantity of that run is missing."""

    def __init__(self, command, card, timeout, real, work, seeds_of):
        self.command, self.card, self.timeout = ib.shlex.split(command), card, timeout
        self.real, self.work, self.seeds_of = real, Path(work), seeds_of
        self.picker = Picker(real)
        self.real_est, self.chunks, self.cannot = {}, {}, {}

    def call(self, log, out):
        cmd = self.command + [str(log), '--card', str(self.card), '--json', str(out)]
        env = {'PATH': os.environ.get('PATH', ''), 'LANG': 'C.UTF-8'}
        try:
            r = ib.subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True, timeout=self.timeout, env=env)
        except ib.subprocess.TimeoutExpired:
            return None, f'identifier timed out after {self.timeout} s', []
        if r.returncode not in (0, 1):
            return None, f'identifier exit {r.returncode}: {(r.stderr.strip() or r.stdout.strip())[-200:]}', []
        try:
            j = json.loads(Path(out).read_text())
        except (OSError, ValueError) as e:
            return None, f'identifier json unreadable: {e}', []
        cannot = [n for n, v in j.get('axes', {}).items() if v.get('cannot_estimate') or 'error' in v]
        for n in cannot:
            j['axes'].pop(n)
        return j, '', cannot

    def __call__(self, log, out, truth):
        run_id = Path(log).stem
        parsed, err, cannot = self.call(log, out)
        self.cannot[(run_id, 'card')] = cannot
        mod = self.work / 'logs' / f'{run_id}-real.BIN'
        try:
            self.chunks[run_id] = inject(log, mod, self.seeds_of[run_id], self.real, self.picker)
            p2, e2, c2 = self.call(mod, self.work / 'est' / f'{run_id}-real.json')
        except Exception as e:
            p2, e2, c2 = None, f'injection: {e}', []
        finally:
            mod.unlink(missing_ok=True)
        self.cannot[(run_id, 'real')] = c2
        self.real_est[run_id] = (ib.read_estimate(p2) if p2 else {}, e2)
        return parsed, err


# ---- run ----------------------------------------------------------------------------------------------------------------------------

def build_context(args, card, work):
    example = ib.tool(args.example, 'the open-loop truth tool')
    hover = ib.Hover(card, example, work)
    marv_run = ib.tool(args.bin, 'marv-run')
    return example, hover, marv_run


def run_all(args, card, work):
    work = Path(work)
    for sub in ('raw', 'logs', 'est', 'scen'):
        (work / sub).mkdir(parents=True, exist_ok=True)
    real = load_real(npz=work / 'real-segments.npz')
    example, hover, marv_run = build_context(args, card, work)
    waves, plans = args.waves.split(','), args.plans.split(',')
    scales = [float(x) for x in args.scales.split(',')]
    plants = GATED_PLANTS if args.plants == 'gated' else ib.select_plants(args.plants)
    seeds = ib.parse_seeds(args.seeds)
    paths, jobs, expected, notes = {}, [], {}, []
    for wave in waves:
        for plan in plans:
            for sc in scales:
                fl = f'{wave}|{plan}|{sc}'
                paths[fl] = scenario_for(wave, plan, sc, work / 'scen')
                expected[fl] = ib.scenario_info(paths[fl])['rising']
    nominal = [p for p in ib.PLANTS if p['name'] == 'nominal'][0]
    with cf.ThreadPoolExecutor(args.jobs) as ex:
        list(ex.map(lambda path: hover.factor(nominal, path), paths.values()))
    with cf.ThreadPoolExecutor(args.jobs) as ex:
        list(ex.map(lambda a: hover.factor(*a), [(p, path) for path in paths.values() for p in plants]))
    for fl, path in paths.items():
        for pl in plants:
            h = hover.factor(pl, path)
            notes.append((fl, pl['name'], h))
            p = work / 'scen' / (re.sub(r'\W+', '_', fl) + f'-{pl["name"]}.toml')
            p.write_text(ib.scenario_text(path, pl, h['factor'] if pl['name'] != 'nominal' else 1.0))
            for s in seeds:
                jobs.append((fl, pl, s, p))
    order = list(range(len(jobs)))
    import random
    random.Random(args.shuffle_seed).shuffle(order)
    ids = {k: f'r{pos:05d}' for pos, k in enumerate(order)}
    jobs = [(a, b, c, ids[k], e) for k, (a, b, c, e) in enumerate(jobs)]
    seeds_of = {j[3]: j[2] for j in jobs}
    ident = DualIdentifier(args.identifier, args.card, args.timeout, real, work, seeds_of)
    truth = {p['name']: ib.true_values(p, card, 'step') for p in ib.PLANTS}
    ctx = dict(work=work, bin=marv_run, card_path=args.card, env_path=args.env, run_flags=args.run_flags, expected=expected, keep=False,
               keep_sim=False, skip_flagged=False, identifier=ident, truth=truth, card=card, example=example)
    t0 = time.time()
    with cf.ThreadPoolExecutor(args.jobs) as ex:
        rows = list(ex.map(lambda j: ib.fly_and_score(j, ctx), jobs))
    ctx['elapsed'] = time.time() - t0
    ctx['notes'] = notes
    for r in rows:
        r['est_card'] = r['est']
        r['est_real'], r['error_real'] = ident.real_est.get(r['run_id'], ({}, 'no real result'))
        r['chunks'] = ident.chunks.get(r['run_id'], [])
        r['cannot_card'], r['cannot_real'] = ident.cannot.get((r['run_id'], 'card'), []), ident.cannot.get((r['run_id'], 'real'), [])
    return rows, ctx, jobs


# ---- report -------------------------------------------------------------------------------------------------------------------------

def case_rows(rows, case):
    return [dict(r, est=r['est_' + case], error=r['error'] if case == 'card' else r['error_real']) for r in rows]


def tolerance(args):
    need = tomllib.loads(Path(args.need).read_text())
    return ib.TolSet([str(args.need)], need)


def cell_table(rows, ctx, tol, min_pass=0):
    """{(flight, plant, quantity): summary} of ib.score for these rows."""
    return ib.score(rows, ctx, tol)


def fmt(q, v):
    return f'{v * 100:.2f}%' if ib.kind_of(q) == 'rel' else f'{v * 1e3:.2f}ms'


JUDGED = ['b.roll', 'b.pitch', 'b.yaw', 'tau_plus_Td.roll', 'tau_plus_Td.pitch', 'tau_plus_Td.yaw', 'g']


def passes(summary, flight, min_pass=0):
    """(pass, failing cells) for one flight id: every judged quantity on every gated plant, at least ceil(0.9 N) seeds."""
    fail = []
    for (f, p, q), s in summary.items():
        if f == flight and s['gated'] and q in JUDGED and s['hits'] < ib.need_hits(s['n'], min_pass):
            fail.append((p, q, s['hits'], s['n'], s['worst']))
    return not fail, fail


def report(rows, ctx, tol, args):
    out = {}
    waves, plans = args.waves.split(','), args.plans.split(',')
    scales = [float(x) for x in args.scales.split(',')]
    print('\n=== P5-C result: smallest passing scale per wave, plan and noise case (pass = every judged quantity on every gated plant, at least 9 of 10 seeds) ===')
    for case in ('card', 'real'):
        crow = case_rows(rows, case)
        _, summary = ib.score(crow, ctx, tol)
        out[case] = summary
    for wave in waves:
        for plan in plans:
            for case in ('card', 'real'):
                res = {}
                for sc in scales:
                    fl = f'{wave}|{plan}|{sc}'
                    res[sc] = passes(out[case], fl)
                ok = [sc for sc in scales if res[sc][0]]
                note = ''
                if ok:
                    smallest = min(ok)
                    if any(not res[sc][0] for sc in scales if sc > smallest):
                        note = ' (NOT monotonic: a larger scale fails)'
                    ans = f'smallest passing scale {smallest}{note}'
                else:
                    ans = 'NO scale passes (FAIL of this plan at 1.0 as well)' if 1.0 in scales else 'no listed scale passes'
                print(f'\n{wave:8s} plan {plan:6s} noise {case:5s}: {ans}')
                for sc in scales:
                    okk, fail = res[sc]
                    lim = ', '.join(f'{p}:{q} {h}/{n} worst {fmt(q, w)}' for p, q, h, n, w in sorted(fail, key=lambda x: x[2])[:6])
                    print(f'   scale {sc:5.2f}: {"PASS" if okk else "FAIL"}  {"" if okk else str(len(fail)) + " cells below 9/10 -> " + lim}')
    print('\n=== Worst raw error per quantity and plant, at the smallest passing scale and the one below it ===')
    for wave in waves:
        for plan in plans:
            for case in ('card', 'real'):
                ok = [sc for sc in scales if passes(out[case], f'{wave}|{plan}|{sc}')[0]]
                if not ok:
                    continue
                s_min = min(ok)
                below = [sc for sc in scales if sc < s_min]
                for sc in [s_min] + ([max(below)] if below else []):
                    fl = f'{wave}|{plan}|{sc}'
                    print(f'\n{wave} {plan} noise {case} scale {sc}:')
                    plants = list(dict.fromkeys(k[1] for k in out[case] if k[0] == fl))
                    print(f'  {"plant":18s} ' + ' '.join(f'{q:>13s}' for q in JUDGED))
                    for p in plants:
                        cells = []
                        for q in JUDGED:
                            s = out[case].get((fl, p, q))
                            cells.append(f'{fmt(q, s["worst"]) + ("" if s["hits"] >= 9 else "*"):>13s}' if s else f'{"-":>13s}')
                        print(f'  {p:18s} ' + ' '.join(cells))
    return out


def error_stats(rows, ctx, args):
    """Scale 1.0, per axis: mean and sd of the identified-vs-true error (b, tau+Td roll...yaw, g), over gated plants and seeds."""
    print('\n=== Identified against true at scale 1.0 (mean and sd over the 8 plants x seeds; b and g relative, tau+Td in ms) ===')
    for wave in args.waves.split(','):
        for plan in args.plans.split(','):
            fl = f'{wave}|{plan}|1.0'
            if not any(r['flight'] == fl for r in rows):
                continue
            for case in ('card', 'real'):
                print(f'{wave} {plan} noise {case}:')
                for q in JUDGED:
                    errs = []
                    for r in rows:
                        if r['flight'] != fl or not ib.is_gated(r['plant']):
                            continue
                        e = r['est_' + case].get(q)
                        if e:
                            errs.append(ib.error_of(q, e[0], ib.row_truth(r, ctx)))
                    if errs:
                        a = np.array(errs)
                        f = (lambda v: f'{v * 100:+.2f}%') if ib.kind_of(q) == 'rel' else (lambda v: f'{v * 1e3:+.3f}ms')
                        sd = (f'{a.std(ddof=1) * 100:.2f}%' if ib.kind_of(q) == 'rel' else f'{a.std(ddof=1) * 1e3:.3f}ms') if len(a) > 1 else '-'
                        print(f'   {q:18s} n {len(a):3d} mean {f(a.mean())}  sd {sd}  worst {f(a[np.argmax(abs(a))])}')


def write_csv(rows, ctx, tol, path):
    allrows = []
    for case in ('card', 'real'):
        csv_rows, _ = ib.score(case_rows(rows, case), ctx, tol)
        for c in csv_rows:
            c['noise'] = case
        allrows += csv_rows
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(allrows[0].keys()))
        w.writeheader()
        w.writerows(allrows)


def cmd_run(args, card):
    work = args.work
    free0 = shutil.disk_usage(work).free
    rows, ctx, jobs = run_all(args, card, work)
    tol = tolerance(args)
    out = report(rows, ctx, tol, args)
    print('\nHover throttle per plant (identify_blind.Hover, the PN-5 method, computed per scenario file): throttle at the first scale and largest difference over the scales of one wave and plan')
    for pl in dict.fromkeys(n for _, n, _ in ctx['notes']):
        diffs, first = 0.0, None
        for wave in args.waves.split(','):
            for plan in args.plans.split(','):
                v = [h['throttle'] for f, n, h in ctx['notes'] if n == pl and f.startswith(f'{wave}|{plan}|')]
                diffs = max(diffs, max(v) - min(v))
        t0_ = [h['throttle'] for f, n, h in ctx['notes'] if n == pl][0]
        print(f'   {pl:18s} {t0_:.4f}  max difference over scales {diffs:.2e}')
    error_stats(rows, ctx, args)
    flagged = [r for r in rows if r['flags']]
    print(f'\nFlights reported (aborted, refused, left the air, no verdict): {len(flagged)} of {len(rows)}')
    for r in flagged[:60]:
        print(f'  {r["flight"]} {r["plant"]} seed {r["seed"]} ({r["run_id"]}): {"; ".join(r["flags"])}')
    print('\nAxes the identifier reported as "cannot estimate" (scored as missing for that axis; flights with at least one, per wave|plan|scale and noise case):')
    for fl in dict.fromkeys(r['flight'] for r in rows):
        for case in ('card', 'real'):
            sel = [r for r in rows if r['flight'] == fl and r['cannot_' + case]]
            if sel:
                ax = {}
                for r in sel:
                    for a in r['cannot_' + case]:
                        ax[a] = ax.get(a, 0) + 1
                print(f'   {fl:18s} {case:5s} {len(sel):3d} of {sum(1 for r in rows if r["flight"] == fl):3d} flights: ' + ', '.join(f'{a} {n}' for a, n in sorted(ax.items())))
    errs = [r for r in rows if r['error'] or r['error_real']]
    print(f'identifier or injection errors: {len(errs)}')
    for r in errs[:20]:
        print(f'  {r["flight"]} {r["plant"]} seed {r["seed"]}: {r["error"]} | {r["error_real"]}')
    if args.csv:
        write_csv(rows, ctx, tol, args.csv)
    chunk_rows = [dict(seed=r['seed'], flight=r['flight'], plant=r['plant'], run=c['run'], axis=c['axis'], log=c['log'], start=c['start'], steps=c['steps'])
                  for r in rows for c in r['chunks']]
    if args.csv and chunk_rows:
        with open(Path(args.csv).with_name(Path(args.csv).stem + '-chunks.csv'), 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(chunk_rows[0].keys()))
            w.writeheader()
            w.writerows(chunk_rows)
    print(f'\nrun time {ctx["elapsed"]:.1f} s for {len(rows)} flights x 2 identifier calls ({args.jobs} jobs); scratch free before {free0 / 1e9:.1f} GB')
    return 0


# ---- the method check (seed 101) ----------------------------------------------------------------------------------------------------

def band_rms(x, dt, fs_hz, hp_hz, lo=None, hi=None):
    from scipy.signal import butter, sosfiltfilt
    sos = butter(2, hp_hz, 'highpass', fs=fs_hz, output='sos')
    return sosfiltfilt(sos, x)


def alpha_of(log):
    sig = identify.signals(log)
    return sig['t'], sig['y'], sig['u']


def cmd_spans(args, card):
    npz = args.npz
    print(f'clean real segments (Angle mode {MODE_ANGLE}, level >= {LEVEL_MIN}, guard {GUARD_S} s, Sat 0, pack >= {VOLT_MIN} V, no missing step):')
    tot = 0
    for name, p in REAL_LOGS.items():
        d = dflog.arrays(str(p), only={'IMU', 'DMD', 'MOT', 'BAT', 'FMT'})
        i0 = d['IMU'][d['IMU']['I'] == 0]
        t = d['DMD']['TimeUS'].astype(np.int64)
        armed = d['MOT']['Arm'] == 1
        print(f'log {name}: IMU-0 rows {len(i0)}, median step {np.median(np.diff(i0["TimeUS"].astype(np.int64)))} us, DMD rows {len(t)} (median step {np.median(np.diff(t))} us, '
              f'{np.mean(np.isin(t, i0["TimeUS"])) * 100:.1f} % at an IMU-0 stamp), armed {armed.sum() * 1.245e-3:.1f} s')
        for mode, label in ((1, 'Angle'), (2, 'Altitude'), (3, 'Position')):
            runs, good, _ = clean_runs(d, mode)
            lens = sorted([(b - a) * 1.245e-3 for a, b in runs], reverse=True)
            print(f'   {label:8s} clean {good.sum() * 1.245e-3:6.1f} s in {len(runs):2d} runs, longest {", ".join(f"{x:.1f}" for x in lens[:6])} s')
            if mode == MODE_ANGLE:
                tot += good.sum() * 1.245e-3
    print(f'Angle total {tot:.1f} s')
    return 0


def cmd_method(args, card):
    work = Path(args.work)
    for sub in ('raw', 'logs', 'est', 'scen'):
        (work / sub).mkdir(parents=True, exist_ok=True)
    seed = int(args.seed)
    real = load_real(npz=work / 'real-segments.npz')
    example, hover, marv_run = build_context(args, card, work)
    nominal = ib.PLANTS[0]
    ident = ib.SubprocessIdentifier(args.identifier, args.card, args.timeout)
    # (a) zero segment: byte-identical identifier result, for both waves.
    print('(a) a zero segment added to the log gives the identifier the same result')
    for wave in ('doublet', 'chirp'):
        scen = scenario_for(wave, 'single', 1.0, work / 'scen')
        raw = work / 'raw' / f'm-{wave}.BIN'
        cmd = [str(marv_run), '--card', args.card, '--env', args.env, '--seed', str(seed), '--scenario', str(scen), '--out', str(raw)] + args.run_flags.split() + ['--params', str(FLOWN_PARAMS)]
        r = ib.subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True)
        assert 'RESULT: PASS' in r.stdout, r.stdout[-300:]
        log, zlog = work / 'logs' / f'm-{wave}.BIN', work / 'logs' / f'm-{wave}-zero.BIN'
        ib.strip_log(raw, log)
        raw.unlink()
        chunks = inject(log, zlog, seed, real, Picker(real), zero=True)
        for c in chunks:
            per = ', '.join(f'{n} {sum((b - a) // c["steps"] for a, b in v["runs"])} chunks ({sum((b - a) // c["steps"] * c["steps"] for a, b in v["runs"]) * 1.245e-3:.0f} s)' for n, v in real.items())
            print(f'   {wave} {identify.AXES[c["axis"]]:6s} chunk {c["steps"]} steps = {c["steps"] * 1.25e-3:.2f} s; non-overlapping real chunks of that length per log: {per}')
        a, _ = ident(log, work / 'est' / 'a.json', None)
        b, _ = ident(zlog, work / 'est' / 'b.json', None)
        a.pop('log'), b.pop('log')
        same_json = json.dumps(a, sort_keys=True) == json.dumps(b, sort_keys=True)
        print(f'   {wave}: identifier JSON (every estimate, se, per-run fit; the log path excluded) identical: {same_json}; BIN bytes identical: {log.read_bytes() == zlog.read_bytes()}')
        zlog.unlink()
        log.unlink()
    # (b) rates and alignment; (c) rms
    print('\n(b) rates and alignment')
    for name, v in real.items():
        n = sum(b - a for a, b in v['runs'])
        print(f'   real log {name}: {n} clean Angle steps = {n * 1.245e-3:.1f} s in {len(v["runs"])} runs (steps 1245 us median, IMU-0 and DMD at the same stamp)')
    scen = scenario_for('doublet', 'single', 1.0, work / 'scen')
    raw = work / 'raw' / 'm-b.BIN'
    cmd = [str(marv_run), '--card', args.card, '--env', args.env, '--seed', str(seed), '--scenario', str(scen), '--out', str(raw)] + args.run_flags.split() + ['--params', str(FLOWN_PARAMS)]
    ib.subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True)
    log, mlog = work / 'logs' / 'm-b.BIN', work / 'logs' / 'm-b-real.BIN'
    ib.strip_log(raw, log)
    raw.unlink()
    chunks = inject(log, mlog, seed, real, Picker(real))
    d0 = dflog.arrays(str(log), only={'IMU', 'DMD', 'EXC'})
    d1 = dflog.arrays(str(mlog), only={'IMU', 'DMD', 'EXC'})
    i0, i1 = d0['IMU'][d0['IMU']['I'] == 0], d1['IMU'][d1['IMU']['I'] == 0]
    print(f'   simulator log: IMU-0 rows {len(i0)}, step {np.unique(np.diff(i0["TimeUS"].astype(np.int64)))} us; DMD rows {len(d0["DMD"])}, all at an IMU-0 stamp: '
          f'{bool(np.all(np.isin(d0["DMD"]["TimeUS"], i0["TimeUS"])))}')
    print(f'   after injection: stamps unchanged: IMU {np.array_equal(i0["TimeUS"], i1["TimeUS"])}, DMD {np.array_equal(d0["DMD"]["TimeUS"], d1["DMD"]["TimeUS"])}, EXC {np.array_equal(d0["EXC"], d1["EXC"])}; '
          f'instance-1 IMU rows unchanged: {np.array_equal(d0["IMU"][d0["IMU"]["I"] == 1], d1["IMU"][d1["IMU"]["I"] == 1])}')
    print('   chunks (seed %d): %s' % (seed, '; '.join(f'run {c["run"]} {identify.AXES[c["axis"]]}: log {c["log"]} row {c["start"]} ({c["steps"] * 1.25e-3:.1f} s)' for c in chunks)))
    # alignment of the DMD stamp and the gyro stamp: cross-correlation of the demand u (TX or TY, 2 Hz high-pass) with the gyro (same filter)
    # in hover only, lag m = gyro row m steps after the demand row; the same table for the simulator and for each real log
    from scipy.signal import butter, sosfiltfilt
    sos = butter(2, 2.0, 'highpass', fs=800.0, output='sos')

    def xcorr(u, y, lags):
        u, y = sosfiltfilt(sos, u), sosfiltfilt(sos, y)
        u, y = u - u.mean(), y - y.mean()
        n = len(u)
        return [(u[max(0, -m):n - max(0, m)] @ y[max(0, m):n - max(0, -m)]) / np.sqrt((u @ u) * (y @ y)) for m in lags]
    sig = identify.signals(d0)
    t = sig['t']
    runs = exc_runs(log)
    free = (t > 2_500_000) & ~np.any([(t >= r['t0'] - 1_000_000) & (t <= r['t1'] + 2_000_000) for r in runs], 0)
    gyro_sim = np.stack([i0['GyrX'], i0['GyrY'], i0['GyrZ']], 1)
    ksim = np.searchsorted(i0['TimeUS'], t)
    sim_idx = np.where(free)[0]
    brk = np.where(np.diff(sim_idx) > 1)[0]
    st, en = np.r_[0, brk + 1], np.r_[brk + 1, len(sim_idx)]
    blk = sim_idx[st[np.argmax(en - st)]:en[np.argmax(en - st)]]
    lags = list(range(-4, 9))
    print('\n   demand-to-gyro cross-correlation in hover, correlation at lag m (gyro row m steps after the DMD row of the same stamp), roll axis then pitch axis:')
    print('   ' + ' '.join(f'{m:>6d}' for m in lags) + '   peak lag')
    for axis in (0, 1):
        for label, u, y in [('simulator', sig['u'][blk, axis], gyro_sim[ksim[blk], axis])] + [
                (f'real {n}', v['u'][slice(*max(v['runs'], key=lambda r: r[1] - r[0])), 1 + axis], v['gyr'][slice(*max(v['runs'], key=lambda r: r[1] - r[0])), axis])
                for n, v in real.items()]:
            c = xcorr(u, y, lags)
            print(f'   {label:10s} {"xy"[axis]}: ' + ' '.join(f'{x:+6.3f}' for x in c) + f'   {lags[int(np.argmax(np.abs(c)))]:+d}')
    # rms table
    print('\n(c) rms of the real signals added, in the identifier\'s band, next to the excitation and the card noise (per run of the seed-%d log)' % seed)
    names = {1: 'roll', 2: 'pitch', 3: 'yaw', 4: 'thrust'}
    b_card = identify.card_values(args.card)
    sig1 = identify.signals(d1)

    def bandpass(x, lo, hi):
        return sosfiltfilt(butter(2, [lo, hi], 'bandpass', fs=800.0, output='sos'), x)
    quiet = (t > 2_500_000) & ~np.any([(t >= q['t0'] - 1_000_000) & (t <= q['t1'] + 2_000_000) for q in runs], 0)
    print(f'{"axis":7s} {"d rms":>9s} | {"y: sim in run":>13s} {"sim quiet":>10s} {"added":>9s} {"added/quiet":>11s}  (y after the identifier\'s high-pass, rad/s^2; thrust m/s^2) | {"u: d":>8s} {"added":>9s}')
    for r in runs:
        ax = r['axis']
        a = ax - 1
        hp = butter(2, identify.HIGH_PASS_HZ[ax], 'highpass', fs=800.0, output='sos')
        win = (t >= r['t0'] - 300_000) & (t <= r['t1'] + 500_000)
        run = (t >= r['t0']) & (t <= r['t1'])
        y0, y1 = sosfiltfilt(hp, sig['y'][:, a]), sosfiltfilt(hp, sig1['y'][:, a])
        u0, u1 = sosfiltfilt(hp, sig['u'][:, a]), sosfiltfilt(hp, sig1['u'][:, a])
        rms = lambda x, m: float(np.sqrt(np.mean(x[m] ** 2)))
        print(f'{names[ax]:7s} {r["drms"]:9.4f} | {rms(y0, run):13.3f} {rms(y0, quiet):10.3f} {rms(y1 - y0, win):9.3f} {rms(y1 - y0, win) / rms(y0, quiet):11.1f}'
              f'  {"":58s}| {r["drms"]:8.4f} {rms(u1 - u0, win):9.5f}')
    print('   d: the excitation (N m, thrust N); the b-scaled response is b_card d =', ', '.join(f'{names[r["axis"]]} {b_card[names[r["axis"]]] * r["drms"]:.2f}' for r in runs), '(rad/s^2 or m/s^2 per unit... g in 1/kg)')
    print('   band split of the same signals (rms, gyro in rad/s, accel Z in m/s^2, mean removed): [2,30] Hz / [30,100] Hz / [100,400) Hz')
    gyr_add = np.stack([i1['GyrX'], i1['GyrY'], i1['GyrZ']], 1).astype(float) - gyro_sim.astype(float)
    acc_add = i1['AccZ'].astype(float) - i0['AccZ'].astype(float)
    tt = i0['TimeUS'].astype(np.int64)
    qi = (tt > 2_500_000) & ~np.any([(tt >= q['t0'] - 1_000_000) & (tt <= q['t1'] + 2_000_000) for q in runs], 0)
    for r in runs:
        ax = r['axis']
        sel = (tt >= r['t0'] - 300_000) & (tt <= r['t1'] + 500_000)
        sim_x = gyro_sim[:, ax - 1].astype(float) if ax < 4 else i0['AccZ'].astype(float)
        add_x = gyr_add[:, ax - 1] if ax < 4 else acc_add
        cells = []
        for lo, hi in ((2, 30), (30, 100), (100, 399)):
            cells.append(f'{float(np.sqrt(np.mean(bandpass(add_x, lo, hi)[sel] ** 2))):9.4f} (sim {float(np.sqrt(np.mean(bandpass(sim_x, lo, hi)[qi] ** 2))):.4f})')
        print(f'   {names[ax]:7s} added ' + ' / '.join(cells))
    print('   the real logs themselves (clean Angle segments, each run filtered separately, rms of the three gyro axes and of accel Z, [2,30] / [30,100] / [100,400) Hz):')
    for n, v in real.items():
        cells = []
        for lo_, hi_ in ((2, 30), (30, 100), (100, 399)):
            acc = {k: [] for k in ('gx', 'gy', 'gz', 'az')}
            for a_, b_ in v['runs']:
                if b_ - a_ < 4000:
                    continue
                for k_, x_ in (('gx', v['gyr'][a_:b_, 0]), ('gy', v['gyr'][a_:b_, 1]), ('gz', v['gyr'][a_:b_, 2]), ('az', v['acc'][a_:b_, 2])):
                    acc[k_].append(bandpass(x_, lo_, hi_))
            cells.append(' '.join(f'{float(np.sqrt(np.mean(np.concatenate(xs) ** 2))):.4f}' for xs in acc.values()))
        print(f'   log {n}: ' + ' / '.join(cells))
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0], formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--need', type=Path, default=ROOT / 'tools/fit/blind-need.toml')
    ap.add_argument('--identifier', default='python3 -I tools/fit/identify.py')
    ap.add_argument('--timeout', type=int, default=900)
    ap.add_argument('--card', default='marv-card/marv.toml')
    ap.add_argument('--env', default='env/default.toml')
    ap.add_argument('--bin', default='target/release/marv-run')
    ap.add_argument('--example', default='target/release/examples/blind_truth')
    ap.add_argument('--run-flags', default=ib.DEFAULT_RUN_FLAGS + f' --params {FLOWN_PARAMS}')
    ap.add_argument('--work', type=Path)
    ap.add_argument('--csv', type=Path)
    ap.add_argument('--npz', type=Path)
    ap.add_argument('--seed', default='101')
    ap.add_argument('--seeds', default='601-610')
    ap.add_argument('--scales', default=','.join(str(s) for s in SCALES))
    ap.add_argument('--plants', default='gated')
    ap.add_argument('--waves', default='doublet,chirp')
    ap.add_argument('--plans', default='single,card')
    ap.add_argument('--jobs', type=int, default=12)
    ap.add_argument('--shuffle-seed', type=int, default=1)
    mode = ap.add_mutually_exclusive_group(required=True)
    mode.add_argument('--method-check', action='store_true')
    mode.add_argument('--real-spans', action='store_true')
    mode.add_argument('--run', action='store_true')
    args = ap.parse_args()
    os.chdir(ROOT)
    if args.work:
        args.work = args.work.resolve()
        if ROOT in [args.work, *args.work.parents]:
            ib.die('--work must be outside the repository')
    card = ib.load_card()
    if args.real_spans:
        return cmd_spans(args, card)
    if not args.work:
        ib.die('--work is required')
    if args.method_check:
        return cmd_method(args, card)
    return cmd_run(args, card)


if __name__ == '__main__':
    sys.exit(main())
