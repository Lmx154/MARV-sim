#!/usr/bin/env python3
"""P5-D (PN-7): the board in HIL against the simulator, identified the same way, on the plant --point 0.8,1.25,0.060.

  python3 -I tools/fit/board_vs_sim.py sim    --out <dir> [--seeds 701-703] [--work <dir>]   fly the simulator, identify, truth per run
  python3 -I tools/fit/board_vs_sim.py board  --out <file.json> --wave doublet|chirp <log.BIN>...   truth and identification of board logs
  python3 -I tools/fit/board_vs_sim.py link   [--tau-up S --tau-dn S] --hil <log.BIN>... [--sim <log.BIN>...]   delay probe, no identifier
  python3 -I tools/fit/board_vs_sim.py gate   --sim <sim.json> --board <board.json>... --link-file <link-delay.txt>

Truth (PN-5, PN-7): per run, the base level of each motor is the median of its commanded level in the last 0.2 s before the run starts
(simulator: ROT; board: the MOT record, columns C0..C3, by DShot line) and the pack voltage the mean of the BAT record over the same window
(the plant's terminal voltage in both: marv-hil sends plant.pack_v() as its battery reading, and its plant is the same sagging pack on a
16.0 V rest voltage, marv-hil.rs PACK_REST_V and send_sensors; the board's BAT is that value). r_up and r_dn come from the plant's motor
model (blind_truth response), b_true and g_true as in identify_blind.py; the identifier is never used for truth.

Gate, as fixed before any board log of this package was identified (the PN-7 text leaves these open; they are not changed after a result):
  b (roll, pitch, yaw) and g: EVERY board flight within 10 % of ITS OWN truth, and the mean of the board flights within 10 % of the mean of the
    three simulator flights (relative to the simulator mean).
  tau + Td: for every board flight, (board - mean of the three simulator flights) - extra delay of the HIL link, within 2.7 ms (roll, pitch) and 9.1 ms
    (yaw); the extra delay is read from the link-delay file written before the identifier ran on any board log (UNKNOWN there: reported UNKNOWN,
    not judged). Yaw against 2.7 ms is printed too. The same with the mean of the board flights is printed for information.
  A wave passes when all of its quantities pass. Overall (owner's correction, PN-7 says every board estimate): the gate passes only when BOTH waves pass; each is printed.
Validity (P5-D, written before the c4..c6 flights): a flight is VOID, whatever its values, when the simulated vehicle (marv-hil's plant, not the
estimate) is lower than 2 m above ground at any time from 1 s before the start of a run to 1 s after its end. The plant height is the 'plant NED' z
of the once-a-second lines of the flight's hil.txt (next to the log); those lines carry no board time, so the series is aligned with the board log by
least squares against the logged steering position (SPN PD, 1 Hz samples of the estimate) over the offset of the first line; heights are interpolated
between lines and 1 s of the 1 Hz sampling is added on each side of the window as margin. A wave with a void flight does not pass.
Reported apart, not gated: r_up and r_dn of the truth, the identifier's error against each, per-flight values.

The link probe (subcommand link) fits, to the eRPM the board logged, the rotor speed the logged motor levels would give through the plant's first-order
rotor lag (asymmetric 0.045 up, 0.060 down by default) as a pure time shift of the level record; the shift between the MOT stamps and the ESC stamps. It uses
the ESC and MOT records only, never the identifier.
"""
import argparse
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import dflog
import identify_blind as ib

ROOT = ib.ROOT
AXES = ib.AXES
PLANT = dict(name='pn7', point='0.8,1.25,0.060', payload=False)
SIM_SEEDS = '701-703'
BOARD_REF_N = 10.757423
GATE_B = 0.10
GATE_G = 0.10
TD_TOL_S = {'roll': 0.0027, 'pitch': 0.0027, 'yaw': 0.0091}
QUANT = ['b.roll', 'b.pitch', 'b.yaw', 'g', 'tau_plus_Td.roll', 'tau_plus_Td.pitch', 'tau_plus_Td.yaw']
AXIS_NAMES = {1: 'roll', 2: 'pitch', 3: 'yaw', 4: 'thrust'}
IDENTIFY = ROOT / 'tools/fit/identify.py'


def die(text, code=2):
    print(f'board_vs_sim: {text}', file=sys.stderr)
    sys.exit(code)


def tool_paths():
    return ib.tool('target/release/marv-run', 'marv-run'), ib.tool('target/release/examples/blind_truth', 'the open-loop truth tool')


def identify_log(log, out, card):
    cmd = [sys.executable, '-I', str(IDENTIFY), str(log), '--card', str(card), '--json', str(out)]
    r = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True, env={'PATH': os.environ.get('PATH', ''), 'LANG': 'C.UTF-8'})
    if r.returncode != 0 or not Path(out).is_file():
        return None, f'identify exit {r.returncode}: {(r.stderr.strip() or r.stdout.strip())[-300:]}'
    return json.loads(Path(out).read_text()), ''


def est_of(doc):
    return {k: [v[0], v[1]] for k, v in ib.read_estimate(doc).items()}


def local_json(loc):
    return {k: dict(r_up=v['r_up'], r_dn=v['r_dn'], true_up=v['true_up'], true_dn=v['true_dn'], true=v['true'], runs=v['runs'],
                    base=[float(x) for x in v['base']], volts=v['volts']) for k, v in loc.items()}


def cmd_sim(a):
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    ib.PLANTS.append(PLANT)
    card = ib.load_card()
    work = Path(a.work) if a.work else Path(tempfile.mkdtemp(prefix='p5d-', dir=a.work_root))
    work.mkdir(parents=True, exist_ok=True)
    ns = argparse.Namespace(flights='excite,excite-chirp', plants=PLANT['name'], seeds=a.seeds, example='target/release/examples/blind_truth',
                            bin='target/release/marv-run', card='marv-card/marv.toml', env='env/default.toml',
                            run_flags=f'{ib.DEFAULT_RUN_FLAGS} --params {a.params}', keep=True, keep_sim_records=False, skip_flagged=False,
                            jobs=a.jobs, td_convention='step', shuffle_seed=1, min_pass=0, identifier=None)
    ident = ib.SubprocessIdentifier(f'{sys.executable} -I tools/fit/identify.py', ns.card, 900)
    rows, ctx = ib.run_blind(ns, ident, None, work, card, quiet=True)
    doc = dict(plant=PLANT, params=str(a.params), flights=[], hover={})
    for fl, name, h in ctx['notes']:
        thr_board = h['throttle'] * ib.weight_ref_n(card) / BOARD_REF_N
        doc['hover'][fl] = dict(sim_throttle=h['throttle'], factor=h['factor'], level_used=h['level_used'], level_balanced=h['level_balanced'],
                                board_throttle=thr_board, ratio_mid=h['check']['r_mid'], pack_v_mid=h['v_mid'])
    for r in rows:
        key = f'{r["flight"]}-s{r["seed"]}'
        shutil.copy(work / 'est' / f'{r["run_id"]}.json', out / f'est-{key}.json') if (work / 'est' / f'{r["run_id"]}.json').is_file() else None
        log = work / 'logs' / f'{r["run_id"]}.BIN'
        if log.is_file():
            shutil.copy(log, out / f'sim-{key}.BIN')
        doc['flights'].append(dict(wave='doublet' if r['flight'] == 'excite' else 'chirp', flight=r['flight'], seed=r['seed'], verdict=r['verdict'],
                                   flags=r['flags'], error=r['error'], est=r['est'], local=local_json(r.get('local') or {}),
                                   local_runs=[dict(axis=x['axis'], base=[float(y) for y in x['base']], volts=x['volts'], step=[float(y) for y in x['step']],
                                                    r_up=x['r_up'], r_dn=x['r_dn'], formula_check=x['formula_check']) for x in r.get('local_runs', [])]))
    (out / 'sim.json').write_text(json.dumps(doc, indent=1))
    t = ctx['truth_all'][PLANT['name']]
    print(f'whole-range truth of the plant: b {[round(t["b"][x], 2) for x in AXES]} g {t["g"]:.4f} tau {t["tau"]["roll"] * 1e3:.1f} ms Td {t["Td"]["roll"] * 1e3:.4f} ms')
    for fl, h in doc['hover'].items():
        print(f'hover {fl}: simulator throttle {h["sim_throttle"]:.4f}, level {h["level_used"]} (balanced {h["level_balanced"]}), '
              f'BOARD throttle (stored HOV_REF_N {BOARD_REF_N} N) {h["board_throttle"]:.4f}, pack V mid {h["pack_v_mid"]:.2f}')
    print_table(doc['flights'], 'simulator')
    if not a.keep_work:
        shutil.rmtree(work, ignore_errors=True)
    return 0


def fmt(x, p=3):
    return 'n/a' if x is None or (isinstance(x, float) and not np.isfinite(x)) else f'{x:.{p}f}'


def truth_of(flight, q):
    loc = flight['local']
    kind, _, ax = q.partition('.')
    if kind == 'b':
        return loc[ax]['true'] if ax in loc else None
    if kind == 'g':
        return loc['thrust']['true'] if 'thrust' in loc else None
    return None


def print_table(flights, label):
    print(f'\n{label}: estimate / truth (b, g) and tau + Td in ms; truth = mean of r_up and r_dn at each run\'s base level and voltage')
    head = f'{"wave":8s} {"flight":10s} ' + ' '.join(f'{q:>16s}' for q in QUANT)
    print(head)
    for f in flights:
        cells = []
        for q in QUANT:
            e = f['est'].get(q)
            if e is None:
                cells.append(f'{"MISSING":>16s}')
            elif q.startswith('tau_plus_Td'):
                cells.append(f'{e[0] * 1e3:13.3f} ms')
            else:
                t = truth_of(f, q)
                cells.append(f'{e[0]:8.3f} ({e[0] / t:6.3f})' if t else f'{e[0]:8.3f} (n/a)')
        print(f'{f["wave"]:8s} {f.get("name", "s" + str(f.get("seed", ""))):10s} ' + ' '.join(cells))
    print('truth up/down (b roll, pitch, yaw, g): r_up, r_dn per flight')
    for f in flights:
        parts = [f'{ax} {v["r_up"]:.3f}/{v["r_dn"]:.3f}' for ax, v in f['local'].items()]
        print(f'  {f["wave"]:8s} {f.get("name", "s" + str(f.get("seed", ""))):10s} ' + '  '.join(parts) + (f'  flags {f["flags"]}' if f.get('flags') else ''))


def board_runs(log):
    exc = log['EXC']
    out = []
    rows = []
    for i, st in enumerate(exc['St']):
        if st == 1:
            rows.append(i)
        elif st < 20 and rows:
            out.append((rows, int(st)))
            rows = []
    if rows:
        out.append((rows, None))
    res = []
    for rows, end in out:
        t0, t1 = exc['TimeUS'][rows[0]] * 1e-6, exc['TimeUS'][rows[-1]] * 1e-6
        res.append(dict(axis=AXIS_NAMES.get(int(exc['Ax'][rows[0]]), '?'), from_s=float(t0), to_s=float(t1), end=end))
    return res


def board_truth(path, wave, scale, card, example, scen, truth):
    log = dflog.arrays(str(path))
    for need in ('EXC', 'MOT', 'BAT'):
        if need not in log:
            die(f'{path}: no {need} record')
    runs = [r for r in board_runs(log) if r['end'] == 2]
    mot, bat = log['MOT'], log['BAT']
    local_runs = []
    for r in runs:
        r['wave'] = wave
        start = r['from_s']
        t = mot['TimeUS'] * 1e-6
        sel = (t >= start - ib.BASE_WINDOW_S) & (t < start)
        base = np.array([np.median(mot[f'C{i}'][sel]) for i in range(4)])
        tb = bat['TimeUS'] * 1e-6
        sb = (tb >= start - ib.BASE_WINDOW_S) & (tb < start)
        volts = float(np.mean(bat['Volt'][sb])) if sb.any() else float(bat['Volt'][tb < start][-1])
        step = ib.asked_levels(card, base, r['axis'], wave, scale)
        up, dn, chk = ib.response_of(example, scen, PLANT['point'], base, step, volts)
        local_runs.append(dict(axis=r['axis'], base=base, volts=volts, step=step, r_up=float(up.mean()), r_dn=float(dn.mean()), formula_check=chk,
                               n_base=int(sel.sum())))
    return runs, local_runs, ib.local_truth(local_runs, truth)


MIN_HEIGHT_M = 2.0
HEIGHT_PAD_S = 1.0


def plant_heights(log_path, runs):
    """Minimum plant height above ground per run, window from 1 s before the start to 1 s after the end (plus the 1 Hz sampling margin)."""
    hil = Path(log_path).parent / 'hil.txt'
    z = [float(m.group(1)) for m in (re.search(r'plant NED \S+ \S+ (\S+) m', l) for l in hil.read_text().splitlines()) if m]
    if not z:
        return None
    h = -np.array(z)
    log = dflog.arrays(str(log_path))
    spn = log['SPN']
    ts, hb = spn['TimeUS'] * 1e-6, -spn['PD'].astype(float)
    k = np.arange(len(h))
    air = h > 1.0
    best = (None, 1e18)
    for t0 in np.arange(ts[0] - 5.0, ts[-1], 0.05):
        t = t0 + k[air]
        if t[0] < ts[0] or t[-1] > ts[-1]:
            continue
        e = float(np.sum((np.interp(t, ts, hb) - h[air]) ** 2))
        if e < best[1]:
            best = (float(t0), e)
    t0, e = best
    tg = t0 + k
    out = []
    for r in runs:
        w = np.arange(r['from_s'] - HEIGHT_PAD_S, r['to_s'] + HEIGHT_PAD_S, 0.05)
        near = (tg >= w[0] - 1.0) & (tg <= w[-1] + 1.0)
        out.append(dict(axis=r['axis'], min_height_m=float(min(np.interp(w, tg, h).min(), h[near].min() if near.any() else 1e9))))
    return dict(t0_board_s=t0, rms_vs_estimate_m=float(np.sqrt(e / max(air.sum(), 1))), runs=out)


def cmd_board(a):
    card = ib.load_card()
    ib.PLANTS.append(PLANT)
    example = ib.tool('target/release/examples/blind_truth', 'the open-loop truth tool')
    scen = ROOT / 'scenarios' / ('excite.toml' if a.wave == 'doublet' else 'excite-chirp.toml')
    truth = ib.true_values(PLANT, card)
    flights = []
    work = Path(tempfile.mkdtemp(prefix='p5d-board-', dir=a.work_root))
    for path in a.logs:
        runs, local_runs, local = board_truth(path, a.wave, a.scale, card, example, scen, truth)
        flags = []
        if len(runs) != 4:
            flags.append(f'{len(runs)} completed runs of 4')
        doc, err = identify_log(path, work / (Path(path).parent.name + '-' + Path(path).stem + '.json'), 'marv-card/marv.toml')
        est = est_of(doc) if doc else {}
        if err:
            flags.append(err)
        ph = plant_heights(path, runs)
        void = ph is None or any(x['min_height_m'] < MIN_HEIGHT_M for x in ph['runs'])
        flights.append(dict(wave=a.wave, name=Path(path).parent.name, log=str(path), flags=flags, est=est, local=local_json(local),
                            heights=ph, void=void,
                            runs=[dict(r, from_s=r['from_s'], to_s=r['to_s']) for r in runs],
                            local_runs=[dict(axis=x['axis'], base=[float(y) for y in x['base']], volts=x['volts'], step=[float(y) for y in x['step']],
                                             r_up=x['r_up'], r_dn=x['r_dn'], formula_check=x['formula_check'], n_base=x['n_base']) for x in local_runs]))
    shutil.rmtree(work, ignore_errors=True)
    Path(a.out).write_text(json.dumps(dict(plant=PLANT, wave=a.wave, scale=a.scale, flights=flights), indent=1))
    print_table(flights, 'board')
    for f in flights:
        ph = f['heights']
        print(f'validity {f["name"]}: ' + ('NO HEIGHT DATA' if ph is None else f'alignment t0 {ph["t0_board_s"]:.2f} s, rms to estimate {ph["rms_vs_estimate_m"]:.2f} m, min plant height per run '
              + ' '.join(f'{x["axis"]} {x["min_height_m"]:.1f}' for x in ph['runs']) + ' m') + ('  VOID' if f['void'] else '  valid'))
    return 0


def ref_levels(log):
    """MOT stamps and commanded levels, ESC stamps and eRPM, from one log."""
    mot, esc, exc = log['MOT'], log['ESC'], log['EXC']
    return (mot['TimeUS'].astype(np.int64), np.stack([mot[f'C{i}'] for i in range(4)], 1).astype(float),
            esc['TimeUS'].astype(np.int64), np.stack([esc[f'E{i}'] for i in range(4)], 1).astype(float), exc['TimeUS'][exc['St'] == 1].astype(np.int64))


def shift_fit(path, shifts_us, tau_up, tau_dn):
    """Residual sum of squares of eRPM against the first-order rotor response of the logged levels shifted by s, per motor, summed; windows are the
    excitation runs from 0.1 s before to 0.3 s after."""
    tm, levels, ts, erpm, starts = ref_levels(dflog.arrays(str(path)))
    runs = []
    prev = None
    for t in starts:
        if prev is None or t - prev > 500_000:
            runs.append([t, t])
        else:
            runs[-1][1] = t
        prev = t
    sel = np.zeros(len(ts), bool)
    for lo, hi in runs:
        sel |= (ts >= lo - 100_000) & (ts <= hi + 300_000)
    rss = np.zeros((len(shifts_us), 4))
    for i in range(4):
        c = levels[:, i]
        w, y0 = c[0], np.empty(len(tm))
        for k in range(len(tm)):
            y0[k] = w
            if k + 1 < len(tm):
                tau = tau_up if c[k] > w else tau_dn
                w = c[k] + (w - c[k]) * np.exp(-(tm[k + 1] - tm[k]) * 1e-6 / tau)
        for j, s in enumerate(shifts_us):
            q = ts[sel] - s
            k = np.clip(np.searchsorted(tm, q, side='right') - 1, 0, len(tm) - 2)
            tau = np.where(c[k] > y0[k], tau_up, tau_dn)
            y = c[k] + (y0[k] - c[k]) * np.exp(-(q - tm[k]) * 1e-6 / tau)
            m = np.vstack([y, np.ones_like(y)]).T
            coef = np.linalg.lstsq(m, erpm[sel, i], rcond=None)[0]
            rss[j, i] = np.sum((m @ coef - erpm[sel, i]) ** 2)
    return rss


def best_shift(rss, shifts):
    tot = rss.sum(1)
    j = int(np.argmin(tot))
    lo, hi = max(j - 4, 0), j + 5
    p = np.polyfit(shifts[lo:hi], tot[lo:hi], 2)
    return -p[1] / (2 * p[0]), [float(shifts[int(np.argmin(rss[:, i]))]) for i in range(4)]


def cmd_link(a):
    shifts = np.arange(-1000, 2001, 25)
    for label, paths in (('HIL', a.hil), ('sim', a.sim)):
        for p in paths:
            s, per = best_shift(shift_fit(p, shifts, a.tau_up, a.tau_dn), shifts)
            print(f'{label} {p}: shift {s:.0f} us, per motor {per}')
    return 0


def read_link(path):
    text = Path(path).read_text()
    if re.search(r'^extra delay: UNKNOWN', text, re.M):
        return None
    m = re.search(r'^extra delay: ([0-9.]+) ms', text, re.M)
    if not m:
        die(f'{path}: no line "extra delay: <x> ms" or "extra delay: UNKNOWN"')
    return float(m.group(1)) * 1e-3


def mean_est(flights, q):
    v = [f['est'][q][0] for f in flights if q in f['est']]
    return float(np.mean(v)) if len(v) == len(flights) and v else None


def cmd_gate(a):
    sim = json.loads(Path(a.sim).read_text())
    boards = [json.loads(Path(p).read_text()) for p in a.board]
    link = read_link(a.link_file)
    print(f'link extra delay: {"UNKNOWN" if link is None else f"{link * 1e3:.3f} ms"} (from {a.link_file})')
    print_table(sim['flights'], 'simulator')
    waves = {}
    for b in boards:
        waves.setdefault(b['wave'], []).extend(b['flights'])
        print_table(b['flights'], f'board {b["wave"]}')
    verdicts = {}
    for wave, bf in waves.items():
        sf = [f for f in sim['flights'] if f['wave'] == wave]
        print(f'\n== wave {wave}: {len(bf)} board flights, {len(sf)} simulator flights')
        ok_all = True
        for q in QUANT:
            sm = mean_est(sf, q)
            bm = mean_est(bf, q)
            if q.startswith('tau_plus_Td'):
                ax = q.split('.')[1]
                tol = TD_TOL_S[ax]
                if link is None or sm is None:
                    print(f'  {q:18s} UNKNOWN (no link delay or no simulator estimate)')
                    ok_all = False
                    continue
                d = [(f['est'][q][0] - sm - link) if q in f['est'] else None for f in bf]
                good = all(x is not None and abs(x) <= tol for x in d)
                mean_d = None if bm is None else bm - sm - link
                print(f'  {q:18s} board - sim - link per flight (ms) {[None if x is None else round(x * 1e3, 3) for x in d]}  tolerance {tol * 1e3:.1f}  '
                      f'{"PASS" if good else "FAIL"}   (mean {fmt(None if mean_d is None else mean_d * 1e3)} ms; sim mean {fmt(None if sm is None else sm * 1e3)} ms, sim spread '
                      f'{fmt(None if not sf else (max(f["est"][q][0] for f in sf) - min(f["est"][q][0] for f in sf)) * 1e3)} ms)')
                if ax == 'yaw':
                    d27 = [None if x is None else abs(x) <= TD_TOL_S['roll'] for x in d]
                    print(f'  {"":18s} yaw against 2.7 ms (printed, not judged): {d27}')
                ok_all &= good
            else:
                tol = GATE_B if q.startswith('b') else GATE_G
                rel = []
                for f in bf:
                    t = truth_of(f, q)
                    rel.append(None if q not in f['est'] or not t else f['est'][q][0] / t - 1.0)
                each = all(x is not None and abs(x) <= tol for x in rel)
                vs = None if sm is None or bm is None else bm / sm - 1.0
                means = vs is not None and abs(vs) <= tol
                srel = [None if q not in f['est'] or not truth_of(f, q) else f['est'][q][0] / truth_of(f, q) - 1.0 for f in sf]
                print(f'  {q:18s} board error vs own truth {[None if x is None else round(x * 100, 1) for x in rel]} % {"PASS" if each else "FAIL"}   '
                      f'board mean vs sim mean {fmt(None if vs is None else vs * 100, 1)} % {"PASS" if means else "FAIL"}   (sim error vs truth '
                      f'{[None if x is None else round(x * 100, 1) for x in srel]} %)')
                ok_all &= each and means
        void = [f['name'] for f in bf if f.get('void', True)]
        if void:
            print(f'  VOID flights (a run lower than {MIN_HEIGHT_M} m above ground): {void}')
            ok_all = False
        verdicts[wave] = ok_all
        print(f'  wave {wave}: {"PASS" if ok_all else "FAIL"}')
    gate = bool(verdicts) and all(verdicts.values()) and set(verdicts) == {'doublet', 'chirp'}
    print(f'\nPN-7 GATE: {"PASS" if gate else "FAIL"} (both waves must pass; per wave {verdicts})')
    return 0 if gate else 1


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    sub = ap.add_subparsers(dest='cmd', required=True)
    s = sub.add_parser('sim')
    s.add_argument('--out', required=True)
    s.add_argument('--seeds', default=SIM_SEEDS)
    s.add_argument('--params', default='/home/luis/Documents/MARV-V2-firmware-notes/hold-compare-20261215/inputs/flown.params')
    s.add_argument('--work')
    s.add_argument('--work-root')
    s.add_argument('--jobs', type=int, default=3)
    s.add_argument('--keep-work', action='store_true')
    b = sub.add_parser('board')
    b.add_argument('--out', required=True)
    b.add_argument('--wave', choices=('doublet', 'chirp'), required=True)
    b.add_argument('--scale', type=float, default=1.0)
    b.add_argument('--work-root')
    b.add_argument('logs', nargs='+')
    l = sub.add_parser('link')
    l.add_argument('--tau-up', type=float, default=0.045)
    l.add_argument('--tau-dn', type=float, default=0.060)
    l.add_argument('--hil', nargs='*', default=[])
    l.add_argument('--sim', nargs='*', default=[])
    g = sub.add_parser('gate')
    g.add_argument('--sim', required=True)
    g.add_argument('--board', nargs='+', required=True)
    g.add_argument('--link-file', required=True)
    a = ap.parse_args()
    os.chdir(ROOT)
    return {'sim': cmd_sim, 'board': cmd_board, 'link': cmd_link, 'gate': cmd_gate}[a.cmd](a)


if __name__ == '__main__':
    sys.exit(main())
