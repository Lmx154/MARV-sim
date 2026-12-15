#!/usr/bin/env python3
"""Gate test of PN-3 (plan.md): does a synthesized gain set match or beat the current firmware gains in the simulator, on truth?

  python3 -I tools/fit/compare_gains.py --new <gains.param> [--old <gains.param | current>] [--seeds 301-310] [--jobs 8]
                                        [--work <dir>] [--csv <file>] [--table <file>] [--bin target/release/marv-run]
  python3 -I tools/fit/compare_gains.py --self-check [--work <dir>]

Run from the repository root after cargo build --release -p marv-sim --bin marv-run --example blind_truth.
`current` (the default for --old) is marv-run with no --params, the firmware's compiled gains. Exit 0 when the gate passes, 1 when it
fails (2 on a tool error). The runs are paired by seed; nothing here is tuned, the rule and the numbers are PN-3's.

Runs: marv-run --controller pid, seeds 301..310, plants P0 (nominal) and P1..P4 (the points of scenarios/spread.toml: kF 0.7/1.3,
inertia 1.25/0.75, lag 0.060/0.030 as tools/matrix.py names them), per scenario and estimator:
  steps.toml       eskf3        M1 M2 M3 M4
  steps-short.toml eskf1 eskf2 eskf3   M1 M2 M3 M4   (+0.5 for 0.4 s, -0.5 for 0.4 s, centre, per axis; PN-3's fair steps)
  hover.toml       eskf3        M5 M6
  alt-hold.toml    eskf2 eskf3  M7
  pos-hold.toml    eskf3        M8
  and M9 on every one of them.
Metrics, all on truth (TRU), smaller is better:
  M1 roll, M2 pitch: integral of |truth Euler angle - SETP Euler angle| dt over every step segment of the axis (deg s); M3: the same
  for yaw rate, |truth body r - SETP heading rate| (deg); M4: worst overshoot over every segment of every axis (percent of the
  move), the engine's own definition (verdict.rs step_response): the largest (signal - goal) in the move's direction within the
  segment, goal the setpoint at the end of the segment; M5 peak and M6 settled tilt (deg), the largest truth tilt from the
  disturbance (5.0 s) and from settle_from_s (8.0 s) to the end, as hover.toml's own tilt_before/peak/settled checks do; M7 rms of
  truth D - SPN target D over alt-hold.toml's verdict windows (m); M8 rms of the horizontal distance truth N,E - SPN target N,E over
  pos-hold.toml's verdict windows (m); M9 rms of the commanded motor level change between consecutive flight steps (MOT C0..C3,
  all four motors, levels) from 2.0 s to the end.
Rule per metric, scenario, estimator and plant: d = new - old per seed; MATCH when mean(d) <= 2 se, BEAT when mean(d) < -2 se, else
WORSE, se = sd(d, ddof 1)/sqrt(10). A pair with a missing or non-finite value makes the row INVALID (counted as WORSE).
Gate (all four): no M1..M8 row WORSE or INVALID on any plant; at least one of M1, M2, M7, M8 BEAT on the nominal plant; no run
that has RESULT PASS with the old gains has RESULT FAIL with the new ones; M9 ratio mean(new)/mean(old) <= 1.10 on every row.

Decisions the rule left open, taken before the synthesized set was flown:
  1. Every (scenario, estimator, plant) row is a row of the gate: M1..M4 on steps.toml and on steps-short.toml with eskf3, and on
     steps-short.toml with eskf1 and eskf2; the rule is applied to each, none is averaged away.
  2. Step segments: the segment of a stick change runs to the next change of the same stick, the last one 1.5 s (steps.toml's hold_s):
     steps.toml 1.5 s step + 1.5 s return; steps-short 0.4 s, 0.4 s, 1.5 s. The window starts at the script row's time.
  3. M4 is taken over the three axes (yaw included, in percent of its own move), the worst segment; relative to the setpoint at the
     segment's end, so a 0.4 s step that has not reached its goal has overshoot 0 in its own segment.
  4. M9 window: from 2.0 s (after the arming and throttle row, the hover verdict's own start) to the end of the scenario; it is
     the per-row ratio of means over the seeds, and the gate needs every row at most 1.10. The per-plant pooled ratio (rms over the
     rows) is printed for information only.
  5. Position hold: scenarios/pos-hold.toml, the repo's only holding scenario with the pilot's own hold windows ([10,20] ... [131,140]) that exclude
     the stick moves, the yaw turn and the GNSS loss; its card drag, no spread air cell. Altitude hold: alt-hold.toml's windows.
  6. Angle-mode hover throttle on the off-nominal plants (steps, steps-short, hover): the scenario's throttle rows are scaled as
     tools/fit/identify_blind.py does (its Hover.factor: plant mass over thrust scale and rotor-speed ratio at the hover level, from the
     library's plant model through examples/blind_truth hover); old and new gains fly the same scaled file. alt-hold and pos-hold fly
     in Altitude and Position mode, where the throttle row is a climb-rate stick, and are not scaled.
  7. Preroll as tools/matrix.py and tools/m2_suite.py: 2.0 s, pos-hold 60 s.
  8. The steps-short scenario's engine verdict is the stick-sign one with a throttle mark that cannot fail; the run's RESULT is
     read for the "no pass becomes a fail" clause.
--self-check: the current set against itself (two independent runs; every difference must be exactly 0 and every verdict MATCH,
which also says whether the simulator is deterministic), and the current set against a set with ATC_ANG_RP_P at the firmware minimum
1.5 (tuning.rs Gains::MIN), which must give M1 and M2 WORSE on the nominal plant of steps.toml.
"""
import argparse
import concurrent.futures as cf
import csv
import math
import os
import re
import subprocess
import sys
import tempfile
import tomllib
from pathlib import Path

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import dflog
import identify_blind as ib

ROOT = Path(__file__).resolve().parent.parent.parent
PLANTS = [('P0', None), ('P1', '0.7,1.25,0.060'), ('P2', '0.7,1.25,0.030'), ('P3', '1.3,0.75,0.060'), ('P4', '1.3,0.75,0.030')]
HOLD_AFTER_S = 1.5
M9_FROM_S = 2.0
M9_LIMIT = 1.10
SE_MULT = 2.0
SCENARIOS = [
    dict(name='steps', file='scenarios/steps.toml', ests=['eskf3'], preroll='2.0', angle=True, metrics=['M1', 'M2', 'M3', 'M4', 'M9']),
    dict(name='steps-short', file='scenarios/steps-short.toml', ests=['eskf1', 'eskf2', 'eskf3'], preroll='2.0', angle=True,
         metrics=['M1', 'M2', 'M3', 'M4', 'M9']),
    dict(name='hover', file='scenarios/hover.toml', ests=['eskf3'], preroll='2.0', angle=True, metrics=['M5', 'M6', 'M9']),
    dict(name='alt-hold', file='scenarios/alt-hold.toml', ests=['eskf2', 'eskf3'], preroll='2.0', angle=False, metrics=['M7', 'M9']),
    dict(name='pos-hold', file='scenarios/pos-hold.toml', ests=['eskf3'], preroll='60', angle=False, metrics=['M8', 'M9']),
]
METRICS = ['M1', 'M2', 'M3', 'M4', 'M5', 'M6', 'M7', 'M8', 'M9']
UNITS = {'M1': 'deg s', 'M2': 'deg s', 'M3': 'deg', 'M4': '%', 'M5': 'deg', 'M6': 'deg', 'M7': 'm', 'M8': 'm', 'M9': 'levels'}
LOG_RECORDS = {'TRU', 'SETP', 'MOT', 'SPN', 'DMD'}
DETUNED = 'ATC_ANG_RP_P,1.5\n'


def die(text, code=2):
    print(f'compare_gains: {text}', file=sys.stderr)
    sys.exit(code)


def us(s):
    return int(round(s * 1e6))


def euler_deg(q):
    w, x, y, z = q[:, 0], q[:, 1], q[:, 2], q[:, 3]
    roll = np.arctan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    pitch = np.arcsin(np.clip(2.0 * (w * y - z * x), -1.0, 1.0))
    return np.degrees(roll), np.degrees(pitch)


def tilt_deg(q):
    return np.degrees(np.arccos(np.clip(1.0 - 2.0 * (q[:, 1] ** 2 + q[:, 2] ** 2), -1.0, 1.0)))


def quat(rec, names):
    return np.stack([rec[n] for n in names], axis=1).astype(np.float64)


def held(src_t, src_v, t):
    """Value of the latest record at or before each time t (hold-last), the first record before the log starts."""
    return src_v[np.clip(np.searchsorted(src_t, t, side='right') - 1, 0, len(src_t) - 1)]


def segments(script, axis):
    """(start_us, end_us) of every stick change of the axis: to the next change of the same stick, the last one HOLD_AFTER_S."""
    changes, prev = [], 0.0
    for row in script:
        v = float(row.get(axis, 0.0))
        if v != prev:
            changes.append(row['t_s'])
        prev = v
    return [(us(a), us(b) if i + 1 < len(changes) else us(a + HOLD_AFTER_S)) for i, (a, b) in
            enumerate(zip(changes, changes[1:] + [None]))]


def step_metrics(d, scen):
    tru, setp = d['TRU'], d['SETP']
    t = tru['TimeUS'].astype(np.int64)
    dt = float(np.median(np.diff(t[:100]))) * 1e-6
    q_t, q_s = quat(tru, ['Q1', 'Q2', 'Q3', 'Q4']), held(setp['TimeUS'], quat(setp, ['Q1', 'Q2', 'Q3', 'Q4']), t)
    roll, pitch = euler_deg(q_t)
    roll_sp, pitch_sp = euler_deg(q_s)
    yaw_rate = np.degrees(tru['R'].astype(np.float64))
    yaw_rate_sp = np.degrees(held(setp['TimeUS'], setp['RZ'].astype(np.float64), t))
    script = scen['rc']['script']
    out, worst = {}, 0.0
    for key, axis, sig, sp in (('M1', 'roll', roll, roll_sp), ('M2', 'pitch', pitch, pitch_sp), ('M3', 'yaw', yaw_rate, yaw_rate_sp)):
        total = 0.0
        for a, b in segments(script, axis):
            inside = (t >= a) & (t < b)
            if not inside.any():
                return {k: math.nan for k in ('M1', 'M2', 'M3', 'M4')}
            total += float(np.abs(sig[inside] - sp[inside]).sum()) * dt
            i0 = np.flatnonzero(t < a)
            base = sp[i0[-1]] if len(i0) else sp[inside][0]
            goal = sp[inside][-1]
            amp = goal - base
            if abs(amp) > 1e-6:
                beyond = float(((sig[inside] - goal) * math.copysign(1.0, amp)).max())
                worst = max(worst, 100.0 * max(beyond, 0.0) / abs(amp))
        out[key] = total
    out['M4'] = worst
    return out


def hover_metrics(d, scen):
    v = scen['verdict']
    t, tilt = d['TRU']['TimeUS'].astype(np.int64), tilt_deg(quat(d['TRU'], ['Q1', 'Q2', 'Q3', 'Q4']))
    return {'M5': float(tilt[t >= us(v['disturbance_s'])].max()), 'M6': float(tilt[t >= us(v['settle_from_s'])].max())}


def windows_mask(t, windows):
    mask = np.zeros(len(t), dtype=bool)
    for a, b in windows:
        mask |= (t >= us(a)) & (t < us(b))
    return mask


def alt_metrics(d, scen):
    tru, spn = d['TRU'], d['SPN']
    t = tru['TimeUS'].astype(np.int64)
    err = tru['PD'].astype(np.float64) - held(spn['TimeUS'], spn['PD'].astype(np.float64), t)
    err = err[windows_mask(t, scen['verdict']['windows'])]
    return {'M7': float(np.sqrt(np.mean(err ** 2))) if len(err) else math.nan}


def pos_metrics(d, scen):
    tru, spn = d['TRU'], d['SPN']
    t = tru['TimeUS'].astype(np.int64)
    en = tru['PN'].astype(np.float64) - held(spn['TimeUS'], spn['PN'].astype(np.float64), t)
    ee = tru['PE'].astype(np.float64) - held(spn['TimeUS'], spn['PE'].astype(np.float64), t)
    err = np.hypot(en, ee)[windows_mask(t, scen['verdict']['windows'])]
    return {'M8': float(np.sqrt(np.mean(err ** 2))) if len(err) else math.nan}


def effort(d):
    mot = d['MOT']
    sel = mot['TimeUS'].astype(np.int64) >= us(M9_FROM_S)
    lv = np.stack([mot[c] for c in ('C0', 'C1', 'C2', 'C3')], axis=1).astype(np.float64)[sel]
    return float(np.sqrt(np.mean(np.diff(lv, axis=0) ** 2))) if len(lv) > 1 else math.nan


def run_one(job):
    sc, est, plant, point, label, params, seed, scenario_path, binary = job
    bin_path = Path(tempfile.mkdtemp(dir=os.environ['COMPARE_GAINS_WORK'])) / 'run.BIN'
    cmd = [str(binary), '--card', 'marv-card/marv.toml', '--env', 'env/default.toml', '--seed', str(seed), '--scenario', str(scenario_path),
           '--out', str(bin_path), '--estimator', est, '--controller', 'pid', '--preroll', sc['preroll']]
    if point:
        cmd += ['--point', point]
    if params:
        cmd += ['--params', str(params)]
    row = dict(scenario=sc['name'], estimator=est, plant=plant, gains=label, seed=seed, result='NONE', fails='', error='')
    row.update({m: math.nan for m in METRICS})
    row.update(sat_frac=math.nan, motor_max=math.nan)
    try:
        r = subprocess.run(['nice'] + cmd, cwd=ROOT, capture_output=True, text=True)
        text = r.stdout + r.stderr
        m = re.search(r'RESULT: (\w+)', text)
        row['result'] = m.group(1) if m else 'NONE'
        row['fails'] = ' '.join(n for n, _, v in re.findall(r'^CHECK (\S+) (\S+) .*?(PASS|FAIL)$', text, re.M) if v == 'FAIL')
        if not m:
            row['error'] = (r.stderr.strip() or text.strip() or 'no output').splitlines()[0][:200]
            return row
        d = dflog.arrays(str(bin_path), only=LOG_RECORDS)
        scen = tomllib.loads((ROOT / sc['file']).read_text())
        vals = {}
        if 'M1' in sc['metrics']:
            vals.update(step_metrics(d, scen))
        if 'M5' in sc['metrics']:
            vals.update(hover_metrics(d, scen))
        if 'M7' in sc['metrics']:
            vals.update(alt_metrics(d, scen))
        if 'M8' in sc['metrics']:
            vals.update(pos_metrics(d, scen))
        vals['M9'] = effort(d)
        row.update(vals)
        t = d['DMD']['TimeUS'].astype(np.int64)
        row['sat_frac'] = float((d['DMD']['Sat'][t >= us(M9_FROM_S)] != 0).mean())
        row['motor_max'] = float(max(d['MOT'][c].max() for c in ('C0', 'C1', 'C2', 'C3')))
    except Exception as e:
        row['error'] = f'{type(e).__name__}: {e}'[:200]
    finally:
        bin_path.unlink(missing_ok=True)
        bin_path.parent.rmdir()
    return row


def scenario_files(work, card, example, plants=PLANTS):
    """(scenario name, plant) -> path of the file to fly: the file itself, or for Angle-mode scenarios a copy with the plant's hover throttle."""
    hover = ib.Hover(card, example, work)
    files, factors = {}, {}
    for sc in SCENARIOS:
        src = ROOT / sc['file']
        for plant, point in plants:
            if not sc['angle'] or point is None:
                files[(sc['name'], plant)], factors[(sc['name'], plant)] = src, 1.0
                continue
            p = dict(name=plant, point=point, payload=False)
            h = hover.factor(p, src)
            path = work / f'{sc["name"]}-{plant}.toml'
            path.write_text(ib.scenario_text(src, p, h['factor']))
            files[(sc['name'], plant)], factors[(sc['name'], plant)] = path, h['factor']
    return files, factors


def fly(gain_sets, seeds, jobs, work, binary):
    """gain_sets: {label: params path or None}. Returns the rows of every run."""
    card, example = ib.load_card(), ib.tool('target/release/examples/blind_truth', 'the hover throttle of the off-nominal plants')
    files, factors = scenario_files(work, card, example)
    os.environ['COMPARE_GAINS_WORK'] = str(work)
    todo = [(sc, est, plant, point, label, params, seed, files[(sc['name'], plant)], binary)
            for sc in SCENARIOS for est in sc['ests'] for plant, point in PLANTS for label, params in gain_sets.items() for seed in seeds]
    print(f'{len(todo)} runs, {jobs} at a time', flush=True)
    with cf.ProcessPoolExecutor(jobs) as ex:
        rows = list(ex.map(run_one, todo, chunksize=4))
    for r in rows:
        r['hover_factor'] = factors[(r['scenario'], r['plant'])]
    return rows


def judge(d):
    n = len(d)
    mean = float(np.mean(d))
    se = float(np.std(d, ddof=1) / math.sqrt(n)) if n > 1 else math.nan
    if not (math.isfinite(mean) and math.isfinite(se)):
        return mean, se, 'INVALID'
    if mean < -SE_MULT * se:
        return mean, se, 'BEAT'
    return mean, se, 'MATCH' if mean <= SE_MULT * se else 'WORSE'


def compare(rows, old, new, seeds):
    by = {}
    for r in rows:
        by[(r['scenario'], r['estimator'], r['plant'], r['gains'], r['seed'])] = r
    table, effort_rows, verdict_rows = [], [], []
    for sc in SCENARIOS:
        for est in sc['ests']:
            for plant, _ in PLANTS:
                pair = [(by.get((sc['name'], est, plant, old, s)), by.get((sc['name'], est, plant, new, s))) for s in seeds]
                for m in sc['metrics']:
                    a = np.array([p[0][m] if p[0] else math.nan for p in pair])
                    b = np.array([p[1][m] if p[1] else math.nan for p in pair])
                    if m == 'M9':
                        ok = np.isfinite(a).all() and np.isfinite(b).all()
                        ratio = float(b.mean() / a.mean()) if ok else math.nan
                        effort_rows.append(dict(scenario=sc['name'], estimator=est, plant=plant, old=float(a.mean()), new=float(b.mean()),
                                                ratio=ratio, ok=ok and ratio <= M9_LIMIT, a=a, b=b))
                        continue
                    mean, se, v = judge(b - a)
                    table.append(dict(scenario=sc['name'], estimator=est, plant=plant, metric=m, old=float(a.mean()), new=float(b.mean()),
                                      d=mean, se=se, verdict=v, worse_seeds=int(np.sum(b > a)), a=a, b=b))
                po = [p[0]['result'] if p[0] else 'NONE' for p in pair]
                pn = [p[1]['result'] if p[1] else 'NONE' for p in pair]
                lost = [s for s, x, y in zip(seeds, po, pn) if x == 'PASS' and y != 'PASS']
                verdict_rows.append(dict(scenario=sc['name'], estimator=est, plant=plant, old_pass=po.count('PASS'), new_pass=pn.count('PASS'),
                                         n=len(seeds), lost=lost))
    return table, effort_rows, verdict_rows


def gate(table, effort_rows, verdict_rows):
    bad = [t for t in table if t['metric'] in ('M1', 'M2', 'M3', 'M4', 'M5', 'M6', 'M7', 'M8') and t['verdict'] in ('WORSE', 'INVALID')]
    beaten = [t for t in table if t['plant'] == 'P0' and t['metric'] in ('M1', 'M2', 'M7', 'M8') and t['verdict'] == 'BEAT']
    lost = [v for v in verdict_rows if v['lost']]
    over = [e for e in effort_rows if not e['ok']]
    parts = [('G1 no M1..M8 worse than a match on any plant', not bad), ('G2 one of M1, M2, M7, M8 beaten on the nominal plant', bool(beaten)),
             ('G3 no pass of the scenario verdict lost', not lost), ('G4 M9 at most 1.10 x the current effort on every row', not over)]
    return parts, bad, beaten, lost, over


def fmt(x, w=9):
    return f'{x:{w}.4f}' if math.isfinite(x) else f'{"nan":>{w}}'


def render(table, effort_rows, verdict_rows, parts, bad, beaten, lost, over, old, new, seeds, files):
    out = [f'PN-3 comparison: old = {old}, new = {new}, seeds {seeds[0]}..{seeds[-1]} (n = {len(seeds)}), controller pid, paired by seed',
           'd = new - old per seed; MATCH when mean(d) <= 2 se, BEAT when mean(d) < -2 se, else WORSE. Smaller is better. old and new are means over the seeds.', '']
    out.append(f'{"scenario":<12}{"est":<6}{"plant":<6}{"metric":<7}{"unit":<8}{"old":>10}{"new":>10}{"d=new-old":>11}{"se":>9}{"worse/n":>8}  verdict')
    for t in table:
        out.append(f'{t["scenario"]:<12}{t["estimator"]:<6}{t["plant"]:<6}{t["metric"]:<7}{UNITS[t["metric"]]:<8}{fmt(t["old"], 10)}{fmt(t["new"], 10)}'
                   f'{fmt(t["d"], 11)}{fmt(t["se"])}{t["worse_seeds"]:>5}/{len(seeds):<2}  {t["verdict"]}')
    out += ['', 'M9 effort (rms of the motor level change between steps, levels; ratio = mean new / mean old, limit 1.10)']
    out.append(f'{"scenario":<12}{"est":<6}{"plant":<6}{"old":>10}{"new":>10}{"ratio":>8}  verdict')
    for e in effort_rows:
        out.append(f'{e["scenario"]:<12}{e["estimator"]:<6}{e["plant"]:<6}{fmt(e["old"], 10)}{fmt(e["new"], 10)}{fmt(e["ratio"], 8)}  {"OK" if e["ok"] else "OVER"}')
    out += ['', 'M9 pooled per plant (information only: rms over the rows of the plant, new / old)']
    for plant, _ in PLANTS:
        rs = [e for e in effort_rows if e['plant'] == plant]
        po = math.sqrt(np.mean([e['old'] ** 2 for e in rs]))
        pn = math.sqrt(np.mean([e['new'] ** 2 for e in rs]))
        out.append(f'  {plant}: old {po:.4f} new {pn:.4f} ratio {pn / po:.4f}')
    out += ['', 'Scenario verdict (the engine\'s RESULT) with old and new gains: runs passing of n; "lost" = seeds that pass with old and not with new']
    out.append(f'{"scenario":<12}{"est":<6}{"plant":<6}{"old pass":>9}{"new pass":>9}  lost')
    for v in verdict_rows:
        out.append(f'{v["scenario"]:<12}{v["estimator"]:<6}{v["plant"]:<6}{v["old_pass"]:>6}/{v["n"]:<2}{v["new_pass"]:>6}/{v["n"]:<2}  {v["lost"] or "-"}')
    out += ['', 'Hover throttle factor on the plants (Angle-mode scenarios, identify_blind.Hover.factor): ' +
            ', '.join(f'{p} {files[p]:.4f}' for p, _ in PLANTS), '']
    out.append('GATE')
    for text, ok in parts:
        out.append(f'  {"PASS" if ok else "FAIL"}  {text}')
    for t in bad:
        out.append(f'    {t["verdict"]}: {t["scenario"]} {t["estimator"]} {t["plant"]} {t["metric"]} old {t["old"]:.4f} new {t["new"]:.4f} d {t["d"]:.4f} se {t["se"]:.4f}')
    for t in beaten:
        out.append(f'    BEAT on nominal: {t["scenario"]} {t["estimator"]} {t["metric"]} old {t["old"]:.4f} new {t["new"]:.4f} d {t["d"]:.4f} se {t["se"]:.4f}')
    for v in lost:
        out.append(f'    LOST: {v["scenario"]} {v["estimator"]} {v["plant"]} seeds {v["lost"]}')
    for e in over:
        out.append(f'    OVER: {e["scenario"]} {e["estimator"]} {e["plant"]} old {e["old"]:.4f} new {e["new"]:.4f} ratio {e["ratio"]:.4f}')
    counts = {k: sum(1 for t in table if t['verdict'] == k) for k in ('BEAT', 'MATCH', 'WORSE', 'INVALID')}
    out.append(f'  rows: {counts}')
    out.append(f'GATE VERDICT: {"PASS" if all(ok for _, ok in parts) else "FAIL"}')
    return '\n'.join(out)


def write_csv(rows, path):
    cols = ['scenario', 'estimator', 'plant', 'gains', 'seed', 'result', 'fails', 'error', 'hover_factor'] + METRICS + ['sat_frac', 'motor_max']
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=cols)
        w.writeheader()
        for r in rows:
            w.writerow({c: (f'{r[c]:.9g}' if isinstance(r[c], float) else r[c]) for c in cols})


def seeds_of(text):
    a, _, b = text.partition('-')
    return list(range(int(a), int(b) + 1)) if b else [int(x) for x in text.split(',')]


def run_comparison(old_path, new_path, seeds, jobs, work, binary, csv_path=None, table_path=None):
    rows = fly({'old': old_path, 'new': new_path}, seeds, jobs, work, binary)
    table, effort_rows, verdict_rows = compare(rows, 'old', 'new', seeds)
    parts, bad, beaten, lost, over = gate(table, effort_rows, verdict_rows)
    factors = {p: next(r['hover_factor'] for r in rows if r['plant'] == p and r['scenario'] == 'steps') for p, _ in PLANTS}
    text = render(table, effort_rows, verdict_rows, parts, bad, beaten, lost, over, old_path or 'current', new_path or 'current', seeds, factors)
    if csv_path:
        write_csv(rows, csv_path)
    if table_path:
        Path(table_path).write_text(text + '\n')
    errors = [r for r in rows if r['error']]
    return rows, table, text, all(ok for _, ok in parts), errors


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--new', help='the synthesized gains (NAME,VALUE file, or `current`)')
    ap.add_argument('--old', default='current', help='the reference gains: a file or `current` (marv-run without --params)')
    ap.add_argument('--seeds', default='301-310')
    ap.add_argument('--jobs', type=int, default=8)
    ap.add_argument('--work', type=Path, help='scratch folder for the logs and scenario copies (outside the repository)')
    ap.add_argument('--csv', type=Path)
    ap.add_argument('--table', type=Path)
    ap.add_argument('--bin', type=Path, default=ROOT / 'target/release/marv-run')
    ap.add_argument('--self-check', action='store_true')
    a = ap.parse_args()
    if not a.self_check and not a.new:
        die('--new or --self-check is required')
    if not a.bin.is_file():
        die(f'{a.bin} is missing: cargo build --release -p marv-sim --bin marv-run --example blind_truth')
    work = a.work or Path(tempfile.mkdtemp(prefix='compare-gains-'))
    work.mkdir(parents=True, exist_ok=True)
    if ROOT in (work.resolve(), *work.resolve().parents):
        die('--work must be outside the repository')
    seeds = seeds_of(a.seeds)
    old = None if a.old == 'current' else a.old
    if a.self_check:
        ok = True
        rows, table, text, _, errors = run_comparison(None, None, seeds, a.jobs, work, a.bin, a.csv, a.table)
        zero = all(t['d'] == 0.0 and t['se'] == 0.0 and t['verdict'] == 'MATCH' for t in table) and not errors \
            and all(v['old_pass'] == v['new_pass'] and not v['lost'] for v in compare(rows, 'old', 'new', seeds)[2])
        print(text)
        print(f'SELF-CHECK 1 (current against itself, two independent runs): {"PASS" if zero else "FAIL"}: {len(table)} rows, '
              f'{sum(1 for t in table if t["d"] != 0.0)} with d != 0, {sum(1 for t in table if t["verdict"] != "MATCH")} not MATCH, {len(errors)} errors')
        ok &= zero
        detuned = work / 'detuned.param'
        detuned.write_text(DETUNED)
        rows, table, text, _, errors = run_comparison(None, str(detuned), seeds, a.jobs, work, a.bin, None, None)
        print(text)
        want = [t for t in table if t['scenario'] == 'steps' and t['plant'] == 'P0' and t['metric'] in ('M1', 'M2')]
        worse = all(t['verdict'] == 'WORSE' for t in want) and len(want) == 2 and not errors
        for t in want:
            print(f'  detuned steps P0 {t["metric"]}: old {t["old"]:.4f} new {t["new"]:.4f} d {t["d"]:.4f} se {t["se"]:.4f} {t["verdict"]}')
        print(f'SELF-CHECK 2 (ATC_ANG_RP_P at the firmware minimum 1.5): {"PASS" if worse else "FAIL"}: M1 and M2 WORSE on the nominal plant of steps.toml')
        ok &= worse
        sys.exit(0 if ok else 1)
    new = None if a.new == 'current' else a.new
    if new and not Path(new).is_file():
        die(f'{a.new}: no such file')
    rows, table, text, passed, errors = run_comparison(old, new, seeds, a.jobs, work, a.bin, a.csv, a.table)
    print(text)
    for r in errors:
        print(f'ERROR {r["scenario"]} {r["estimator"]} {r["plant"]} {r["gains"]} seed {r["seed"]}: {r["error"]}', file=sys.stderr)
    sys.exit(0 if passed and not errors else 1)


if __name__ == '__main__':
    main()
