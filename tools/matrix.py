#!/usr/bin/env python3
"""Simulator matrix: estimator x controller x scenario x plant x seed, one marv-run per cell, from the repository root.

  python3 -I tools/matrix.py --out-dir <dir> [--params <file>] [--estimators a,b] [--controllers a,b] [--scenarios a,b]
                             [--plants P0,P1] [--seeds 1,2] [--jobs N] [--bin target/release/marv-run]

Writes <out-dir>/results.json (one row per run: every CHECK value, the failing checks, the steer line's tilt errors and the
controller's fallback count) and prints a pass/fail summary per scenario; exit 0 only if every run passed.
A plant is P0 (the card) or one of the offset points P1..P4 given to marv-run --point; --params is a parameter file (marv-run --params).
"""
import argparse
import collections
import json
import os
import re
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from itertools import product
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
POINTS = {'P0': None, 'P1': '0.7,1.25,0.060', 'P2': '0.7,1.25,0.030', 'P3': '1.3,0.75,0.060', 'P4': '1.3,0.75,0.030'}
PREROLL = {'steps': '2.0', 'alt-hold': '2.0', 'hover': '2.0'}
BARO = {'mahony-baro', 'eskf2', 'eskf3', 'ekf2', 'ukf2'}
ESTIMATORS = 'mahony mahony-baro eskf1 eskf2 eskf3 ekf1 ekf2 ukf2'.split()
CONTROLLERS = 'pid lqr lqi so3 ladrc indi aindi geol1 stsmc empc lmpc'.split()


def run(job, binary, params, work):
    est, ctl, scen, plant, seed = job
    out = work / f'{est}-{ctl}-{scen}-{plant}-{seed}.BIN'
    cmd = [str(binary), '--card', 'marv-card/marv.toml', '--env', 'env/default.toml', '--seed', str(seed),
           '--scenario', f'scenarios/{scen}.toml', '--out', str(out), '--estimator', est, '--controller', ctl]
    if scen in PREROLL:
        cmd += ['--preroll', PREROLL[scen]]
    if POINTS[plant]:
        cmd += ['--point', POINTS[plant]]
    if params:
        cmd += ['--params', str(params)]
    r = subprocess.run(['nice'] + cmd, cwd=ROOT, capture_output=True, text=True)
    text = r.stdout + r.stderr
    out.unlink(missing_ok=True)
    row = dict(est=est, ctl=ctl, scen=scen, point=plant, seed=seed, exit=r.returncode,
               result=(re.search(r'RESULT: (\w+)', text) or [0, 'NONE'])[1], checks={}, fails=[])
    for name, val, verdict in re.findall(r'^CHECK (\S+) (\S+) .*?(PASS|FAIL)$', text, re.M):
        try:
            row['checks'][name] = float(val)
        except ValueError:
            row['checks'][name] = val
        if verdict == 'FAIL':
            row['fails'].append(name)
    m = re.search(r'^steer \S+ (.*)$', text, re.M)
    if m:
        kv = m.group(1).split('|')[0].split()
        d = dict(zip(kv[0::2], kv[1::2]))
        for k in ('tilt_rms_after_deg', 'tilt_max_after_deg', 'takeoff_rms_deg', 'reinits'):
            if k in d:
                row[k] = float(d[k])
    m = re.search(r'^ctl \S+ fallbacks (\d+)', text, re.M)
    if m:
        row['fallbacks'] = int(m.group(1))
    if row['result'] == 'NONE':
        row['err'] = (r.stderr.strip() or text.strip() or 'no output').splitlines()[0][:200]
    return row


def choice(text, allowed, what):
    items = text.split(',')
    bad = [i for i in items if i not in allowed]
    if bad:
        sys.exit(f'matrix: {what} {",".join(bad)} not in {",".join(allowed)}')
    return items


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--out-dir', required=True, type=Path, help='results.json goes here (not inside the repository)')
    ap.add_argument('--params', type=Path, help='parameter file for marv-run --params')
    ap.add_argument('--estimators', default='eskf1,eskf2,eskf3')
    ap.add_argument('--controllers', default='pid')
    ap.add_argument('--scenarios', default='steps,hover')
    ap.add_argument('--plants', default='P0')
    ap.add_argument('--seeds', default='1')
    ap.add_argument('--jobs', type=int, default=os.cpu_count() or 1)
    ap.add_argument('--bin', type=Path, default=ROOT / 'target/release/marv-run')
    a = ap.parse_args()
    if ROOT in (a.out_dir.resolve(), *a.out_dir.resolve().parents):
        sys.exit('matrix: --out-dir must be outside the repository')
    est = choice(a.estimators, ESTIMATORS, 'estimator')
    ctl = choice(a.controllers, CONTROLLERS, 'controller')
    plants = choice(a.plants, list(POINTS), 'plant')
    seeds = [int(s) for s in a.seeds.split(',')]
    scens = a.scenarios.split(',')
    for s in scens:
        if not (ROOT / f'scenarios/{s}.toml').is_file():
            sys.exit(f'matrix: no scenarios/{s}.toml')
    jobs = [j for j in product(est, ctl, scens, plants, seeds) if not (j[2] == 'alt-hold' and j[0] not in BARO)]
    a.out_dir.mkdir(parents=True, exist_ok=True)
    print(len(jobs), 'runs', flush=True)
    with tempfile.TemporaryDirectory(dir=a.out_dir) as work, ThreadPoolExecutor(a.jobs) as ex:
        rows = list(ex.map(lambda j: run(j, a.bin, a.params, Path(work)), jobs))
    (a.out_dir / 'results.json').write_text(json.dumps(rows))
    count = collections.Counter((r['scen'], r['result']) for r in rows)
    for scen in scens:
        print(f'{scen}: ' + ' '.join(f'{v} {k}' for k in ('PASS', 'FAIL', 'NONE') if (v := count[(scen, k)])))
    for r in rows:
        if r['result'] != 'PASS':
            print(f"{r['result']} {r['est']} {r['ctl']} {r['scen']} {r['point']} seed {r['seed']}: " + (r.get('err') or ','.join(r['fails'])))
    sys.exit(0 if all(r['result'] == 'PASS' for r in rows) else 1)


main()
