#!/usr/bin/env python3
"""Phase 4 (PN-4 of the firmware's docs/plan.md): a numeric search over eight spec values of synthesize.py, scored in the simulator.

  python3 -I tools/fit/optimize_spec.py self-check --out-dir <dir> --work <scratch> [--phase3 <card-synth.param>] [--jobs 14]
  python3 -I tools/fit/optimize_spec.py train --log <evals.jsonl> --work <scratch> [--budget 250] [--jobs 14]
  python3 -I tools/fit/optimize_spec.py best --log <evals.jsonl> --out-dir <dir>
  python3 -I tools/fit/optimize_spec.py test --log <evals.jsonl> --best-param <file> --phase3 <file> --out-dir <dir> --work <scratch>

Run from the repository root after cargo build --release -p marv-sim --bin marv-run --example blind_truth. The two Phase 3 tools are
used as modules: synthesize.py turns a spec into the 21 gains and refuses (30 deg, 6 dB, stability on the card model, firmware
ranges, ratio rule); compare_gains.py flies a gain set (its run_one, SCENARIOS, PLANTS, hover throttle) and computes M1..M9 on
truth. Nothing of either is copied here.

PN-4 (binding, not changed here): variables rate_bw, yaw_bw, att_bw, velz_bw, vel_bw, pos_bw, yaw_i, vel_i, each 0.5..1.5 x its
PN-2 value (synthesize.SPEC); rate_lead, fltd_hz, rate_i as PN-2. r_i(p) = metric i with the candidate / with the current gains,
same seeds, plant p, for M1 M2 M3 M7 M8 M9, pooled over scenarios and estimators; c(p) = mean of the six; J = 0.5 mean_p c(p) +
0.5 max_p c(p). Penalty added to J: 10 x the sum of violations of r_9(p) <= 1.10, M4(p) <= max(10 %, M4 of the current gains on
p) in units of 1, r_3(p) <= 1.02. Training: compare_gains.PLANTS (nominal and the four spread points), seeds 401..403, at most
250 evaluations, fixed random start seed 4, one run. Test once: seeds 411..420, plants nominal and (kF, inertia, lag) = (0.8, 1.1,
0.055), (0.8, 1.1, 0.035), (1.2, 0.9, 0.055), (1.2, 0.9, 0.035). Gate: per test seed, cost of the optimized set minus cost of the
Phase 3 set; PASS when mean < -2 x standard error (sd ddof 1 / sqrt(10)).

Decisions PN-4 left open, taken before the training run:
  D1 Method: CMA-ES (Hansen, "The CMA Evolution Strategy: A Tutorial", 2016, its default parameters for n = 8: lambda 10, mu 5,
     logarithmic weights, cumulative step-size adaptation), written in numpy here (no new dependency). Why: the cost is
     deterministic but not smooth (max over plants, hinge penalties, gains rounded to 3 significant figures by synthesize.py so
     the cost is piecewise constant at small steps, closed-loop metrics that bend with the trajectory); model- and
     gradient-based methods (BOBYQA, Powell, finite differences) assume smoothness and break on refused points; CMA-ES uses only
     the ranking, so the scale of J against the penalty does not matter; 250 evaluations are 25 generations of 10 in 8
     dimensions; the 10 candidates of a generation are flown at once (parallel marv-run); hard refusals are handled by
     resampling (a refused draw is replaced by the next draw), cheap here because a refusal is known from the card model in
     about 2 s without flying. Nelder-Mead is sequential and degenerates in 8 dimensions; Bayesian optimisation would need a
     library that is not installed.
  D2 Coordinates: x_k = value / PN-2 value in [0.5, 1.5]. CMA-ES works on an unbounded y; x = y mirrored into the box (period
     2, reflection at 0.5 and 1.5, the reflective boundary handling of evolution strategies), so the box is never left and only
     synthesize.py's refusals are resampled. (Decided after a first debug run of the tool on seed 901, plant P0, in which plain
     rejection of out-of-box draws refused 353 of 384 draws for a start near the box edge; no cost value was used.)
  D3 "Fixed random start (seed 4)": numpy default_rng(4) draws the initial mean uniformly in the box, then every sample from the
     same generator, in a fixed order; sigma0 = 0.3 (in x, 0.3 of the box width).
  D4 Budget: an evaluation is a flown candidate; 250 = 25 full generations. Refused draws are not flown, not counted, and logged
     with their reason. Draws are screened 16 at a time (fixed, independent of --jobs); the first 10 accepted in draw order make
     the generation; more than 640 draws in one generation stops the run with an error.
  D5 Pooling: r_i(p) = sum over every run of plant p that has metric i (all its scenarios, estimators and seeds) with the
     candidate / the same sum with the current gains. M1 M2 M3 come from steps (eskf3) and steps-short (eskf1, eskf2, eskf3),
     M7 from alt-hold (eskf2, eskf3), M8 from pos-hold (eskf3), M9 from all eight runs including hover (compare_gains computes
     M9 on every scenario). M5 and M6 are flown (hover) but are not part of the cost: PN-4 does not list them.
  D6 M4(p) = max over the four step rows (steps eskf3, steps-short eskf1..3) of the mean over the seeds of the run's M4
     (compare_gains: worst segment overshoot, percent); its limit max(10, the same quantity with the current gains on p).
  D7 Cost minimised F = J + penalty, the penalty a sum over plants and the three constraints. A candidate with a run that has no
     RESULT or a non-finite metric needed by the cost gets F = inf (it is counted as an evaluation).
  D8 Best = smallest F of the flown candidates, the earliest on a tie.
  D9 Test cost per seed: F with that seed's runs alone (r_i(p) of the seed, M4(p) of the seed with the current gains' M4 of the
     same seed in its limit). The gate is on F (penalty included, the cost that was minimised); J alone and the penalty are
     printed beside it. Pooled values over the ten seeds per plant are printed for information.
  D10 Test plant names T0 (nominal) and T1..T4 in PN-4's order; their Angle-mode hover throttle as compare_gains decision 6.
  D11 The current gains' runs are cached per (plant point, seed, scenario, estimator) in <log>.current.json, tied to the sha256
     of marv-run; the training, the self-check and the test reuse it.
  D12 Resume: the log is JSON lines, one per refused draw, flown candidate (spec, gains, margins on the card model, per-plant
     metrics, r_i, c, M4 and limits, violations, J, penalty, F, every run's raw metrics) and finished generation, written in
     draw order as each completes. A restart replays the run from seed 4 and reuses every record found (the draw and x must be
     identical, else it stops); an unterminated last line (a crash mid-write) is dropped. The header (tool, compare_gains,
     synthesize, marv-run sha256, seeds, plants, rng seed) must match; the budget may be raised on a resume.
  D13 --jobs 14 by default: at most 14 logs on disk at once (pos-hold about 58 MB each); every BIN is deleted when scored.
Measured before the run (seeds 901..903, current gains): 120 runs, 2.6 s of marv-run and 28 s of CPU in all; with 16 cores one
generation of 10 candidates takes about 25 s, so 250 evaluations about 12 minutes. No reduction of the budget.

self-check:
  S1 synthesize.synthesize at the PN-2 spec (every x = 1) gives exactly the gains of the Phase 3 file (the optimizer's synthesis
     is synthesize.py's).
  S2 the current gains flown again as a candidate on the training set against the cache: J = 1 and penalty 0 exactly, every run's
     metrics equal.
  S3 the Phase 3 file on the training set: J, penalty and the per-plant parts printed and written to <out-dir>/phase3-train.json.
  S4 toy run (plant P0, seed 901, budget 12): uninterrupted run A; run B stopped after 5 evaluations, half a record appended as a
     crash would leave it, resumed to 12: B's log equals A's byte for byte. Negative: resuming with another rng seed is refused.
"""
import argparse
import concurrent.futures as cf
import hashlib
import json
import math
import os
import shutil
import subprocess
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import compare_gains as cg
import synthesize as syn

ROOT = cg.ROOT
VARS = ['rate_bw', 'yaw_bw', 'att_bw', 'velz_bw', 'vel_bw', 'pos_bw', 'yaw_i', 'vel_i']
LO, HI = 0.5, 1.5
TRAIN_SEEDS = [401, 402, 403]
TRAIN_PLANTS = list(cg.PLANTS)
TEST_SEEDS = list(range(411, 421))
TEST_PLANTS = [('T0', None), ('T1', '0.8,1.1,0.055'), ('T2', '0.8,1.1,0.035'), ('T3', '1.2,0.9,0.055'), ('T4', '1.2,0.9,0.035')]
BUDGET = 250
RNG_SEED = 4
SIGMA0 = 0.3
LAMBDA = 10
CHUNK = 16
MAX_DRAWS = 640
COST_METRICS = ['M1', 'M2', 'M3', 'M7', 'M8', 'M9']
STEP_ROWS = [('steps', 'eskf3'), ('steps-short', 'eskf1'), ('steps-short', 'eskf2'), ('steps-short', 'eskf3')]
R9_MAX, R3_MAX, M4_FLOOR, PEN_W = 1.10, 1.02, 10.0, 10.0
RUN_KEYS = ['scenario', 'estimator', 'plant', 'seed', 'result', 'fails', 'error'] + cg.METRICS
BIN = ROOT / 'target/release/marv-run'
FW_DIR = os.path.join(os.path.dirname(syn.REPO), 'MARV-V2-firmware')
_SYN = {}


def die(text, code=2):
    print(f'optimize_spec: {text}', file=sys.stderr)
    sys.exit(code)


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def clean(x):
    if isinstance(x, float):
        return x if math.isfinite(x) else None
    if isinstance(x, dict):
        return {k: clean(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [clean(v) for v in x]
    if isinstance(x, np.floating):
        return clean(float(x))
    if isinstance(x, np.integer):
        return int(x)
    if isinstance(x, np.bool_):
        return bool(x)
    return x


def num(x):
    return math.nan if x is None else float(x)


def syn_ctx():
    if not _SYN:
        fw = syn.firmware_tables(FW_DIR)
        model = syn.card_model(os.path.join(syn.REPO, 'marv-card/marv.toml'))
        _SYN.update(fw=fw, ctx=syn.Ctx(model, fw, True))
    return _SYN['fw'], _SYN['ctx']


def mirror(y):
    w = HI - LO
    t = np.mod(np.asarray(y, float) - LO, 2 * w)
    return LO + np.where(t <= w, t, 2 * w - t)


def spec_of_x(x):
    spec = dict(syn.SPEC)
    for k, v in zip(VARS, x):
        spec[k] = float(syn.SPEC[k] * v)
    return spec


def screen(x):
    """Synthesis on the card model and synthesize.py's refusals; no flight."""
    x = [float(v) for v in x]
    out = [k for k, v in zip(VARS, x) if not LO <= v <= HI]
    if out:
        return dict(ok=False, reason='outside 0.5..1.5 x PN-2: ' + ', '.join(out))
    fw, ctx = syn_ctx()
    try:
        v = syn.synthesize(ctx, spec_of_x(x), fw)
    except ValueError as e:
        return dict(ok=False, reason=f'synthesize: {e}')
    bad, rng, rat = syn.check(fw, ctx, v)
    if bad or rng or rat:
        why = [f'{n} {a} {syn.fmt_m(m)}' for n, a, m in bad] + [f'{n} out of range' for n in rng] + [f'ratio {r}' for r in rat]
        return dict(ok=False, reason='refused: ' + '; '.join(why))
    margins = [dict(loop=n, axis=a, wc=m['wc'], pm=m['pm'], gm=m['gm'], stable=bool(m['stable'])) for n, a, m in syn.evaluate(ctx, v)]
    return dict(ok=True, gains=[float(g) for g in v], margins=margins)


def param_file(work, label, gains, header):
    fw, _ = syn_ctx()
    p = Path(work) / f'{label}.param'
    p.write_text(syn.param_text(fw, gains, header))
    return p


def run_row(job):
    r = cg.run_one(job)
    return {k: r[k] for k in RUN_KEYS}


class Flyer:
    """Flies gain sets with compare_gains.run_one on a set of plants; the hover-throttle scenario copies are made once."""

    def __init__(self, work, jobs, plants):
        self.work = Path(work).resolve()
        self.work.mkdir(parents=True, exist_ok=True)
        if ROOT in (self.work.resolve(), *self.work.resolve().parents):
            die('--work must be outside the repository')
        if not BIN.is_file():
            die(f'{BIN} is missing: cargo build --release -p marv-sim --bin marv-run --example blind_truth')
        os.environ['COMPARE_GAINS_WORK'] = str(self.work)
        card = cg.ib.load_card()
        example = cg.ib.tool('target/release/examples/blind_truth', 'the hover throttle of the off-nominal plants')
        self.files = {}
        self.factors = {}
        self.plants = list(plants)
        self.add_plants(card, example, plants)
        self.pool = cf.ProcessPoolExecutor(jobs)

    def add_plants(self, card, example, plants):
        files, factors = cg.scenario_files(self.work, card, example, plants)
        self.files.update(files)
        self.factors.update(factors)

    def jobs_for(self, label, params, plants, seeds):
        return [(sc, est, plant, point, label, str(params) if params else None, seed, self.files[(sc['name'], plant)], BIN)
                for sc in cg.SCENARIOS for est in sc['ests'] for plant, point in plants for seed in seeds]

    def fly(self, sets, plants, seeds, done=None):
        """sets: [(label, params or None)]. done(label, rows) is called in the order of `sets` as each set completes."""
        futs = {}
        for label, params in sets:
            for job in self.jobs_for(label, params, plants, seeds):
                futs[self.pool.submit(run_row, job)] = label
        need = {label: len(self.jobs_for(label, None, plants, seeds)) for label, _ in sets}
        got = {label: [] for label, _ in sets}
        order, nxt = [label for label, _ in sets], 0
        for f in cf.as_completed(futs):
            got[futs[f]].append(f.result())
            while nxt < len(order) and len(got[order[nxt]]) == need[order[nxt]]:
                if done:
                    done(order[nxt], keyed(got[order[nxt]]))
                nxt += 1
        return {label: keyed(rows) for label, rows in got.items()}


def keyed(rows):
    return {(r['plant'], r['seed'], r['scenario'], r['estimator']): r for r in rows}


class CurrentCache:
    """The current gains' runs per (plant point, seed, scenario, estimator), tied to the marv-run binary."""

    def __init__(self, path):
        self.path = Path(path)
        self.bin_sha = sha(BIN)
        self.rows = {}
        if self.path.is_file():
            d = json.loads(self.path.read_text())
            if d['bin_sha256'] != self.bin_sha:
                die(f'{self.path}: made with another marv-run (sha256 {d["bin_sha256"][:16]}...), delete it or use the same binary')
            self.rows = d['rows']

    @staticmethod
    def key(point, seed, scenario, est):
        return f'{point or "nominal"}|{seed}|{scenario}|{est}'

    def get(self, flyer, plants, seeds):
        pts = dict(plants)
        missing = [(p, pt) for p, pt in plants if any(self.key(pt, s, sc['name'], e) not in self.rows
                                                      for s in seeds for sc in cg.SCENARIOS for e in sc['ests'])]
        if missing:
            rows = flyer.fly([('current', None)], missing, seeds)['current']
            for (plant, seed, scen, est), r in rows.items():
                self.rows[self.key(pts[plant], seed, scen, est)] = clean(r)
            tmp = self.path.with_suffix('.tmp')
            tmp.write_text(json.dumps({'bin_sha256': self.bin_sha, 'rows': self.rows}, sort_keys=True))
            tmp.replace(self.path)
        out = {}
        for plant, point in plants:
            for s in seeds:
                for sc in cg.SCENARIOS:
                    for e in sc['ests']:
                        r = dict(self.rows[self.key(point, s, sc['name'], e)])
                        r['plant'] = plant
                        out[(plant, s, sc['name'], e)] = r
        return out


def runs_with(metric):
    return [(sc['name'], e) for sc in cg.SCENARIOS for e in sc['ests'] if metric in sc['metrics']]


def cost(cand, cur, plants, seeds):
    """PN-4's cost of a candidate's runs against the current gains' runs (same plants and seeds)."""
    per, bad = {}, []
    for plant, _ in plants:
        sums_c, sums_o, r = {}, {}, {}
        for m in COST_METRICS:
            a = b = 0.0
            for scen, est in runs_with(m):
                for s in seeds:
                    rc, ro = cand[(plant, s, scen, est)], cur[(plant, s, scen, est)]
                    if rc['result'] == 'NONE' or rc['error'] or not math.isfinite(num(rc[m])):
                        bad.append(f'{plant} {scen} {est} seed {s} {m}')
                    a += num(rc[m])
                    b += num(ro[m])
            sums_c[m], sums_o[m], r[m] = a, b, a / b
        m4c = max(float(np.mean([num(cand[(plant, s, sc, e)]['M4']) for s in seeds])) for sc, e in STEP_ROWS)
        m4o = max(float(np.mean([num(cur[(plant, s, sc, e)]['M4']) for s in seeds])) for sc, e in STEP_ROWS)
        lim = max(M4_FLOOR, m4o)
        viol = {'r9': max(0.0, r['M9'] - R9_MAX), 'M4': max(0.0, (m4c - lim) / 100.0), 'r3': max(0.0, r['M3'] - R3_MAX)}
        per[plant] = dict(sum_cand=sums_c, sum_cur=sums_o, r=r, c=float(np.mean([r[m] for m in COST_METRICS])), M4=m4c, M4_cur=m4o,
                          M4_lim=lim, viol=viol)
    cs = [per[p]['c'] for p, _ in plants]
    J = 0.5 * float(np.mean(cs)) + 0.5 * max(cs)
    pen = PEN_W * sum(v for p, _ in plants for v in per[p]['viol'].values())
    F = J + pen
    if bad or not math.isfinite(F):
        F = math.inf
    return dict(J=J, penalty=pen, F=F, plants=per, invalid=bad[:20])


class CMA:
    """CMA-ES, Hansen's tutorial (2016) with its default parameters."""

    def __init__(self, n, mean, sigma, lam):
        self.n, self.m, self.sigma, self.lam = n, np.array(mean, float), sigma, lam
        self.mu = lam // 2
        w = np.log((lam + 1) / 2) - np.log(np.arange(1, self.mu + 1))
        self.w = w / w.sum()
        self.mueff = 1.0 / np.sum(self.w ** 2)
        self.cc = (4 + self.mueff / n) / (n + 4 + 2 * self.mueff / n)
        self.cs = (self.mueff + 2) / (n + self.mueff + 5)
        self.c1 = 2 / ((n + 1.3) ** 2 + self.mueff)
        self.cmu = min(1 - self.c1, 2 * (self.mueff - 2 + 1 / self.mueff) / ((n + 2) ** 2 + self.mueff))
        self.damps = 1 + 2 * max(0.0, math.sqrt((self.mueff - 1) / (n + 1)) - 1) + self.cs
        self.chin = math.sqrt(n) * (1 - 1 / (4 * n) + 1 / (21 * n * n))
        self.pc, self.ps = np.zeros(n), np.zeros(n)
        self.B, self.D, self.C = np.eye(n), np.ones(n), np.eye(n)
        self.gen = 0

    def draw(self, rng):
        z = rng.standard_normal(self.n)
        return self.m + self.sigma * (self.B @ (self.D * z))

    def tell(self, xs, fs):
        idx = sorted(range(len(fs)), key=lambda i: (fs[i], i))[:self.mu]
        xsel = np.array([xs[i] for i in idx])
        old = self.m
        self.m = self.w @ xsel
        y = (self.m - old) / self.sigma
        inv_sqrt = self.B @ np.diag(1 / self.D) @ self.B.T
        self.ps = (1 - self.cs) * self.ps + math.sqrt(self.cs * (2 - self.cs) * self.mueff) * (inv_sqrt @ y)
        hsig = np.linalg.norm(self.ps) / math.sqrt(1 - (1 - self.cs) ** (2 * (self.gen + 1))) / self.chin < 1.4 + 2 / (self.n + 1)
        self.pc = (1 - self.cc) * self.pc + hsig * math.sqrt(self.cc * (2 - self.cc) * self.mueff) * y
        art = (xsel - old) / self.sigma
        self.C = ((1 - self.c1 - self.cmu) * self.C + self.c1 * (np.outer(self.pc, self.pc) + (1 - hsig) * self.cc * (2 - self.cc) * self.C)
                  + self.cmu * art.T @ np.diag(self.w) @ art)
        self.sigma *= math.exp((self.cs / self.damps) * (np.linalg.norm(self.ps) / self.chin - 1))
        self.C = np.triu(self.C) + np.triu(self.C, 1).T
        d2, self.B = np.linalg.eigh(self.C)
        self.D = np.sqrt(np.maximum(d2, 1e-30))
        self.gen += 1


class Log:
    """JSON lines in draw order; a restart reuses the records already there."""

    def __init__(self, path, header):
        self.path = Path(path)
        self.old = []
        if self.path.is_file():
            data = self.path.read_bytes()
            if data and not data.endswith(b'\n'):
                data = data[:data.rfind(b'\n') + 1]
                self.path.write_bytes(data)
                print(f'{self.path}: dropped an unterminated last line', flush=True)
            self.old = [json.loads(line) for line in data.decode().splitlines() if line.strip()]
        self.pos = 0
        if self.old:
            if self.old[0] != clean(header):
                diff = [k for k in header if self.old[0].get(k) != clean(header).get(k)]
                die(f'{self.path}: header differs from this run ({", ".join(diff)}); refusing to resume', 1)
            self.pos = 1
        else:
            self.append(header)
            self.pos = 1

    def append(self, rec):
        with open(self.path, 'a') as f:
            f.write(json.dumps(clean(rec), sort_keys=True) + '\n')
            f.flush()
            os.fsync(f.fileno())

    def lookup(self, kind, draw):
        for r in self.old[self.pos:]:
            if r['kind'] == kind and r.get('draw') == draw:
                return r
        return None

    def emit(self, rec, compare='all'):
        rec = json.loads(json.dumps(clean(rec), sort_keys=True))
        if self.pos < len(self.old):
            have = self.old[self.pos]
            same = have == rec if compare == 'all' else all(have.get(k) == rec.get(k) for k in compare)
            if not same:
                die(f'{self.path}: record {self.pos} differs on replay ({have.get("kind")} draw {have.get("draw")}); refusing to resume', 1)
            self.pos += 1
            return have
        self.append(rec)
        self.pos += 1
        return rec


def header_of(seeds, plants, rng_seed):
    return dict(kind='header', tool='optimize_spec.py PN-4', vars=VARS, pn2={k: syn.SPEC[k] for k in syn.SPEC}, box=[LO, HI],
                seeds=seeds, plants=[list(p) for p in plants], rng_seed=rng_seed, sigma0=SIGMA0, lam=LAMBDA,
                chunk=CHUNK, sha256={'optimize_spec.py': sha(__file__), 'compare_gains.py': sha(cg.__file__),
                                     'synthesize.py': sha(syn.__file__), 'marv-run': sha(BIN)})


def optimize(log_path, work, jobs, budget, seeds, plants, rng_seed, cache_path=None, flyer=None):
    log = Log(log_path, header_of(seeds, plants, rng_seed))
    flyer = flyer or Flyer(work, jobs, plants)
    cur = CurrentCache(cache_path or str(log_path) + '.current.json').get(flyer, plants, seeds)
    rng = np.random.default_rng(rng_seed)
    es = CMA(len(VARS), rng.uniform(LO, HI, len(VARS)), SIGMA0, LAMBDA)
    flown, draw, best = 0, 0, None
    while flown < budget:
        accepted, draws_gen = [], 0
        while len(accepted) < LAMBDA:
            if draws_gen >= MAX_DRAWS:
                die(f'generation {es.gen}: {MAX_DRAWS} draws without {LAMBDA} accepted', 1)
            ys = [es.draw(rng) for _ in range(CHUNK)]
            xs = [mirror(y) for y in ys]
            ids = list(range(draw, draw + CHUNK))
            draw += CHUNK
            draws_gen += CHUNK
            known = {}
            for i in ids:
                r = log.lookup('refused', i) or log.lookup('flown', i)
                if r:
                    known[i] = dict(ok=r['kind'] == 'flown', reason=r.get('reason'), gains=r.get('gains_list'), margins=r.get('margins'))
            todo = [(i, x) for i, x in zip(ids, xs) if i not in known]
            for (i, _), res in zip(todo, flyer.pool.map(screen, [x for _, x in todo])):
                known[i] = res
            for i, x, y in zip(ids, xs, ys):
                if len(accepted) == LAMBDA:
                    break
                if known[i]['ok']:
                    accepted.append((i, x, known[i], y))
                else:
                    log.emit(dict(kind='refused', gen=es.gen, draw=i, x=[float(v) for v in x], y=[float(v) for v in y], reason=known[i]['reason']))
        fly_now = accepted[:budget - flown]
        fs = {}
        sets, pending = [], {}
        for i, x, res, _ in fly_now:
            have = log.lookup('flown', i)
            if have:
                fs[i] = num(have['F']) if have['F'] is not None else math.inf
                pending[i] = have
            else:
                p = param_file(flyer.work, f'cand-{i}', res['gains'], [f'optimize_spec draw {i}'])
                sets.append((f'cand-{i}', p))
        order = [i for i, _, _, _ in fly_now]
        out = {}

        def record(i, x, y, res, rows):
            fw, _ = syn_ctx()
            c = cost(rows, cur, plants, seeds)
            rec = dict(kind='flown', gen=es.gen, draw=i, n=order.index(i) + flown, x=[float(v) for v in x], y=[float(v) for v in y], spec=spec_of_x(x),
                       gains=dict(zip(fw['names'], res['gains'])), gains_list=res['gains'], margins=res['margins'],
                       J=c['J'], penalty=c['penalty'], F=c['F'], plants=c['plants'], invalid=c['invalid'],
                       runs=[rows[k] for k in sorted(rows, key=lambda k: (k[0], k[1], k[2], k[3]))])
            return rec

        emitted = [0]

        def flush():
            while emitted[0] < len(order):
                i = order[emitted[0]]
                if i in pending:
                    log.emit(pending[i], compare=['kind', 'draw', 'x'])
                elif i in out:
                    log.emit(out[i], compare=['kind', 'draw', 'x'])
                else:
                    return
                emitted[0] += 1

        info = {i: (x, res, y) for i, x, res, y in fly_now}

        def done(label, rows):
            i = int(label.split('-')[1])
            x, res, y = info[i]
            out[i] = record(i, x, y, res, rows)
            fs[i] = out[i]['F']
            flush()

        flush()
        if sets:
            flyer.fly(sets, plants, seeds, done)
        flush()
        for i in order:
            Path(flyer.work / f'cand-{i}.param').unlink(missing_ok=True)
        flown += len(fly_now)
        for i in order:
            if best is None or fs[i] < best[0]:
                best = (fs[i], i)
        print(f'gen {es.gen}: flown {flown}/{budget}, draws {draw}, F ' + ' '.join(f'{fs[i]:.4f}' for i in order)
              + f'; best so far {best[0]:.4f} (draw {best[1]})', flush=True)
        if len(fly_now) == LAMBDA:
            es.tell([y for _, _, _, y in accepted], [fs[i] for i, _, _, _ in accepted])
            log.emit(dict(kind='generation', gen=es.gen - 1, mean=[float(v) for v in es.m], sigma=float(es.sigma),
                          x_mean=[float(v) for v in mirror(es.m)], F=[fs[i] for i in order], best_F=best[0], best_draw=best[1]))
    return log_path


def read_log(path):
    data = Path(path).read_text()
    return [json.loads(line) for line in data.splitlines() if line.strip()]


def best_of(recs):
    flown = [r for r in recs if r['kind'] == 'flown']
    return min(flown, key=lambda r: (num(r['F']) if r['F'] is not None else math.inf, r['n'])), flown


def plant_table(title, c, plants):
    out = [title, f'{"plant":<6}' + ''.join(f'{"r_" + m[1:]:>8}' for m in COST_METRICS) + f'{"c(p)":>8}{"M4 %":>8}{"M4 lim":>8}'
           + f'{"v r9":>8}{"v M4":>8}{"v r3":>8}']
    for p, _ in plants:
        d = c['plants'][p]
        out.append(f'{p:<6}' + ''.join(f'{num(d["r"][m]):8.4f}' for m in COST_METRICS) + f'{num(d["c"]):8.4f}{num(d["M4"]):8.2f}'
                   f'{num(d["M4_lim"]):8.2f}' + ''.join(f'{num(d["viol"][k]):8.4f}' for k in ('r9', 'M4', 'r3')))
    out.append(f'J {num(c["J"]):.4f}  penalty {num(c["penalty"]):.4f}  F = J + penalty {num(c["F"]):.4f}')
    return out


def raw_table(c, plants):
    out = [f'{"plant":<6}{"metric":<7}{"sum new":>12}{"sum current":>13}']
    for p, _ in plants:
        for m in COST_METRICS:
            d = c['plants'][p]
            out.append(f'{p:<6}{m:<7}{num(d["sum_cand"][m]):12.4f}{num(d["sum_cur"][m]):13.4f}')
        out.append(f'{p:<6}{"M4":<7}{num(c["plants"][p]["M4"]):12.4f}{num(c["plants"][p]["M4_cur"]):13.4f}   (max over step rows of the seed mean, %)')
    return out


def cmd_self_check(a):
    ok = True
    fw, _ = syn_ctx()
    phase3 = syn.gains_from_text(fw, Path(a.phase3).read_text())
    res = screen([1.0] * len(VARS))
    s1 = res['ok'] and [syn.f32(g) for g in res['gains']] == phase3
    print(f'S1 synthesis at the PN-2 spec equals {a.phase3}: {"PASS" if s1 else "FAIL"}')
    ok &= s1
    out = Path(a.out_dir)
    out.mkdir(parents=True, exist_ok=True)
    flyer = Flyer(a.work, a.jobs, TRAIN_PLANTS)
    cache = CurrentCache(a.cache or out / 'evals.jsonl.current.json')
    cur = cache.get(flyer, TRAIN_PLANTS, TRAIN_SEEDS)
    again = flyer.fly([('again', None)], TRAIN_PLANTS, TRAIN_SEEDS)['again']
    c = cost(again, cur, TRAIN_PLANTS, TRAIN_SEEDS)
    same = all(clean({k: again[key][k] for k in RUN_KEYS}) == clean({k: cur[key][k] for k in RUN_KEYS}) for key in cur)
    s2 = c['J'] == 1.0 and c['penalty'] == 0.0 and same
    print('\n'.join(plant_table('S2 current gains flown again against the cache (training plants and seeds)', c, TRAIN_PLANTS)))
    print(f'S2 J = 1 and penalty 0 exactly, every run equal: {"PASS" if s2 else "FAIL"} (J {c["J"]!r}, penalty {c["penalty"]!r}, runs equal {same})')
    ok &= s2
    p3 = flyer.fly([('phase3', Path(a.phase3).resolve())], TRAIN_PLANTS, TRAIN_SEEDS)['phase3']
    c3 = cost(p3, cur, TRAIN_PLANTS, TRAIN_SEEDS)
    print('\n'.join(plant_table(f'S3 Phase 3 set {a.phase3} on the training set (seeds 401..403)', c3, TRAIN_PLANTS)))
    print('\n'.join(raw_table(c3, TRAIN_PLANTS)))
    (out / 'phase3-train.json').write_text(json.dumps(clean(dict(c3, runs=[p3[k] for k in sorted(p3)])), sort_keys=True) + '\n')
    toy = Path(a.work) / 'toy'
    if toy.exists():
        shutil.rmtree(toy)
    toy.mkdir()
    tp, ts = [('P0', None)], [901]
    optimize(toy / 'A.jsonl', a.work, a.jobs, 12, ts, tp, RNG_SEED, toy / 'cache.json', flyer)
    optimize(toy / 'B.jsonl', a.work, a.jobs, 5, ts, tp, RNG_SEED, toy / 'cache.json', flyer)
    linesA = (toy / 'A.jsonl').read_bytes().splitlines(keepends=True)
    head = (toy / 'B.jsonl').read_bytes()
    nflownB = sum(1 for line in head.splitlines() if b'"kind": "flown"' in line)
    nxt = linesA[len(head.splitlines())]
    (toy / 'B.jsonl').write_bytes(head + nxt[:len(nxt) // 2])
    (toy / 'B5.jsonl').write_bytes((toy / 'B.jsonl').read_bytes())
    optimize(toy / 'B.jsonl', a.work, a.jobs, 12, ts, tp, RNG_SEED, toy / 'cache.json', flyer)
    eq = (toy / 'A.jsonl').read_bytes() == (toy / 'B.jsonl').read_bytes()
    nA = sum(1 for r in read_log(toy / 'A.jsonl') if r['kind'] == 'flown')
    print(f'S4 toy run: A {nA} flown, {len(linesA)} records; B stopped at {nflownB} flown + half a record, resumed: '
          f'{"PASS" if eq and nA == 12 and nflownB == 5 else "FAIL"} (byte-identical {eq})')
    ok &= eq and nA == 12 and nflownB == 5
    r = subprocess.run([sys.executable, '-I', __file__, 'train', '--log', str(toy / 'A.jsonl'), '--work', str(a.work),
                        '--budget', '12', '--rng-seed', '5', '--toy'], cwd=ROOT, capture_output=True, text=True)
    neg = r.returncode == 1 and 'refusing to resume' in r.stderr
    print(f'S4 negative: resuming A with rng seed 5 exits {r.returncode}: {"PASS" if neg else "FAIL"} ({r.stderr.strip()[:160]})')
    ok &= neg
    print(f'SELF-CHECK: {"PASS" if ok else "FAIL"}')
    return 0 if ok else 1


def cmd_train(a):
    if a.toy:
        optimize(a.log, a.work, a.jobs, a.budget, [901], [('P0', None)], a.rng_seed, Path(a.log).parent / 'cache.json')
    else:
        optimize(a.log, a.work, a.jobs, a.budget, TRAIN_SEEDS, TRAIN_PLANTS, a.rng_seed)
    return 0


def cmd_best(a):
    recs = read_log(a.log)
    best, flown = best_of(recs)
    out = Path(a.out_dir)
    spec = best['spec']
    (out / 'best-spec.toml').write_text(''.join(f'{k} = {spec[k]!r}\n' for k in syn.SPEC))
    r = subprocess.run([sys.executable, '-I', str(ROOT / 'tools/fit/synthesize.py'), '--spec', str(out / 'best-spec.toml'), '--out',
                        str(out / 'best.param'), '--report', str(out / 'best-synth-report.txt')], cwd=ROOT, capture_output=True, text=True)
    fw, _ = syn_ctx()
    same = r.returncode == 0 and syn.gains_from_text(fw, (out / 'best.param').read_text()) == [syn.f32(g) for g in best['gains_list']]
    lines = [f'best of {len(flown)} flown: draw {best["draw"]} (evaluation {best["n"]}, generation {best["gen"]}), F {num(best["F"]):.4f}',
             'x = ' + ', '.join(f'{k} {v:.4f}' for k, v in zip(VARS, best['x'])),
             'spec = ' + ', '.join(f'{k} {spec[k]:.5g}' for k in syn.SPEC),
             f'synthesize.py --spec best-spec.toml --out best.param: exit {r.returncode}; gains equal the flown ones: {same}', '']
    lines += plant_table('training set, best', best, TRAIN_PLANTS)
    lines += raw_table(best, TRAIN_PLANTS)
    p3 = out / 'phase3-train.json'
    if p3.is_file():
        lines += [''] + plant_table('training set, Phase 3 set', json.loads(p3.read_text()), TRAIN_PLANTS)
    ranked = sorted(flown, key=lambda q: (num(q['F']) if q['F'] is not None else math.inf, q['n']))
    lines += ['', 'ten best evaluations: n draw F J penalty x']
    for q in ranked[:10]:
        lines.append(f'  {q["n"]:4d} {q["draw"]:5d} {num(q["F"]):8.4f} {num(q["J"]):8.4f} {num(q["penalty"]):8.4f}  '
                     + ' '.join(f'{v:.3f}' for v in q['x']))
    gens = [q for q in recs if q['kind'] == 'generation']
    lines += ['', f'generations {len(gens)}; refused draws {sum(1 for q in recs if q["kind"] == "refused")}; flown {len(flown)}']
    for g in gens:
        lines.append(f'  gen {g["gen"]:2d} sigma {g["sigma"]:.4f} best_F {num(g["best_F"]):.4f} gen F min {min(num(f) if f is not None else math.inf for f in g["F"]):.4f}')
    text = '\n'.join(lines)
    (out / 'train-table.txt').write_text(text + '\n')
    print(text)
    print(r.stdout[-3000:])
    return 0 if same else 1


def cmd_test(a):
    out = Path(a.out_dir)
    flyer = Flyer(a.work, a.jobs, TEST_PLANTS)
    cur = CurrentCache(str(a.log) + '.current.json').get(flyer, TEST_PLANTS, TEST_SEEDS)
    got = flyer.fly([('optimized', Path(a.best_param).resolve()), ('phase3', Path(a.phase3).resolve())], TEST_PLANTS, TEST_SEEDS)
    rows = []
    for label, d in (('current', cur), *got.items()):
        for k in sorted(d):
            rows.append(dict(d[k], gains=label, hover_factor=flyer.factors[(k[2], k[0])], sat_frac=math.nan, motor_max=math.nan))
    cg.write_csv(rows, out / 'test-runs.csv')
    lines = [f'PN-4 test: seeds {TEST_SEEDS[0]}..{TEST_SEEDS[-1]}, plants ' + ', '.join(f'{p} {pt or "nominal"}' for p, pt in TEST_PLANTS),
             f'optimized {a.best_param}; Phase 3 {a.phase3}; current = marv-run without --params', '',
             'per seed: F = J + penalty of each set against the current gains on that seed alone; d = optimized - Phase 3',
             f'{"seed":>5}{"F opt":>10}{"J opt":>9}{"pen opt":>9}{"F P3":>10}{"J P3":>9}{"pen P3":>9}{"d":>10}']
    d = []
    for s in TEST_SEEDS:
        co = cost(got['optimized'], cur, TEST_PLANTS, [s])
        cp = cost(got['phase3'], cur, TEST_PLANTS, [s])
        d.append(co['F'] - cp['F'])
        lines.append(f'{s:>5}{co["F"]:10.4f}{co["J"]:9.4f}{co["penalty"]:9.4f}{cp["F"]:10.4f}{cp["J"]:9.4f}{cp["penalty"]:9.4f}{d[-1]:10.4f}')
    d = np.array(d)
    mean, se = float(d.mean()), float(d.std(ddof=1) / math.sqrt(len(d)))
    passed = math.isfinite(mean) and math.isfinite(se) and mean < -2 * se
    lines += [f'mean d {mean:.5f}, se {se:.5f}, -2 se {-2 * se:.5f}; optimized better on {int(np.sum(d < 0))} of {len(d)} seeds',
              f'PHASE 4 GATE (mean d < -2 se): {"PASS" if passed else "FAIL"}', '']
    for label in ('optimized', 'phase3'):
        c = cost(got[label], cur, TEST_PLANTS, TEST_SEEDS)
        lines += plant_table(f'test set pooled over seeds 411..420 (information): {label}', c, TEST_PLANTS)
        lines += raw_table(c, TEST_PLANTS) + ['']
    text = '\n'.join(lines)
    (out / 'test-table.txt').write_text(text + '\n')
    print(text)
    return 0 if passed else 1


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    sub = ap.add_subparsers(dest='cmd', required=True)
    s = sub.add_parser('self-check')
    s.add_argument('--out-dir', required=True)
    s.add_argument('--work', required=True)
    s.add_argument('--phase3', default='/home/luis/Documents/MARV-V2-firmware-notes/p3-synth/card-synth.param')
    s.add_argument('--cache')
    s.add_argument('--jobs', type=int, default=14)
    t = sub.add_parser('train')
    t.add_argument('--log', required=True)
    t.add_argument('--work', required=True)
    t.add_argument('--budget', type=int, default=BUDGET)
    t.add_argument('--jobs', type=int, default=14)
    t.add_argument('--rng-seed', type=int, default=RNG_SEED)
    t.add_argument('--toy', action='store_true', help='the self-check toy set: plant P0, seed 901')
    b = sub.add_parser('best')
    b.add_argument('--log', required=True)
    b.add_argument('--out-dir', required=True)
    e = sub.add_parser('test')
    e.add_argument('--log', required=True)
    e.add_argument('--best-param', required=True)
    e.add_argument('--phase3', required=True)
    e.add_argument('--out-dir', required=True)
    e.add_argument('--work', required=True)
    e.add_argument('--jobs', type=int, default=14)
    a = ap.parse_args()
    return {'self-check': cmd_self_check, 'train': cmd_train, 'best': cmd_best, 'test': cmd_test}[a.cmd](a)


if __name__ == '__main__':
    sys.exit(main())
