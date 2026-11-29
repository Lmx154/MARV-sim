"""M4 sim gates (decision-m4-allocator-20261129): G7 (invariants 4, 6, 7) and the learn-demo two-run map flow.

  cargo build --release -p marv-sim
  python3 -I tools/m4_gates.py <out-dir> [jobs] [sections]        (run from the repository root)

sections: comma list of g76, g77, learn, tlm, stale, g6 (default all). tlm (amendment 2026-11-29) needs learn's map: the
270-cell takeoff-land matrix flown on the card, on the learned map, and on the learned map with --erpm-swap (negative
control). stale: the learned map flown on a plant whose four lines are at speed_scale 0.92.

Prints one PASS/FAIL line per gate with its numbers; exit 0 when every gate run passes, 1 otherwise.
"""
import re
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from m2_suite import SUITE  # noqa: E402

OUT = Path(sys.argv[1])
JOBS = int(sys.argv[2]) if len(sys.argv) > 2 else 4
SECTIONS = sys.argv[3].split(',') if len(sys.argv) > 3 else ['g76', 'g77', 'learn', 'tlm', 'stale', 'g6']
BIN = 'target/release/marv-run'
BASE = ['--card', 'marv-card/marv.toml', '--env', 'env/default.toml', '--seed', '1']
OUT.mkdir(parents=True, exist_ok=True)
fails = []


def marv(name, args, base=BASE):
    if '--spread' not in args:
        args = args + ['--out', str(OUT / (name + '.BIN'))]
    p = subprocess.run([BIN] + base + args, capture_output=True, text=True)
    txt = p.stdout + p.stderr
    (OUT / (name + '.txt')).write_text(txt)
    return p.returncode, txt


def gate(name, ok, detail):
    print('%s %s: %s' % ('PASS' if ok else 'FAIL', name, detail))
    if not ok:
        fails.append(name)


def result(txt):
    m = re.search(r'^RESULT: (\S+)', txt, re.M)
    return m.group(1) if m else 'ERR'


# G7 invariant 6: CardAllocator flown, MapAllocator(card line, pack_v None) beside it, on the same demand, over the
# suite (new plant, with pack volts so the flown side sees them and the shadow does not).
def g7_6(job):
    name, scn, flags = job
    _, txt = marv('g7-6-' + name, ['--scenario', scn, '--pack-v', '--alloc', 'compare'] + flags)
    m = re.search(r'alloc_compare: steps (\d+) max_dlevel (\d+) flag_mismatch_steps (\d+)', txt)
    return name, (int(m.group(1)), int(m.group(2)), int(m.group(3))) if m else None


if 'g76' in SECTIONS:
    with ThreadPoolExecutor(JOBS) as ex:
        rows = list(ex.map(g7_6, SUITE))
    bad = [(n, r) for n, r in rows if r is None or r[1] > 1 or r[2] != 0]
    steps = sum(r[0] for _, r in rows if r)
    worst = max((r[1] for _, r in rows if r), default=-1)
    flagged = sum(r[2] for _, r in rows if r)
    gate('G7-inv6 refactor equivalence', not bad,
         '%d scenarios, %d steps, max |dlevel| %d, flag-mismatch steps %d%s' %
         (len(rows), steps, worst, flagged, '' if not bad else '; bad: %s' % bad))


# G7 invariant 7: take-off and landing, CardAllocator vs MapAllocator on the card line flown: TD and disarm times.
def times(txt):
    return re.findall(r'\b(td_s|stop_s|mstop_s|disarm_s|land_s) (\S+)', txt)


if 'g77' in SECTIONS:
    tl = []
    for scn in ['scenarios/takeoff-land.toml', 'scenarios/hover.toml', 'scenarios/rc-loss.toml']:
        n = Path(scn).stem
        _, a = marv('g7-7-%s.card' % n, ['--scenario', scn])
        _, b = marv('g7-7-%s.map' % n, ['--scenario', scn, '--alloc', 'card-line'])
        tl.append((n, result(a), result(b), times(a), times(b)))
    ok = all(ra == rb and ra != 'ERR' and ta and ta == tb for _, ra, rb, ta, tb in tl)
    gate('G7-inv7 floor/touchdown unchanged', ok,
         '; '.join('%s card %s %s map %s %s' % (n, ra, ta, rb, tb) for n, ra, rb, ta, tb in tl))

MAP = OUT / 'learn-demo.map'
if 'learn' in SECTIONS:
    # The two-run flow: run A learns and saves, run B flies the saved map.
    _, a = marv('learn-A', ['--scenario', 'scenarios/learn-demo.toml', '--pack-v', '--learn', '--save-map', str(MAP)])
    rc, b = marv('learn-B', ['--scenario', 'scenarios/learn-demo.toml', '--pack-v', '--load-map', str(MAP)])
    alloc_b = re.search(r'^alloc: .*$', b, re.M)
    gate('learn-demo B flies the learned map', rc == 0 and alloc_b is not None and 'learned map' in alloc_b.group(0),
         alloc_b.group(0) if alloc_b else 'no alloc line (rc %d)' % rc)

    # G7 invariant 4: eRPM (the plateau input) withheld changes nothing when no plateau occurs.
    _, c = marv('learn-B-noplateau', ['--scenario', 'scenarios/learn-demo.toml', '--pack-v', '--load-map', str(MAP), '--no-plateau'])
    strip = lambda t: [ln for ln in t.splitlines() if 'learn-B' not in ln and '.BIN' not in ln]
    plateaus = re.findall(r'plateau\w*[ :=]+(\d+)', b)
    same = strip(b) == strip(c) and result(b) != 'ERR'
    gate('G7-inv4 plateau input withheld = no plateau', same, 'outputs %s; plateau counts in B %s' % ('identical' if same else 'differ', plateaus or 'none printed'))



# Amendment 2026-11-29: the takeoff-land matrix (its own seeds axis, so no --seed), card vs learned map vs --erpm-swap.
CELL = re.compile(r'^(p\d-map[AB]-air\d-gnd\d-seed\d+)  (PASS|FAIL)  ?(.*)$')
END = re.compile(r'^alloc_end: .*plateau_steps (\d+) t_hi_diff_steps (\d+)')
WATCH = re.compile(r'^(no_saturation|single_flight|liftoff\w*)$')


def matrix(name, flags):
    _, txt = marv(name, ['--spread', 'scenarios/takeoff-land-matrix.toml', '--out-dir', str(OUT / name), '--pack-v'] + flags,
                  base=BASE[:4])
    cells, pend = {}, None
    for ln in txt.splitlines():
        m = END.match(ln)
        if m:
            pend = (int(m.group(1)), int(m.group(2)))
        m = CELL.match(ln)
        if m:
            fails = {c.strip() for c in m.group(3).split(',') if c.strip()}
            cells[m.group(1)] = (m.group(2), fails, pend)
            pend = None
    return cells


if 'tlm' in SECTIONS:
    card = matrix('tlm-card', [])
    lmap = matrix('tlm-map', ['--load-map', str(MAP)])
    swap = matrix('tlm-map-erpmswap', ['--load-map', str(MAP), '--erpm-swap'])
    npass = lambda c: sum(v[0] == 'PASS' for v in c.values())
    plat = lambda c: sum(1 for v in c.values() if v[2] and v[2][0] > 0)
    diff = lambda c: sum(v[2][1] for v in c.values() if v[2])
    noend = lambda c: sum(1 for v in c.values() if not v[2])
    same = [k for k in card if k in lmap and lmap[k][0] == card[k][0] and lmap[k][1] == card[k][1]]
    gate('TLM nominal: map verdicts = card, 0 plateau events, T_hi untouched',
         len(card) == 270 and len(lmap) == 270 and len(same) == 270 and plat(lmap) == 0 and diff(lmap) == 0 and noend(lmap) == 0,
         'cells card %d map %d; PASS card %d map %d; identical verdict+checks %d/270 (verdict only %d); plateau cells %d; '
         't_hi diff steps %d; cells without alloc_end %d' %
         (len(card), len(lmap), npass(card), npass(lmap), len(same),
          sum(1 for k in card if k in lmap and lmap[k][0] == card[k][0]), plat(lmap), diff(lmap), noend(lmap)))
    if len(same) != 270:
        print('  differing cells: %s' % '; '.join('%s card %s %s map %s %s' % (k, card[k][0], sorted(card[k][1]),
              lmap.get(k, ('-',))[0], sorted(lmap.get(k, ('', set()))[1])) for k in card if k not in same)[:3000])
    # Against the nominal map (same allocator, true eRPM): the checks the false plateaus add.
    new_watch = {k: sorted(c for c in v[1] - lmap.get(k, ('', set()))[1] if WATCH.match(c)) for k, v in swap.items()}
    new_watch = {k: v for k, v in new_watch.items() if v}
    by_check = {}
    for v in new_watch.values():
        for c in v:
            by_check[c] = by_check.get(c, 0) + 1
    abs_watch = sum(1 for v in swap.values() if any(WATCH.match(c) for c in v[1]))
    gate('TLM --erpm-swap: false plateaus return, T_hi untouched, no new no_saturation/single_flight/liftoff failures',
         len(swap) == 270 and plat(swap) > 0 and diff(swap) == 0 and noend(swap) == 0 and not new_watch,
         'cells %d; PASS %d (map %d, card %d); plateau cells %d; t_hi diff steps %d; cells with a watched check failing %d '
         '(map %d); cells with a new watched failure vs map %d, by check %s' %
         (len(swap), npass(swap), npass(lmap), npass(card), plat(swap), diff(swap), abs_watch,
          sum(1 for v in lmap.values() if any(WATCH.match(c) for c in v[1])), len(new_watch), by_check))

if 'stale' in SECTIONS:
    stale = []
    for scn in ['scenarios/takeoff-land.toml', 'scenarios/hover.toml']:
        n = Path(scn).stem
        knobs = sum((['--speed-scale', '%d,0.92' % m] for m in range(4)), [])
        _, t = marv('stale-%s' % n, ['--scenario', scn, '--pack-v', '--load-map', str(MAP)] + knobs)
        _, c = marv('stale-%s.card' % n, ['--scenario', scn, '--pack-v'] + knobs)
        e = re.search(r'^alloc_end: .*$', t, re.M)
        # hover_trim (the pilot's thrust ratio against the card's plant) fails by construction on a 0.85x-thrust plant,
        # the card's too: judged are the other checks.
        bad = [c for c, v in re.findall(r'^CHECK (\S+) .* (PASS|FAIL)$', t, re.M) if v == 'FAIL' and c != 'hover_trim']
        ht = re.search(r'^CHECK hover_trim (\S+)', t, re.M)
        stale.append((n, result(t), result(c), bad, ht.group(1) if ht else '-', e.group(0) if e else 'no alloc_end'))
    gate('stale map (speed_scale 0.92 all lines) lifts off, hovers, lands', all(r != 'ERR' and not b for _, r, _, b, _, _ in stale),
         '; '.join('%s map %s (card %s) failing checks besides hover_trim %s, hover_trim %s, %s' % x for x in stale))

if 'g6' in SECTIONS:
    # G6: mass 1.3x and COG +15 mm (x), card vs learned map: no regression (failing checks of the map within the card's).
    rows = []
    for scn in ['scenarios/hover.toml', 'scenarios/steps.toml', 'scenarios/takeoff-land.toml']:
        n = Path(scn).stem
        k = ['--scenario', scn, '--pack-v', '--mass-scale', '1.3', '--cog', '0.015,0']
        _, c = marv('g6-%s-card' % n, k)
        _, m = marv('g6-%s-map' % n, k + ['--load-map', str(MAP)])
        fc, fm = [set(re.findall(r'^CHECK (\S+) .* FAIL$', t, re.M)) for t in (c, m)]
        e = re.search(r'plateau_steps (\d+) t_hi_diff_steps (\d+)', m)
        rows.append((n, result(c), sorted(fc), result(m), sorted(fm), sorted(fm - fc), e.groups() if e else None))
    gate('G6 mass 1.3x + COG 15 mm: map no regression vs card', all(r[3] != 'ERR' and not r[5] for r in rows),
         '; '.join('%s card %s %s map %s %s new %s (plateau_steps, t_hi_diff) %s' % r for r in rows))

print('m4_gates: %d FAIL' % len(fails))
sys.exit(1 if fails else 0)
