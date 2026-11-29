"""M4 sim gates (decision-m4-allocator-20261129): G7 (invariants 4, 6, 7) and the learn-demo two-run map flow.

  cargo build --release -p marv-sim
  python3 -I tools/m4_gates.py <out-dir> [jobs]        (run from the repository root)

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
BIN = 'target/release/marv-run'
BASE = ['--card', 'marv-card/marv.toml', '--env', 'env/default.toml', '--seed', '1']
OUT.mkdir(parents=True, exist_ok=True)
fails = []


def marv(name, args):
    if '--spread' not in args:
        args = args + ['--out', str(OUT / (name + '.BIN'))]
    p = subprocess.run([BIN] + BASE + args, capture_output=True, text=True)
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


tl = []
for scn in ['scenarios/takeoff-land.toml', 'scenarios/hover.toml', 'scenarios/rc-loss.toml']:
    n = Path(scn).stem
    _, a = marv('g7-7-%s.card' % n, ['--scenario', scn])
    _, b = marv('g7-7-%s.map' % n, ['--scenario', scn, '--alloc', 'card-line'])
    tl.append((n, result(a), result(b), times(a), times(b)))
ok = all(ra == rb and ra != 'ERR' and ta and ta == tb for _, ra, rb, ta, tb in tl)
gate('G7-inv7 floor/touchdown unchanged', ok, '; '.join('%s card %s %s map %s %s' % (n, ra, ta, rb, tb) for n, ra, rb, ta, tb in tl))

# The two-run flow: run A learns and saves, run B flies the saved map.
MAP = OUT / 'learn-demo.map'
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

print('m4_gates: %d FAIL' % len(fails))
sys.exit(1 if fails else 0)
