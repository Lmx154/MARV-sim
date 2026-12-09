"""M2: the scenario suite on the old plant (--linear-motor) and the new one (top-end curve + sagging pack), seed 1, nominal card.

  cargo build --release -p marv-sim
  python3 -I tools/m2_suite.py <out-dir> [jobs]        (run from the repository root)

Writes <out-dir>/<name>.{old,new}.txt (+ .BIN) and prints one row per scenario: RESULT old and new, the failing checks of the
new run, the battery cell-byte changes (old -> new) and the hands-off states.
"""
import re
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

OUT = Path(sys.argv[1])
JOBS = int(sys.argv[2]) if len(sys.argv) > 2 else 4
BIN = 'target/release/marv-run'
BASE = ['--card', 'marv-card/marv.toml', '--env', 'env/default.toml', '--seed', '1']
HO = ['--estimator', 'eskf3', '--pilot-speed', '3.0']
ALT = ['--estimator', 'eskf2', '--preroll', '2.0']
POS = ['--estimator', 'eskf3', '--preroll', '60']

SUITE = [
    ('hover', 'scenarios/hover.toml', []),
    ('steps', 'scenarios/steps.toml', []),
    ('stick-sign', 'scenarios/stick-sign.toml', []),
    ('rc-loss', 'scenarios/rc-loss.toml', []),
    ('alt-hold', 'scenarios/alt-hold.toml', ALT),
    ('takeoff-land', 'scenarios/takeoff-land.toml', []),
    ('pos-hold', 'scenarios/pos-hold.toml', POS),
    ('ho-n-a-h2-t1-g112', 'scenarios/handsoff-n/ho-n-a-h2-t1-g112.toml', HO),
    ('ho-n-a-h10-t1-g088', 'scenarios/handsoff-n/ho-n-a-h10-t1-g088.toml', HO),
    ('ho-n-a-h10-t3-g100', 'scenarios/handsoff-n/ho-n-a-h10-t3-g100.toml', HO),
    ('ho-n-a-h30-t2-g112', 'scenarios/handsoff-n/ho-n-a-h30-t2-g112.toml', HO),
    ('ho-n-b-h60-g088', 'scenarios/handsoff-n2/ho-n-b-h60-g088.toml', HO),
    ('ho-n-b-h60-g112', 'scenarios/handsoff-n2/ho-n-b-h60-g112.toml', HO),
    ('ho-n-p2-chop60-1s', 'scenarios/mission-p3/ho-n-p2-chop60-1s.toml', HO),
    ('ho-n-p2-chop60-4s', 'scenarios/mission-p3/ho-n-p2-chop60-4s.toml', HO),
    ('ms-p3-low', 'scenarios/mission-p3/ms-p3-low.toml', HO),
    ('ms-p3-low-crit', 'scenarios/mission-p3/ms-p3-low-crit.toml', HO),
    ('ms-p3-crit-auto', 'scenarios/mission-p3/ms-p3-crit-auto.toml', HO),
    ('ms-p3-crit-ret', 'scenarios/mission-p3/ms-p3-crit-ret.toml', HO),
    ('ms-p3-start-crit', 'scenarios/mission-p3/ms-p3-start-crit.toml', HO),
    ('ms-p3-start-off', 'scenarios/mission-p3/ms-p3-start-off.toml', HO),
    ('ms-p4-alt', 'scenarios/mission-p3/ms-p4-alt.toml', HO),
    ('ms-p4-pos', 'scenarios/mission-p3/ms-p4-pos.toml', HO),
    ('mr-r1-square', 'scenarios/mission-r/mr-r1-square.toml', HO),
    ('mr-r2-auto', 'scenarios/mission-r/mr-r2-auto.toml', HO),
    ('mr-r2-hold', 'scenarios/mission-r/mr-r2-hold.toml', HO),
    ('mr-r3-baro', 'scenarios/mission-r/mr-r3-baro.toml', HO),
    ('ms-m3-land', 'scenarios/mission/ms-m3-land.toml', HO),
    ('ms-m3-abort', 'scenarios/mission/ms-m3-abort.toml', HO),
    ('ms-m3-nohb', 'scenarios/mission/ms-m3-nohb.toml', HO),
    ('ms-m4-hbstop', 'scenarios/mission/ms-m4-hbstop.toml', HO),
    ('ms-smoke', 'scenarios/ms-smoke/ms-smoke.toml', HO),
    ('ms-smoke-a', 'scenarios/ms-smoke/ms-smoke-a.toml', HO),
    ('ms-smoke-c', 'scenarios/ms-smoke/ms-smoke-c.toml', HO),
    ('heavy-rig-992', 'scenarios/heavy-rig-992.toml', []),
    ('heavy-rig', 'scenarios/heavy-rig.toml', []),
    ('heavy-rig-com-offset', 'scenarios/negative/heavy-rig-com-offset.toml', []),
]


def run(job):
    name, scn, flags, tag = job
    extra = ['--linear-motor'] if tag == 'old' else []
    cmd = [BIN] + BASE + ['--scenario', scn, '--out', str(OUT / ('%s.%s.BIN' % (name, tag)))] + flags + extra
    p = subprocess.run(cmd, capture_output=True, text=True)
    (OUT / ('%s.%s.txt' % (name, tag))).write_text(p.stdout + p.stderr)


def read(name, tag):
    f = OUT / ('%s.%s.txt' % (name, tag))
    return f.read_text() if f.exists() else ''


def result(txt):
    m = re.search(r'^RESULT: (\S+)', txt, re.M)
    return m.group(1) if m else 'ERR'


def field(txt, key):
    m = re.search(key + r' (\S+)', txt)
    return m.group(1) if m else '-'


if __name__ == '__main__':
    OUT.mkdir(parents=True, exist_ok=True)
    if len(sys.argv) <= 3 or sys.argv[3] != 'report':  # `report` only re-reads the files of an earlier run
        jobs = [(n, s, f, t) for n, s, f in SUITE for t in ('old', 'new')]
        with ThreadPoolExecutor(JOBS) as ex:
            list(ex.map(run, jobs))
    print('RESULT is the scenario\'s own [verdict] (the mission and hands-off files carry the take-off/landing verdict, which they')
    print('fail by design, old and new alike); the hands-off state letters and times are the behaviour to compare.')
    print('%-22s %-5s %-5s %s' % ('scenario', 'old', 'new', 'batt_cells old -> new | states old | states new (S stop, P pos, H hold, A auto, R return, L land, B blind, T)'))
    for name, _, _ in SUITE:
        o, n = read(name, 'old'), read(name, 'new')
        so, sn = field(o, 'states'), field(n, 'states')
        print('%-22s %-5s %-5s %s -> %s | %s | %s' % (name, result(o), result(n), field(o, 'batt_cells'), field(n, 'batt_cells'),
                                                    so, 'same' if so == sn else sn))
    print()
    print('Failing checks (new), for the scenarios whose own verdict is meaningful:')
    for name in ('hover', 'steps', 'stick-sign', 'rc-loss', 'alt-hold', 'takeoff-land', 'pos-hold'):
        for tag in ('old', 'new'):
            t = read(name, tag)
            print('  %-14s %s %s %s' % (name, tag, result(t), ','.join(l.split()[1] for l in t.splitlines() if l.startswith('CHECK') and 'FAIL' in l)))
