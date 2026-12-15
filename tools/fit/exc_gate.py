"""Phase 1 gate: does a flight log (.BIN) hold, during every excitation run, each field identification needs?

  python3 -I tools/fit/exc_gate.py <log.BIN> [--allow-missing NAME[,NAME...]]

Reads only the written file (tools/fit/dflog.py). A run is the EXC rows with St 1 up to its end row (St 2..19). For each run it
checks, per flight step of the run (the EXC row times), that IMU (instance 0), NAV, NTCH, PIDT, DMD and MOT each have a row at
exactly that time and ESC has one within 2 ms before it, that BAT rows (10 Hz) cover the run, and that PARM rows exist from
before the run. Exit 0 when every run passes, 1 when a record is missing or short, 2 when the file has no run.
"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import dflog

PER_STEP = {
    'IMU': ('GyrX', 'GyrY', 'GyrZ', 'AccX', 'AccY', 'AccZ'),
    'NAV': ('Q1', 'Q2', 'Q3', 'Q4', 'GX', 'GY', 'GZ'),
    'NTCH': ('GX', 'GY', 'GZ', 'F0', 'On'),
    'PIDT': ('TarX', 'PX', 'IX', 'DX', 'TarY', 'PY', 'IY', 'DY', 'TarZ', 'PZ', 'IZ', 'DZ'),
    'DMD': ('Ok', 'Thr', 'TX', 'TY', 'TZ', 'Sat'),
    'MOT': ('Arm', 'Mode', 'A0', 'A1', 'A2', 'A3', 'C0', 'C1', 'C2', 'C3'),
}
ESC_FIELDS = ('E0', 'E1', 'E2', 'E3', 'Fl', 'XDly')
BAT_FIELDS = ('Volt',)
PARM_NAMES = ('ATC_RAT_RLL_P', 'ATC_ANG_RP_P', 'EXC_AXIS', 'EXC_WAVE', 'EXC_SCALE')
ESC_BEFORE_US = 2000
BAT_PERIOD_US = 100_000


def runs_of(exc):
    out, open_ = [], None
    for t, ax, st in zip(exc['TimeUS'], exc['Ax'], exc['St']):
        if st == 1:
            if open_ is None:
                open_ = {'ax': int(ax), 'times': []}
            open_['times'].append(int(t))
        elif st < 20:
            r = open_ or {'ax': int(ax), 'times': []}
            r['end'], r['t_end'] = int(st), int(t)
            out.append(r)
            open_ = None
    if open_ is not None:
        open_['end'], open_['t_end'] = None, open_['times'][-1]
        out.append(open_)
    return out


def main(argv):
    args = [a for a in argv[1:] if not a.startswith('--')]
    allow = set()
    if '--allow-missing' in argv:
        allow = set(argv[argv.index('--allow-missing') + 1].split(','))
        args = [a for a in args if a != argv[argv.index('--allow-missing') + 1]]
    log = dflog.arrays(args[0])
    if 'EXC' not in log:
        print('no EXC record in the file')
        return 2
    runs = runs_of(log['EXC'])
    if not runs:
        print('EXC rows exist but no run')
        return 2
    bad = 0
    names = {1: 'roll', 2: 'pitch', 3: 'yaw', 4: 'thrust'}
    for i, r in enumerate(runs):
        times = np.array(r['times'], dtype=np.int64)
        print('run %d axis %s end %s steps %d from %.3f s to %.3f s' % (i + 1, names.get(r['ax'], '?'), r['end'], len(times),
                                                                    times[0] * 1e-6 if len(times) else float('nan'), r['t_end'] * 1e-6))
        for name, fields in PER_STEP.items():
            rec = log.get(name)
            if rec is None:
                miss = name in allow
                print('  %-5s MISSING record%s' % (name, ' (allowed)' if miss else ''))
                bad += not miss
                continue
            if name == 'IMU':
                rec = rec[rec['I'] == 0]
            absent = [f for f in fields if f not in rec.dtype.names]
            have = np.isin(times, rec['TimeUS'])
            finite = all(np.isfinite(rec[f].astype(float)).all() for f in fields if f in rec.dtype.names)
            ok = not absent and have.all()
            print('  %-5s rows at %d of %d steps, fields %s%s%s' % (name, have.sum(), len(times), 'all present' if not absent else 'ABSENT ' + ','.join(absent),
                                                                '' if finite else ', NON-FINITE VALUES', '' if ok else '  FAIL'))
            bad += not ok
        esc = log.get('ESC')
        if esc is None:
            miss = 'ESC' in allow
            print('  ESC   MISSING record%s' % (' (allowed)' if miss else ''))
            bad += not miss
        else:
            e = np.sort(esc['TimeUS'].astype(np.int64))
            i0 = np.searchsorted(e, times, side='right') - 1
            near = (i0 >= 0) & (times - e[np.clip(i0, 0, None)] <= ESC_BEFORE_US)
            absent = [f for f in ESC_FIELDS if f not in esc.dtype.names]
            ok = near.all() and not absent
            print('  ESC   a row within %d us before %d of %d steps, fields %s%s' % (ESC_BEFORE_US, near.sum(), len(times),
                                                                                  'all present' if not absent else 'ABSENT ' + ','.join(absent), '' if ok else '  FAIL'))
            bad += not ok
        bat = log.get('BAT')
        if bat is None:
            miss = 'BAT' in allow
            print('  BAT   MISSING record%s' % (' (allowed)' if miss else ''))
            bad += not miss
        else:
            t0, t1 = times[0], r['t_end']
            n = int(((bat['TimeUS'] >= t0) & (bat['TimeUS'] <= t1)).sum())
            need = max(1, int((t1 - t0) // BAT_PERIOD_US) - 1)
            absent = [f for f in BAT_FIELDS if f not in bat.dtype.names]
            ok = n >= need and not absent
            print('  BAT   %d rows in the run, %d needed at 10 Hz%s' % (n, need, '' if ok else '  FAIL'))
            bad += not ok
        parm = log.get('PARM')
        if parm is None:
            miss = 'PARM' in allow
            print('  PARM  MISSING record%s' % (' (allowed)' if miss else ''))
            bad += not miss
        else:
            seen = {n.decode() if isinstance(n, bytes) else str(n) for n in parm['Name'][parm['TimeUS'] <= times[0]]}
            lack = [n for n in PARM_NAMES if n not in seen]
            print('  PARM  %d names before the run, missing %s%s' % (len(seen), lack or 'none', '' if not lack else '  FAIL'))
            bad += bool(lack)
    print('GATE %s' % ('PASS' if not bad else 'FAIL (%d)' % bad))
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
