#!/usr/bin/env python3
"""Figures from one scripted HIL flight's board log (tools/hil_flight.sh output, hil/flight.txt): attitude and rate tracking
during the stick steps, position and height hold, and the step timing of the board's defmt log when given.

  python3 -I tools/flight_log.py <log.BIN> [--defmt <defmt.txt>] [--out <flight.json>]

Prints one JSON line. Needs numpy.
"""
import argparse
import json
import re
import sys
from pathlib import Path

import numpy as np

sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parent / 'fit'))
import dflog


def rot_z(q):
    w, x, y, z = q.T
    return np.c_[2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)]


def analyse(log, defmt):
    d = dflog.arrays(log)
    msg = [(r['TimeUS'] / 1e6, r['Message'].decode(errors='replace').rstrip('\0')) for r in d['MSG']]
    rc = d['RCS']
    tr = rc['TimeUS'] / 1e6
    armed = [t for t, s in msg if 'PILOT armed' in s]
    out = dict(name=Path(log).stem, armed=bool(armed),
               texts=[s for t, s in msg if 'refused' in s or 'fallback' in s.lower() or 'FALL' in s or 'estimator' in s][-6:])
    if not armed:
        return out
    stick = np.flatnonzero((np.abs(rc['R']) > 0.05) | (np.abs(rc['P']) > 0.05) | (np.abs(rc['Y']) > 0.05))
    stick = stick[tr[stick] > armed[0]]
    s0 = tr[stick[0]]
    gaps = np.flatnonzero(np.diff(tr[stick]) > 8.0)
    s1 = tr[stick[gaps[0]]] + 3.0 if len(gaps) else tr[stick[-1]] + 3.0
    nav = d['NAV']
    tn = nav['TimeUS'] / 1e6
    sp = d['SETP']
    ts = sp['TimeUS'] / 1e6
    pt = d['PIDT']
    tp = pt['TimeUS'] / 1e6
    sel = (tn >= s0) & (tn <= s1)
    t = tn[sel]
    g = np.c_[nav['GX'], nav['GY'], nav['GZ']][sel]
    i = np.clip(np.searchsorted(tp, t), 0, len(tp) - 1)
    tar = np.c_[pt['TarX'], pt['TarY'], pt['TarZ']][i]
    q = np.c_[nav['Q1'], nav['Q2'], nav['Q3'], nav['Q4']]
    roll = np.degrees(np.arctan2(2 * (q[:, 0] * q[:, 1] + q[:, 2] * q[:, 3]), 1 - 2 * (q[:, 1] ** 2 + q[:, 2] ** 2)))
    m = (tn >= s0) & (tn <= s0 + 1.45)
    tt = tn[m] - s0
    r = roll[m] - roll[np.searchsorted(tn, s0) - 1]
    final = float(r[tt >= 1.05].mean())
    r = r * (1.0 if final >= 0 else -1.0)
    final = abs(final)
    t10 = float(tt[np.argmax(r >= 0.1 * final)])
    t90 = float(tt[np.argmax(r >= 0.9 * final)])
    out.update(step_window_s=[round(float(s0), 2), round(float(s1), 2)],
               rate_err_rms_dps=round(float(np.degrees(np.sqrt(((g - tar) ** 2).sum(axis=1).mean()))), 2),
               rate_cmd_max_dps=round(float(np.degrees(np.abs(tar).max())), 1),
               roll_step_deg=round(final, 2), roll_rise_ms=round((t90 - t10) * 1000, 1), roll_t90_ms=round(t90 * 1000, 1),
               roll_overshoot_pct=round(100 * (float(r.max()) - final) / final, 1))
    k3 = (sp['K'] == 3) & (ts >= armed[0])
    if k3.any():
        tk3 = ts[k3]
        qs = np.c_[sp['Q1'], sp['Q2'], sp['Q3'], sp['Q4']][k3]
        j = np.clip(np.searchsorted(tn, tk3), 0, len(tn) - 1)
        zn, zs = rot_z(q[j]), rot_z(qs)
        tilt = np.degrees(np.arccos(np.clip((zn * zs).sum(axis=1), -1, 1)))
        out.update(pos_tilt_err_rms_deg=round(float(np.sqrt((tilt ** 2).mean())), 3), pos_tilt_err_max_deg=round(float(tilt.max()), 2),
                   pos_tilt_cmd_max_deg=round(float(np.degrees(np.arccos(np.clip(zs[:, 2], -1, 1))).max()), 1))
    pos = [r['TimeUS'] / 1e6 for r in d['MODE'] if r['Sel'] == 3 and r['Eff'] == 3]
    if pos:
        p0, p1 = pos[0] + 5.0, pos[0] + 14.5
        k = d['NKF1']
        k = k[k['I'] == 0]
        tk = k['TimeUS'] / 1e6
        s = d['SPN']
        tsp = s['TimeUS'] / 1e6
        m = (tk >= p0) & (tk <= p1)
        tt = tk[m]
        e = np.hypot(k['PN'][m] - np.interp(tt, tsp, s['PN']), k['PE'][m] - np.interp(tt, tsp, s['PE']))
        hh = (-k['PD'][m]) - (-np.interp(tt, tsp, s['PD']))
        out.update(pos_hold_rms_m=round(float(np.sqrt((e ** 2).mean())), 3), pos_hold_max_m=round(float(e.max()), 3),
                   height_hold_rms_m=round(float(np.sqrt((hh ** 2).mean())), 3))
    dm = d['DMD']
    td = dm['TimeUS'] / 1e6
    fl = (td >= s0) & (td <= (pos[0] + 24.0 if pos else s1))
    out['saturated_steps'] = int((dm['Sat'][fl] != 0).sum())
    out['demand_not_ok_steps'] = int((dm['Ok'][fl] == 0).sum())
    if defmt:
        text = Path(defmt).read_text(errors='replace')
        rows = [tuple(map(int, m)) for m in re.findall(
            r'STAT\] STEP: .*?flight step (\d+) us \(estimator (\d+) us, controller (\d+) us, allocator (\d+) us', text)]
        ctl = re.findall(r'STAT\] CTL[^\n]*', text)
        if rows:
            a = np.array(rows)
            out.update(step_windows=len(rows), flight_step_us_median=int(np.median(a[:, 0])), flight_step_us_max=int(a[:, 0].max()),
                       estimator_us_median=int(np.median(a[:, 1])), estimator_us_max=int(a[:, 1].max()),
                       controller_us_median=int(np.median(a[:, 2])), controller_us_max=int(a[:, 2].max()))
        if ctl:
            out['ctl_stat'] = ctl[-1][:220]
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('log', type=Path)
    ap.add_argument('--defmt', type=Path)
    ap.add_argument('--out', type=Path)
    a = ap.parse_args()
    line = json.dumps(analyse(a.log, a.defmt))
    if a.out:
        a.out.write_text(line)
    print(line)


main()
