#!/usr/bin/env python3
"""Hold error of a flight log: setpoint minus estimate in Position and Altitude hold (the rule of hold_compare.py, hold-compare-20261215).

  python3 -I tools/fit/hold_error.py <log.BIN> [<log.BIN> ...]          print the table
  python3 -I tools/fit/hold_error.py --old-table                        today's figures next to the old table (logs 261 and 254)
  from hold_error import hold_stats; rows = hold_stats(path)            one dict per (mode, rule)

The rule, as in the old study (all of it from the log, nothing from outside this repository):
  - error N, E = SPN - NKF1 (instance 0) position; height error, up positive = estimate D - setpoint D; resampled to 50 Hz;
  - airborne: armed, DMD Thr above 0.6 x its 90th percentile over the armed span, estimated height above the arming point over 1 m,
    1 s trimmed at both ends of every such stretch (a simulator log is an air start: the height condition is dropped);
  - hold: effective mode (MODE Eff) 3 = Position or 2 = Altitude, sticks (RCS) inside the firmware's dead zones
    (roll and pitch |x| <= 0.10, throttle 0.5 +- 0.10, yaw |x| <= 0.0375), the setpoint not jumping (> 0.02 m per 20 ms); every onset of
    a stick, mode change or setpoint jump drops the next 3 s; a stretch shorter than 5 s is not used;
  - rules: 'strict' all four sticks (Position), 'noyaw' roll, pitch and throttle (Position), 'thr' throttle only (Altitude: roll and
    pitch are flown by hand there);
  - spectra: Welch, Hann, 20 s segments, 50 % overlap, linear detrend, resolution 0.05 Hz, top peak at or above 0.05 Hz; none for a
    stretch shorter than 20 s.
A marv-run log has no NKF1 record: then the error is the TRUTH (TRU) position about where the vehicle was when the setpoint was set
(the old study's "truth" definition), `source` = 'truth', and it is not the estimate-based number of a real log.
"""
import argparse
import os
import sys

import numpy as np
from scipy import signal

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import dflog

FS = 50.0
DZ_XY, DZ_THR, DZ_YAW = 0.10, 0.10, 0.0375
DROP_S, TRIM_S, MINRUN_S = 3.0, 1.0, 5.0
NPERSEG = int(20 * FS)
RULES = [(3, 'strict'), (3, 'noyaw'), (2, 'thr')]
MODE_NAME = {3: 'Position', 2: 'Altitude'}
RECORDS = {'FMT', 'NKF1', 'SPN', 'DMD', 'MOT', 'RCS', 'MODE', 'TRU'}
OLD_TABLE = {  # hold-compare-report.txt: (log, mode, rule) -> (horizontal rms m, height rms m)
    ('261', 3, 'strict'): (0.296, 0.175), ('254', 3, 'noyaw'): (0.359, 0.131), ('261', 3, 'noyaw'): (0.374, 0.157),
    ('261', 2, 'thr'): (None, 0.204), ('254', 2, 'thr'): (None, 0.160)}
NOTES = '/home/luis/Documents/MARV-V2-firmware-notes/'
OLD_LOGS = {'261': NOTES + 'flight-20261211b/00000261.BIN', '254': NOTES + 'flight-20261211/00000254.BIN'}


def binmean(t, x, t0, n):
    k = np.floor((t - t0) * FS).astype(np.int64)
    ok = (k >= 0) & (k < n) & np.isfinite(x)
    s = np.bincount(k[ok], weights=x[ok], minlength=n)
    c = np.bincount(k[ok], minlength=n)
    with np.errstate(invalid='ignore', divide='ignore'):
        r = s / c
    r[c == 0] = np.nan
    idx = np.arange(n)
    g = np.isfinite(r)
    if g.sum() > 1:
        r = np.interp(idx, idx[g], r[g])
    return r


def runs_of(mask):
    m = np.r_[False, mask, False]
    d = np.diff(m.astype(np.int8))
    return list(zip(np.flatnonzero(d == 1), np.flatnonzero(d == -1)))


def trailing(viol, sec):
    w = int(sec * FS)
    c = np.cumsum(np.r_[0, viol.astype(np.int64)])
    n = len(viol)
    lo = np.maximum(np.arange(n) - w + 1, 0)
    return (c[np.arange(n) + 1] - c[lo]) > 0


def grid(path, air_start=None):
    """The log on a 50 Hz grid: estimate and setpoint, thrust demand, armed, sticks, effective mode."""
    d = dflog.arrays(str(path), only=RECORDS)
    for need in ('DMD', 'MOT', 'RCS', 'MODE', 'SPN'):
        if need not in d or len(d[need]) == 0:
            raise ValueError(f'no {need} record')
    t0 = d['DMD']['TimeUS'][0] / 1e6
    n = int((d['DMD']['TimeUS'][-1] / 1e6 - t0) * FS)
    if n < 100:
        raise ValueError('log too short')
    tg = t0 + (np.arange(n) + 0.5) / FS
    sp, ts = d['SPN'], d['SPN']['TimeUS'] / 1e6
    g = {'t': tg}
    if 'NKF1' in d and len(d['NKF1']):
        k = d['NKF1'][d['NKF1']['I'] == 0]
        tk = k['TimeUS'] / 1e6
        g['source'] = 'estimate'
        for nm in ('PN', 'PE', 'PD'):
            g['est_' + nm] = np.interp(tg, tk, k[nm])
            g['sp_' + nm] = np.interp(tg, ts, sp[nm], left=np.nan, right=np.nan)
    elif 'TRU' in d:
        tr = d['TRU']
        ttr = tr['TimeUS'] / 1e6
        g['source'] = 'truth'
        for nm in ('PN', 'PE', 'PD'):
            g['tru_' + nm] = np.interp(tg, ttr, tr[nm])
            g['sp_' + nm] = np.interp(tg, ts, sp[nm], left=np.nan, right=np.nan)
        g['est_PD'] = g['tru_PD']
    else:
        raise ValueError('no NKF1 and no TRU record: no estimate to compare the setpoint with')
    near = np.interp(tg, ts, np.r_[0, np.diff(ts)] < 0.05, left=0, right=0) > 0.5
    for nm in ('PN', 'PE', 'PD'):
        g['sp_' + nm][~near] = np.nan
    g['thr'] = binmean(d['DMD']['TimeUS'] / 1e6, d['DMD']['Thr'].astype(float), t0, n)
    mot = d['MOT']
    g['arm'] = np.interp(tg, mot['TimeUS'] / 1e6, mot['Arm'].astype(float)) > 0.5
    rc = d['RCS']
    trc = rc['TimeUS'] / 1e6
    ix = np.clip(np.searchsorted(trc, tg, side='right') - 1, 0, len(trc) - 1)
    for nm in 'RPTY':
        g['rc_' + nm] = rc[nm][ix].astype(float)
    mo = d['MODE']
    ix = np.searchsorted(mo['TimeUS'] / 1e6, tg, side='right') - 1
    g['mode'] = np.where(ix >= 0, mo['Eff'][np.clip(ix, 0, None)], 0).astype(int)
    g['air_start'] = ('TRU' in d and 'NKF1' not in d) if air_start is None else air_start
    return g


def airborne(g):
    thr, arm = g['thr'], g['arm']
    air = np.zeros(len(thr), bool)
    for a, b in runs_of(arm):
        if b - a < 2000:
            continue
        x = thr[a:b] > 0.6 * np.percentile(thr[a:b], 90)
        if not g['air_start']:
            x &= -(g['est_PD'][a:b] - g['est_PD'][a]) > 1.0
        for aa, bb in runs_of(x):
            aa += int(TRIM_S * FS)
            bb -= int(TRIM_S * FS)
            if bb > aa:
                air[a + aa:a + bb] = True
    return air


def kept(g, air, mode, rule):
    xy_v = (np.abs(g['rc_R']) > DZ_XY) | (np.abs(g['rc_P']) > DZ_XY)
    t_v = np.abs(g['rc_T'] - 0.5) > DZ_THR
    y_v = np.abs(g['rc_Y']) > DZ_YAW
    v = {'strict': xy_v | t_v | y_v, 'noyaw': xy_v | t_v, 'thr': t_v}[rule]
    sp = np.where(mode == 3, g['sp_PN'], g['sp_PD'])
    spd = np.abs(np.r_[0, np.diff(g['sp_PD'])]) > 0.02
    if mode == 3:
        spd |= np.abs(np.r_[0, np.diff(g['sp_PN'])]) > 0.02
        spd |= np.abs(np.r_[0, np.diff(g['sp_PE'])]) > 0.02
    spd |= ~np.isfinite(sp)
    ev = v | spd | np.r_[False, np.diff(g['mode']) != 0]
    return air & (g['mode'] == mode) & ~trailing(ev, DROP_S), spd


def segments(g, air, mode, rule):
    """Per kept stretch: error N, E (Position), height error (up positive) and thrust demand."""
    ok, spd = kept(g, air, mode, rule)
    out = []
    jumps = np.flatnonzero(spd)
    for a, b in runs_of(ok):
        if (b - a) / FS < MINRUN_S:
            continue
        s = slice(a, b)
        if g['source'] == 'estimate':
            r = dict(err_N=g['sp_PN'][s] - g['est_PN'][s], err_E=g['sp_PE'][s] - g['est_PE'][s], err_h=g['est_PD'][s] - g['sp_PD'][s])
        else:
            j = jumps[jumps < a]
            cap = int(j[-1]) if len(j) else a      # where the setpoint was last set: the vehicle's truth position then is the setpoint
            r = dict(err_N=g['tru_PN'][cap] - g['tru_PN'][s], err_E=g['tru_PE'][cap] - g['tru_PE'][s], err_h=g['tru_PD'][s] - g['tru_PD'][cap])
        r['thr'] = g['thr'][s]
        r['t0'], r['t1'] = float(g['t'][a]), float(g['t'][b - 1])
        out.append(r)
    return out


def peak_hz(arrs):
    """Top Welch peak (Hz) of the sum of the signals' spectra over the stretches of at least 20 s (weights: number of segments), or None."""
    psd, w = 0.0, 0.0
    f = None
    for runs_ in zip(*arrs):
        if len(runs_[0]) < NPERSEG:
            continue
        p = 0
        for r in runs_:
            f, q = signal.welch(r, fs=FS, window='hann', nperseg=NPERSEG, noverlap=NPERSEG // 2, detrend='linear', scaling='density')
            p = p + q
        nseg = 1 + (len(runs_[0]) - NPERSEG) // (NPERSEG // 2)
        psd = psd + p * nseg
        w += nseg
    if not w:
        return None
    psd = psd / w
    idx = np.flatnonzero(f >= 0.05)
    pk = [i for i in idx[1:-1] if psd[i] > psd[i - 1] and psd[i] >= psd[i + 1]]
    return float(f[max(pk, key=lambda i: psd[i])]) if pk else None


def summarise(segs, mode, rule, source):
    secs = sum(len(r['err_h']) for r in segs) / FS
    row = dict(mode=mode, mode_name=MODE_NAME[mode], rule=rule, source=source, seconds=secs, runs=len(segs),
               run_seconds=[round(len(r['err_h']) / FS, 1) for r in segs], horizontal_rms=None, horizontal_p95=None, height_rms=None,
               height_mean=None, horizontal_peak_hz=None, height_peak_hz=None, thrust_sd_n=None, thrust_mean_n=None,
               windows_s=[(round(r['t0'], 1), round(r['t1'], 1)) for r in segs])
    if not segs:
        return row
    cat = lambda k: np.concatenate([r[k] for r in segs])
    eh = cat('err_h')
    row['height_rms'], row['height_mean'] = float(np.sqrt(np.mean(eh ** 2))), float(eh.mean())
    row['height_peak_hz'] = peak_hz([[r['err_h'] for r in segs]])
    row['thrust_sd_n'], row['thrust_mean_n'] = float(cat('thr').std()), float(cat('thr').mean())
    if mode == 3:
        en, ee = cat('err_N'), cat('err_E')
        row['horizontal_rms'] = float(np.sqrt(np.mean(en ** 2 + ee ** 2)))
        row['horizontal_p95'] = float(np.percentile(np.hypot(en, ee), 95))
        row['horizontal_peak_hz'] = peak_hz([[r['err_N'] for r in segs], [r['err_E'] for r in segs]])
    return row


def hold_stats(path, air_start=None):
    """One dict per (mode, rule) of RULES: mode (3 Position, 2 Altitude), mode_name, rule, source ('estimate' or 'truth'), seconds kept, runs,
    horizontal_rms and height_rms (m), horizontal_peak_hz and height_peak_hz (top Welch peak, None when no stretch has 20 s),
    thrust_sd_n (N), and more (p95, means, the stretches' times). Raises ValueError when the log cannot give a hold error.
    air_start: None = a simulator log without NKF1 (marv-run without --log-nav); True for a marv-run --log-nav log (an air start whose
    error is setpoint minus the logged estimate); False = a real log."""
    g = grid(path, air_start)
    air = airborne(g)
    return [summarise(segments(g, air, mode, rule), mode, rule, g['source']) for mode, rule in RULES]


def fmt(x, nd=3, unit=''):
    return '-' if x is None else f'{x:.{nd}f}{unit}'


def table(rows):
    lines = [f'{"mode":9s} {"rule":7s} {"source":8s} {"s":>6s} {"runs":>4s} {"horiz rms m":>11s} {"height rms m":>12s} {"peak Hz h|z":>12s} {"thr sd N":>9s}']
    for r in rows:
        lines.append(f'{r["mode_name"]:9s} {r["rule"]:7s} {r["source"]:8s} {r["seconds"]:6.0f} {r["runs"]:4d} {fmt(r["horizontal_rms"]):>11s} '
                     f'{fmt(r["height_rms"]):>12s} {fmt(r["horizontal_peak_hz"], 2) + "|" + fmt(r["height_peak_hz"], 2):>12s} {fmt(r["thrust_sd_n"], 2):>9s}')
    return '\n'.join(lines)


def old_table():
    print('log  rule        old horiz/height (m)   now horiz/height (m)   match')
    ok = True
    for (name, mode, rule), (oh, oz) in OLD_TABLE.items():
        row = [r for r in hold_stats(OLD_LOGS[name]) if r['mode'] == mode and r['rule'] == rule][0]
        mh = oh is None or abs(round(row['horizontal_rms'], 3) - oh) <= 0.0011
        mz = abs(round(row['height_rms'], 3) - oz) <= 0.0011
        ok &= mh and mz
        print(f'{name:4s} {MODE_NAME[mode][:3]} {rule:7s} {fmt(oh):>8s} / {oz:.3f}          {fmt(row["horizontal_rms"]):>8s} / {row["height_rms"]:.3f}'
              f'       {"yes" if mh and mz else "NO"}')
    return 0 if ok else 1


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('logs', nargs='*')
    ap.add_argument('--old-table', action='store_true')
    a = ap.parse_args()
    if a.old_table:
        return old_table()
    if not a.logs:
        ap.error('give a log or --old-table')
    for p in a.logs:
        print(p)
        print(table(hold_stats(p)))
    return 0


if __name__ == '__main__':
    sys.exit(main())
