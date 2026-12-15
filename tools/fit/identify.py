"""Phase 2 identifier: the vehicle model from a flight log with excitation runs (PN-1, PN-1b).

  python3 -I tools/fit/identify.py <log.BIN> [--card marv-card/marv.toml] --json <out.json>
  python3 -I tools/fit/identify.py --self-test

Model per torque axis: angular acceleration = b * e^(-s Td) / (tau s + 1) * (DMD torque + EXC value), the demand held for one
step and the gyro differenced over one step. Thrust: specific force z = -g * e^(-s Td) / (tau s + 1) * (DMD Thr + EXC value).
The loop is closed during a run, so the demand is correlated with the noise and a plain regression of acceleration on demand
is biased. The excitation d is the instrument: it is set by the generator, not by the loop, so it is uncorrelated with the
gyro noise and the disturbances. For each run the tool forms the cross-correlations R_dy(l) = sum d(k) y(k + l) and
R_du(l) = sum d(k) u(k + l) over lags -0.3..0.5 s; since y = G u + v, R_dy = G * R_du + R_dv with R_dv zero in expectation,
and (b, tau, Td) are fitted to that relation by least squares (an instrumental-variable output-error fit, the time-domain
form of S_dy / S_du). Runs of one axis are pooled into one fit; the per-run fits are reported too. Standard errors are
the sandwich estimate with the residual autocovariance (Bartlett, 0.3 s). Thrust takes tau and Td from the roll and pitch
fits when the log has them (the same motors), otherwise fits all three.

Reads only EXC, DMD and IMU (instance 0, raw gyro and accel): never ROT, TRU or any simulator record.
A run is EXC St 1 rows ended by an St 2 row; any other end is skipped with a message. Exit 0 when every axis that has a
completed run gives finite estimates off their bounds, 1 when one cannot be estimated, 2 when the log has no usable run.
"""
import argparse
import json
import os
import sys
import tomllib

import numpy as np
from scipy.linalg import toeplitz
from scipy.optimize import least_squares
from scipy.signal import butter, sosfiltfilt

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import dflog

RECORDS = {'EXC', 'DMD', 'IMU'}
AXES = {1: 'roll', 2: 'pitch', 3: 'yaw', 4: 'thrust'}
PRE_S, POST_S, WARM_S, HAC_S = 0.3, 0.5, 0.2, 0.3
TAU_LIM, TD_LIM = (0.005, 0.3), (-0.005, 0.03)  # Td may go below 0: a bound at the physical limit would bias a small delay
HIGH_PASS_HZ = {1: 2.0, 2: 2.0, 3: 2.0, 4: 0.3}
GRID_TAU, GRID_TD = np.linspace(0.01, 0.2, 39), np.linspace(-0.0025, 0.025, 56)


def model(theta, ru, dt, order, fixed=None):
    """The model's response to the sequence ru (gain, then tau and Td, or tau and Td from `fixed`). `order` is the number of
    one-step averaging factors: 2 for the gyro difference (input hold and difference), 1 for the accelerometer (hold)."""
    gain, tau, td = (theta[0], *fixed) if fixed else theta
    n = 1 << int(np.ceil(np.log2(len(ru) + 512)))
    w = 2 * np.pi * np.fft.rfftfreq(n, dt)
    z = np.ones_like(w, dtype=complex)
    z[1:] = (1 - np.exp(-1j * w[1:] * dt)) / (1j * w[1:] * dt)
    h = gain * np.exp(-1j * w * td) / (1 + 1j * w * tau) * z ** order
    return np.fft.irfft(np.fft.rfft(ru, n) * h, n)[:len(ru)]


def correlations(d, u, y, k0, k1, pre, post):
    """R_du and R_dy over lags -pre..post for the run occupying steps k0..k1 (inclusive), scaled by 1/sqrt(sum d^2), plus
    the run's d and the u and y it saw (for the covariance)."""
    dr = d[k0:k1 + 1]
    seg = slice(k0 - pre, k1 + post + 1)
    us, ys = u[seg] - u[seg].mean(), y[seg] - y[seg].mean()
    s = np.sqrt(np.sum(dr ** 2))
    return np.correlate(us, dr, 'valid') / s, np.correlate(ys, dr, 'valid') / s, dr / s, us, ys


def fit(blocks, dt, order, sign, fixed=None):
    """Fits (gain, tau, Td), or the gain alone with `fixed` = (tau, Td), to the blocks from `correlations`. Returns the
    estimate, its covariance and the residual rms. The covariance is the sandwich with the exact covariance of the noise
    term R_dv: (R_dd conv R_vv) / sum d^2, with R_vv from the residual v = y - G u over the run (Bartlett, 0.3 s)."""
    warm = int(round(WARM_S / dt))

    def res(theta):
        return np.concatenate([(sign * model(theta, ru, dt, order, fixed) - ry)[warm:] for ru, ry, *_ in blocks])

    if fixed:
        x = np.concatenate([(sign * model([1.0], ru, dt, order, fixed))[warm:] for ru, *_ in blocks])
        y = np.concatenate([ry[warm:] for _, ry, *_ in blocks])
        theta = np.array([x @ y / (x @ x)])
        jac = x[:, None]
    else:
        best = None
        for tau in GRID_TAU:
            for td in GRID_TD:
                x = np.concatenate([(sign * model([1.0, tau, td], ru, dt, order))[warm:] for ru, *_ in blocks])
                y = np.concatenate([ry[warm:] for _, ry, *_ in blocks])
                g = x @ y / (x @ x)
                sse = np.sum((g * x - y) ** 2)
                if best is None or sse < best[0]:
                    best = (sse, [g, tau, td])
        lo, hi = [-np.inf, TAU_LIM[0], TD_LIM[0]], [np.inf, TAU_LIM[1], TD_LIM[1]]
        r = least_squares(res, best[1], bounds=(lo, hi), x_scale=[abs(best[1][0]), 0.01, 0.001], diff_step=1e-4)
        theta, jac = r.x, r.jac
    e = res(theta)
    lag = int(round(HAC_S / dt))
    meat, at = np.zeros((len(theta), len(theta))), 0
    for ru, _, dr, us, ys in blocks:
        n = len(ru) - warm
        v = (sign * model(theta, us, dt, order, fixed) - ys)[warm:]
        rvv = np.array([v[:len(v) - m] @ v[m:] / len(v) for m in range(lag + 1)]) * (1 - np.arange(lag + 1) / (lag + 1))
        c = np.convolve(np.correlate(dr, dr, 'full'), np.r_[rvv[:0:-1], rvv])
        mid = len(c) // 2
        col = np.zeros(n)
        col[:min(n, mid + 1)] = c[mid:mid + n]
        jb = jac[at:at + n]
        meat += jb.T @ toeplitz(col) @ jb
        at += n
    bread = np.linalg.inv(jac.T @ jac)
    return theta, bread @ meat @ bread, float(np.sqrt(np.mean(e ** 2)))


def runs_of(exc):
    """Completed and aborted runs from the EXC rows: St 1 rows, then the end row."""
    out, rows = [], []
    for i, st in enumerate(exc['St']):
        if st == 1:
            rows.append(i)
        elif st < 20 and rows:
            out.append({'axis': int(exc['Ax'][rows[0]]), 'rows': rows, 'end': int(st)})
            rows = []
    if rows:
        out.append({'axis': int(exc['Ax'][rows[0]]), 'rows': rows, 'end': None})
    return out


def signals(log):
    """Per-step arrays on the DMD stamps: time, gyro difference and specific force z (y), and the DMD torque and thrust (u)."""
    dmd, imu = log['DMD'], log['IMU'][log['IMU']['I'] == 0]
    t = dmd['TimeUS'].astype(np.int64)
    k = np.searchsorted(imu['TimeUS'], t)
    if np.any(k >= len(imu)) or np.any(imu['TimeUS'][np.minimum(k, len(imu) - 1)] != t):
        raise SystemExit('IMU instance 0 has no row at some DMD stamp')
    gyr = np.stack([imu['GyrX'], imu['GyrY'], imu['GyrZ']], 1).astype(float)
    tim = imu['TimeUS'].astype(float) * 1e-6
    kp = np.maximum(k - 1, 0)
    alpha = np.where((k > 0)[:, None], (gyr[k] - gyr[kp]) / np.maximum(tim[k] - tim[kp], 1e-6)[:, None], 0.0)
    base = np.stack([dmd['TX'], dmd['TY'], dmd['TZ'], dmd['Thr']], 1).astype(float)
    return {'t': t, 'y': np.c_[alpha, imu['AccZ'][k].astype(float)], 'u': base}


def windows(t, runs, exc_val, dt):
    """For each completed run: its step range on the timeline, or the reason it cannot be used."""
    pre, post = int(round(PRE_S / dt)), int(round(POST_S / dt))
    for r in runs:
        k = np.searchsorted(t, exc_val['TimeUS'][r['rows']])
        r.update(k0=int(k[0]), k1=int(k[-1]), t0=float(exc_val['TimeUS'][r['rows'][0]]) * 1e-6, pre=pre, post=post)
        vals = np.asarray(exc_val['Val'][r['rows']], float)
        r['wave'] = 'doublet' if np.count_nonzero(np.diff(np.sign(vals[vals != 0])) != 0) <= 3 else 'chirp'
        if r['end'] != 2:
            r['skip'] = 'aborted (end St %s)' % r['end']
        elif np.any(k >= len(t)) or np.any(t[np.minimum(k, len(t) - 1)] != exc_val['TimeUS'][r['rows']]):
            r['skip'] = 'EXC rows without a DMD row'
        elif k[0] - pre < 1 or k[-1] + post >= len(t):
            r['skip'] = 'too close to the log start or end'
        elif np.max(np.diff(t[k[0] - pre:k[-1] + post + 1])) > 1.5 * dt * 1e6:
            r['skip'] = 'a step is missing in the window'


def axis_blocks(sig, runs, d, dt):
    """The run's correlations after the same zero-phase high-pass filter on u and y: a linear filter commutes with the
    plant, so y = G u still holds, and it removes the slow disturbance (wind, trim drift) that would otherwise dominate
    the noise in the correlations."""
    blocks = []
    for r in runs:
        a = r['axis'] - 1
        sos = butter(2, HIGH_PASS_HZ[r['axis']], 'highpass', fs=1 / dt, output='sos')
        u, y = sosfiltfilt(sos, sig['u'][:, a] + d), sosfiltfilt(sos, sig['y'][:, a])
        blocks.append(correlations(d, u, y, r['k0'], r['k1'], r['pre'], r['post']))
    return blocks


def summary(theta, cov, names):
    se = np.sqrt(np.maximum(np.diag(cov), 0))
    out = {n: {'value': float(v), 'se': float(s)} for n, v, s in zip(names, theta, se)}
    if 'tau' in names:
        var = cov[1, 1] + cov[2, 2] + 2 * cov[1, 2]
        out['tau_td'] = {'value': float(theta[1] + theta[2]), 'se': float(np.sqrt(max(var, 0)))}
    return out


def identify(sig, runs, d_of, dt):
    """Per axis: the pooled fit and the per-run fits. d_of(run) gives the run's excitation on the timeline."""
    result, failed = {}, []
    tau_td = []
    for ax in (1, 2, 3, 4):
        use = [r for r in runs if r['axis'] == ax and 'skip' not in r]
        name = AXES[ax]
        if not use:
            result[name] = {'runs': 0}
            continue
        blocks = [axis_blocks(sig, [r], d_of(r), dt)[0] for r in use]
        torque = ax < 4
        order, sign = (2, 1.0) if torque else (1, -1.0)
        fixed = None
        if not torque and tau_td:
            fixed = tuple(np.mean([v for v in tau_td], 0))
        names = ['b', 'tau', 'Td'] if torque else (['g'] if fixed else ['g', 'tau', 'Td'])
        try:
            theta, cov, rms = fit(blocks, dt, order, sign, fixed)
            per = [dict(summary(*fit([b], dt, order, sign, fixed)[:2], names), wave=r['wave'], t0=r.get('t0')) for b, r in zip(blocks, use)]
        except (np.linalg.LinAlgError, ValueError) as e:
            result[name] = {'runs': len(use), 'error': str(e)}
            failed.append(name)
            continue
        out = summary(theta, cov, names)
        out.update(runs=len(use), waves=[r['wave'] for r in use], residual_rms=rms, per_run=per)
        if fixed:
            out['tau_td_from'] = {'tau': fixed[0], 'Td': fixed[1], 'axes': 'roll and pitch'}
        bad = [n for n in names if not np.isfinite(out[n]['se']) or out[n]['se'] == 0]
        if len(theta) == 3:
            bad += [n for n, v, (lo, hi) in (('tau', theta[1], TAU_LIM), ('Td', theta[2], TD_LIM)) if v <= lo + 1e-6 or v >= hi - 1e-6]
        if bad:
            out['cannot_estimate'] = bad
            failed.append(name)
        if ax in (1, 2) and not bad:
            tau_td.append(theta[1:])
        result[name] = out
    return result, failed


def card_values(path):
    c = tomllib.load(open(path, 'rb'))
    j = np.diag(np.array(c['mass']['inertia']['v']))
    return {'roll': 1 / j[0], 'pitch': 1 / j[1], 'yaw': 1 / j[2], 'thrust': 1 / c['mass']['mass']['v']}


def run_log(path, card, out):
    log = dflog.arrays(path, only=RECORDS)
    if 'EXC' not in log or 'DMD' not in log or 'IMU' not in log:
        print('the log has no EXC, DMD or IMU record')
        return 2
    sig = signals(log)
    dt = float(np.median(np.diff(sig['t']))) * 1e-6
    exc = log['EXC']
    runs = runs_of(exc)
    windows(sig['t'], runs, exc, dt)
    for r in runs:
        if 'skip' in r:
            print('skip: %s run at %.2f s: %s' % (AXES.get(r['axis'], r['axis']), r['t0'], r['skip']))

    def d_of(r):
        d = np.zeros(len(sig['t']))
        d[r['k0']:r['k1'] + 1] = exc['Val'][r['rows']]
        return d

    if not any('skip' not in r for r in runs):
        print('no completed excitation run in the log')
        return 2
    result, failed = identify(sig, runs, d_of, dt)
    ref = card_values(card) if card else {}
    for name, v in result.items():
        q = 'b' if name != 'thrust' else 'g'
        if q in v and name in ref:
            v['card_' + q] = ref[name]
            v['ratio_to_card'] = v[q]['value'] / ref[name]
    doc = {'log': os.path.abspath(path), 'step_s': dt, 'card': card,
           'runs': [{k: r.get(k) for k in ('axis', 'wave', 't0', 'end', 'skip')} for r in runs], 'axes': result}
    json.dump(doc, open(out, 'w'), indent=1)
    for name, v in result.items():
        if not v.get('runs'):
            print('%-6s no run' % name)
            continue
        q = 'b' if name != 'thrust' else 'g'
        line = '%-6s runs %d  %s %.4g +- %.2g' % (name, v['runs'], q, v[q]['value'], v[q]['se']) if q in v else name + ' ' + v.get('error', '')
        if 'tau_td' in v:
            line += '  tau %.4f  Td %.4f  tau+Td %.4f +- %.4f s' % (v['tau']['value'], v['Td']['value'], v['tau_td']['value'], v['tau_td']['se'])
        print(line + ('  CANNOT ESTIMATE ' + ','.join(v['cannot_estimate']) if 'cannot_estimate' in v else ''))
    return 1 if failed else 0


def synthetic(dist_nm, gyro_sd, seed, b0=194.0, tau0=0.0525, td0=0.004375):
    """One torque axis in closed loop at 800 Hz (P angle, PI rate on the noisy gyro), plant at 125 us sub-steps with a held
    and delayed demand, first-order lag, a constant and a coloured (0.3 s) disturbance torque; a chirp run (3 s, 2 to
    30 Hz, 0.19 N m) and a doublet run (2 x 50 ms, 0.16 N m)."""
    rng = np.random.default_rng(seed)
    sub, dt = 10, 0.00125
    h = dt / sub
    n = int(14.0 / dt)
    d = np.zeros(n)
    k_c, nc = int(3.0 / dt), int(3.0 / dt)
    tc = np.arange(nc) * dt
    d[k_c:k_c + nc] = 0.19 * np.sin(2 * np.pi * 2.0 * 3.0 / np.log(15.0) * (15.0 ** (tc / 3.0) - 1)) * np.clip(np.minimum(tc, 3.0 - tc) / 0.25, 0, 1)
    k_d = int(9.0 / dt)
    d[k_d:k_d + 40], d[k_d + 40:k_d + 80] = 0.16, -0.16
    runs = [{'axis': 1, 'k0': k_c, 'k1': k_c + nc - 1}, {'axis': 1, 'k0': k_d, 'k1': k_d + int(1.2 / dt) - 1}]
    for r in runs:
        r.update(pre=int(PRE_S / dt), post=int(POST_S / dt), wave='')
    phi = om = x = integ = w = 0.0
    queue = [0.0] * int(round(td0 / h))
    gyro, base = np.zeros(n), np.zeros(n)
    for k in range(n):
        gyro[k] = om + rng.normal(0, gyro_sd)
        rate_err = 4.5 * (0 - phi) - gyro[k]
        integ += 0.2 * rate_err * dt
        base[k] = 0.166 * rate_err + integ
        for _ in range(sub):
            queue.append(base[k] + d[k])
            x += (queue.pop(0) - x) * (1 - np.exp(-h / tau0))
            w += -w * h / 0.3 + dist_nm * np.sqrt(2 * h / 0.3) * rng.normal()
            om += b0 * (x + w + 0.09) * h
            phi += om * h
    sig = {'t': (np.arange(n) * dt * 1e6).astype(np.int64), 'u': np.c_[base, base, base, base], 'y': np.zeros((n, 4))}
    sig['y'][1:, 0] = np.diff(gyro) / dt
    d_of = lambda r: np.where((np.arange(n) >= r['k0']) & (np.arange(n) <= r['k1']), d, 0.0)
    return sig, runs, d_of, dt, (b0, tau0, td0)


def self_test():
    """Noise-free closed loop: the fit must be exact (0.5 %, 0.2 ms). Noisy closed loop (gyro noise, 0.02 N m coloured
    disturbance), seeds 0..7: the fit's mean error must be within 3 standard errors of the mean of zero; a plain regression of
    acceleration on the lagged demand (true tau and Td given) must be biased beyond that, and a fit with the delay assumed
    0 must show a tau error at least 3 times the fit's. Exit 0 on pass."""
    sig, runs, d_of, dt, (b0, tau0, td0) = synthetic(0.0, 0.0, 0)
    v = identify(sig, runs, d_of, dt)[0]['roll']
    e_b, e_s = v['b']['value'] / b0 - 1, v['tau_td']['value'] - (tau0 + td0)
    print('noise-free: b %.2f (true %.2f, error %+.2f %%), tau+Td error %+.3f ms' % (v['b']['value'], b0, 100 * e_b, 1e3 * e_s))
    ok = abs(e_b) < 0.005 and abs(e_s) < 0.0002
    rows = []
    for seed in range(8):
        sig, runs, d_of, dt, _ = synthetic(0.02, 1.4e-3, seed)
        res, failed = identify(sig, runs, d_of, dt)
        v = res['roll']
        warm = int(round(WARM_S / dt))
        blocks = [axis_blocks(sig, [r], d_of(r), dt)[0] for r in runs]
        wrong = least_squares(lambda p: np.concatenate([(model([p[0], p[1], 0.0], ru, dt, 2) - ry)[warm:] for ru, ry, *_ in blocks]),
                              [b0, 0.05], bounds=([0, TAU_LIM[0]], [np.inf, TAU_LIM[1]])).x
        sel = np.zeros(len(sig['t']), bool)
        for r in runs:
            sel[r['k0']:r['k1'] + r['post']] = True
        lagged = model([1.0, tau0, td0], sig['u'][:, 0] + sum(d_of(r) for r in runs), dt, 2)
        xs, ys = lagged[sel] - lagged[sel].mean(), sig['y'][sel, 0] - sig['y'][sel, 0].mean()
        rows.append([v['b']['value'] / b0 - 1, v['b']['se'] / b0, v['tau_td']['value'] - tau0 - td0, v['tau_td']['se'],
                     abs(v['tau']['value'] - tau0), (xs @ ys / (xs @ xs)) / b0 - 1, abs(wrong[1] - tau0)])
        ok &= not failed
        print('noisy seed %d: IV b error %+.2f %% (se %.2f %%), tau+Td error %+.2f ms (se %.2f); plain regression b error %+.2f %%; '
              'delay assumed 0: tau error %.2f ms (IV %.2f ms)' % (seed, 100 * rows[-1][0], 100 * rows[-1][1], 1e3 * rows[-1][2],
                                                                    1e3 * rows[-1][3], 100 * rows[-1][5], 1e3 * rows[-1][6], 1e3 * rows[-1][4]))
    m, sd = np.mean(rows, 0), np.std(rows, 0, ddof=1) / np.sqrt(len(rows))
    print('means over 8 seeds: IV b error %+.2f +- %.2f %%, tau+Td %+.2f +- %.2f ms; plain regression b error %+.2f +- %.2f %%; '
          'tau error with the delay assumed 0: %.2f ms, IV %.2f ms' % (100 * m[0], 100 * sd[0], 1e3 * m[2], 1e3 * sd[2], 100 * m[5], 100 * sd[5],
                                                                     1e3 * m[6], 1e3 * m[4]))
    ok &= abs(m[0]) < 3 * sd[0] and abs(m[2]) < 3 * sd[2] and abs(m[5]) > 3 * sd[5] and abs(m[5]) > 2 * abs(m[0]) and m[6] > 3 * m[4]
    print('self-test', 'PASS' if ok else 'FAIL')
    return 0 if ok else 1


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('log', nargs='?')
    ap.add_argument('--card', default=None)
    ap.add_argument('--json')
    ap.add_argument('--self-test', action='store_true')
    a = ap.parse_args()
    if a.self_test:
        return self_test()
    if not a.log or not a.json:
        ap.error('give <log.BIN> and --json <out>, or --self-test')
    return run_log(a.log, a.card, a.json)


if __name__ == '__main__':
    sys.exit(main())
