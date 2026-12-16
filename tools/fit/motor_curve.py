"""Motor curve without a breakpoint: rotor speed against motor level and pack volts, fitted from flight logs.

  python3 -I tools/fit/motor_curve.py <logs...>            # final fit of FORM on the logs given, and its report
  python3 -I tools/fit/motor_curve.py --form F <logs...>   # the same with form F (quadratic, balance, saturating)
  python3 -I tools/fit/motor_curve.py --select             # the form study: fit on November, judge on December
  python3 -I tools/fit/motor_curve.py --hover-slope <logs...>  # hover_slope() of each log

  import motor_curve; d = motor_curve.fit([paths]); print(motor_curve.report(d)); motor_curve.speed_rads(d, level, volts)
  motor_curve.hover_slope(path) -> dict(level, volts, slope, spread, lag_s, rows)

Rows (form-rule.txt, amendment 1): the commanded level through a first-order lag whose time constant is chosen per log
(20..100 ms, least residual of a smooth surface), every armed row with pack > 12 V and rotor > 300 rad/s. steady_rows() keeps
the old selection of fit_motor_pack.rows() for comparison. The vendor point (2126 rad/s at level 2000, 16.8 V) is an equality
constraint in every form; outside the observed level and volts ranges the curve is extrapolated. The rule that chose FORM is
MARV-V2-firmware-notes/w1-card/form-rule.txt. Needs numpy and scipy.
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
from numpy.lib.stride_tricks import sliding_window_view
from scipy.optimize import least_squares
from scipy.signal import lfilter
import dflog

K = 2 * np.pi / 60 / 7
V0 = 15.4
VENDOR_L, VENDOR_V, VENDOR_W = 2000.0, 16.8, 2126.0
NOTES = '/home/luis/Documents/MARV-V2-firmware-notes/'
NOV = [dflog.path(n) for n in (314, 344, 349, 316, 281, 286)]
DEC = [NOTES + 'flight-20261210b/00000197.BIN', NOTES + 'flight-20261210c/00000207.BIN',
       NOTES + 'flight-20261211/00000254.BIN', NOTES + 'flight-20261211b/00000261.BIN']
FORMS = ('quadratic', 'balance', 'saturating')
FREE = {'quadratic': ('b', 'c', 'p'), 'balance': ('c', 'd'), 'saturating': ('L0', 'S', 'p')}
START = {'quadratic': (1.2, -1e-4, 0.8), 'balance': (5e-4, 0.0), 'saturating': (-50.0, 1500.0, 0.8)}
LOWER = {'quadratic': (-np.inf, -np.inf, 0.0), 'balance': (1e-9, -np.inf), 'saturating': (-np.inf, 1.0, 0.0)}
FORM = 'balance'
WINDOWS = (450, 500, 550, 600, 650)
TAUS = np.round(np.arange(0.020, 0.1001, 0.005), 3)
AIRBORNE_RADS = 300.0


def steady_rows(p):
    """(motor, level, rad/s, pack volts) rows, the selection of fit_motor_pack.rows()."""
    o = dflog.arrays(p, {'MOT', 'ESC', 'BAT'})
    m, e, b = o['MOT'], o['ESC'], o['BAT']
    tm = m['TimeUS'] / 1e6
    C = np.stack([m['C%d' % k] for k in range(4)], 1).astype(float)
    te = e['TimeUS'] / 1e6
    E = np.stack([e['E%d' % k] for k in range(4)], 1).astype(float) * K
    w = max(1, int(0.03 * len(tm) / (tm[-1] - tm[0])))
    win = sliding_window_view(np.pad(C, ((w, w), (0, 0)), mode='edge'), 2 * w + 1, axis=0)
    steady = (win.max(-1) - win.min(-1)) <= 20
    j = np.clip(np.searchsorted(tm, te), 0, len(tm) - 1)
    Cm, st, ar, vb = C[j], steady[j], m['Arm'][j] == 1, np.interp(te, b['TimeUS'] / 1e6, b['Volt'])
    out = []
    for k in range(4):
        pred = 93.6 + 1.2064 * Cm[:, k]
        ok = st[:, k] & ar & (Cm[:, k] > 100) & (E[:, k] > 0.5 * pred) & (E[:, k] < 1.5 * pred) & (vb > 12)
        out.append(np.stack([np.full(ok.sum(), k), Cm[ok, k], E[ok, k], vb[ok]], 1))
    return np.concatenate(out)


def lag_rows(p):
    """(motor, lagged level, rad/s, pack volts) rows of every airborne armed ESC row, and the lag in s chosen for this log."""
    o = dflog.arrays(p, {'MOT', 'ESC', 'BAT'})
    m, e, b = o['MOT'], o['ESC'], o['BAT']
    tm = m['TimeUS'] / 1e6
    C = np.stack([m['C%d' % k] for k in range(4)], 1).astype(float)
    te = e['TimeUS'] / 1e6
    E = np.stack([e['E%d' % k] for k in range(4)], 1).astype(float) * K
    V = np.interp(te, b['TimeUS'] / 1e6, b['Volt'])
    j = np.clip(np.searchsorted(tm, te), 0, len(tm) - 1)
    base = (m['Arm'][j] == 1) & (V > 12)
    dt = float(np.median(np.diff(tm)))
    pick = [np.where(base & (E[:, k] > AIRBORNE_RADS))[0] for k in range(4)]
    n = sum(len(x) for x in pick)
    sub = np.sort(np.random.default_rng(1).choice(n, min(n, 200000), replace=False))
    best = None
    for tau in TAUS:
        a = 1 - np.exp(-dt / tau)
        F = lfilter([a], [1, -(1 - a)], C, axis=0, zi=((1 - a) * C[0])[None, :])[0]
        R = np.concatenate([np.stack([np.full(len(ix), k), F[j[ix], k], E[ix, k], V[ix]], 1) for k, ix in enumerate(pick)])
        S = R[sub]
        X = np.stack([(S[:, 0] == k).astype(float) for k in range(4)] + [S[:, 1], S[:, 1] ** 2, S[:, 1] * S[:, 3], S[:, 3]], 1)
        res = S[:, 2] - X @ np.linalg.lstsq(X, S[:, 2], rcond=None)[0]
        rms = float(np.sqrt(np.mean(res ** 2)))
        if best is None or rms < best[0]:
            best = (rms, float(tau), R)
    return best[2], best[1]


def load(paths, lags=None):
    out = []
    for p in paths:
        R, tau = lag_rows(p)
        out.append(R)
        if lags is not None:
            lags[os.path.basename(p)] = tau
    return np.concatenate(out)


def hover_slope(path):
    """Local slope dw/dlevel at this log's median airborne level, from the lag-corrected rows within +-50 levels; spread is
    max - min of the four motors' own slopes."""
    R, tau = lag_rows(path)
    Lh = float(np.median(R[:, 1]))
    W = R[np.abs(R[:, 1] - Lh) <= 50]
    k, L, w, V = W.T
    Lm, Vm = L.mean(), V.mean()

    def beta(mask, motors):
        X = np.stack([(k[mask] == i).astype(float) for i in motors] + [L[mask] - Lm, V[mask] - Vm], 1)
        return float(np.linalg.lstsq(X, w[mask], rcond=None)[0][-2])
    per = [beta(k == i, [i]) for i in range(4) if (k == i).sum() > 100]
    return {'level': Lh, 'volts': float(np.median(W[:, 3])), 'slope': beta(np.ones(len(k), bool), range(4)),
            'spread': float(max(per) - min(per)) if per else float('nan'), 'per_motor': per, 'lag_s': tau, 'rows': int(len(W))}


def full(form, x, anchor=True):
    """All parameters of a form from its free ones (plus the anchored one)."""
    q = dict(zip(FREE[form], x[:len(FREE[form])]))
    q['V0'] = V0
    if form == 'quadratic':
        q['a'] = (VENDOR_W / (VENDOR_V / V0) ** q['p'] - q['b'] * VENDOR_L - q['c'] * VENDOR_L ** 2) if anchor else x[-1]
    elif form == 'balance':
        q['a'] = ((VENDOR_W + q['c'] * VENDOR_W ** 2 + q['d']) / (VENDOR_L * VENDOR_V)) if anchor else x[-1]
    else:
        q['W'] = (VENDOR_W / ((VENDOR_V / V0) ** q['p'] * (1 - np.exp(-(VENDOR_L - q['L0']) / q['S'])))) if anchor else x[-1]
    return q


def curve(form, q, L, V):
    L, V = np.asarray(L, float), np.asarray(V, float)
    if form == 'quadratic':
        return (q['a'] + q['b'] * L + q['c'] * L * L) * (V / q['V0']) ** q['p']
    if form == 'balance':
        c = q['c']
        return (-1 + np.sqrt(np.maximum(1 + 4 * c * (q['a'] * L * V - q['d']), 0.0))) / (2 * c)
    return q['W'] * (1 - np.exp(-(L - q['L0']) / q['S'])) * (V / q['V0']) ** q['p']


def speed_rads(d, level, volts):
    """Rotor speed of a fit() result at the given level(s) and pack volts."""
    return curve(d['form'], d['params'], level, volts)


def balanced(R, seed=1, cap=3000):
    rng = np.random.default_rng(seed)
    L = R[:, 1]
    sel = [rng.choice(ix, min(len(ix), cap), replace=False)
           for lo in range(100, 2001, 10) if len(ix := np.where((L >= lo) & (L < lo + 10))[0])]
    return R[np.concatenate(sel)]


def solve(form, R, anchor=True):
    B = balanced(R)
    L, w, V = B[:, 1], B[:, 2], B[:, 3]
    x0, lo = list(START[form]), list(LOWER[form])
    if not anchor:
        x0.append(full(form, np.array(START[form]))['a' if form != 'saturating' else 'W'])
        lo.append(-np.inf)
    r = least_squares(lambda x: curve(form, full(form, x, anchor), L, V) - w, x0, bounds=(lo, [np.inf] * len(x0)),
                      x_scale='jac', max_nfev=2000)
    return full(form, r.x, anchor)


def local_slopes(form, q, R):
    """(window, rows, measured slope, model slope) for each 50-level window 450..700 holding at least 500 rows."""
    out = []
    for lo in WINDOWS:
        m = (R[:, 1] >= lo) & (R[:, 1] < lo + 50)
        if m.sum() < 500:
            continue
        k, L, w, V = R[m].T
        Lm, Vm = L.mean(), V.mean()
        X = np.stack([(k == i).astype(float) for i in range(4)] + [L - Lm, V - Vm], 1)
        X = X[:, np.abs(X).sum(0) > 0]
        beta = np.linalg.lstsq(X, w, rcond=None)[0][-2]
        model = (curve(form, q, Lm + 1, Vm) - curve(form, q, Lm - 1, Vm)) / 2
        out.append((lo, int(m.sum()), float(beta), float(model)))
    return out


def judge(form, q, R):
    rms = float(np.sqrt(np.mean((curve(form, q, R[:, 1], R[:, 3]) - R[:, 2]) ** 2)))
    s = local_slopes(form, q, R)
    slope = float(np.sqrt(np.mean([(b - a) ** 2 for _, _, a, b in s]))) if s else float('nan')
    return rms, slope, s


def sane(form, q):
    L = np.arange(1.0, 2001.0)
    mono = all(bool(np.all(np.diff(curve(form, q, L, v)) > 0)) for v in (12.0, 14.5, 15.4, 16.8))
    idle = float(curve(form, q, 111.0, V0))
    return mono and idle > 0, idle


def pct(x):
    return {'p5_p95': [float(a) for a in np.percentile(x, [5, 95])], 'min_max': [float(x.min()), float(x.max())]}


def fit(paths, form=None):
    """Final fit of `form` (default FORM) on the logs `paths`: a dict with form, params, level_range, volt_range, rows,
    rms_rads, per_motor, src, anchor, monotonic, idle_rads."""
    form = form or FORM
    lags = {}
    R = load(paths, lags)
    q = solve(form, R)
    res = curve(form, q, R[:, 1], R[:, 3]) - R[:, 2]
    per = []
    for k in range(4):
        m = R[:, 0] == k
        if m.any():
            per.append({'motor': k, 'rows': int(m.sum()), 'median_ratio': float(np.median(R[m, 2] / (R[m, 2] + res[m]))),
                        'rms_rads': float(np.sqrt(np.mean(res[m] ** 2))), 'level_median': float(np.median(R[m, 1]))})
    ok, idle = sane(form, q)
    return {'form': form, 'params': {k: float(v) for k, v in q.items()}, 'level_range': pct(R[:, 1]),
            'volt_range': pct(R[:, 3]), 'rows': int(len(R)), 'rms_rads': float(np.sqrt(np.mean(res ** 2))), 'per_motor': per,
            'src': [os.path.basename(p) for p in paths], 'anchor': [VENDOR_L, VENDOR_V, VENDOR_W], 'monotonic': ok,
            'idle_rads': idle, 'lag_s': lags}


def report(d):
    lr, vr = d['level_range'], d['volt_range']
    lines = ['form %s  params %s' % (d['form'], ', '.join('%s=%.6g' % kv for kv in d['params'].items())),
             'logs %s  rows %d  rms %.1f rad/s' % (' '.join(d['src']), d['rows'], d['rms_rads']),
             'lag per log (s): %s' % ', '.join('%s %.3f' % kv for kv in d['lag_s'].items()),
             'level observed: 5-95 %% %.0f..%.0f, min-max %.0f..%.0f' % (*lr['p5_p95'], *lr['min_max']),
             'pack volts observed: 5-95 %% %.2f..%.2f, min-max %.2f..%.2f' % (*vr['p5_p95'], *vr['min_max']),
             'top anchor (equality): %.0f rad/s at level %.0f, %.1f V (vendor point)' % (d['anchor'][2], d['anchor'][0], d['anchor'][1]),
             'monotonic 1..2000 at 12/14.5/15.4/16.8 V and positive at idle: %s (level 111 at %.1f V: %.0f rad/s)' % (
                 d['monotonic'], V0, d['idle_rads'])]
    for p in d['per_motor']:
        lines.append('  motor %d rows %d median level %.0f measured/model %.4f rms %.1f rad/s' % (
            p['motor'], p['rows'], p['level_median'], p['median_ratio'], p['rms_rads']))
    lo, hi = lr['min_max']
    vlo, vhi = vr['min_max']
    for v in (14.5, 15.4, 16.8):
        row = []
        for L in (111, 300, 450, 550, 615, 700, 900, 1200, 1600, 2000):
            tag = '' if lo <= L <= hi and vlo <= v <= vhi else '*'
            row.append('%d:%.0f%s' % (L, speed_rads(d, L, v), tag))
        lines.append('  %.1f V  %s' % (v, '  '.join(row)))
    lines.append('  * extrapolated (outside the observed level or volts range)')
    if len(d['src']) == 1:
        lines.append('a fit on one log alone reads the slope about 8 % low, so use hover_slope for a single flight')
    return '\n'.join(lines)


def select():
    lags = {}
    nov, dec = load(NOV, lags), load(DEC, lags)
    allr = np.concatenate([nov, dec])
    print('November rows %d, December rows %d; lag per log (s) %s' % (len(nov), len(dec), lags))
    res = {}
    for form in FORMS:
        for anchor in (True, False):
            q = solve(form, nov, anchor)
            rms, slope, s = judge(form, q, dec)
            print('%-10s anchor %-5s free %d  held-out rms %.2f rad/s  slope error %.4f  params %s' % (
                form, anchor, len(FREE[form]) + (0 if anchor else 1), rms, slope,
                ', '.join('%s=%.5g' % kv for kv in q.items())))
            print('           windows (lo, rows, measured, model): %s' % ', '.join(
                '(%d, %d, %.3f, %.3f)' % t for t in s))
            if anchor:
                qa = solve(form, allr)
                ok, idle = sane(form, qa)
                res[form] = (rms, slope, ok)
                print('           final curve on all ten logs: monotonic and positive at idle %s, level 111 at 15.4 V %.0f rad/s' % (ok, idle))
    live = {f: v for f, v in res.items() if v[2]}
    br, bs = min(v[0] for v in live.values()), min(v[1] for v in live.values())
    score = {f: v[0] / br + v[1] / bs for f, v in live.items()}
    q = [f for f, v in live.items() if v[0] <= 1.10 * br and v[1] <= 1.10 * bs]
    if not q:
        q = [f for f in live if score[f] <= 1.10 * min(score.values())]
    choice = min(q, key=lambda f: (len(FREE[f]), score[f]))
    print('disqualified: %s; qualifying: %s; scores %s; chosen: %s' % (
        [f for f in res if f not in live], q, {f: round(s, 4) for f, s in score.items()}, choice))


if __name__ == '__main__':
    args = sys.argv[1:]
    if args == ['--select']:
        select()
    elif args[:1] == ['--hover-slope'] and len(args) > 1:
        for p in args[1:]:
            print(p, {k: (round(v, 4) if isinstance(v, float) else v) for k, v in hover_slope(p).items()})
    elif args[:1] == ['--form'] and len(args) > 2:
        print(report(fit(args[2:], args[1])))
    elif args and not args[0].startswith('--'):
        print(report(fit(args)))
    else:
        print(__doc__)
        sys.exit(2)
