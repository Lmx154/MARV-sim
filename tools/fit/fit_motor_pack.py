"""Fits behind the top-end motor curve and the pack model (marv-sim/src/plant.rs, pack.rs), and writes the test fixtures.

  python3 -I tools/fit/fit_motor_pack.py rows      # steady (level, rad/s, pack V) rows from MOT+ESC+BAT -> /tmp/m2_rows.npy
  python3 -I tools/fit/fit_motor_pack.py curve     # exponent on pack volts, the top-end curve (needs rows)
  python3 -I tools/fit/fit_motor_pack.py pack      # OCV knots, capacity, R0, R1, tau from BAT volts/amps (5 logs)
  python3 -I tools/fit/fit_motor_pack.py power     # rotor electrical power against sum(w^3)
  python3 -I tools/fit/fit_motor_pack.py fixture355  # marv-sim/tests/data/log355_bat.csv (BAT only)
  python3 -I tools/fit/fit_motor_pack.py fixtures  # marv-sim/tests/data/*.csv (needs rows)

Needs numpy and scipy. Run it from the repository root; the flight logs are read from `dflog.FLIGHTS`.
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
from scipy.optimize import least_squares
from scipy.signal import savgol_filter  # noqa: F401  (unused; kept out of the fits)
from numpy.lib.stride_tricks import sliding_window_view
import dflog

K = 2 * np.pi / 60 / 7  # eRPM -> rad/s, 14 poles
ROWS = '/tmp/m2_rows.npy'
SOC = np.array([0, .05, .1, .2, .3, .4, .5, .6, .7, .8, .9, 1.0])
CELL = np.array([3.30, 3.50, 3.60, 3.68, 3.72, 3.75, 3.79, 3.84, 3.90, 3.98, 4.08, 4.15])
CARD_V, VENDOR_V, VENDOR_W = 15.4, 16.8, 2126.0  # card line measured at 15.2-15.6 V; vendor full throttle at 16.8 V
KNEE = 615.0


def rows():
    out = []
    for n in (314, 344, 349, 316, 281, 286):
        o, _ = dflog.decode(dflog.path(n))
        mot, esc, bat = o['MOT'], o['ESC'], o['BAT']
        tm = np.array([m['TimeUS'] for m in mot]) / 1e6
        C = np.array([[m['C%d' % k] for k in range(4)] for m in mot], float)
        arm = np.array([m['Arm'] for m in mot])
        te = np.array([e['TimeUS'] for e in esc]) / 1e6
        E = np.array([[e['E%d' % k] for k in range(4)] for e in esc], float) * K
        tb = np.array([b['TimeUS'] for b in bat]) / 1e6
        V = np.array([b['Volt'] for b in bat])
        w = max(1, int(0.03 * len(tm) / (tm[-1] - tm[0])))  # +-30 ms
        win = sliding_window_view(np.pad(C, ((w, w), (0, 0)), mode='edge'), 2 * w + 1, axis=0)
        steady = (win.max(-1) - win.min(-1)) <= 20
        j = np.clip(np.searchsorted(tm, te), 0, len(tm) - 1)
        Cm, st, ar, vb = C[j], steady[j], arm[j] == 1, np.interp(te, tb, V)
        for k in range(4):
            pred = 93.6 + 1.2064 * Cm[:, k]
            ok = st[:, k] & ar & (Cm[:, k] > 100) & (E[:, k] > 0.5 * pred) & (E[:, k] < 1.5 * pred) & (vb > 12)
            out.append(np.stack([np.full(ok.sum(), n), np.full(ok.sum(), k), Cm[ok, k], E[ok, k], vb[ok]], 1))
        print(n, 'rows', sum(len(a) for a in out[-4:]))
    np.save(ROWS, np.concatenate(out))


def curve():
    n, k, L, w, V = np.load(ROWS).T
    rng = np.random.default_rng(1)
    sel = np.concatenate([rng.choice(ix, min(len(ix), 3000), replace=False)
                          for lo in range(400, 1000, 10) if len(ix := np.where((L >= lo) & (L < lo + 10))[0])])
    L, w, V, n = L[sel], w[sel], V[sel], n[sel]
    KN = np.arange(400, 951, 50)

    def free(x):
        return (np.interp(L, KN, x[1:]) * (V / CARD_V) ** x[0] - w) / w
    r = least_squares(free, [0.5] + list(93.6 + 1.2064 * KN))
    print('free piecewise g(L) at %.1f V, exponent p=%.3f, rms %.2f %%' % (CARD_V, r.x[0], 100 * np.sqrt(np.mean(r.fun ** 2))))
    for a, b in zip(KN, r.x[1:]):
        print('  L %4d  g %.0f   card line %.0f' % (a, b, 93.6 + 1.2064 * a))
    wk = 93.6 + 1.2064 * KNEE

    def g(Lv, s, c):
        d = Lv - KNEE
        return np.where(Lv <= KNEE, 93.6 + 1.2064 * Lv, wk + s * d - c * d * d)

    def res(x):
        p, s, c = x
        o = list((g(L, s, c) * (V / CARD_V) ** p - w) / w)
        o += [30.0 * (g(np.array([2000.0]), s, c)[0] * (VENDOR_V / CARD_V) ** p - VENDOR_W) / VENDOR_W] * 200
        return np.array(o)
    r2 = least_squares(res, [0.5, 1.0, 1e-4])
    p, s, c = r2.x
    print('top-end: exponent p=%.3f slope=%.4f curvature=%.3e (knee %g, w_knee %.1f @%.1f V); w(2000)@16.8V=%.0f; rms %.2f %%' % (
        p, s, c, KNEE, wk, CARD_V, g(np.array([2000.0]), s, c)[0] * (VENDOR_V / CARD_V) ** p,
        100 * np.sqrt(np.mean(res(r2.x)[:len(L)] ** 2))))
    m = (n == 314) & (L >= 880)
    print('log 314, level>=880: n=%d mean level %.0f V %.2f measured %.0f model %.0f rad/s' % (
        m.sum(), L[m].mean(), V[m].mean(), w[m].mean(), (g(L[m], s, c) * (V[m] / CARD_V) ** p).mean()))


def bat(n):
    o, _ = dflog.decode(dflog.path(n))
    b = o['BAT']
    t = np.array([x['TimeUS'] for x in b]) / 1e6
    return t - t[0], np.array([x['Volt'] for x in b]), np.array([x['Curr'] for x in b])


def pack():
    def decimate(t, v, i, k=10):  # 10 Hz -> 1 Hz block means: the state is slow, the fit is 10x cheaper
        m = len(t) // k * k
        return tuple(a[:m].reshape(-1, k).mean(1) for a in (t, v, i))
    data = {n: decimate(*bat(n)) for n in (314, 344, 349, 316, 281, 355)}
    FREE = list(range(1, 11))  # every knot but SOC 0 (never reached; kept at 3.30 so the table stays monotone) and the logged full-pack rest; 355 runs to the end-of-pack knee

    def start(n, t, v, i, r0, soc0, cell):
        """State of charge at the first sample. 355 does not start full: it is the table's inverse at the first rest volts (as the
        simulator and tests/realism.rs do), so the upper knots are fitted too; the others start near 1."""
        if n == 355:
            return float(np.interp((v[:1].mean() + r0 * i[:1].mean()) / 4, cell, SOC))
        return min(1.0, soc0)

    def sim(t, i, c_ah, r0, r1, tau, soc0, cell):
        v, soc, vrc = np.empty(len(t)), soc0, 0.0
        for k in range(len(t)):
            dt = t[k] - t[k - 1] if k else 0.0
            if dt > 0:
                a = np.exp(-dt / tau)
                vrc = vrc * a + r1 * i[k] * (1 - a)
                soc -= i[k] * dt / 3600.0 / c_ah
            v[k] = 4 * np.interp(soc, SOC, cell) - r0 * i[k] - vrc
        return v

    def unpack(x):
        cell = CELL.copy()
        cell[FREE] = x[4:4 + len(FREE)]
        return x[0], x[1], x[2], x[3], cell, x[4 + len(FREE):]

    def resid(x):
        c, r0, r1, tau, cell, soc0 = unpack(x)
        out = []
        for j, n in enumerate(data):
            t, v, i = data[n]
            m = v > 10
            w = np.where(v[m] < 14.8, 3.0, 1.0)  # the low end decides the minimum
            if n == 355:
                w = w * np.where(v[m] < 14.4, 3.0, 1.0)  # the knee: LOW (14.32 V) and CRITICAL (13.55 V) crossings
            out.append((sim(t, i, c, r0, r1, tau, start(n, t, v, i, r0, soc0[j], cell), cell) - v)[m] * w)
        return np.concatenate(out)
    x0 = [2.0, 0.022, 0.013, 24.0] + list(CELL[FREE]) + [1.0] * (len(data) - 1) + [0.8]
    lo = [0.8, 0, 0, 1.0] + [2.9] * len(FREE) + [0.95] * (len(data) - 1) + [0.6]
    hi = [4.0, 0.1, 0.1, 200.0] + [4.14] * len(FREE) + [1.0] * len(data)
    r = least_squares(resid, x0, bounds=(lo, hi), x_scale=[1, .01, .01, 10] + [.1] * len(FREE) + [.05] * len(data))
    c, r0, r1, tau, cell, soc0 = unpack(r.x)
    print('C=%.3f Ah R0=%.1f mOhm R1=%.1f mOhm tau=%.1f s; soc0 %s' % (c, r0 * 1e3, r1 * 1e3, tau, np.round(soc0[:-1], 3)))
    print('cell OCV at soc', list(SOC), '\n  ', [round(float(a), 3) for a in cell])
    for j, n in enumerate(data):
        t, v, i = data[n]
        vm = sim(t, i, c, r0, r1, tau, start(n, t, v, i, r0, soc0[j], cell), cell)
        m = v > 10
        print('  log %d rms %.3f V; min log %.2f model %.2f; at max current (%.1f A) log %.2f model %.2f' % (
            n, np.sqrt(np.mean((vm - v)[m] ** 2)), v[m].min(), vm[m].min(), i.max(), v[np.argmax(i)], vm[np.argmax(i)]))
    for n in (314, 344, 349, 316, 281, 286, 355):  # plain regressions V = a - R I - k Ah for comparison
        t, v, i = bat(n)
        ah = np.cumsum(i * np.diff(t, prepend=t[0])) / 3600
        ok = v > 10
        x, *_ = np.linalg.lstsq(np.stack([np.ones(ok.sum()), -i[ok], -ah[ok]], 1), v[ok], rcond=None)
        print('  regression log %d: V = %.2f - %.1f mOhm I - %.2f V/Ah Ah' % (n, x[0], x[1] * 1e3, x[2]))


def power():
    out = []
    for n in (314, 344, 349, 316):
        o, _ = dflog.decode(dflog.path(n))
        te = np.array([e['TimeUS'] for e in o['ESC']]) / 1e6
        E = np.array([[e['E%d' % k] for k in range(4)] for e in o['ESC']], float) * K
        E[(E > 1500) | (E < 50)] = np.nan
        tb = np.array([b['TimeUS'] for b in o['BAT']]) / 1e6
        V = np.array([b['Volt'] for b in o['BAT']])
        I = np.array([b['Curr'] for b in o['BAT']])
        w3 = np.nansum(E ** 3, 1)
        ok = np.sum(~np.isnan(E), 1) == 4
        for j in range(2, len(tb)):
            m = ok & (te >= tb[j] - 0.3) & (te < tb[j])
            if m.sum() >= 20:
                out.append([V[j], I[j], w3[m].mean()])
    R = np.array(out)
    P = R[:, 0] * R[:, 1]
    X = np.stack([np.ones(len(R)), R[:, 2]], 1)
    x, *_ = np.linalg.lstsq(X, P, rcond=None)
    print('P_elec = %.2f W + %.4e W/(rad/s)^3 * sum(w^3): %d samples, rms %.1f W (%.2f A) of mean %.0f W' % (
        x[0], x[1], len(R), (P - X @ x).std(), ((P - X @ x) / R[:, 0]).std(), P.mean()))


def fixtures():
    n, k, L, w, V = np.load(ROWS).T
    m = (n == 314) & (L >= 880) & (L < 940)
    np.savetxt('marv-sim/tests/data/log314_top.csv', np.stack([L[m], w[m], V[m]], 1), delimiter=',', fmt='%.2f',
               header='level,rad_s,pack_volts: log 314 steady rows, command level 880..940 (MOT.C, ESC eRPM, BAT volts)', comments='# ')
    lines = ['# level_lo,count,median_rad_s,median_pack_volts: steady rows pooled over logs 314,344,349,316,281,286, 50-level bins']
    for lo in range(450, 950, 50):
        b = (L >= lo) & (L < lo + 50)
        if b.sum() >= 200:
            lines.append('%d,%d,%.1f,%.3f' % (lo, b.sum(), np.median(w[b]), np.median(V[b])))
    open('marv-sim/tests/data/curve_bins.csv', 'w').write('\n'.join(lines) + '\n')
    t, v, i = bat(344)
    np.savetxt('marv-sim/tests/data/log344_bat.csv', np.stack([t, v, i], 1), delimiter=',', fmt='%.3f',
               header='t_s,volts,amps: log 344 BAT at 10 Hz', comments='# ')
    print('wrote fixtures')


def fixture355():
    t, v, i = bat(355)
    np.savetxt('marv-sim/tests/data/log355_bat.csv', np.stack([t, v, i], 1), delimiter=',', fmt='%.3f',
               header='t_s,volts,amps: log 355 BAT at 10 Hz (full flight to the end-of-pack knee, rest after landing)', comments='# ')
    print('wrote log355_bat.csv')


if __name__ == '__main__':
    {'rows': rows, 'curve': curve, 'pack': pack, 'power': power, 'fixtures': fixtures, 'fixture355': fixture355}[sys.argv[1]]()
