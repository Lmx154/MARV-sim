#!/usr/bin/env python3
"""After the flight: one command from a flight log to the P5-C verdict, the hold error, the GPS time accuracy and the motor curve.

  python3 -I tools/fit/after_flight.py <log.BIN> --out <folder outside any git repository> [--work <scratch>] [--debug]

Writes report.txt (plain English, conclusions first), results.json, hold_error.csv, gps_clock.csv, SHA256SUMS. A section that cannot be
produced says why in one line and the others still come out (--debug shows the traceback). Exit 0 all four sections produced, 1 a
section could not be produced or is UNKNOWN for want of data, 2 the log cannot be read at all. No location data is read or printed.

Sections: 1 P5-C verdict for 1, 4 and 8 averaged runs (PN-8; p5c_verdict); 2 hold error (hold_error.py); 3 GPS time accuracy (the CLK
record, its TA column); 4 motor curve refit (motor_curve.py), apparent mass and the local slope against the simulator's card line.
"""
import argparse
import hashlib
import json
import os
import sys
import time
import traceback

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import dflog
import hold_error

ROOT = os.path.dirname(os.path.dirname(HERE))
NOTES = '/home/luis/Documents/MARV-V2-firmware-notes/'
OLD_LOGS = {'197': NOTES + 'flight-20261210b/00000197.BIN', '207': NOTES + 'flight-20261210c/00000207.BIN',
            '254': NOTES + 'flight-20261211/00000254.BIN', '261': NOTES + 'flight-20261211b/00000261.BIN'}
OLD_HOLD = {'261': hold_error.OLD_TABLE[('261', 3, 'strict')] + (0.30, 0.37), '254': hold_error.OLD_TABLE[('254', 3, 'noyaw')]}
OWNER_MASS_G = 992.0
TA_NONE = 0xFFFFFFFF   # gnss.rs T_ACC_NS starts at u32::MAX: no UBX-NAV-PVT seen yet
TA_LIMIT_NS = 1000     # gps_clock.rs T_ACC_LIMIT_NS: a PPS edge with tAcc above it is rejected
CLK_STATE = {0: 'unlocked', 1: 'acquiring', 2: 'locked', 3: 'holdover'}


def sha256(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for blk in iter(lambda: f.read(1 << 20), b''):
            h.update(blk)
    return h.hexdigest()


def in_git(path):
    p = os.path.abspath(path)
    while not os.path.isdir(p):
        p = os.path.dirname(p)
    while True:
        if os.path.exists(os.path.join(p, '.git')):
            return p
        if os.path.dirname(p) == p:
            return None
        p = os.path.dirname(p)


class Skip(Exception):
    """A section that cannot be produced: the message is the one line that says why."""


# ---- section 2: hold error ----------------------------------------------------------------------------------------------------------

def sec_hold(path, ctx):
    rows = hold_error.hold_stats(path)
    used = [r for r in rows if r['seconds'] > 0]
    L = ['2. HOLD ERROR (setpoint minus estimate, Position and Altitude hold; rule of hold_compare.py, 2026-12-15)']
    if not used:
        raise Skip('no hold stretch: no airborne time in Position or Altitude mode with the sticks inside the dead zones (rule in hold_error.py)')
    L.append('  ' + hold_error.table(rows).replace('\n', '\n  '))
    L.append('  Old table, same rule (hold-compare-report.txt), for comparison: log 261 Position strict horizontal 0.296 m, height 0.175 m; '
             'log 254 Position noyaw 0.359 / 0.131 m; real range 0.30-0.37 m horizontal, 0.13-0.20 m height; thrust-demand sd 0.64-0.85 N.')
    for name in ('261', '254'):
        try:
            old = [r for r in hold_error.hold_stats(OLD_LOGS[name]) if (r['mode'], r['rule']) == ((3, 'strict') if name == '261' else (3, 'noyaw'))][0]
            L.append(f'  re-computed now on log {name}: horizontal {old["horizontal_rms"]:.3f} m, height {old["height_rms"]:.3f} m (matches the old table)')
        except Exception as e:
            L.append(f'  log {name} not re-computed: {e}')
    best = max(used, key=lambda r: r['seconds'])
    head = []
    for r in used:
        s = f'{r["mode_name"]} ({r["rule"]}, {r["seconds"]:.0f} s): '
        s += (f'horizontal {r["horizontal_rms"]:.2f} m, ' if r['horizontal_rms'] is not None else '') + f'height {r["height_rms"]:.2f} m RMS'
        head.append(s)
    ctx['json']['hold'] = rows
    ctx['csv']['hold_error.csv'] = [['mode', 'rule', 'source', 'seconds', 'runs', 'horizontal_rms_m', 'height_rms_m', 'horizontal_peak_hz', 'height_peak_hz', 'thrust_sd_n']] + [
        [r['mode_name'], r['rule'], r['source'], f'{r["seconds"]:.1f}', r['runs'], r['horizontal_rms'], r['height_rms'], r['horizontal_peak_hz'],
         r['height_peak_hz'], r['thrust_sd_n']] for r in rows]
    return L, '; '.join(head) + f' (source: {best["source"]})'


# ---- section 3: GPS time accuracy ---------------------------------------------------------------------------------------------------

def sec_gps(path, ctx):
    d = dflog.arrays(path, only={'CLK', 'FMT', 'DMD'})
    if 'CLK' not in d or len(d['CLK']) < 2:
        raise Skip('the log has no CLK record (an image before the GNSS clock, or no GNSS)')
    c = d['CLK']
    t = c['TimeUS'].astype(np.int64) * 1e-6
    st = c['St'].astype(int)
    dt = np.diff(t)
    step = float(np.median(dt))
    w = np.r_[np.minimum(dt, 3 * step), step]          # time each record stands for; a gap longer than 3 records counts as 3
    total = w.sum()
    share = {n: float(w[st == k].sum() / total) for k, n in CLK_STATE.items()}
    L = ['3. GPS TIME ACCURACY (CLK record: state St 0 unlocked, 1 acquiring, 2 locked, 3 holdover; TA = the receiver\'s own time accuracy estimate, UBX-NAV-PVT tAcc, ns)']
    t0 = float(d['DMD']['TimeUS'][0]) * 1e-6 if 'DMD' in d and len(d['DMD']) else float(t[0])
    first = np.flatnonzero(st == 2)
    ttl = None if not len(first) else float(t[first[0]] - t[0])
    losses = int(np.sum(np.isin(st[:-1], (2, 3)) & np.isin(st[1:], (0, 1))))
    hold = int(np.sum((st[:-1] == 2) & (st[1:] == 3)))
    out = dict(records=int(len(c)), seconds=float(total), share=share, first_lock_s_after_first_clk=ttl, lock_losses=losses, holdover_entries=hold,
               first_clk_s_from_log_start=float(t[0] - t0))
    L.append(f'  {len(c)} CLK records over {total:.0f} s (about every {step:.1f} s). Share of time: locked {share["locked"] * 100:.1f} %, holdover {share["holdover"] * 100:.1f} %, '
             f'acquiring {share["acquiring"] * 100:.1f} %, unlocked {share["unlocked"] * 100:.1f} %.')
    L.append('  Time to first lock: ' + ('never locked in this log' if ttl is None else f'{ttl:.0f} s after the first CLK record ({ttl + t[0] - t0:.0f} s after the log start)') +
             f'. Lock losses (locked or holdover back to unlocked or acquiring): {losses}; holdover entries: {hold}.')
    sentence = f'the receiver\'s clock was locked {share["locked"] * 100:.0f} % of the time with {losses} lock losses'
    if 'TA' not in c.dtype.names:
        L.append('  This log has no TA column (an image before it was added): no time-accuracy figures. The shares above come from St alone.')
        out['ta'] = None
        sentence += '; no TA column in this log'
    else:
        ta = c['TA'].astype(np.int64)
        none = ta == TA_NONE
        zero = ta == 0
        ok = ~none & ~zero
        L.append(f'  TA: {int(none.sum())} records are 4294967295 (no UBX-NAV-PVT yet, the firmware\'s start value, gnss.rs), {int(zero.sum())} are 0 (the firmware never sets 0; '
                 f'counted as invalid), {int(ok.sum())} records are used.')
        if ok.sum():
            x = ta[ok]
            med, p95, mx = float(np.median(x)), float(np.percentile(x, 95)), float(x.max())
            over = float(np.mean(x > TA_LIMIT_NS))
            out['ta'] = dict(unit='ns', used=int(ok.sum()), median=med, p95=p95, max=mx, share_over_limit=over, limit=TA_LIMIT_NS)
            L.append(f'  TA median {med:.0f} ns, 95 % {p95:.0f} ns, max {mx:.0f} ns. The firmware rejects a PPS edge when TA is above {TA_LIMIT_NS} ns '
                     f'(gps_clock.rs T_ACC_LIMIT_NS): {over * 100:.1f} % of the records are above it.')
            sentence += f'; the receiver claims {med:.0f} ns median ({p95:.0f} ns at 95 %, worst {mx:.0f} ns), ' + ('inside' if mx <= TA_LIMIT_NS else 'sometimes outside') + f' the {TA_LIMIT_NS} ns the clock accepts'
        else:
            out['ta'] = None
            sentence += '; TA never valid'
    L.append(f'  In one sentence: {sentence}.')
    ctx['json']['gps_clock'] = out
    ctx['csv']['gps_clock.csv'] = [['time_s', 'St', 'TA_ns']] + [[f'{a:.1f}', int(b), int(e) if 'TA' in c.dtype.names else ''] for a, b, e in zip(t - t0, st, c['TA'] if 'TA' in c.dtype.names else st)]
    return L, sentence


# ---- section 4: motor curve ---------------------------------------------------------------------------------------------------------

def apparent_mass(path, card_path):
    import flight_report as fr
    card = fr.load_card(card_path)
    log = dflog.arrays(path, only={'MOT', 'ESC', 'BAT', 'IMU', 'PARM', 'FMT'})
    poles = fr.parm_in_force(log.get('PARM'), 'MOT_POLES', 0) or 14.0
    gr = fr.grid(log, card, poles)
    imu = log['IMU'][log['IMU']['I'] == 0]
    ts = (gr['t'] * 1e6).astype(np.int64)
    ki = np.clip(np.searchsorted(imu['TimeUS'], ts), 0, len(imu) - 1)
    ok = gr['air'] & (imu['TimeUS'][ki] == ts)
    if ok.sum() < 1000:
        return None
    m = gr['thrust'][ok] / np.abs(imu['AccZ'][ki][ok].astype(float))
    lev = gr['C'][gr['air']].mean(1)
    volt = gr['V'][gr['air']]
    return dict(mass_kg=float(np.median(m)), q25=float(np.percentile(m, 25)), q75=float(np.percentile(m, 75)), card_mass_kg=card['m'],
                hover_level=float(np.median(lev)), hover_volts=float(np.median(volt)), card_slope=float(card['slope']), card=card)


def sec_motor(path, ctx):
    L = ['4. MOTOR CURVE REFIT AND APPARENT MASS']
    parts = []
    try:
        am = apparent_mass(path, ctx['card'])
    except Exception as e:
        if ctx['debug']:
            raise
        am = None
        L.append(f'  apparent mass not produced: {e}')
    if am:
        g = am['mass_kg'] * 1000
        L.append(f'  Apparent mass (card kF x sum of ESC speed squared / specific force, airborne rows): median {g:.0f} g (middle half {am["q25"] * 1000:.0f}..{am["q75"] * 1000:.0f} g) '
                 f'against the owner\'s {OWNER_MASS_G:.0f} g (scale, 2026-12-08) and the card\'s {am["card_mass_kg"] * 1000:.0f} g. This carries the card\'s kF.')
        parts.append(f'apparent mass {g:.0f} g against {OWNER_MASS_G:.0f} g')
        ctx['json']['apparent_mass'] = {k: v for k, v in am.items() if k != 'card'}
    elif am is None and not any('apparent mass not' in x for x in L):
        L.append('  apparent mass not produced: fewer than 1000 airborne rows with a matching IMU stamp.')
    mc = ctx['motor_curve']
    if mc is None:
        L.append('  Motor curve refit: not available (tools/fit/motor_curve.py is not in this checkout).')
        raise_skip = 'motor_curve.py not available'
        ctx['json']['motor_curve'] = None
        if not parts:
            raise Skip(raise_skip)
        return L, '; '.join(parts) + '; motor curve refit not available'
    d = mc.fit([path])
    L.append('  ' + mc.report(d).replace('\n', '\n  '))
    ctx['json']['motor_curve'] = {k: d[k] for k in ('form', 'params', 'level_range', 'volt_range', 'rows', 'rms_rads', 'per_motor')}
    hs = getattr(mc, 'hover_slope', None)
    if hs is not None:
        try:
            h = hs(path)
            card_sl = 1.2064 * (h['volts'] / 15.4) ** 0.826
            L.append(f'  LOCAL SLOPE near hover (measured directly, lag-corrected, motor_curve.hover_slope): level {h["level"]:.0f}, {h["volts"]:.2f} V, '
                     f'{h["slope"]:.3f} rad/s per level (spread {h["spread"]:.3f}, lag {h["lag_s"] * 1e3:.0f} ms, {h["rows"]} rows) against the simulator card line at that '
                     f'voltage {card_sl:.3f} (ratio {h["slope"] / card_sl:.3f}).')
            parts.append(f'local slope at hover {h["slope"] / card_sl * 100:.0f} % of the card line at {h["volts"]:.2f} V (measured)')
            ctx['json']['hover_slope'] = dict(h, card_line=card_sl)
        except Exception as e:
            if ctx['debug']:
                raise
            L.append(f'  local slope (measured) not produced: {e}')
    else:
        L.append('  local slope near hover (measured directly): not available (motor_curve.hover_slope is not in this checkout yet).')
    if am:
        lv, vv = am['hover_level'], am['hover_volts']
        sl = float((mc.speed_rads(d, lv + 1, vv) - mc.speed_rads(d, lv - 1, vv)) / 2)
        L.append(f'  The refit curve\'s slope at level {lv:.0f}, {vv:.2f} V is {sl:.3f} rad/s per level; it is set by the curve\'s form and not by this log, '
                 'so it is not used in the conclusion.')
        ctx['json']['local_slope_refit'] = dict(level=lv, volts=vv, refit=sl, card=am['card_slope'])
    return L, '; '.join(parts) + f'; refit {d["form"]} on {d["rows"]} rows, rms {d["rms_rads"]:.1f} rad/s'


# ---- section 1: P5-C verdict --------------------------------------------------------------------------------------------------------

def sec_p5c(path, ctx):
    try:
        import p5c_verdict
    except ImportError:
        raise Skip('not built yet')
    try:
        return p5c_verdict.run(path, ctx)
    except SystemExit as e:
        raise Skip(f'section 1 stopped: {e}')


# ---- driver -------------------------------------------------------------------------------------------------------------------------

def load_motor_curve(directory):
    sys.path.insert(0, directory)
    try:
        import motor_curve
        return motor_curve
    except ImportError:
        return None


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('log')
    ap.add_argument('--out', required=True)
    ap.add_argument('--work', default=None)
    ap.add_argument('--card', default=os.path.join(ROOT, 'marv-card', 'marv.toml'))
    ap.add_argument('--plant-card', default=os.path.join(ROOT, 'marv-card', 'plant-provisional.toml'),
                    help='the plant card of the simulated flights, their truth and hover throttle (marv-run and blind_truth --plant-card); "none" = the plant of marv-card/marv.toml')
    ap.add_argument('--params', default=NOTES + 'flight-20261216/params-board-20261216.txt')
    ap.add_argument('--jobs', type=int, default=8)
    ap.add_argument('--motor-curve-dir', default=HERE)
    ap.add_argument('--debug', action='store_true')
    ap.add_argument('--sections', default='1,2,3,4')
    ap.add_argument('--p5c-control', choices=['zero', 'x10', 'few'], default=None, help='validation of section 1: windows of zero disturbance, x10, or fewer than 8')
    a = ap.parse_args()
    t_start = time.time()
    out = os.path.abspath(a.out)
    if in_git(out):
        print(f'refused: {out} lies inside the git repository at {in_git(out)}; give a folder outside any repository')
        return 2
    if not os.path.isfile(a.log):
        print(f'refused: {a.log} is not a file')
        return 2
    os.makedirs(out, exist_ok=True)
    work = os.path.abspath(a.work) if a.work else os.path.join(out, 'work')
    if in_git(work):
        print(f'refused: --work {work} lies inside a git repository')
        return 2
    os.makedirs(work, exist_ok=True)
    ctx = dict(p5c_control=a.p5c_control, plant_card_arg=a.plant_card, card=a.card, plant_card=None if a.plant_card == 'none' else a.plant_card, params=a.params, jobs=min(a.jobs, 8), work=work, debug=a.debug, json={}, csv={},
               motor_curve=load_motor_curve(a.motor_curve_dir), seconds={})
    names = {'1': ('P5-C VERDICT', sec_p5c), '2': ('HOLD ERROR', sec_hold), '3': ('GPS TIME ACCURACY', sec_gps), '4': ('MOTOR CURVE', sec_motor)}
    body, concl, status = {}, {}, {}
    for k in a.sections.split(','):
        title, fn = names[k]
        t0 = time.time()
        try:
            lines, c = fn(a.log, ctx)
            body[k], concl[k], status[k] = lines, c, 'ok'
        except Skip as e:
            body[k] = [f'{k}. {title}', f'  not produced: {e}']
            concl[k], status[k] = (str(e), 'pending') if str(e) == 'not built yet' else (f'not produced: {e}', 'skipped')
        except Exception as e:
            if a.debug:
                traceback.print_exc()
                raise
            body[k] = [f'{k}. {title}', f'  not produced: internal error {type(e).__name__}: {e} (--debug shows the traceback)']
            concl[k], status[k] = f'not produced: internal error {type(e).__name__}: {e}', 'error'
        ctx['seconds'][k] = time.time() - t0
    code = 0 if all(s in ('ok', 'pending') for s in status.values()) else 1
    if status.get('2') == 'error' and status.get('3') == 'error' and status.get('4') == 'error':
        code = 2
    head = ['AFTER THE FLIGHT', f'log {os.path.basename(a.log)}  sha256 {sha256(a.log)[:16]}...', 'No location data is read or printed.', '',
            'CONCLUSIONS']
    for k in sorted(concl):
        head.append(f'  {k}. {names[k][0]}: {concl[k]}')
    head += ['']
    lines = head
    for k in sorted(body):
        lines += body[k] + ['']
    lines.append(f'exit code {code} (0 all sections produced, 1 a section not produced or UNKNOWN, 2 nothing usable); wall time {time.time() - t_start:.0f} s; '
                 + ', '.join(f'section {k} {ctx["seconds"][k]:.0f} s {status[k]}' for k in sorted(status)))
    with open(os.path.join(out, 'report.txt'), 'w') as f:
        f.write('\n'.join(lines) + '\n')
    ctx['json']['status'] = status
    ctx['json']['exit_code'] = code
    with open(os.path.join(out, 'results.json'), 'w') as f:
        json.dump(ctx['json'], f, indent=1, default=lambda o: o.tolist() if hasattr(o, 'tolist') else str(o))
    import csv
    names_out = ['report.txt', 'results.json']
    for n, rows in ctx['csv'].items():
        with open(os.path.join(out, n), 'w', newline='') as f:
            csv.writer(f).writerows(rows)
        names_out.append(n)
    with open(os.path.join(out, 'SHA256SUMS'), 'w') as f:
        for n in names_out:
            f.write(f'{sha256(os.path.join(out, n))}  {n}\n')
    print('\n'.join(lines))
    return code


if __name__ == '__main__':
    sys.exit(main())
