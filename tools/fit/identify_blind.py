#!/usr/bin/env python3
"""Blind test of the vehicle identifier (PN-1, PN-1b, PN-5): fly perturbed plants, hold the true values, score the identifier.

  python3 -I tools/fit/identify_blind.py --tolerance <file.toml | flight=file.toml> [--flights excite,excite-chirp] [--plants all] [--seeds 501-510]
                                         [--identifier "python3 -I tools/fit/identify.py"] [--work <dir>] [--csv <file>] [--keep]
  python3 -I tools/fit/identify_blind.py --truth            true values and Angle-mode hover throttle per plant, no flight
  python3 -I tools/fit/identify_blind.py --pulse-check      open-loop pulse test of the plant and sensor models against the formulas, and of the PN-5 up and down response
  python3 -I tools/fit/identify_blind.py --self-check --tolerance <file.toml>   three stand-in identifiers through the same pipeline

Run from the repository root with target/release/marv-run and target/release/examples/blind_truth built
(cargo build --release -p marv-sim --bin marv-run --example blind_truth).

What it does for every (flight, plant, seed): writes a scratch copy of the flight scenario (the hover throttle of that plant, the
payload table for the payload plant), runs marv-run with --point for the perturbed plant, takes the .BIN, strips what would reveal
the plant (the `point` MSG record and the simulator-only records TRU, ROT, GND, PIL unless --keep-sim-records), stores it under a
neutral name and calls the identifier as a subprocess with the log and the card only:
  <identifier> <log> --card <card> --json <out>
The identifier's JSON is read per axis (roll, pitch, yaw): b, tau, Td, tau_plus_Td, and g (a top-level "g", or "thrust"/"vertical" "g",
or a "g" under each axis), each a number or an object with "value" and "stderr".

Tolerance (TOML, given by whoever owns the PN-1 spread rule, never computed or stored here; --tolerance is repeatable: <flight>=FILE per flight type,
or one FILE with a [<flight>] table (e.g. [excite], [excite-chirp]) each holding the tables below, or one flat FILE for all). Each flight type is scored
on its own; raw error, tolerance and the PN-1 need (--need, tools/fit/blind-need.toml) are printed side by side. One table per quantity, one key per axis:
  [b]            roll = 0.10  pitch = 0.10  yaw = 0.10     relative: |estimate - true| / true
  [tau_plus_Td]  roll = 0.0027 ...                         seconds: |estimate - true|
  [g]            thrust = 0.10                              relative (key "thrust", "all" or an axis name)
A quantity with no entry (tau and Td alone) is printed and written to the CSV but not judged. PASS for a quantity on a plant needs
at least 9 of 10 seeds inside (ceil(0.9 N) for N seeds, --min-pass overrides); the gate is every judged quantity on every plant.
PN-5 (the gate): b and g are the plant's LOCAL motor response at each flight's own base point, never the whole-range ratio of PN-1b and never the
identifier's output. Per excitation run (EXC lines of marv-run, the start of the excitation): the base level of each motor is the median of its
commanded level (ROT records) and the pack voltage the mean of BAT over the last 0.2 s before the run; D per motor is the level change the allocator makes
for the run's amplitude (excite.rs amplitude_any x the scenario's [excite] scale, MIX of the card, the card line and the card thrust coefficient); the plant's
motor model (blind_truth response, plant.rs motor curve and (V/15.4)^0.826) gives r(D) = [w(L+D,V)^2 - w(L,V)^2] / [w_c(L+D)^2 - w_c(L)^2]; r_up = r(+D),
r_dn = r(-D), each averaged over the four motors. b_true = s (J^-1)_ii mean(r_up, r_dn) and g_true = (s/m) mean(r_up, r_dn), the mean over the runs of that axis
(thrust runs for g); the up-going and down-going values are reported apart and the identifier's error is given against each of the three (CSV columns).
The plant thrust x0.8 is flown and scored but is not gated. --pulse-check confirms it by open-loop steps of the plant at each plant's hover level.
PN-1b values, still used for tau, Td and as the base of the above: b = s (J^-1)_ii (s the thrust scale, J the composite inertia of payload.rs
compose x the inertia scale), tau = the lag (--point sets both time constants; the card's mean of 0.045 and 0.060 otherwise),
g = s / m, and Td = 312.5 us + the IMU latency in whole IMU periods, derived from the simulator's loop (marv-run.rs):
  a flight step stamped T (a multiple of IMU_PERIOD_US 1250 us, sensors.rs:9, marv-run.rs:1631 and 1756) leaves its motor command in
  `newest`; the motor levels are latched only when k % ESC_TICKS == 0, every 1000 us (marv-run.rs:46-47, 1538-1539); so the command
  acts after (-T) mod 1000 us = 0, 750, 500, 250 us for T = 0, 1250, 2500, 3750 (period 5000 us), mean 375 us; plant.step then moves
  the rotors by the exact exponential over the 125 us tick and takes the torque from the speeds at the END of the tick (plant.rs:130-142,
  marv-run.rs:1606), which leads a continuous model by half a tick, 62.5 us; the gyro is the truth rate at the end of the tick with
  `latency_ticks` whole periods of delay (sensors.rs:41, 49, 67-71), 0 for the card's latency 0. Td = 375 - 62.5 = 312.5 us.
  --td-convention sample adds half a DMD period (625 us), for an identifier that treats DMD as samples of a continuous signal.
--pulse-check confirms b, g and Td on every plant without a controller (marv-sim/examples/blind_truth.rs).
Raw errors of every run are printed and written to the CSV. A BIN is deleted as soon as its run is scored unless --keep.
"""
import argparse
import concurrent.futures as cf
import csv
import json
import math
import os
import random
import re
import shlex
import shutil
import subprocess
import sys
import tempfile
import time
import tomllib
from pathlib import Path

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import dflog

ROOT = Path(__file__).resolve().parent.parent.parent
AXES = ('roll', 'pitch', 'yaw')
SIM_RECORDS = ('TRU', 'ROT', 'GND', 'PIL')
DEFAULT_FLIGHTS = 'excite,excite-chirp'
DEFAULT_RUN_FLAGS = '--estimator eskf3 --controller pid --preroll 2.0'
PLANTS = [
    dict(name='nominal', point=None, payload=False),
    dict(name='inertia-0.75', point='1.0,0.75,-', payload=False),
    dict(name='inertia-1.25', point='1.0,1.25,-', payload=False),
    dict(name='lag-0.030', point='1.0,1.0,0.030', payload=False),
    dict(name='lag-0.060', point='1.0,1.0,0.060', payload=False),
    dict(name='thrust-0.7', point='0.7,1.0,-', payload=False),
    dict(name='thrust-1.3', point='1.3,1.0,-', payload=False),
    dict(name='payload-heavy-rig', point=None, payload=True),
    dict(name='thrust-0.8', point='0.8,1.0,-', payload=False, gated=False),
]
PAYLOAD_SOURCE = 'scenarios/heavy-rig.toml'
WEIGHT_REF_SOURCE = '../MARV-V2-firmware/crates/fw-flight/src/hover_ref.rs'
EXCITE_SOURCE = '../MARV-V2-firmware/crates/fw-flight/src/flight_critical/core_loop/excite.rs'
BASE_WINDOW_S = 0.2
MIX_COLUMN = {'thrust': 0, 'roll': 1, 'pitch': 2, 'yaw': 3}
TD_SAMPLE_EXTRA_US = None


def die(text, code=2):
    print(f'identify_blind: {text}', file=sys.stderr)
    sys.exit(code)


def src_const(path, name):
    m = re.search(rf'const {name}: u64 = (\d+);', (ROOT / path).read_text())
    if not m:
        die(f'{path}: const {name} not found, the delay derivation must be redone')
    return int(m.group(1))


def timing():
    tick = src_const('marv-sim/src/bin/marv-run.rs', 'TICK_US')
    esc = src_const('marv-sim/src/bin/marv-run.rs', 'ESC_TICKS')
    imu = src_const('marv-sim/src/sensors.rs', 'IMU_PERIOD_US')
    return tick, esc, imu


def load_card():
    return tomllib.loads((ROOT / 'marv-card/marv.toml').read_text())


def compose(mass, inertia, items, scale=1.0):
    """marv-sim/src/payload.rs compose: composite mass, centre and inertia about the new centre of mass."""
    base = mass * scale
    total = base + sum(i['mass_kg'] for i in items)
    com = np.zeros(3)
    for i in items:
        com += i['mass_kg'] * np.array(i['position_frd_m'])
    com /= total
    j = np.array(inertia) * scale

    def shift(d):
        return (d @ d) * np.eye(3) - np.outer(d, d)

    j = j + base * shift(-com)
    for i in items:
        d = np.array(i['position_frd_m']) - com
        j = j + i['mass_kg'] * shift(d)
        if i.get('inertia_kg_m2') is not None:
            j = j + np.array(i['inertia_kg_m2'])
    return total, j


def payload_items():
    root = tomllib.loads((ROOT / PAYLOAD_SOURCE).read_text())
    return root['plant']['item']


def parse_point(text):
    if text is None:
        return 1.0, 1.0, None
    kf, jn, lag = [p.strip() for p in text.split(',')]
    return float(kf), float(jn), (None if lag == '-' else float(lag))


def plant_mass(card, plant_card=None):
    """The card's mass, or the plant card's when one is given (the plant card is laid over mass and motor curve only)."""
    if plant_card:
        over = tomllib.loads(Path(plant_card).read_text())
        if 'mass' in over and 'mass' in over['mass']:
            return over['mass']['mass']['v']
    return card['mass']['mass']['v']


def true_values(plant, card, convention='step', plant_card=None):
    """PN-1b: b = (kF_true/kF_card) (J^-1)_ii (yaw also x K_M ratio, 1 here), tau = mean(up, down), g = (kF_true/kF_card)/m_true."""
    tick, esc, imu = timing()
    kf, jscale, lag = parse_point(plant['point'])
    mass = plant_mass(card, plant_card)
    inertia = card['mass']['inertia']['v']
    items = payload_items() if plant['payload'] else []
    m, j = compose(mass, inertia, items)
    j = j * jscale
    jinv = np.linalg.inv(j)
    prop = card['propulsion']
    up, down = prop['time_constant_up']['v'], prop['time_constant_down']['v']
    tau = lag if lag is not None else 0.5 * (up + down)
    lcm = esc * tick * (imu // math.gcd(esc * tick, imu))
    waits = [(-(n * imu)) % (esc * tick) for n in range(lcm // imu)]
    td_us = sum(waits) / len(waits) - tick / 2
    latency = card['imu1']['latency']['v']
    td_us += round(latency * 1e6 / imu) * imu
    if convention == 'sample':
        td_us += imu / 2
    td = td_us * 1e-6
    out = {'b': {a: kf * jinv[i, i] for i, a in enumerate(AXES)}, 'tau': {a: tau for a in AXES},
           'Td': {a: td for a in AXES}, 'tau_plus_Td': {a: tau + td for a in AXES}, 'g': kf / m}
    out['mass'] = m
    out['inertia_diag_inverse'] = [1.0 / j[i, i] for i in range(3)]
    out['inertia_inverse'] = jinv
    out['kf'] = kf
    out['waits_us'] = waits
    return out


def weight_ref_n(card):
    text = (ROOT / WEIGHT_REF_SOURCE).read_text()
    m = re.search(r'pub const DEFAULT: Settings = Settings \{\s*ref_n: ([0-9_.]+)', text)
    return float(m.group(1).replace('_', '')) if m else card['mass']['mass']['v'] * 9.80665


def amplitude_of(axis, wave):
    """The firmware's excitation amplitude (N m, thrust in N), read from excite.rs amplitude_any, never copied by hand."""
    text = (ROOT / EXCITE_SOURCE).read_text()
    body = re.search(r'pub fn amplitude_any\(.*?\n\}', text, re.S)
    if not body:
        die(f'{EXCITE_SOURCE}: amplitude_any not found, PN-5 amplitudes must be redone')
    arms = re.findall(r'\(AXIS_(\w+), (\w+)\) => ([0-9.]+),', body.group(0))
    want = 'WAVE_DOUBLET' if wave == 'doublet' else '_'
    for ax, w, v in arms:
        if ax.lower() == axis and w == want:
            return float(v)
    for ax, w, v in arms:
        if ax.lower() == axis and w == '_':
            return float(v)
    die(f'amplitude_any has no arm for axis {axis} wave {wave}')


def card_mix(card):
    """marv-card/build.rs: per-motor thrust = MIX [T, tx, ty, tz]; rows by DShot line."""
    by_line = [None] * 4
    for name in ('front_right', 'rear_right', 'front_left', 'rear_left'):
        m = card['motors'][name]
        by_line[m['dshot_line']] = (card['rotor_position'][name]['v'], 1.0 if m['spin'] == 'ccw' else -1.0)
    km = card['propulsion']['moment_coefficient']['v']
    mat = np.array([[1.0] * 4, [-p[1] for p, _ in by_line], [p[0] for p, _ in by_line], [s * km for _, s in by_line]])
    return np.linalg.inv(mat)


def asked_levels(card, base, axis, wave, scale):
    """D per motor: the level change the allocator makes from the base level for the run's amplitude (card thrust coefficient, card line)."""
    p = card['propulsion']
    kf, w0, wmax, lo, hi = p['thrust_coefficient']['v'], p['speed_at_level_min']['v'], p['max_rotor_speed']['v'], p['level_min']['v'], p['level_max']['v']
    d_thrust = card_mix(card)[:, MIX_COLUMN[axis]] * amplitude_of(axis, wave) * scale
    wc = w0 + (np.asarray(base) - lo) / (hi - lo) * (wmax - w0)
    w_new = np.sqrt((kf * wc ** 2 + np.abs(d_thrust)) / kf)
    return lo + (w_new - w0) / (wmax - w0) * (hi - lo) - np.asarray(base)


def response_of(example, scen, point, base, step, volts, volts_after=None, plant_card=None):
    """The plant's motor model (blind_truth response): r_up and r_dn per motor, PN-5."""
    cmd = [str(example), 'response', '--scenario', str(scen), '--base', ','.join(f'{x:.6f}' for x in base),
           '--step', ','.join(f'{x:.6f}' for x in step),
           '--volts', f'{volts:.6f}' + ('' if volts_after is None else f',{volts_after:.6f}')]
    if point:
        cmd += ['--point', point]
    if plant_card:
        cmd += ['--plant-card', str(plant_card)]
    r = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True)
    rows = re.findall(r'^r (\d) (\S+) (\S+)$', r.stdout, re.M)
    chk = re.search(r'formula_vs_plant_max_rel_diff (\S+)', r.stdout)
    if len(rows) != 4 or not chk:
        die(f'blind_truth response failed: {r.stderr.strip() or r.stdout.strip()}')
    return np.array([float(x[1]) for x in rows]), np.array([float(x[2]) for x in rows]), float(chk.group(1))


def run_truths(raw, runs, card, plant, example, scen, scale, plant_card=None):
    """PN-5 per run: base levels (median of the last 0.2 s before the excitation, per motor), pack voltage over the same window,
    r_up and r_dn of the four motors, from the simulator's ROT and BAT records and the plant's motor model."""
    d = dflog.arrays(str(raw))
    rot, bat = d['ROT'], d['BAT']
    out = []
    for r in runs:
        start = r['from_s']
        sel = (rot['TimeUS'] * 1e-6 >= start - BASE_WINDOW_S) & (rot['TimeUS'] * 1e-6 < start)
        base = np.array([np.median(rot[f'L{i}'][sel]) for i in range(4)])
        sb = (bat['TimeUS'] * 1e-6 >= start - BASE_WINDOW_S) & (bat['TimeUS'] * 1e-6 < start)
        volts = float(np.mean(bat['Volt'][sb])) if sb.any() else float(bat['Volt'][bat['TimeUS'] * 1e-6 < start][-1])
        step = asked_levels(card, base, r['axis'], r['wave'], scale)
        up, dn, chk = response_of(example, scen, plant['point'], base, step, volts, plant_card=plant_card)
        out.append(dict(axis=r['axis'], base=base, volts=volts, step=step, r_up=float(up.mean()), r_dn=float(dn.mean()), formula_check=chk,
                        n_base=int(sel.sum())))
    return out


def local_truth(runs, t):
    """Per axis (and thrust for g), the mean over the runs of r_up, r_dn and the b and g they give: b = (s/J_ii) r, g = (s/m) r (PN-5)."""
    res = {}
    for key in ('roll', 'pitch', 'yaw', 'thrust'):
        sel = [r for r in runs if r['axis'] == key]
        if not sel:
            continue
        base = t['g'] if key == 'thrust' else t['b'][key]
        up, dn = float(np.mean([r['r_up'] for r in sel])), float(np.mean([r['r_dn'] for r in sel]))
        res[key] = dict(r_up=up, r_dn=dn, true_up=base * up, true_dn=base * dn, true=base * 0.5 * (up + dn), runs=len(sel),
                        base=np.mean([r['base'] for r in sel], axis=0), volts=float(np.mean([r['volts'] for r in sel])))
    return res


def scenario_info(path):
    root = tomllib.loads(Path(path).read_text())
    rows = root['rc']['script']
    on = [r['t_s'] for r in rows if r.get('excite')]
    rising = sum(1 for a, b in zip([False] + [bool(r.get('excite')) for r in rows[:-1]], rows) if not a and b.get('excite'))
    start = min(on) if on else 2.0
    end = max(r['t_s'] for r in rows) if on else root['scenario']['duration_s']
    return dict(start=start, end=end, rising=rising, name=root['scenario']['name'])


def scenario_text(flight_path, plant, factor):
    text = Path(flight_path).read_text()
    if plant['payload']:
        if re.search(r'^\[plant\]', text, re.M):
            die(f'{flight_path}: already has a [plant] table')
        text += '\n[plant]\n'
        for item in payload_items():
            text += '[[plant.item]]\n'
            for k, v in item.items():
                text += f'{k} = {json.dumps(v)}\n'
    if factor != 1.0:
        def scale(m):
            v = float(m.group(2))
            return f'{m.group(1)}{v * factor:.4f}' if v > 0 else m.group(0)
        text = re.sub(r'(throttle\s*=\s*)([0-9.]+)', scale, text)
    return text


def tool(path_text, what):
    p = (ROOT / path_text) if not os.path.isabs(path_text) else Path(path_text)
    if not p.is_file():
        die(f'{p} is missing: cargo build --release -p marv-sim --bin marv-run --example blind_truth ({what})')
    return p


def hover_probe(example, scen, point, window, level=None, plant_card=None):
    cmd = [str(example), 'hover', '--scenario', str(scen), '--from-s', str(window[0]), '--to-s', str(window[1])]
    if point:
        cmd += ['--point', point]
    if level is not None:
        cmd += ['--level', str(level)]
    if plant_card:
        cmd += ['--plant-card', str(plant_card)]
    r = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True)
    m = re.search(r'hover level (\d+) ratio_from (\S+) ratio_mid (\S+) ratio_to (\S+) pack_v_mid (\S+) speed_ratio_mid (\S+)', r.stdout)
    if not m:
        die(f'blind_truth hover failed: {r.stderr.strip() or r.stdout.strip()}')
    return dict(level=int(m.group(1)), r_from=float(m.group(2)), r_mid=float(m.group(3)), r_to=float(m.group(4)),
                v_mid=float(m.group(5)), c=float(m.group(6)))


def level_of_throttle(throttle, card, w_ref):
    """The firmware's Angle-mode thrust = 2 throttle W_ref, the allocator's level of a quarter of it (alloc.rs level())."""
    prop = card['propulsion']
    k, w0, wmax = prop['thrust_coefficient']['v'], prop['speed_at_level_min']['v'], prop['max_rotor_speed']['v']
    w = math.sqrt(2.0 * throttle * w_ref / 4.0 / k)
    return round(1 + (w - w0) / (wmax - w0) * (prop['level_max']['v'] - prop['level_min']['v']))


class Hover:
    """The Angle-mode hover throttle of every plant: throttle = nominal scenario throttle x f,
    f = [ (m / m_card) / (s c^2) ] / [ 1 / c_nom^2 ], m the plant's mass, s its thrust scale, c = plant rotor speed / card line speed
    at the hover level at the middle of the excitation window (pack sag included, from the library's plant model)."""

    shared = {}

    def __init__(self, card, example, work, plant_card=None):
        self.card, self.example, self.work, self.cache = card, example, Path(work), (Hover.shared if not plant_card else {})
        self.plant_card = plant_card
        self.w_ref = weight_ref_n(card)

    def probe_scenario(self, plant, flight_path):
        p = self.work / f'probe-{plant["name"]}-{Path(flight_path).stem}.toml'
        p.write_text(scenario_text(flight_path, plant, 1.0))
        return p

    def factor(self, plant, flight_path):
        key = (plant['name'], str(flight_path))
        if key in self.cache:
            return self.cache[key]
        info = scenario_info(flight_path)
        window = (info['start'], info['end'])
        nom = [p for p in PLANTS if p['name'] == 'nominal'][0]
        h_nom = self.cache.get(('probe', 'nominal', str(flight_path)))
        if h_nom is None:
            h_nom = hover_probe(self.example, self.probe_scenario(nom, flight_path), None, window)
            self.cache[('probe', 'nominal', str(flight_path))] = h_nom
        t = true_values(plant, self.card, plant_card=self.plant_card)
        h = hover_probe(self.example, self.probe_scenario(plant, flight_path), plant['point'], window, plant_card=self.plant_card)
        m_ratio = t['mass'] / self.card['mass']['mass']['v']
        f = (m_ratio / (t['kf'] * h['c'] ** 2)) / (1.0 / h_nom['c'] ** 2)
        scn = tomllib.loads(Path(flight_path).read_text())['rc']['script']
        thr0 = max(r['throttle'] for r in scn)
        thr = thr0 * f
        level = level_of_throttle(thr, self.card, self.w_ref)
        check = hover_probe(self.example, self.probe_scenario(plant, flight_path), plant['point'], window, level, plant_card=self.plant_card)
        res = dict(factor=f, throttle=thr, c=h['c'], v_mid=h['v_mid'], level_balanced=h['level'], level_used=level,
                   check=check, thr0=thr0, window=window, m_ratio=m_ratio)
        self.cache[key] = res
        return res


def strip_log(src, dst, keep_sim=False):
    d = Path(src).read_bytes()
    fmts = {128: (89, 'FMT')}
    out = bytearray()
    i, dropped = 0, {'point': 0, 'sim': 0}
    while i < len(d):
        if i + 3 <= len(d) and d[i] == 0xA3 and d[i + 1] == 0x95 and d[i + 2] in fmts and i + fmts[d[i + 2]][0] <= len(d):
            t = d[i + 2]
            ln, name = fmts[t]
            rec = d[i:i + ln]
            if t == 128:
                fmts[rec[3]] = (rec[4], rec[5:9].rstrip(b'\0').decode())
                name = fmts[rec[3]][1]
                if name in SIM_RECORDS and not keep_sim:
                    dropped['sim'] += 1
                    i += ln
                    continue
            elif name == 'MSG' and rec[11:].split(b'\0')[0].startswith(b'point '):
                dropped['point'] += 1
                i += ln
                continue
            elif name in SIM_RECORDS and not keep_sim:
                dropped['sim'] += 1
                i += ln
                continue
            out += rec
            i += ln
        else:
            out.append(d[i])
            i += 1
    Path(dst).write_bytes(bytes(out))
    return dropped


def left_air(raw):
    d = dflog.arrays(str(raw))
    if 'TRU' not in d:
        return None
    tru = d['TRU']
    cos_tilt = 1.0 - 2.0 * (tru['Q2'] ** 2 + tru['Q3'] ** 2)
    return dict(min_cos_tilt=float(cos_tilt.min()), max_alt_dev_m=float(np.abs(tru['PD'] - tru['PD'][0]).max()),
                max_horizontal_m=float(np.hypot(tru['PN'], tru['PE']).max()))


def parse_flight_output(text, expected_runs):
    res = re.search(r'RESULT: (\w+)', text)
    runs = re.findall(r'^EXC run (\d+) axis (\w+) wave (\w+) end (\d+) from \S+ s to \S+ s steps \d+ start_tilt_deg \S+ '
                      r'peak_tilt_deg (\S+) peak_rate_deg_per_s \S+ peak_heading_deg \S+ motor_level_min (\d+) motor_level_max (\d+)', text, re.M)
    refusals = re.search(r'records EXC \d+: (\d+) runs, (\d+) refusals', text)
    flags = []
    if not res:
        flags.append('marv-run produced no verdict')
    if expected_runs and len(runs) != expected_runs:
        flags.append(f'{len(runs)} excitation runs of {expected_runs}')
    for r in runs:
        if int(r[3]) != 2:
            flags.append(f'run {r[0]} ({r[1]}) ended with code {r[3]}')
    if refusals and int(refusals.group(2)):
        flags.append(f'{refusals.group(2)} refusals')
    timed = [dict(axis=m[1], wave=m[2], from_s=float(m[4]), to_s=float(m[5])) for m in re.findall(
        r'^EXC run (\d+) axis (\w+) wave (\w+) end (\d+) from (\S+) s to (\S+) s', text, re.M)]
    return dict(verdict=res.group(1) if res else 'NONE', flags=flags, runs=timed,
                peak_tilt=max([float(r[4]) for r in runs], default=float('nan')),
                motor_min=min([int(r[5]) for r in runs], default=-1), motor_max=max([int(r[6]) for r in runs], default=-1))


def number(x):
    if isinstance(x, dict):
        x = x.get('value')
    if isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x):
        return None
    return float(x)


def stderr_of(x):
    return number(x.get('stderr', x.get('se'))) if isinstance(x, dict) else None


def read_estimate(j):
    """{'b.roll': (value, stderr), ..., 'g': (value, stderr)} from the identifier's JSON; missing entries are absent."""
    root = j.get('axes', j) if isinstance(j, dict) else {}
    est = {}
    for a in AXES:
        node = root.get(a, {}) if isinstance(root.get(a), dict) else {}
        for q in ('b', 'tau', 'Td', 'tau_plus_Td'):
            x = node.get(q, node.get('tau_td') if q == 'tau_plus_Td' else None)  # tau_td: identify.py's name
            v = number(x)
            if v is not None:
                est[f'{q}.{a}'] = (v, stderr_of(x))
    for where in (root.get('g'), (root.get('thrust') or {}).get('g'), (root.get('vertical') or {}).get('g'), (root.get('z') or {}).get('g')):
        v = number(where)
        if v is not None:
            est['g'] = (v, stderr_of(where))
            break
    else:
        per = {a: root.get(a, {}).get('g') for a in AXES if isinstance(root.get(a), dict)}
        for a, node in per.items():
            v = number(node)
            if v is not None:
                est[f'g.{a}'] = (v, stderr_of(node))
    return est


def true_of(name, t):
    q, _, a = name.partition('.')
    return t['g'] if q == 'g' else t[q][a]


def kind_of(name):
    return 'rel' if name.split('.')[0] in ('b', 'g') else 'abs'


def tolerance_of(tol, name):
    q, _, a = name.partition('.')
    table = tol.get(q)
    if not table:
        return None
    if q == 'g':
        for k in ([a] if a else []) + ['thrust', 'all', 'g']:
            if k in table:
                return float(table[k])
        return None
    return float(table[a]) if a in table else None


def error_of(name, est, t):
    true = true_of(name, t)
    return (est - true) / true if kind_of(name) == 'rel' else est - true


class TolSet:
    def __init__(self, specs, need):
        self.per_flight, self.shared, self.need = {}, [], need
        for s in specs:
            name, sep, path = s.partition('=')
            if not sep or '/' in name or name.endswith('.toml'):
                self.shared.append(tomllib.loads(Path(s).read_text()))
            else:
                self.per_flight[name] = tomllib.loads(Path(path).read_text())

    def for_flight(self, flight):
        if flight in self.per_flight:
            return self.per_flight[flight]
        for doc in self.shared:
            if isinstance(doc.get(flight), dict):
                return doc[flight]
        for doc in self.shared:
            if any(k in doc for k in ('b', 'tau_plus_Td', 'g')):
                return doc
        die(f'no tolerance for flight {flight}: give --tolerance {flight}=<file> or a file with a [{flight}] table')


def row_truth(row, ctx):
    """PN-5 truth of one flight: b and g are the plant's local response at the run's own base point (mean of up and down), the rest PN-1b."""
    t = dict(ctx['truth'][row['plant']])
    loc = row.get('local') or {}
    nan = float('nan')
    t['b'] = {a: loc[a]['true'] if a in loc else nan for a in AXES}
    t['g'] = loc['thrust']['true'] if 'thrust' in loc else nan
    t['b_up'] = {a: loc[a]['true_up'] if a in loc else nan for a in AXES}
    t['b_dn'] = {a: loc[a]['true_dn'] if a in loc else nan for a in AXES}
    t['g_up'] = loc['thrust']['true_up'] if 'thrust' in loc else nan
    t['g_dn'] = loc['thrust']['true_dn'] if 'thrust' in loc else nan
    return t


def is_gated(plant_name):
    return all(p.get('gated', True) for p in PLANTS if p['name'] == plant_name)


QUANTITIES = ['b.roll', 'b.pitch', 'b.yaw', 'tau_plus_Td.roll', 'tau_plus_Td.pitch', 'tau_plus_Td.yaw', 'g',
              'tau.roll', 'tau.pitch', 'tau.yaw', 'Td.roll', 'Td.pitch', 'Td.yaw']


class SubprocessIdentifier:
    def __init__(self, command, card, timeout):
        self.command, self.card, self.timeout = shlex.split(command), card, timeout

    def __call__(self, log, out, truth):
        cmd = self.command + [str(log), '--card', str(self.card), '--json', str(out)]
        env = {'PATH': os.environ.get('PATH', ''), 'LANG': 'C.UTF-8'}
        try:
            r = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True, timeout=self.timeout, env=env)
        except subprocess.TimeoutExpired:
            return None, f'identifier timed out after {self.timeout} s'
        if r.returncode != 0:
            return None, f'identifier exit {r.returncode}: {(r.stderr.strip() or r.stdout.strip())[-200:]}'
        try:
            return json.loads(Path(out).read_text()), ''
        except (OSError, ValueError) as e:
            return None, f'identifier json unreadable: {e}'


class CallbackIdentifier:
    def __init__(self, fn):
        self.fn = fn

    def __call__(self, log, out, truth):
        Path(out).write_text(json.dumps(self.fn(truth)))
        return json.loads(Path(out).read_text()), ''


def json_of(values):
    out = {a: {q: {'value': values[q][a], 'stderr': 0.0} for q in ('b', 'tau', 'Td', 'tau_plus_Td')} for a in AXES}
    out['thrust'] = {'g': {'value': values['g'], 'stderr': 0.0}}
    return out


def fly_and_score(job, ctx):
    flight, plant, seed, run_id, scen = job
    t0 = time.time()
    raw = ctx['work'] / 'raw' / f'x{run_id}.BIN'
    log = ctx['work'] / 'logs' / f'{run_id}.BIN'
    cmd = [str(ctx['bin']), '--card', str(ctx['card_path']), '--env', str(ctx['env_path']), '--seed', str(seed),
           '--scenario', str(scen), '--out', str(raw)] + shlex.split(ctx['run_flags'])
    if plant['point']:
        cmd += ['--point', plant['point']]
    r = subprocess.run(['nice'] + cmd, cwd=ROOT, capture_output=True, text=True)
    info = parse_flight_output(r.stdout + r.stderr, ctx['expected'][flight])
    row = dict(flight=flight, plant=plant['name'], seed=seed, run_id=run_id, flags=list(info['flags']), verdict=info['verdict'],
               peak_tilt=info['peak_tilt'], motor_min=info['motor_min'], motor_max=info['motor_max'], est={}, error='', bytes=0)
    if not raw.is_file():
        row['flags'].append('no log written')
        row['error'] = (r.stderr.strip() or r.stdout.strip())[:200]
        return row
    row['bytes'] = raw.stat().st_size
    info_s = scenario_info(scen)
    scale = tomllib.loads(Path(scen).read_text()).get('excite', {}).get('scale', 1.0)
    row['local_runs'] = run_truths(raw, info['runs'], ctx['card'], plant, ctx['example'], scen, scale)
    row['local'] = local_truth(row['local_runs'], ctx['truth'][plant['name']])
    if ctx['identifier'] is None:
        raw.unlink(missing_ok=True)
        return row
    try:
        air = left_air(raw)
        row['air'] = air
        if air and (air['min_cos_tilt'] < 0.5 or air['max_alt_dev_m'] > 30.0):
            row['flags'].append(f'left the air: min cos tilt {air["min_cos_tilt"]:.2f}, altitude change {air["max_alt_dev_m"]:.1f} m')
        row['dropped'] = strip_log(raw, log, ctx['keep_sim'])
    finally:
        if not ctx['keep']:
            raw.unlink(missing_ok=True)
    if row['flags'] and ctx['skip_flagged']:
        log.unlink(missing_ok=True)
        row['skipped'] = True
        return row
    out = ctx['work'] / 'est' / f'{run_id}.json'
    try:
        parsed, err = ctx['identifier'](log, out, row_truth(row, ctx))
    finally:
        if not ctx['keep']:
            log.unlink(missing_ok=True)
    if parsed is None:
        row['error'] = err
    else:
        row['est'] = read_estimate(parsed)
    row['seconds'] = time.time() - t0
    return row


def local_of(row, n):
    loc = row.get('local') or {}
    return loc.get('thrust') if n.split('.')[0] == 'g' else loc.get(n.partition('.')[2])


def score(rows, ctx, tol):
    """Per row, per quantity: true, estimate, error, tolerance, hit, and the PN-5 up/down detail. Returns csv rows and the verdict tables."""
    csv_rows, summary = [], {}
    for row in rows:
        t = row_truth(row, ctx)
        lag = parse_point([p for p in PLANTS if p['name'] == row['plant']][0]['point'])[2]
        up_down = [lag, lag] if lag is not None else [ctx['card']['propulsion']['time_constant_up']['v'], ctx['card']['propulsion']['time_constant_down']['v']]
        names = list(QUANTITIES)
        if 'g' not in row['est'] and any(k.startswith('g.') for k in row['est']):
            names = [n for n in names if n != 'g'] + [f'g.{a}' for a in AXES]
        for n in names:
            e = row['est'].get(n)
            tol_n = tolerance_of(tol.for_flight(row['flight']), n)
            need_n = tolerance_of(tol.need, n)
            true = true_of(n, t)
            err = error_of(n, e[0], t) if e else None
            hit = (err is not None and abs(err) <= tol_n) if tol_n is not None else None
            detail = dict(base_levels='', volts='', r_up='', r_dn='', true_up='', true_dn='', err_up='', err_dn='')
            q = n.split('.')[0]
            loc = local_of(row, n) if q in ('b', 'g') else None
            if loc:
                a = n.partition('.')[2]
                tu, td = (t['g_up'], t['g_dn']) if q == 'g' else (t['b_up'][a], t['b_dn'][a])
                detail = dict(base_levels=';'.join(f'{x:.1f}' for x in loc['base']), volts=f'{loc["volts"]:.4f}', r_up=loc['r_up'], r_dn=loc['r_dn'],
                              true_up=tu, true_dn=td, err_up=(e[0] - tu) / tu if e else '', err_dn=(e[0] - td) / td if e else '')
            csv_rows.append(dict(flight=row['flight'], plant=row['plant'], gated=int(is_gated(row['plant'])), seed=row['seed'], run_id=row['run_id'], quantity=n,
                                 kind=kind_of(n), true=true, estimate=e[0] if e else '', stderr=(e[1] if e and e[1] is not None else ''),
                                 error=err if err is not None else '', tolerance=tol_n if tol_n is not None else '', need=need_n if need_n is not None else '',
                                 hit='' if hit is None else int(hit), **detail, tau_up_s=up_down[0], tau_dn_s=up_down[1],
                                 flags=';'.join(row['flags']), skipped=int(bool(row.get('skipped')))))
            if tol_n is not None and not row.get('skipped'):
                s = summary.setdefault((row['flight'], row['plant'], n), dict(hits=0, n=0, worst=0.0, tol=tol_n, need=need_n, sum=0.0, gated=is_gated(row['plant'])))
                s['n'] += 1
                s['hits'] += int(bool(hit))
                if err is None or not math.isfinite(err):
                    s['worst'] = float('inf')
                else:
                    s['worst'] = max(s['worst'], abs(err))
                    s['sum'] += err
    return csv_rows, summary


def fmt_err(name, err):
    if err is None:
        return '   n/a'
    return f'{err * 100:+6.1f}%' if kind_of(name) == 'rel' else f'{err * 1e3:+6.2f}ms'


def print_raw(rows, ctx, tol):
    cols = ['b.roll', 'b.pitch', 'b.yaw', 'tau_plus_Td.roll', 'tau_plus_Td.pitch', 'tau_plus_Td.yaw', 'g', 'tau.roll', 'Td.roll']
    for flight in dict.fromkeys(r['flight'] for r in rows):
        print(f'\nRaw errors against the PN-5 truth (mean of up and down), flight {flight} (b and g relative, times in ms; * = outside its tolerance, - = not judged; plants marked (ng) are not gated):')
        print(f'{"plant":18s} {"seed":>4s} ' + ' '.join(f'{c:>12s}' for c in cols) + '  flags')
        for label, src in (('tolerance', tol.for_flight(flight)), ('need (PN-1)', tol.need)):
            vals = [tolerance_of(src, c) for c in cols]
            print(f'{label:23s} ' + ' '.join(f'{"-" if v is None else (f"{v * 100:.1f}%" if kind_of(c) == "rel" else f"{v * 1e3:.2f}ms"):>12s}' for c, v in zip(cols, vals)))
        for r in [x for x in rows if x['flight'] == flight]:
            t = row_truth(r, ctx)
            cells = []
            for c in cols:
                g_name = c
                if c == 'g' and 'g' not in r['est']:
                    g_name = next((k for k in r['est'] if k.startswith('g.')), 'g')
                e = r['est'].get(g_name)
                err = error_of(g_name, e[0], t) if e else None
                tol_c = tolerance_of(tol.for_flight(flight), c)
                mark = '-' if tol_c is None else ('*' if err is None or not abs(err) <= tol_c else ' ')
                cells.append(f'{fmt_err(c, err):>11s}{mark}')
            tail = ('SKIPPED ' if r.get('skipped') else '') + ';'.join(r['flags']) + (' ' + r['error'] if r['error'] else '')
            name = r['plant'] + ('' if is_gated(r['plant']) else ' (ng)')
            print(f'{name:18s} {r["seed"]:4d} ' + ' '.join(cells) + '  ' + tail)


def need_hits(n, min_pass):
    return min_pass if min_pass else math.ceil(0.9 * n)


def print_summary(summary, min_pass, title=''):
    gate = True
    print(f'\n{title}Per plant and quantity (hits = seeds inside the tolerance; mean and worst are raw errors; plants marked (not gated) are excluded from the gate):')
    for flight in dict.fromkeys(k[0] for k in summary):
        print(f'flight {flight}')
        for plant in dict.fromkeys(k[1] for k in summary if k[0] == flight):
            parts = []
            for (f, p, q), s in summary.items():
                if f == flight and p == plant:
                    ok = s['hits'] >= need_hits(s['n'], min_pass)
                    gate &= ok or not s['gated']
                    fm = (lambda v: '-' if v is None else (f'{v * 100:.1f}%' if kind_of(q) == 'rel' else f'{v * 1e3:.2f}ms'))
                    mean = fm(s['sum'] / s['n']) if s['n'] and math.isfinite(s['sum']) else 'n/a'
                    mean = ('+' if mean[0] != '-' and mean != 'n/a' and s['sum'] >= 0 else '') + mean if mean != 'n/a' else mean
                    parts.append(f'{q} {s["hits"]}/{s["n"]} {"PASS" if ok else "FAIL"} (mean {mean}, worst {fm(s["worst"])}, tol {fm(s["tol"])}, need {fm(s["need"])})')
            print(f'  {plant + ("" if is_gated(plant) else " (not gated)"):30s} ' + '; '.join(parts))
    return gate


def flight_gates(summary, min_pass):
    out = {}
    for (f, p, q), s in summary.items():
        if s['gated']:
            out[f] = out.get(f, True) and s['hits'] >= need_hits(s['n'], min_pass)
    return out


def print_yaw_27(rows, ctx):
    print('\nYaw tau + Td against 2.7 ms as well (printed for the owner, the gate uses 9.1 ms; seeds inside 2.7 ms, raw error mean and worst in ms):')
    for flight in dict.fromkeys(r['flight'] for r in rows):
        for plant in dict.fromkeys(r['plant'] for r in rows if r['flight'] == flight):
            errs = []
            for r in rows:
                if (r['flight'], r['plant']) == (flight, plant) and not r.get('skipped'):
                    e = r['est'].get('tau_plus_Td.yaw')
                    errs.append(e[0] - ctx['truth'][plant]['tau_plus_Td']['yaw'] if e else float('nan'))
            hit = sum(1 for x in errs if abs(x) <= 2.7e-3)
            print(f'  {flight:13s} {plant:18s} {hit}/{len(errs)} inside 2.7 ms, mean {np.nanmean(errs) * 1e3:+.2f} ms, worst {max(abs(x) for x in errs) * 1e3:.2f} ms')


def print_updown(rows, ctx):
    print('\nUp-going and down-going response per plant (PN-5, reported apart, not gated). Per flight type and plant, mean over the seeds: base level of the four motors, pack volts,')
    print('r_up and r_dn of the run on each axis, and the identifier\'s mean raw error against the up, down and mean truth (b roll, b pitch, b yaw, g):')
    for flight in dict.fromkeys(r['flight'] for r in rows):
        print(f'flight {flight}')
        for plant in dict.fromkeys(r['plant'] for r in rows if r['flight'] == flight):
            sel = [r for r in rows if (r['flight'], r['plant']) == (flight, plant) and r.get('local')]
            if not sel:
                continue
            lv = np.mean([np.mean(r['local']['roll']['base']) for r in sel if 'roll' in r['local']])
            volts = np.mean([r['local']['roll']['volts'] for r in sel if 'roll' in r['local']])
            parts = []
            for key in ('roll', 'pitch', 'yaw', 'thrust'):
                ru = np.mean([r['local'][key]['r_up'] for r in sel if key in r['local']])
                rd = np.mean([r['local'][key]['r_dn'] for r in sel if key in r['local']])
                parts.append(f'{key} r_up {ru:.4f} r_dn {rd:.4f}')
            print(f'  {plant + ("" if is_gated(plant) else " (ng)"):22s} base {lv:6.1f} V {volts:6.3f}  ' + '  '.join(parts))
            cells = []
            for q in ('b.roll', 'b.pitch', 'b.yaw', 'g'):
                a = q.partition('.')[2]
                e_up, e_dn, e_mn = [], [], []
                for r in sel:
                    tt = row_truth(r, ctx)
                    est = r['est'].get(q)
                    if not est:
                        continue
                    tu, td = (tt['g_up'], tt['g_dn']) if q == 'g' else (tt['b_up'][a], tt['b_dn'][a])
                    tm = tt['g'] if q == 'g' else tt['b'][a]
                    e_up.append(est[0] / tu - 1.0)
                    e_dn.append(est[0] / td - 1.0)
                    e_mn.append(est[0] / tm - 1.0)
                if e_mn:
                    cells.append(f'{q}: up {np.mean(e_up) * 100:+6.2f}% dn {np.mean(e_dn) * 100:+6.2f}% mean {np.mean(e_mn) * 100:+6.2f}%')
            print(' ' * 26 + '   '.join(cells))


def prepare(args, card, work, tol_needed=True):
    example = tool(args.example, 'the open-loop truth tool')
    hover = Hover(card, example, work)
    return example, hover


def build_jobs(args, card, work, hover, flights, plants, seeds):
    jobs, expected, scen_dir = [], {}, Path(work) / 'scen'
    scen_dir.mkdir(parents=True, exist_ok=True)
    notes = []
    for fl in flights:
        path = resolve_flight(fl)
        expected[fl] = scenario_info(path)['rising']
        hover.factor([p for p in PLANTS if p['name'] == 'nominal'][0], path)
        with cf.ThreadPoolExecutor(args.jobs) as ex:
            list(ex.map(lambda q: hover.factor(q, path), plants))
        for pl in plants:
            h = hover.factor(pl, path)
            notes.append((fl, pl['name'], h))
            p = scen_dir / f'{fl}-{pl["name"]}.toml'
            p.write_text(scenario_text(path, pl, h['factor'] if pl['name'] != 'nominal' else 1.0))
            for s in seeds:
                jobs.append((fl, pl, s, None, p))
    order = list(range(len(jobs)))
    random.Random(args.shuffle_seed).shuffle(order)
    ids = {}
    for pos, k in enumerate(order):
        ids[k] = f'r{pos:04d}'
    jobs = [(a, b, c, ids[k], e) for k, (a, b, c, _, e) in enumerate(jobs)]
    return jobs, expected, notes


def resolve_flight(name):
    p = Path(name)
    if p.suffix == '.toml' and p.is_file():
        return p
    q = ROOT / 'scenarios' / f'{name}.toml'
    if q.is_file():
        return q
    die(f'flight {name}: no such scenario file or scenarios/{name}.toml')


def parse_seeds(text):
    out = []
    for part in text.split(','):
        if '-' in part:
            a, b = part.split('-')
            out += list(range(int(a), int(b) + 1))
        else:
            out.append(int(part))
    return out


def select_plants(text):
    if text == 'all':
        return list(PLANTS)
    names = text.split(',')
    bad = [n for n in names if n not in [p['name'] for p in PLANTS]]
    if bad:
        die(f'plants {",".join(bad)} not in {",".join(p["name"] for p in PLANTS)}')
    return [p for p in PLANTS if p['name'] in names]


def run_blind(args, identifier, tol, work, card, quiet=False):
    flights = [f for f in args.flights.split(',') if f]
    plants, seeds = select_plants(args.plants), parse_seeds(args.seeds)
    for sub in ('raw', 'logs', 'est'):
        (Path(work) / sub).mkdir(parents=True, exist_ok=True)
    example, hover = prepare(args, card, work)
    marv_run = tool(args.bin, 'marv-run')
    jobs, expected, notes = build_jobs(args, card, work, hover, flights, plants, seeds)
    truth = {p['name']: true_values(p, card, args.td_convention) for p in PLANTS}
    if not quiet:
        print(f'whole-range values of PN-1b (s/J, s/m; reference only, the gate truth is per flight: PN-5 local response, see the per-plant table below); {args.td_convention} convention for Td; b in 1/(kg m^2), times in ms, g in 1/kg:')
        for p in plants:
            t = truth[p['name']]
            print(f'  {p["name"]:18s} b {t["b"]["roll"]:8.3f} {t["b"]["pitch"]:8.3f} {t["b"]["yaw"]:8.3f}  tau {t["tau"]["roll"] * 1e3:7.3f}'
                  f'  Td {t["Td"]["roll"] * 1e3:6.4f}  tau+Td {t["tau_plus_Td"]["roll"] * 1e3:8.4f}  g {t["g"]:7.4f}  mass {t["mass"]:6.3f}')
    ctx = dict(work=Path(work), bin=marv_run, card_path=args.card, env_path=args.env, run_flags=args.run_flags, expected=expected,
               keep=args.keep, keep_sim=args.keep_sim_records, skip_flagged=args.skip_flagged, identifier=identifier, truth=truth, card=card, example=example)
    t0 = time.time()
    with cf.ThreadPoolExecutor(args.jobs) as ex:
        rows = list(ex.map(lambda j: fly_and_score(j, ctx), jobs))
    ctx['elapsed'] = time.time() - t0
    ctx['notes'] = notes
    ctx['truth_all'] = truth
    return rows, ctx


def report(rows, ctx, tol, args, csv_path):
    csv_rows, summary = score(rows, ctx, tol)
    print_raw(rows, ctx, tol)
    if csv_path:
        with open(csv_path, 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(csv_rows[0].keys()))
            w.writeheader()
            w.writerows(csv_rows)
    flagged = [r for r in rows if r['flags']]
    print(f'\nFlights reported (aborted, refused, left the air or no verdict): {len(flagged)} of {len(rows)}')
    for r in flagged:
        print(f'  {r["flight"]} {r["plant"]} seed {r["seed"]} ({r["run_id"]}): {"; ".join(r["flags"])}'
              + ('  [skipped]' if r.get('skipped') else ''))
    print('\nFlights per plant over the seeds (verdict of the simulator\'s excite check, peak truth tilt, motor levels, base level of the four motors at the roll run, largest formula-vs-plant difference of the motor model):')
    for key in dict.fromkeys((r['flight'], r['plant']) for r in rows):
        sel = [r for r in rows if (r['flight'], r['plant']) == key]
        bases = [np.mean(r['local']['roll']['base']) for r in sel if r.get('local') and 'roll' in r['local']]
        chk = max([x['formula_check'] for r in sel for x in r.get('local_runs', [])], default=float('nan'))
        print(f'  {key[0]:13s} {key[1]:18s} verdict PASS {sum(r["verdict"] == "PASS" for r in sel)}/{len(sel)}, peak tilt up to '
              f'{max(r["peak_tilt"] for r in sel):.2f} deg, motor level {min(r["motor_min"] for r in sel)}..{max(r["motor_max"] for r in sel)}, '
              f'roll base level {min(bases, default=float("nan")):.1f}..{max(bases, default=float("nan")):.1f}, formula check {chk:.1e}')
    for r in [x for x in rows if x['error']]:
        print(f'  identifier or flight error {r["flight"]} {r["plant"]} seed {r["seed"]}: {r["error"]}')
    gate = print_summary(summary, args.min_pass, 'PN-5 truth (the plant\'s local motor response at each run\'s base level and voltage; this is the gate). ')
    per_flight = flight_gates(summary, args.min_pass)
    for fl, ok in per_flight.items():
        print(f'  flight type {fl}: {"PASS" if ok else "FAIL"}')
    gate = any(per_flight.values())
    print(f'\nGATE: {"PASS" if gate else "FAIL"} (passes when at least one flight type passes every judged quantity on every gated plant; {len(summary)} quantity-plant cells, '
          f'at least {need_hits(max((s["n"] for s in summary.values()), default=0), args.min_pass)} seeds each inside tolerance)')
    print_yaw_27(rows, ctx)
    print_updown(rows, ctx)
    return gate, summary, csv_rows


def cmd_truth(args, card):
    with tempfile.TemporaryDirectory(prefix='blind-truth-') as work:
        example, hover = prepare(args, card, work)
        for fl in [f for f in args.flights.split(',') if f]:
            path = resolve_flight(fl)
            print(f'\nflight {fl}')
            print(f'{"plant":18s} {"b roll":>9s} {"b pitch":>9s} {"b yaw":>9s} {"tau ms":>8s} {"Td ms":>7s} {"tau+Td ms":>9s} {"g":>7s} {"mass":>6s}'
                  f' {"thr":>7s} {"L":>4s} {"Lbal":>4s} {"F/W from/mid/to":>20s} {"c":>7s} {"V":>7s}')
            for p in PLANTS:
                t = true_values(p, card, args.td_convention)
                h = hover.factor(p, path)
                chk = h['check']
                thr = h['thr0'] if p['name'] == 'nominal' else h['throttle']
                used = chk if p['name'] != 'nominal' else hover_probe(example, hover.probe_scenario(p, path), None, h['window'],
                                                                     level_of_throttle(h['thr0'], card, hover.w_ref))
                print(f'{p["name"]:18s} {t["b"]["roll"]:9.3f} {t["b"]["pitch"]:9.3f} {t["b"]["yaw"]:9.3f} {t["tau"]["roll"] * 1e3:8.3f}'
                      f' {t["Td"]["roll"] * 1e3:7.4f} {t["tau_plus_Td"]["roll"] * 1e3:9.4f} {t["g"]:7.4f} {t["mass"]:6.3f}'
                      f' {thr:7.4f} {used["level"]:4d} {h["level_balanced"]:4d} {used["r_from"]:6.4f}/{used["r_mid"]:6.4f}/{used["r_to"]:6.4f}'
                      f' {h["c"]:7.4f} {h["v_mid"]:7.3f}')


def cmd_pulse(args, card):
    example = tool(args.example, 'the open-loop truth tool')
    ok = True
    with tempfile.TemporaryDirectory(prefix='blind-pulse-') as work:
        hover = Hover(card, example, work)
        path = resolve_flight(args.flights.split(',')[0])
        print('open-loop pulse test (no controller): plant, backend and IMU model of the library, pulses of +-1 level (and +-3) on the base level 540')
        print(f'{"plant":18s} {"axis":>6s} {"formula":>10s} {"pulse":>10s} {"error":>8s}  limit 1%')
        td_rows = []
        for p in PLANTS:
            t = true_values(p, card, args.td_convention)
            scen = hover.probe_scenario(p, path)
            res = {}
            for lv in (1, 3):
                cmd = [str(example), 'pulse', '--scenario', str(scen), '--levels', str(lv)] + (['--point', p['point']] if p['point'] else [])
                r = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True)
                if r.returncode:
                    die(f'blind_truth pulse failed: {r.stderr}')
                res[lv] = r.stdout
            b = {m[0]: float(m[1]) for m in re.findall(r'^b (\w+) (\S+) ', res[1], re.M)}
            g = float(re.search(r'^g (\S+) ', res[1], re.M).group(1))
            for a in AXES:
                e = b[a] / t['b'][a] - 1.0
                ok &= abs(e) <= 0.01
                print(f'{p["name"]:18s} {a:>6s} {t["b"][a]:10.4f} {b[a]:10.4f} {e * 100:+7.3f}%')
            e = g / t['g'] - 1.0
            ok &= abs(e) <= 0.01
            print(f'{p["name"]:18s} {"g":>6s} {t["g"]:10.5f} {g:10.5f} {e * 100:+7.3f}%')
            td = {}
            for lv in (1, 3):
                for a in AXES:
                    ms = [float(m[2]) for m in re.findall(r'^moment (\w+) (\d) (\S+)$', res[lv], re.M) if m[0] == a]
                    td[(lv, a)] = (ms, sum(ms) / len(ms) - t['tau'][a])
            td_rows.append((p['name'], t, td))
        print(f'\ndelay: the pulse gives the first moment of the step response (tau mean + Td), per step phase (the step stamp mod 5 ms)')
        print(f'{"plant":18s} {"axis":>6s} {"per-phase moment - tau (us)":>34s} {"Td pulse":>9s} {"Td 3-level":>10s} {"Td ->0":>8s} {"formula":>8s} {"diff":>8s}  limit 0.2 ms')
        for name, t, td in td_rows:
            for a in AXES:
                ph1, m1 = td[(1, a)]
                ph3, m3 = td[(3, a)]
                lim = (3 * m1 - m3) / 2
                diff = m1 - t['Td'][a]
                ok &= abs(diff) <= 0.2e-3
                per = ' '.join(f'{(x - t["tau"][a]) * 1e6:7.1f}' for x in ph1)
                print(f'{name:18s} {a:>6s} {per:>34s} {m1 * 1e6:9.1f} {m3 * 1e6:10.1f} {lim * 1e6:8.1f} {t["Td"][a] * 1e6:8.1f} {diff * 1e6:+8.1f}')
        print('\nPN-5 check: open-loop steps of the plant at the plant\'s own hover level (top-end motor curve, pack on; no controller), response against the PN-5 r_up and r_dn.')
        print('r_up and r_dn per run come from the motor-model call the blind run uses (blind_truth response) at the hold run\'s base voltage over the window.')
        print('  thrust: all four motors +n (up) and -n (down) levels; response = specific force per card thrust demand; expected s r / m; r from the base voltage to the voltage of the stepped run')
        print('          (the pack sags a little under a step and the base thrust sags with it; the PN-5 truth itself uses the base voltage). Limit 1 % at n = 3.')
        print('  bal:    the pure-axis pattern (positive side +n, negative side -n, then the reverse): half the motors go up, half down, as in PN-5; expected s (r_up + r_dn)/2 / J_ii. Limit 1 % at n = 3.')
        print('  one-sided (information, not limited): only the positive-side motors move, +n or -n; expected s r (J^-1 tau_card)_axis / tau_card_axis at the base voltage. The arms of a one-sided step')
        print('          are not those of the card on the payload plant (the rotor positions move with the centre of mass), so that plant differs there and not in "bal".')
        print(f'{"plant":18s} {"base":>5s} {"n":>3s} {"V base":>7s} {"test":>14s} {"r_up":>8s} {"r_dn":>8s} {"up resp":>10s} {"up exp":>10s} {"up err":>8s} {"dn resp":>10s} {"dn exp":>10s} {"dn err":>8s}')
        for p in PLANTS:
            t = true_values(p, card, args.td_convention)
            scen = hover.probe_scenario(p, path)
            h = hover.factor(p, path)
            level = h['level_used'] if p['name'] != 'nominal' else level_of_throttle(h['thr0'], card, hover.w_ref)
            name = p['name'] + ('' if is_gated(p['name']) else ' (ng)')
            for n in (3, 20):
                r = subprocess.run([str(example), 'steps', '--scenario', str(scen), '--base', str(level), '--amount', str(n)] + (['--point', p['point']] if p['point'] else []),
                                   cwd=ROOT, capture_output=True, text=True)
                hold = re.search(r'^base \d+ amount \d+ hold_v_t0 (\S+) hold_v_window (\S+)', r.stdout, re.M)
                if not hold:
                    die(f'blind_truth steps failed: {r.stderr.strip() or r.stdout.strip()}')
                v_base = float(hold.group(2))
                steps = {(m[0], m[1]): [float(x) for x in m[2:]] for m in re.findall(r'^step (\w+) (\w+) (\S+) (\S+) (\S+) (\S+) (\S+) (\S+)$', r.stdout, re.M)}
                bal = {m[0]: float(m[1]) for m in re.findall(r'^bal (\w+) (\S+) ', r.stdout, re.M)}
                up0, dn0, _ = response_of(example, scen, p['point'], [level] * 4, [n] * 4, v_base)
                r_up, r_dn = float(up0.mean()), float(dn0.mean())
                kf = t['kf']

                def line(test, ru, rd, up_resp, up_exp, dn_resp, dn_exp):
                    cell = lambda a, b: f'{a:10.4f} {b:10.4f} {(a / b - 1.0) * 100:+7.2f}%' if a is not None else f'{"":10s} {"":10s} {"":8s}'
                    print(f'{name:18s} {level:5d} {n:3d} {v_base:7.3f} {test:>14s} {ru:8.4f} {rd:8.4f} {cell(up_resp, up_exp)} {cell(dn_resp, dn_exp)}')
                for q in ('roll', 'pitch', 'yaw'):
                    expected = t['b'][q] * 0.5 * (r_up + r_dn)
                    ok &= n != 3 or abs(bal[q] / expected - 1.0) <= 0.01
                    print(
                        f'{name:18s} {level:5d} {n:3d} {v_base:7.3f} {"bal " + q:>14s} {r_up:8.4f} {r_dn:8.4f} {bal[q]:10.4f} {expected:10.4f} {(bal[q] / expected - 1.0) * 100:+7.2f}%  (mean of up and down)')
                resp_u, _, v_up, *_ = steps[('thrust', 'up')]
                resp_d, _, v_dn, *_ = steps[('thrust', 'down')]
                au, _, _ = response_of(example, scen, p['point'], [level] * 4, [n] * 4, v_base, v_up)
                _, ad, _ = response_of(example, scen, p['point'], [level] * 4, [n] * 4, v_base, v_dn)
                e_u, e_d = t['g'] * float(au.mean()), t['g'] * float(ad.mean())
                ok &= n != 3 or (abs(resp_u / e_u - 1.0) <= 0.01 and abs(resp_d / e_d - 1.0) <= 0.01)
                line('thrust', r_up, r_dn, resp_u, e_u, resp_d, e_d)
                for q in ('roll', 'pitch', 'yaw'):
                    i = AXES.index(q)
                    vals = []
                    for d, rr in (('up', r_up), ('down', r_dn)):
                        resp, _, _, tx, ty, tz = steps[(q, d)]
                        tau = np.array([tx, ty, tz])
                        vals.append((resp, kf * float((t['inertia_inverse'] @ tau)[i] / tau[i]) * rr))
                    line(f'one-sided {q}', r_up, r_dn, vals[0][0], vals[0][1], vals[1][0], vals[1][1])
        print(f'\npulse test: {"PASS" if ok else "FAIL"}')
    return ok


NOMINAL_STANDIN = '''
import json, os, sys, tomllib
log, card_path, out = sys.argv[1], sys.argv[3], sys.argv[5]
card = tomllib.load(open(card_path, 'rb'))
J = card['mass']['inertia']['v']
m = card['mass']['mass']['v']
tau = 0.5 * (card['propulsion']['time_constant_up']['v'] + card['propulsion']['time_constant_down']['v'])
td = 312.5e-6
doc = {a: {'b': {'value': 1.0 / J[i][i], 'stderr': 0.0}, 'tau': {'value': tau, 'stderr': 0.0}, 'Td': {'value': td, 'stderr': 0.0},
           'tau_plus_Td': {'value': tau + td, 'stderr': 0.0}} for i, a in enumerate(('roll', 'pitch', 'yaw'))}
doc['thrust'] = {'g': {'value': 1.0 / m, 'stderr': 0.0}}
json.dump(doc, open(out, 'w'))
json.dump({'argv': sys.argv, 'cwd': os.getcwd(), 'env': sorted(os.environ), 'log_size': os.path.getsize(log),
           'log_has_point': b'point ' in open(log, 'rb').read(), 'dir': sorted(os.listdir(os.path.dirname(log)))}, open(out + '.seen', 'w'))
'''


def cmd_self(args, card, tol):
    ok_all = True
    with tempfile.TemporaryDirectory(prefix='blind-self-', dir=args.work_root) as work:
        standin = Path(work) / 'standin_nominal.py'
        standin.write_text(NOMINAL_STANDIN)
        truth = {p['name']: true_values(p, card, args.td_convention) for p in PLANTS}
        passes = [
            ('oracle (returns the PN-5 true values of each flight)', CallbackIdentifier(lambda t: json_of(t)), 'none'),
            ('15 % error on every roll quantity', CallbackIdentifier(lambda t: json_of(
                {**t, 'b': {**t['b'], 'roll': t['b']['roll'] * 1.15}, 'tau': {**t['tau'], 'roll': t['tau']['roll'] * 1.15},
                 'Td': {**t['Td'], 'roll': t['Td']['roll'] * 1.15}, 'tau_plus_Td': {**t['tau_plus_Td'], 'roll': t['tau_plus_Td']['roll'] * 1.15}})),
             'roll'),
            ('always nominal (subprocess, log and card only)', SubprocessIdentifier(f'python3 -I {standin}', args.card, 60), 'nominal'),
        ]
        for number_, (title, identifier, mode) in enumerate(passes):
            wk = Path(work) / f'pass{number_}'
            wk.mkdir()
            print(f'\n===== self-check: {title}')
            rows, ctx = run_blind(args, identifier, tol, wk, card, quiet=True)
            csv_rows, summary = score(rows, ctx, tol)
            failing = {}
            for (fl, pl, q), s in summary.items():
                if s['hits'] < need_hits(s['n'], args.min_pass):
                    failing.setdefault((fl, pl), set()).add(q)
            judged = {q for (_, _, q) in summary}
            ok = True
            for fl in dict.fromkeys(k[0] for k in summary):
                for p in select_plants(args.plants):
                    got = failing.get((fl, p['name']), set())
                    if mode == 'none':
                        want = set()
                    elif mode == 'roll':
                        want = {q for q in judged if q.endswith('.roll') and abs(
                            0.15 if kind_of(q) == 'rel' else 0.15 * true_of(q, truth[p['name']])) > tolerance_of(tol.for_flight(fl), q)}
                    else:
                        nom = truth['nominal']
                        sel = [r for r in rows if (r['flight'], r['plant']) == (fl, p['name'])]
                        want = set()
                        for q in judged:
                            hits = sum(1 for r in sel if abs(error_of(q, true_of(q, nom), row_truth(r, ctx))) <= tolerance_of(tol.for_flight(fl), q))
                            if sel and hits < need_hits(len(sel), args.min_pass):
                                want.add(q)
                    good = got == want
                    ok &= good
                    print(f'  {fl:13s} {p["name"]:18s} failing {sorted(got) or "-"}  expected {sorted(want) or "-"}  {"ok" if good else "MISMATCH"}')
            if mode == 'nominal':
                seen = json.loads(next((wk / 'est').glob('*.json.seen'), Path('/dev/null')).read_text()) if list((wk / 'est').glob('*.json.seen')) else None
                leak = [w for w in ('inertia', 'lag', 'thrust', 'payload', 'point', 'nominal', 'excite', 'heavy') if seen and any(w in str(x).lower() for x in seen['argv'][1:])]
                print(f'  stand-in saw argv {seen["argv"][1:] if seen else None}, files in the log folder when called {len(seen["dir"]) if seen else None}, '
                      f'plant words in argv: {leak or "none"}, "point " in log: {seen["log_has_point"] if seen else None}')
                ok &= bool(seen) and not leak and not seen['log_has_point']
            print(f'  -> {"ok" if ok else "FAILED"}')
            ok_all &= ok
        print('\n===== self-check: nothing in the logs differs between plants but the dynamics')
        ok_leak = leak_check(args, card, Path(work))
        ok_all &= ok_leak
    print(f'\nself-check: {"PASS" if ok_all else "FAIL"}')
    return ok_all


def leak_check(args, card, work):
    example, hover = prepare(args, card, work)
    marv_run = tool(args.bin, 'marv-run')
    flight = args.flights.split(',')[0]
    path = resolve_flight(flight)
    texts = {}
    (work / 'leak').mkdir()
    for p in PLANTS:
        h = hover.factor(p, path)
        scen = work / 'leak' / f'{p["name"]}.toml'
        scen.write_text(scenario_text(path, p, h['factor'] if p['name'] != 'nominal' else 1.0))
        raw = work / 'leak' / 'raw.BIN'
        cmd = [str(marv_run), '--card', args.card, '--env', args.env, '--seed', '1', '--scenario', str(scen), '--out', str(raw)] + shlex.split(args.run_flags)
        if p['point']:
            cmd += ['--point', p['point']]
        subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True)
        raw_msgs = [bytes(m['Message']).decode('latin1') if not isinstance(m['Message'], str) else m['Message'] for m in dflog.arrays(str(raw))['MSG']]
        out = work / 'leak' / 'log.BIN'
        dropped = strip_log(raw, out)
        d = dflog.arrays(str(out))
        msgs = [m['Message'].decode('latin1') if isinstance(m['Message'], bytes) else m['Message'] for m in d['MSG']]
        texts[p['name']] = (raw_msgs, msgs, sorted(d), dropped)
        raw.unlink()
        out.unlink()
    base = texts['nominal']
    ok = True
    print(f'  nominal raw MSG records: {base[0]}')
    for name, (raw_m, m, names, dropped) in texts.items():
        same = m == base[1]
        ok &= same and not any(n in names for n in SIM_RECORDS)
        print(f'  {name:18s} raw MSG {len(raw_m)} (extra vs nominal: {[x for x in raw_m if x not in base[0]] or "none"}), '
              f'after stripping {len(m)} identical to nominal: {same}, dropped {dropped}, sim records left: {[n for n in names if n in SIM_RECORDS] or "none"}')
    return ok


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0], formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--tolerance', action='append', help='TOML tolerance file, repeatable: FILE (flat, or with a [<flight>] table per flight type) or <flight>=FILE; required')
    ap.add_argument('--need', type=Path, default=ROOT / 'tools/fit/blind-need.toml', help='PN-1 need file, printed beside the tolerance')
    ap.add_argument('--flights', default=DEFAULT_FLIGHTS, help='comma list of scenario names (scenarios/<name>.toml) or .toml paths')
    ap.add_argument('--plants', default='all')
    ap.add_argument('--seeds', default='1-10')
    ap.add_argument('--identifier', default='python3 -I tools/fit/identify.py')
    ap.add_argument('--timeout', type=int, default=900, help='seconds per identifier call')
    ap.add_argument('--card', default='marv-card/marv.toml')
    ap.add_argument('--env', default='env/default.toml')
    ap.add_argument('--bin', default='target/release/marv-run')
    ap.add_argument('--example', default='target/release/examples/blind_truth')
    ap.add_argument('--run-flags', default=DEFAULT_RUN_FLAGS)
    ap.add_argument('--work', type=Path, help='scratch folder (outside the repository); default a fresh temporary folder')
    ap.add_argument('--work-root', default=None, help='parent of temporary scratch folders')
    ap.add_argument('--csv', type=Path, help='write every run and quantity here')
    ap.add_argument('--keep', action='store_true', help='keep the BINs (raw and stripped)')
    ap.add_argument('--keep-sim-records', action='store_true', help='leave TRU, ROT, GND, PIL in the log given to the identifier')
    ap.add_argument('--skip-flagged', action='store_true', help='do not score flights that aborted or left the air (they are still listed)')
    ap.add_argument('--min-pass', type=int, default=0, help='seeds that must be inside the tolerance (default ceil(0.9 N))')
    ap.add_argument('--jobs', type=int, default=min(8, os.cpu_count() or 1))
    ap.add_argument('--shuffle-seed', type=int, default=random.SystemRandom().randrange(1 << 30), help='order of the neutral run names')
    ap.add_argument('--td-convention', choices=('step', 'sample'), default='step',
                    help='step: Td from the stamp of a DMD step to the torque acting; sample: also half a DMD period (DMD as samples of a continuous signal)')
    mode = ap.add_mutually_exclusive_group()
    mode.add_argument('--truth', action='store_true')
    mode.add_argument('--pulse-check', action='store_true')
    mode.add_argument('--self-check', action='store_true')
    args = ap.parse_args()
    os.chdir(ROOT)
    if ROOT in [Path(p).resolve() for p in [args.work or '/nonexistent', *(Path(args.work).resolve().parents if args.work else [])]]:
        die('--work must be outside the repository')
    card = load_card()
    if args.truth:
        cmd_truth(args, card)
        return 0
    if args.pulse_check:
        return 0 if cmd_pulse(args, card) else 1
    if not args.tolerance:
        die('--tolerance <file> is required')
    tol = TolSet(args.tolerance, tomllib.loads(args.need.read_text()))
    if args.self_check:
        return 0 if cmd_self(args, card, tol) else 1
    work = args.work or Path(tempfile.mkdtemp(prefix='blind-', dir=args.work_root))
    Path(work).mkdir(parents=True, exist_ok=True)
    free0 = shutil.disk_usage(work).free
    identifier = SubprocessIdentifier(args.identifier, args.card, args.timeout)
    rows, ctx = run_blind(args, identifier, tol, work, card)
    for fl, name, h in ctx['notes']:
        print(f'hover {fl} {name}: throttle {h["throttle"]:.4f} (factor {h["factor"]:.4f}), level {h["level_used"]}, '
              f'thrust/weight at start/middle/end of the excitation {h["check"]["r_from"]:.4f}/{h["check"]["r_mid"]:.4f}/{h["check"]["r_to"]:.4f}')
    gate, _, _ = report(rows, ctx, tol, args, args.csv)
    big = max((r['bytes'] for r in rows), default=0)
    print(f'\nrun time {ctx["elapsed"]:.1f} s for {len(rows)} runs ({args.jobs} jobs); largest BIN {big / 1e6:.1f} MB, at most {args.jobs} BINs on disk at once '
          f'({args.jobs * big / 1e6:.0f} MB); scratch free before {free0 / 1e9:.1f} GB')
    if not args.keep and not args.work:
        shutil.rmtree(work, ignore_errors=True)
    return 0 if gate else 1


if __name__ == '__main__':
    sys.exit(main())
