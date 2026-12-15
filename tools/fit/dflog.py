"""A minimal DataFlash .BIN reader (FMT-driven), enough for the MOT, ESC and BAT messages of the MARV flight logs."""
import struct

import numpy as np

FM = {'b': ('b', 1), 'B': ('B', 1), 'h': ('h', 2), 'H': ('H', 2), 'i': ('i', 4), 'I': ('I', 4), 'f': ('f', 4), 'd': ('d', 8),
      'q': ('q', 8), 'Q': ('Q', 8), 'n': ('4s', 4), 'N': ('16s', 16), 'Z': ('64s', 64), 'c': ('h', 2), 'C': ('H', 2),
      'e': ('i', 4), 'E': ('I', 4), 'L': ('i', 4), 'M': ('B', 1)}
SC = {'c': .01, 'C': .01, 'e': .01, 'E': .01}

FLIGHTS = '/home/luis/Documents/MARV-V2-drivers/_plan/flights/'
LOGS = {314: '20261123-flight-c', 344: '20261125-field', 349: '20261125-field3', 316: '20261123-flight-d',
        281: '20261122-eskf3-flight2', 286: '20261122-eskf3-flight3', 355: '20261127-field2'}


def path(n, root=FLIGHTS):
    return root + LOGS[n] + '/%08d.BIN' % n


def decode(p):
    """Returns {message name: [record dict, ...]} and the FMT table."""
    d = open(p, 'rb').read()
    i = 0
    fmts = {128: (128, 89, 'FMT', 'BBnNZ', ['Type', 'Length', 'Name', 'Format', 'Columns'])}
    out = {}
    while i + 3 <= len(d):
        if d[i] != 0xA3 or d[i + 1] != 0x95:
            i += 1
            continue
        t = d[i + 2]
        if t not in fmts:
            i += 1
            continue
        _, ln, name, fmt, cols = fmts[t]
        if i + ln > len(d):
            break
        q = i + 3
        vals = []
        for ch in fmt:
            s, n = FM[ch]
            v = struct.unpack_from('<' + s, d, q)[0]
            q += n
            if isinstance(v, bytes):
                v = v.split(b'\0')[0].decode('latin1')
            elif ch in SC:
                v = v * SC[ch]
            vals.append(v)
        if t == 128:
            fmts[vals[0]] = (vals[0], vals[1], vals[2], vals[3], vals[4].split(','))
        else:
            out.setdefault(name, []).append(dict(zip(cols, vals)))
        i += ln
    return out, fmts


def arrays(p, only=None):
    """Returns {message name: numpy structured array, one field per column} (values scaled as in decode); it walks the file by the FMT records.
    With `only` (a set of names), records of other names are skipped, not decoded."""
    d = open(p, 'rb').read()
    buf = np.frombuffer(d, dtype=np.uint8)
    fmts = {128: (89, 'FMT', 'BBnNZ', 'Type,Length,Name,Format,Columns')}
    at = {}
    i = 0
    while i + 3 <= len(d):
        t = d[i + 2]
        if d[i] != 0xA3 or d[i + 1] != 0x95 or t not in fmts or i + fmts[t][0] > len(d):
            i += 1
            continue
        ln = fmts[t][0]
        if t == 128:
            fmts[d[i + 3]] = (d[i + 4], d[i + 5:i + 9].rstrip(b'\0').decode(), d[i + 9:i + 25].rstrip(b'\0').decode(),
                              d[i + 25:i + 89].rstrip(b'\0').decode())
        if only is None or t == 128 or fmts[t][1] in only:
            at.setdefault(t, []).append(i)
        i += ln
    out = {}
    for t, offs in at.items():
        ln, name, fmt, cols = fmts[t]
        raw = np.dtype([(c, 'S' + FM[f][0][:-1] if FM[f][0][-1] == 's' else '<' + FM[f][0]) for c, f in zip(cols.split(','), fmt)])
        o = np.asarray(offs, dtype=np.int64)
        rec = np.ascontiguousarray(buf[o[:, None] + 3 + np.arange(ln - 3)[None, :]]).view(raw).reshape(-1)
        res = np.empty(len(o), dtype=[(c, '<f8' if f in SC else raw[c]) for c, f in zip(cols.split(','), fmt)])
        for c, f in zip(cols.split(','), fmt):
            res[c] = rec[c] * SC[f] if f in SC else rec[c]
        out[name] = res
    return out
