#!/usr/bin/env python3

import sys

sys.dont_write_bytecode = True
import argparse
import bisect
import json
import os
import re
import subprocess
import tomllib

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
KEY = "comment-free"
TABLE = "[package.metadata.marv]"
SAFETY_ID = re.compile(rb"// SAFETY: (MARV-S-[0-9]+)")
REGISTER = os.path.join(ROOT, "tools", "safety.toml")
TABLE_NAME = re.compile(r"MARV-S-[0-9]+")
NODE = re.compile(r'^( *)([A-Z_]+)@(\d+)\.\.(\d+)(?: "(.*)")?$', re.M)
OPEN = {"L_PAREN": "(", "L_BRACK": "[", "L_CURLY": "{"}
CLOSE = {"R_PAREN": "(", "R_BRACK": "[", "R_CURLY": "{"}
DOC_PATH = ("PATH", "PATH_SEGMENT", "NAME_REF")
SHOWN = 20
EXCERPT = 50


def run(cmd, data=None):
    try:
        return subprocess.run(cmd, input=data, capture_output=True, check=True, cwd=ROOT).stdout
    except OSError as e:
        print(f"comments: ERROR: {cmd[0]}: {e}", file=sys.stderr)
    except subprocess.CalledProcessError as e:
        print(f"comments: ERROR: {' '.join(cmd[:3])}: {e.stderr.decode(errors='replace').strip()}", file=sys.stderr)
    sys.exit(2)


def comments(path):
    try:
        with open(path, "rb") as f:
            src = f.read()
    except OSError as e:
        print(f"comments: ERROR: {path}: {e}", file=sys.stderr)
        sys.exit(2)
    tree = run(["rust-analyzer", "parse"], src).decode()
    lines = [i for i, b in enumerate(src) if b == 10]
    nodes = [(len(m.group(1)), m.group(2), int(m.group(3)), int(m.group(4)), m.group(5)) for m in NODE.finditer(tree)]
    line_of = lambda pos: bisect.bisect_left(lines, pos) + 1
    for _, kind, start, end, _ in nodes:
        if kind == "ERROR":
            print(f"comments: ERROR: {path}:{line_of(start)}: syntax error, unexpected {src[start:end].decode(errors='replace')!r}", file=sys.stderr)
            sys.exit(2)
    depth = {"(": 0, "[": 0, "{": 0}
    for _, kind, start, _, _ in nodes:
        if kind in OPEN:
            depth[OPEN[kind]] += 1
        elif kind in CLOSE:
            opener = CLOSE[kind]
            depth[opener] -= 1
            if depth[opener] < 0:
                print(f"comments: ERROR: {path}:{line_of(start)}: syntax error, unmatched closing delimiter", file=sys.stderr)
                sys.exit(2)
    for opener, n in depth.items():
        if n:
            print(f"comments: ERROR: {path}: syntax error, {n} unclosed {opener!r}", file=sys.stderr)
            sys.exit(2)
    found, ids = [], []
    attr = None
    for i, (indent, kind, start, end, text) in enumerate(nodes):
        if kind == "COMMENT":
            body = src[start:end]
            marked = SAFETY_ID.fullmatch(body)
            if marked:
                ids.append((marked.group(1).decode(), line_of(start)))
                continue
            found.append((" ".join(body.decode(errors="replace").split())[:EXCERPT], line_of(start)))
        elif kind == "ATTR":
            attr = (start, end)
        elif kind == "KEY_VALUE_META":
            tail = nodes[i + 1:i + 5]
            if [n[1] for n in tail[:3]] == list(DOC_PATH) and len(tail) == 4 and tail[3][1] == "IDENT" and tail[3][4] == "doc":
                a, b = attr if attr and attr[0] <= start and end <= attr[1] else (start, end)
                found.append((" ".join(src[a:b].decode(errors="replace").split())[:EXCERPT], line_of(a)))
    return found, ids


def load_register(path):
    try:
        with open(path, "rb") as f:
            table = tomllib.load(f)
    except (OSError, tomllib.TOMLDecodeError) as e:
        fatal(f"{path}: {e}")
    for name, body in table.items():
        if not TABLE_NAME.fullmatch(name):
            fatal(f"{path}: table name {name!r} is not MARV-S-<digits>")
        if not isinstance(body, dict) or set(body) != {"claim"}:
            fatal(f"{path}: [{name}] must have the one key claim")
        if not isinstance(body["claim"], str) or not body["claim"].strip():
            fatal(f"{path}: [{name}] claim must be a non-empty string")
    return set(table)


def fatal(what):
    print(f"comments: ERROR: {what}", file=sys.stderr)
    sys.exit(2)


def id_failures(register, regname, sites, complete):
    out = [f"FAIL comments: // SAFETY: {i} | {p}:{n} | {i} is not a table of {regname}" for i, p, n in sites if i not in register]
    if complete:
        used = {i for i, _, _ in sites}
        out += [f"FAIL comments: {i} | {regname} | no tracked .rs file has a `// SAFETY: {i}`" for i in sorted(register - used)]
    return out


def report(findings, why):
    for path, excerpt, line in findings[:SHOWN]:
        print(f"FAIL comments: {excerpt} | {path}:{line} | {why(path)}")
    files = len({p for p, _, _ in findings})
    print(f"comments: {len(findings)} comment(s) in {files} file(s), {min(SHOWN, len(findings))} shown")


def tracked_rs():
    return [f for f in run(["git", "ls-files", "-z", "--", "*.rs"]).decode().split("\0") if f]


def main():
    ap = argparse.ArgumentParser(description=f"Comment-free crates: every workspace package with {TABLE} {KEY} = true has no comment "
                                 "token in a tracked .rs file, except `// SAFETY: MARV-S-<digits>` (tokens from `rust-analyzer parse`), and no `doc` attribute. "
                                 "Every tracked .rs file: each such id is a table of the register and each table is used.")
    ap.add_argument("--file", help="ad hoc: this one file instead of the opted-in crates")
    ap.add_argument("--register", default=REGISTER, help="the safety register to validate `// SAFETY: MARV-S-<digits>` against (default tools/safety.toml)")
    args = ap.parse_args()
    register = load_register(args.register)
    regname = os.path.relpath(args.register, ROOT) if args.register == REGISTER else args.register
    if args.file:
        found, ids = comments(args.file)
        found = [(args.file, e, n) for e, n in found]
        report(found, lambda _: f"{KEY} on the command line")
        bad = id_failures(register, regname, [(i, args.file, n) for i, n in ids], False)
        for line in bad:
            print(line)
        return 1 if found or bad else 0
    meta = json.loads(run(["cargo", "metadata", "--format-version", "1", "--no-deps", "--offline", "--locked"]))
    findings, crates, nfiles, why, free = [], 0, 0, {}, set()
    for p in sorted(meta["packages"], key=lambda p: p["name"]):
        flag = ((p.get("metadata") or {}).get("marv") or {}).get(KEY)
        if flag is None or flag is False:
            continue
        if flag is not True:
            print(f"comments: ERROR: {p['name']}: {TABLE} {KEY} must be true or false, found {flag!r}", file=sys.stderr)
            return 2
        crates += 1
        manifest = os.path.relpath(p["manifest_path"], ROOT)
        crate_dir = os.path.relpath(os.path.dirname(p["manifest_path"]), ROOT)
        files = [f for f in run(["git", "ls-files", "-z", "--", f"{crate_dir}/*.rs"]).decode().split("\0") if f]
        if not files:
            print(f"comments: ERROR: {p['name']}: no tracked .rs file under {crate_dir}", file=sys.stderr)
            return 2
        nfiles += len(files)
        for f in files:
            why[f] = f"{p['name']} declares {KEY} in {manifest}"
            free.add(f)
    if not crates:
        print(f"comments: ERROR: no workspace package has {TABLE} {KEY} = true", file=sys.stderr)
        return 2
    sites = []
    for f in tracked_rs():
        found, ids = comments(os.path.join(ROOT, f))
        sites += [(i, f, n) for i, n in ids]
        if f in free:
            findings += [(f, e, n) for e, n in found]
    bad = id_failures(register, regname, sites, True)
    if findings:
        report(findings, why.__getitem__)
    for line in bad:
        print(line)
    if findings or bad:
        return 1
    print(f"comments: {crates} comment-free crate(s), {nfiles} tracked .rs file(s), no comment; {len(sites)} safety id(s) over {len(register)} registered, all used")
    return 0


if __name__ == "__main__":
    sys.exit(main())
