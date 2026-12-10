#!/usr/bin/env python3

import sys

sys.dont_write_bytecode = True
import argparse
import concurrent.futures
import importlib.util
import os
import subprocess
import tomllib

HERE = os.path.dirname(os.path.abspath(__file__))
_spec = importlib.util.spec_from_file_location("units", os.path.join(HERE, "units.py"))
units = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(units)

CONFIG = os.path.join(HERE, "review.toml")
CONFIG_KEYS = {"watched", "root_package", "package_parent"}


def fatal(what):
    print(f"review: ERROR: {what}", file=sys.stderr)
    sys.exit(2)


def load_config(path):
    try:
        with open(path, "rb") as f:
            table = tomllib.load(f)
    except (OSError, tomllib.TOMLDecodeError) as e:
        fatal(f"{path}: {e}")
    if set(table) != CONFIG_KEYS:
        fatal(f"{path}: must have exactly the keys {', '.join(sorted(CONFIG_KEYS))}")
    if not isinstance(table["watched"], list) or not all(isinstance(w, str) and w for w in table["watched"]):
        fatal(f"{path}: watched must be a list of non-empty paths")
    if not isinstance(table["root_package"], str) or not table["root_package"]:
        fatal(f"{path}: root_package must be a non-empty string")
    if not isinstance(table["package_parent"], str) or table["package_parent"].startswith("/") or table["package_parent"].endswith("/"):
        fatal(f"{path}: package_parent must be a relative directory without a trailing slash, or empty for the top level")
    return table


def package_of(path, config):
    parent = config["package_parent"]
    if not parent:
        rest = path.split("/")
    elif path.startswith(parent + "/"):
        rest = path[len(parent) + 1:].split("/")
    else:
        rest = []
    return rest[0] if len(rest) > 1 else config["root_package"]


def subtree(nodes, i, end):
    return next((j for j in range(i + 1, end) if nodes[j][0] <= nodes[i][0]), end)


def tests_of(src):
    if b"test" not in src:
        return []
    tree = units.run(["rust-analyzer", "parse"], src).decode()
    nodes = [(len(m.group(1)) // 2, m.group(2), src[int(m.group(3)):int(m.group(4))] if m.group(5) is not None else None) for m in units.NODE.finditer(tree)]
    found = []
    for i, (depth, kind, _) in enumerate(nodes):
        if kind != "FN":
            continue
        end = subtree(nodes, i, len(nodes))
        attrs, name, body = [], None, None
        for j in range(i + 1, end):
            d, k, _ = nodes[j]
            if d != depth + 1:
                continue
            stop = subtree(nodes, j, end)
            leaves = [(kk, t) for _, kk, t in nodes[j:stop] if t is not None and kk not in ("WHITESPACE", "COMMENT")]
            if k == "ATTR":
                attrs.append(b"".join(t for _, t in leaves))
            elif k == "NAME":
                name = leaves[0][1].decode()
            elif k == "BLOCK_EXPR":
                body = tuple(leaves)
        if b"#[test]" in attrs and name is not None and body is not None:
            found.append((name, body))
    return found


def names_only(a, b):
    return len(a) == len(b) and all(ka == kb and (ta == tb or ka == "IDENT") for (ka, ta), (kb, tb) in zip(a, b))


def collect(files):
    with concurrent.futures.ThreadPoolExecutor() as pool:
        parsed = list(pool.map(lambda f: (f[0], f[1], tests_of(f[2])), files))
    out = {}
    for package, path, tests in parsed:
        for name, body in tests:
            out.setdefault((package, name), []).append((body, path))
    return out


def base_files(base, config):
    paths = [p for p in units.run(["git", "ls-tree", "-r", "--name-only", base]).decode().split("\n") if p.endswith(".rs")]
    with concurrent.futures.ThreadPoolExecutor() as pool:
        return [(package_of(p, config), p, s) for p, s in zip(paths, pool.map(lambda p: units.run(["git", "show", f"{base}:{p}"]), paths))]


def now_files(config):
    paths = [p for p in units.run(["git", "ls-files", "-z", "--", "*.rs"]).decode().split("\0") if p]
    return [(package_of(p, config), p, open(os.path.join(units.ROOT, p), "rb").read()) for p in paths]


def main():
    ap = argparse.ArgumentParser(description="Review list against a base revision, not a gate: which of the lock, budget and claim files changed, and which tests (fn with #[test]) "
                                 "of the base have a changed body or are gone, by (package, name) and the token sequence of the body (tokens from `rust-analyzer parse`, "
                                 "comments dropped). `names only`: the bodies differ in identifiers alone. `renamed`: the name is gone and the same body stands under another name.")
    ap.add_argument("--base", default="main", help="the base revision (default main)")
    ap.add_argument("--files", nargs=2, metavar=("OLD", "NEW"), help="ad hoc: the tests of these two files as one package, no git")
    args = ap.parse_args()
    base = args.base
    if args.files:
        old, new = ([("p", f, open(f, "rb").read())] for f in args.files)
        base = "OLD"
    else:
        probe = subprocess.run(["git", "rev-parse", "--verify", "--quiet", f"{base}^{{commit}}"], capture_output=True, cwd=units.ROOT)
        if probe.returncode:
            print(f"review: no revision {base} here: no list")
            return 0
        config = load_config(CONFIG)
        old, new = base_files(base, config), now_files(config)
    before, now = collect(old), collect(new)
    files = changed = named = gone = renamed = 0
    bodies = {}
    for (package, _), tests in now.items():
        bodies.setdefault(package, set()).update(b for b, _ in tests)
    if not args.files:
        for path in config["watched"]:
            stat = units.run(["git", "diff", "--numstat", base, "--", path]).decode().split()
            if stat:
                files += 1
                print(f"REVIEW file: {path} | +{stat[0]} -{stat[1]} lines against {base}")
    for (package, name), tests in sorted(before.items()):
        if (package, name) not in now:
            same = all(b in bodies.get(package, ()) for b, _ in tests)
            renamed += same
            gone += not same
            print(f"REVIEW test {'renamed' if same else 'gone'}: {package} {name} | {tests[0][1]}")
            continue
        current = {b for b, _ in now[(package, name)]}
        missing = [(b, p) for b, p in tests if b not in current]
        if missing:
            changed += 1
            only = all(any(names_only(b, c) for c in current) for b, _ in missing)
            named += only
            print(f"REVIEW test changed{', names only' if only else ''}: {package} {name} | {missing[0][1]} | {now[(package, name)][0][1]}")
    print(f"review: {files} file(s), {changed} changed ({named} of them names only), {gone} gone and {renamed} renamed of {sum(map(len, before.values()))} tests in {base}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
