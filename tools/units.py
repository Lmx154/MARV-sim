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
KEY = "unit-names"
TABLE = "[package.metadata.marv]"
VOCABULARY = os.path.join(ROOT, "tools", "units.toml")
SUFFIX_KEY = re.compile(r"[a-z0-9]+(_[a-z0-9]+)*")
NODE = re.compile(r'^( *)([A-Z_]+)@(\d+)\.\.(\d+)(?: "(.*)")?$', re.M)
OPEN = {"L_PAREN": "(", "L_BRACK": "[", "L_CURLY": "{"}
CLOSE = {"R_PAREN": "(", "R_BRACK": "[", "R_CURLY": "{"}
FLOATS = frozenset({"f32", "f64"})
SUFFIXED = re.compile(r"[0-9][0-9_]*(\.[0-9_]*)?([eE][+-]?[0-9_]+)?(f32|f64)")
OWNERS = ("FN", "IMPL", "STRUCT", "ENUM", "UNION", "TRAIT", "TYPE_ALIAS")
ITEM_LISTS = ("SOURCE_FILE", "ITEM_LIST", "ASSOC_ITEM_LIST", "EXTERN_ITEM_LIST")
FORBIDDEN = ("ms", "mss", "ms2")
TEST_ATTRS = ("#[cfg(test)]", "#![cfg(test)]")
SHOWN = 20


class Node:
    def __init__(self, kind, start, end, text):
        self.kind, self.start, self.end, self.text, self.children = kind, start, end, text, []


def run(cmd, data=None):
    try:
        return subprocess.run(cmd, input=data, capture_output=True, check=True, cwd=ROOT).stdout
    except OSError as e:
        print(f"units: ERROR: {cmd[0]}: {e}", file=sys.stderr)
    except subprocess.CalledProcessError as e:
        print(f"units: ERROR: {' '.join(cmd[:3])}: {e.stderr.decode(errors='replace').strip()}", file=sys.stderr)
    sys.exit(2)


def fatal(what):
    print(f"units: ERROR: {what}", file=sys.stderr)
    sys.exit(2)


def load_vocabulary(path):
    try:
        with open(path, "rb") as f:
            table = tomllib.load(f)
    except (OSError, tomllib.TOMLDecodeError) as e:
        fatal(f"{path}: {e}")
    if set(table) != {"suffix"} or not isinstance(table["suffix"], dict) or not table["suffix"]:
        fatal(f"{path}: must be the one non-empty table [suffix]")
    for key, meaning in table["suffix"].items():
        if not SUFFIX_KEY.fullmatch(key):
            fatal(f"{path}: suffix {key!r} is not lower case letters and digits in underscore-separated words")
        if not isinstance(meaning, str) or not meaning.strip():
            fatal(f"{path}: suffix {key!r} meaning must be a non-empty string")
    return set(table["suffix"])


def syntax(path, src, nodes):
    lines = [i for i, b in enumerate(src) if b == 10]
    line_of = lambda pos: bisect.bisect_left(lines, pos) + 1
    for _, kind, start, end, _ in nodes:
        if kind == "ERROR":
            fatal(f"{path}:{line_of(start)}: syntax error, unexpected {src[start:end].decode(errors='replace')!r}")
    depth = {"(": 0, "[": 0, "{": 0}
    for _, kind, start, _, _ in nodes:
        if kind in OPEN:
            depth[OPEN[kind]] += 1
        elif kind in CLOSE:
            opener = CLOSE[kind]
            depth[opener] -= 1
            if depth[opener] < 0:
                fatal(f"{path}:{line_of(start)}: syntax error, unmatched closing delimiter")
    for opener, n in depth.items():
        if n:
            fatal(f"{path}: syntax error, {n} unclosed {opener!r}")
    return line_of


def parse(path):
    try:
        with open(path, "rb") as f:
            src = f.read()
    except OSError as e:
        fatal(f"{path}: {e}")
    tree = run(["rust-analyzer", "parse"], src).decode()
    nodes = [(len(m.group(1)) // 2, m.group(2), int(m.group(3)), int(m.group(4)), m.group(5)) for m in NODE.finditer(tree)]
    line_of = syntax(path, src, nodes)
    stack = []
    for depth, kind, start, end, text in nodes:
        node = Node(kind, start, end, text)
        del stack[depth:]
        if stack:
            stack[-1].children.append(node)
        stack.append(node)
    return src, stack[0], line_of


def named(node, kind):
    return [c for c in node.children if c.kind == kind]


def is_test(node, src):
    return any("".join(src[a.start:a.end].decode(errors="replace").split()) in TEST_ATTRS for a in named(node, "ATTR"))


def idents(node):
    if node.kind in ("IDENT", "SELF_TYPE_KW"):
        yield node.text
    for c in node.children:
        yield from idents(c)


def tokens(node):
    if node.text is not None:
        yield node.kind, node.text
    for c in node.children:
        yield from tokens(c)


def mentions(node, floats):
    return any(t in floats if k in ("IDENT", "SELF_TYPE_KW") else k in ("FLOAT_NUMBER", "INT_NUMBER") and bool(SUFFIXED.fullmatch(t)) for k, t in tokens(node))


def tuples(node, floats, aliased):
    if node.kind == "TUPLE_TYPE" and floats & set(idents(node)):
        return True
    if node.kind == "IDENT" and node.text in aliased:
        return True
    return any(tuples(c, floats, aliased) for c in node.children)


def float_generics(node, floats):
    found = set()
    while True:
        known = floats | found
        before = len(found)
        for params in named(node, "GENERIC_PARAM_LIST"):
            for g in named(params, "TYPE_PARAM"):
                for name in named(g, "NAME"):
                    if any(mentions(c, known) for c in g.children if c.kind != "NAME"):
                        found.add(name.children[0].text)
        for clause in named(node, "WHERE_CLAUSE"):
            for pred in named(clause, "WHERE_PRED"):
                if any(mentions(b, known) for b in named(pred, "TYPE_BOUND_LIST")):
                    found |= {i for c in pred.children if c.kind != "TYPE_BOUND_LIST" for i in idents(c)}
        if node.kind == "TRAIT" and any(mentions(b, known) for b in named(node, "TYPE_BOUND_LIST")):
            found.add("Self")
        if len(found) == before:
            return found


def declared_type(node):
    return next((c for c in node.children if c.kind.endswith("_TYPE")), None)


def flat(src, node):
    return " ".join(src[node.start:node.end].decode(errors="replace").split())


def is_float(typ, floats):
    return typ is not None and bool(floats & set(idents(typ)))


def alias_entries(node, src, floats, aliased, out):
    if is_test(node, src):
        return
    if node.kind in OWNERS:
        floats = floats | float_generics(node, floats)
    if node.kind == "TYPE_ALIAS":
        name = (named(node, "NAME") or [None])[0]
        body = [c for c in node.children if c.kind != "NAME"]
        if name is not None:
            out.append((name.children[0].text, any(floats & set(idents(c)) for c in body), any(tuples(c, floats, aliased) for c in body)))
    if node.kind == "TRAIT":
        name = (named(node, "NAME") or [None])[0]
        body = [c for c in node.children if c.kind in ("TYPE_BOUND_LIST", "WHERE_CLAUSE")]
        if name is not None:
            out.append((name.children[0].text, any(mentions(c, floats) for c in body), False))
    if node.kind == "USE_TREE":
        paths, renames = named(node, "PATH"), named(node, "RENAME")
        names = [n for r in renames for n in named(r, "NAME")]
        if paths and names:
            last = [i for i in idents(named(paths[0], "PATH_SEGMENT")[-1])] if named(paths[0], "PATH_SEGMENT") else []
            out.append((names[0].children[0].text, bool(floats & set(last)), bool(aliased & set(last))))
    for c in node.children:
        alias_entries(c, src, floats, aliased, out)


def collect_aliases(roots):
    floating, tupled = set(), set()
    while True:
        out = []
        for src, root in roots:
            alias_entries(root, src, FLOATS | floating, tupled, out)
        now = ({n for n, f, _ in out if f}, {n for n, _, t in out if t})
        if now == (floating, tupled):
            return FLOATS | floating, tupled
        floating, tupled = now


def item(node, src, line_of, kind, pub, floats, aliased):
    name, typ = (named(node, "NAME") or [None])[0], declared_type(node)
    if name is None or not is_float(typ, floats):
        return None
    return (src[name.start:name.end].decode(), flat(src, typ), line_of(name.start), kind, pub, tuples(typ, floats, aliased), "")


def tuple_fields(node, src, line_of, pub, floats, aliased):
    holder = src[named(node, "NAME")[0].start:named(node, "NAME")[0].end].decode() if named(node, "NAME") else ""
    for lst in named(node, "TUPLE_FIELD_LIST"):
        for i, field in enumerate(named(lst, "TUPLE_FIELD")):
            typ = declared_type(field)
            if is_float(typ, floats):
                yield (f"{holder}.{i}", flat(src, typ), line_of(field.start), "unnamed", pub if pub is not None else bool(named(field, "VISIBILITY")), False, "")


def binders(node):
    if node.kind == "IDENT_PAT":
        for name in named(node, "NAME"):
            yield name.start, name.end
    if node.kind == "WILDCARD_PAT":
        yield node.start, node.end
    for c in node.children:
        yield from binders(c)


def pattern_of(node):
    return next((c for c in node.children if c.kind.endswith("_PAT")), None)


def typed_binders(node, src, line_of, kind, pub, owner, floats):
    pat, typ = pattern_of(node), declared_type(node)
    if pat is None or not is_float(typ, floats):
        return
    for start, end in binders(pat):
        text = src[start:end].decode()
        if text == "_" and kind != "param":
            continue
        yield (text, flat(src, typ), line_of(start), kind, pub and kind == "param", False, owner)


def signature(node, src):
    params = named(node, "PARAM_LIST")
    parts = [flat(src, p) for p in (params[0].children if params else []) if p.kind in ("SELF_PARAM", "PARAM")]
    return f"({', '.join(parts)}) -> {flat(src, declared_type(named(node, 'RET_TYPE')[0]))}"


def fn_items(node, src, line_of, ctx, floats, aliased):
    name, ret = (named(node, "NAME") or [None])[0], named(node, "RET_TYPE")
    if name is None:
        return
    pub = bool(named(node, "VISIBILITY")) or ctx == "pub_trait"
    if ctx != "trait_impl" and ret and is_float(declared_type(ret[0]), floats):
        yield (src[name.start:name.end].decode(), signature(node, src), line_of(name.start), "fn", pub, tuples(declared_type(ret[0]), floats, aliased), "")
    for params in named(node, "PARAM_LIST"):
        for p in named(params, "PARAM"):
            yield from typed_binders(p, src, line_of, "param", pub and ctx != "trait_impl", src[name.start:name.end].decode(), floats)


def items(node, src, line_of, floats, aliased, enum_pub=None, variant=False, ctx=None, listed=False):
    if is_test(node, src):
        return
    pub = bool(named(node, "VISIBILITY"))
    if node.kind in OWNERS:
        floats = floats | float_generics(node, floats)
    if node.kind == "ENUM":
        enum_pub = pub
    elif node.kind == "VARIANT":
        variant = True
        yield from tuple_fields(node, src, line_of, enum_pub, floats, aliased)
    elif node.kind == "STRUCT":
        yield from tuple_fields(node, src, line_of, None, floats, aliased)
    elif node.kind == "TRAIT":
        ctx = "pub_trait" if pub else "trait"
    elif node.kind == "IMPL":
        ctx = "trait_impl" if named(node, "FOR_KW") else "inherent"
    elif node.kind == "FN":
        yield from fn_items(node, src, line_of, ctx, floats, aliased)
        ctx = None
    elif node.kind == "LET_STMT":
        yield from typed_binders(node, src, line_of, "let", False, "", floats)
    elif node.kind == "RECORD_FIELD":
        found = item(node, src, line_of, "field", enum_pub if variant else pub, floats, aliased)
        if found:
            yield found
    elif node.kind in ("CONST", "STATIC"):
        found = item(node, src, line_of, node.kind.lower(), pub or (ctx == "pub_trait" and node.kind == "CONST"), floats, aliased)
        if found:
            yield found
    elif node.kind == "MACRO_RULES" and mentions(node, floats):
        name = named(node, "NAME")
        yield (src[name[0].start:name[0].end].decode() if name else "", "macro_rules!", line_of(node.start), "macro_rules", True, False, "")
    elif node.kind == "MACRO_CALL" and listed and mentions(node, floats):
        yield (flat(src, node.children[0]) if node.children else "", "macro invocation", line_of(node.start), "macro_call", True, False, "")
    for c in node.children:
        yield from items(c, src, line_of, floats, aliased, enum_pub, variant, ctx, node.kind in ITEM_LISTS)


def has_suffix(name, vocabulary):
    low = name.lower()
    return any(low.endswith("_" + s) and low[: -len(s) - 1].strip("_") for s in vocabulary)


def forbidden(name):
    low = name.lower()
    return next((s for s in FORBIDDEN if low == s or low.endswith("_" + s)), None)


def label(kind, pub):
    vis = "pub" if pub else "private"
    return {"fn": f"a {vis} fn returning a float", "param": "a float parameter", "let": "a float let binding"}.get(kind, f"a {vis} float {kind}")


def tuple_message(kind, pub):
    return "returns a tuple: cannot carry one unit suffix" if kind == "fn" else f"{label(kind, pub)} of tuple type cannot carry one unit suffix"


def missing_message(kind, pub):
    return "no vocabulary suffix on a float parameter of a pub fn" if kind == "param" else f"no vocabulary suffix on {label(kind, pub)}"


def judge(found, vocabulary):
    name, _, _, kind, pub, tuple_typed, _ = found
    if kind == "macro_rules":
        return "floats inside a macro body cannot be checked"
    if kind == "macro_call":
        return "floats in an item-level macro invocation: the items it produces cannot be checked"
    bad = forbidden(name)
    if bad:
        return f"forbidden suffix _{bad} on {label(kind, pub)} (float _ms is metres per second: _mps; _mss and _ms2: _mps2)"
    if pub and kind == "unnamed":
        return "unnamed float field of a pub tuple struct or enum variant: it cannot carry a unit suffix"
    if pub and kind == "param" and name == "_":
        return "unnamed float parameter of a pub fn"
    if pub and tuple_typed:
        return tuple_message(kind, pub)
    if pub and not has_suffix(name, vocabulary):
        return missing_message(kind, pub)
    return None


def excluded(path):
    parts = path.split("/")
    return parts[-1].endswith("_tests.rs") or "examples" in parts[:-1]


def check_file(path, shown, vocabulary, who, parsed, world):
    src, root, line_of = parsed
    out = []
    for found in items(root, src, line_of, *world):
        why = judge(found, vocabulary)
        if why:
            out.append((shown, found[2], f"{found[6]}::{found[0]}" if found[6] and found[3] == "param" else found[0], found[1], f"{who}: {why}"))
    return out


def report(findings, limit):
    shown = sorted(findings)[:limit] if limit else sorted(findings)
    for path, line, name, typ, why in shown:
        print(f"FAIL units: {name}: {typ} | {path}:{line} | {why}")
    files = len({f[0] for f in findings})
    print(f"units: {len(findings)} float item(s) breaking the unit rule in {files} file(s), {len(shown)} shown")


def packages(meta, survey):
    chosen = []
    for p in sorted(meta["packages"], key=lambda p: p["name"]):
        flag = ((p.get("metadata") or {}).get("marv") or {}).get(KEY)
        if flag is not None and not isinstance(flag, bool):
            fatal(f"{p['name']}: {TABLE} {KEY} must be true or false, found {flag!r}")
        if flag or survey:
            chosen.append(p)
    return chosen


def owner_of(path, dirs):
    return max((d for d in dirs if d == "." or path.startswith(d + "/")), key=lambda d: 0 if d == "." else len(d))


def crate_files(chosen, meta):
    dirs = {os.path.relpath(os.path.dirname(p["manifest_path"]), ROOT): p for p in meta["packages"]}
    tracked = [f for f in run(["git", "ls-files", "-z", "--", "*.rs"]).decode().split("\0") if f]
    out = {}
    for f in tracked:
        p = dirs[owner_of(f, dirs)]
        if p in chosen and not excluded(f):
            out.setdefault(p["name"], []).append(f)
    for p in chosen:
        if p["name"] not in out:
            fatal(f"{p['name']}: no tracked .rs file")
    return out, {p["name"]: os.path.relpath(p["manifest_path"], ROOT) for p in chosen}


def workspace_parsed():
    tracked = [f for f in run(["git", "ls-files", "-z", "--", "*.rs"]).decode().split("\0") if f]
    return {f: parse(os.path.join(ROOT, f)) for f in tracked if not excluded(f)}


def main():
    ap = argparse.ArgumentParser(description=f"Unit names: every workspace package with {TABLE} {KEY} = true has, in its tracked .rs files outside #[cfg(test)], "
                                 "*_tests.rs and examples/, a unit suffix from tools/units.toml on every pub float field, const and static, on every pub fn (or method of a pub trait, "
                                 "but not of a trait impl) returning a float and on every float parameter of one, destructured or generic or typed by a type alias of a float included, "
                                 "no unnamed float parameter of a pub fn, no float in a tuple struct or enum variant field of a pub type, "
                                 "no pub fn returning a tuple with a float, "
                                 "and no float field, const, static, fn result, fn parameter or typed let ending in _ms, _mss or _ms2; "
                                 "no macro_rules! body and no item-level macro invocation mentioning a float "
                                 "(tokens from `rust-analyzer parse`; type aliases are collected from every tracked .rs file).")
    ap.add_argument("--file", help="ad hoc: this one file as if its crate had opted in")
    ap.add_argument("--vocabulary", default=VOCABULARY, help="the unit vocabulary (default tools/units.toml)")
    ap.add_argument("--survey", action="store_true", help="every workspace package as if it had opted in, every violation printed, exit 0")
    args = ap.parse_args()
    vocabulary = load_vocabulary(args.vocabulary)
    parsed = workspace_parsed()
    if args.file:
        alone = parse(args.file)
        world = collect_aliases([(p[0], p[1]) for p in parsed.values()] + [(alone[0], alone[1])])
        found = check_file(args.file, args.file, vocabulary, f"{KEY} on the command line", alone, world)
        report(found, SHOWN)
        return 1 if found else 0
    meta = json.loads(run(["cargo", "metadata", "--format-version", "1", "--no-deps", "--offline", "--locked"]))
    surveying = args.survey
    chosen = packages(meta, surveying)
    if not chosen:
        fatal(f"no workspace package has {TABLE} {KEY} = true")
    files, manifests = crate_files(chosen, meta)
    world = collect_aliases([(p[0], p[1]) for p in parsed.values()])
    findings = []
    for crate, paths in sorted(files.items()):
        for f in paths:
            findings += check_file(os.path.join(ROOT, f), f, vocabulary, f"{crate} declares {KEY} in {manifests[crate]}" if not surveying else f"{crate} (survey)", parsed[f], world)
    if surveying:
        report(findings, 0)
        return 0
    if findings:
        report(findings, SHOWN)
        return 1
    print(f"units: {len(files)} unit-names crate(s), {sum(map(len, files.values()))} tracked .rs file(s), every pub float field, const, static, fn result and fn parameter has a unit suffix, no pub fn returns a tuple of floats, no float hides in a macro")
    return 0


if __name__ == "__main__":
    sys.exit(main())
