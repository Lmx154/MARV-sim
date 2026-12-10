#!/usr/bin/env bash
set -u
cd "$(dirname "$0")/.." || exit 1

usage() {
    cat <<'USAGE'
Usage: tools/check.sh [fast] [--negative]
Refuses to run (exit 1) when rustc is not the compiler rust-toolchain.toml pins (tools/toolchain.sh), e.g. under RUSTUP_TOOLCHAIN.
Every gate of the simulator, stopping at the first failing step:
  1. docs         CLAUDE.md and README.md are the only tracked Markdown; CLAUDE.md is the one line @README.md; README.md
                  has at most 60 lines and links only to tracked files
  2. comments     tools/comments.py on the crates that declare [package.metadata.marv] comment-free, then tools/units.py on
                  the crates that declare unit-names (both copied from the firmware, the vocabulary tools/units.toml, the
                  safety register tools/safety.toml); a tool with no crate opted in is not run; the crates not yet opted
                  in are printed (the ratchet, not a gate)
  3. clippy       cargo clippy --workspace --all-targets --locked -- -D warnings ([workspace.lints] as the firmware's)
  4. test         cargo test --workspace --locked
  5. deps         cargo check -p marv-card --no-default-features --target thumbv8m.main-none-eabihf --locked: the card crate
                  without std stays no_std on the target the firmware builds it for
  6. golden       when the sibling checkout MARV-V2-firmware exists: cargo build --release -p marv-sim --locked, then
                  python3 -I tools/m2_suite.py <dir> 8; its stdout must equal MARV-V2-firmware/tools/sim-table.txt byte
                  for byte (the table is the firmware's, its owner's to change); on a difference the diff and
                  `git describe --always --dirty` of the firmware are printed and the step fails. Without the sibling:
                  `check: step 6 SKIPPED: ...` and the last line says so
  7. review       tools/review.py, a review list against main, not a gate: which watched files changed (tools/review.toml) and
                  which tests of main have a changed body or are gone; it fails only on a tool error
  8. drift        when the sibling checkout MARV-V2-firmware exists: tools/comments.py, tools/units.py, tools/toolchain.sh and
                  tools/review.py equal MARV-V2-firmware/tools/<same> byte for byte; SKIPPED without the sibling
fast: only steps 1 to 3, 5 and 8 (no test, no suite), not with --negative, and its last line says so.
--negative also requires each negative control to fail its tool for its reason:
  toolchain       RUSTUP_TOOLCHAIN=stable tools/check.sh fast exits 1 with a FAILED line naming the pinned compiler and
                  prints no step
  docs            the step on a temporary git repository holding copies of README.md and CLAUDE.md passes; with one more
                  tracked notes.md it fails naming the tracked Markdown; with README.md over 60 lines it fails naming the lines
  comments        tools/comments.py --file on the firmware's temporary file of seven comment forms and two strings holding
                  `//`: exit 1, seven FAIL lines, none for the strings; `// SAFETY: MARV-S-001` alone with a register that
                  holds it exits 0; `// SAFETY: MARV-S-999999` exits 1 naming it; a syntax error exits 2; with a crate
                  opted in, --register a copy of tools/safety.toml with one extra unused table exits 1 naming it
  units           tools/units.py --file on the firmware's temporary file: exit 1 with a FAIL line for each of its nineteen
                  violations; a syntax error exits 2; --vocabulary a file with an empty meaning exits 2
  review          tools/review.py --files on the firmware's two temporary files: exit 0 with one changed, one gone, one
                  names-only and one renamed line, and no other REVIEW test line
  lint-contracts  cargo clippy -p marv-sim --example lint_negative --features lint-negative exits 101 naming
                  allow_attributes_without_reason as requested by the workspace lints
  deps            cargo check -p marv-card --features std --target thumbv8m.main-none-eabihf exits 101 with E0463 for std:
                  the target has no std, so step 5 would catch a std use
  drift           a copy of the copied tools passes step 8; with one byte of comments.py and one byte of review.py
                  changed, it exits 1 with a FAIL line naming each (only with the sibling)
  golden          a copy of the suite's table with the first ` PASS ` of the hover row turned into ` FAIL `: the step's
                  comparison fails, the unaltered table still passes it (only when step 6 ran; no second suite run)
Exit 0 only if every step gave the required result.
USAGE
}

fail() {
    echo "check: FAILED at step: $1" >&2
    exit 1
}

negative=0
golden_ran=0
selector=""
readme_max_lines=60
target=thumbv8m.main-none-eabihf
firmware="$(cd .. && pwd)/MARV-V2-firmware"
copied="comments.py units.py toolchain.sh review.py"
for arg in "$@"; do
    case "$arg" in
        fast) [ -z "$selector" ] || { usage >&2; exit 2; }; selector="$arg" ;;
        --negative) negative=1 ;;
        -h|--help) usage; exit 0 ;;
        *) usage >&2; exit 2 ;;
    esac
done
if [ "$selector" = fast ] && [ "$negative" -eq 1 ]; then
    usage >&2
    exit 2
fi

tools/toolchain.sh || fail "rustc is not the pinned compiler (tools/toolchain.sh)"

work="$(mktemp -d)"
trap 'rm -rf "$work"' EXIT

docs() {
    local dir="$1" tracked_markdown readme_lines link
    tracked_markdown="$(git -C "$dir" ls-files '*.md' | tr '\n' ' ')"
    [ "$tracked_markdown" = "CLAUDE.md README.md " ] || { echo "the tracked Markdown is not CLAUDE.md and README.md alone: $tracked_markdown"; return 1; }
    [ "$(cat "$dir/CLAUDE.md")" = "@README.md" ] || { echo "CLAUDE.md is not the one line @README.md"; return 1; }
    readme_lines="$(wc -l < "$dir/README.md")"
    [ "$readme_lines" -le "$readme_max_lines" ] || { echo "README.md has $readme_lines lines, at most $readme_max_lines"; return 1; }
    for link in $(grep -oE '(\]\(|(src|href)=")[^)"#]+' "$dir/README.md" | sed -E 's/^(\]\(|(src|href)=")//' | grep -vE '^https?://'); do
        [ -n "$(git -C "$dir" ls-files "$link")" ] || { echo "README.md links to $link, which is not tracked"; return 1; }
    done
}

crates_with() {
    cargo metadata --format-version 1 --no-deps --offline --locked \
        | python3 -I -c 'import json, sys; print(" ".join(sorted(p["name"] for p in json.load(sys.stdin)["packages"] if ((((p.get("metadata") or {}).get("marv") or {}).get(sys.argv[1]) is True) == (sys.argv[2] == "yes")))))' "$1" "$2"
}

opted() {
    local key="$1" tool="$2" on off
    on="$(crates_with "$key" yes)" || fail "comments: cargo metadata"
    off="$(crates_with "$key" no)" || fail "comments: cargo metadata"
    if [ -n "$on" ]; then
        python3 "tools/$tool" || fail "comments: $tool"
    else
        echo "comments: no crate declares $key, tools/$tool has no crate to check"
    fi
    [ -z "$off" ] || echo "comments: not yet $key (the ratchet, not a gate): $off"
}

drift() {
    local dir="$1" tool bad=0
    for tool in $copied; do
        cmp -s "$dir/$tool" "$firmware/tools/$tool" || { echo "FAIL drift: tools/$tool | differs from $firmware/tools/$tool"; bad=1; }
    done
    return "$bad"
}

golden_same() {
    cmp -s "$firmware/tools/sim-table.txt" "$1"
}

echo "== step 1: docs"
why="$(docs .)" || fail "docs: $why"
echo "== step 2: comments"
opted comment-free comments.py
opted unit-names units.py
echo "== step 3: clippy"
cargo clippy --workspace --all-targets --locked -- -D warnings || fail "clippy"
if [ "$selector" != fast ]; then
    echo "== step 4: test"
    cargo test --workspace --locked || fail "test"
fi
echo "== step 5: deps"
cargo check -p marv-card --no-default-features --target "$target" --locked || fail "deps: marv-card without std does not build for $target"
if [ "$selector" != fast ]; then
    echo "== step 6: golden"
    if [ -d "$firmware" ]; then
        golden_ran=1
        cargo build --release -p marv-sim --locked || fail "golden: build"
        mkdir "$work/sim-out"
        python3 -I tools/m2_suite.py "$work/sim-out" 8 >"$work/sim-table.txt" || fail "golden: suite"
        if ! golden_same "$work/sim-table.txt"; then
            diff "$firmware/tools/sim-table.txt" "$work/sim-table.txt"
            echo "MARV-V2-firmware revision: $(git -C "$firmware" describe --always --dirty)"
            fail "golden: the suite's table differs from $firmware/tools/sim-table.txt"
        fi
        echo "golden: the suite's table equals $firmware/tools/sim-table.txt"
    else
        echo "check: step 6 SKIPPED: no MARV-V2-firmware checkout next to this one, the golden table was not compared"
    fi
    echo "== step 7: review (against main, not a gate)"
    python3 tools/review.py || fail "review"
fi
echo "== step 8: drift"
if [ -d "$firmware" ]; then
    drift tools || fail "drift: a copied tool differs from the firmware's"
    echo "drift: tools/$(echo $copied | sed 's/ /, tools\//g') equal the firmware's byte for byte"
else
    echo "check: step 8 SKIPPED: no MARV-V2-firmware checkout next to this one, the copied tools were not compared"
fi
if [ "$selector" = fast ]; then
    echo "check: fast steps passed (1 to 3, 5 and 8): no test was run and the simulator suite was not run"
    exit 0
fi

if [ "$negative" -eq 1 ]; then
    echo "== negative control: toolchain"
    RUSTUP_TOOLCHAIN=stable tools/check.sh fast >"$work/check-toolchain.log" 2>&1
    status=$?
    cat "$work/check-toolchain.log"
    named="$(grep -c '^check: FAILED at step: rustc is not the pinned compiler' "$work/check-toolchain.log")"
    reached="$(grep -c '^== step' "$work/check-toolchain.log")"
    echo "negative toolchain: RUSTUP_TOOLCHAIN=stable tools/check.sh fast exit $status (1 required), FAILED lines naming the pinned compiler $named (1 required), steps reached $reached (0 required)"
    { [ "$status" -eq 1 ] && [ "$named" -eq 1 ] && [ "$reached" -eq 0 ]; } || fail "negative control toolchain"
    echo "== negative control: docs"
    mkdir "$work/docs"
    cp README.md CLAUDE.md "$work/docs/"
    git -C "$work/docs" init -q && git -C "$work/docs" add README.md CLAUDE.md || fail "negative docs: no temporary repository"
    docs "$work/docs" >"$work/check-docs-clean.log"
    clean=$?
    printf '# notes\n' >"$work/docs/notes.md"
    git -C "$work/docs" add notes.md || fail "negative docs: notes.md not tracked"
    docs "$work/docs" >"$work/check-docs-extra.log"
    extra=$?
    cat "$work/check-docs-extra.log"
    extra_named="$(grep -c '^the tracked Markdown is not CLAUDE.md and README.md alone: .*notes.md' "$work/check-docs-extra.log")"
    git -C "$work/docs" rm -q --cached notes.md || fail "negative docs: notes.md not untracked"
    yes '' | head -n "$readme_max_lines" >>"$work/docs/README.md"
    docs "$work/docs" >"$work/check-docs-long.log"
    long=$?
    cat "$work/check-docs-long.log"
    long_named="$(grep -c "^README.md has [0-9]* lines, at most $readme_max_lines" "$work/check-docs-long.log")"
    echo "negative docs: the copy exit $clean (0 required); with notes.md tracked exit $extra (1 required), naming it $extra_named (1 required); README.md over $readme_max_lines lines exit $long (1 required), naming the lines $long_named (1 required)"
    { [ "$clean" -eq 0 ] && [ "$extra" -eq 1 ] && [ "$extra_named" -eq 1 ] && [ "$long" -eq 1 ] && [ "$long_named" -eq 1 ]; } || fail "negative control docs"
    echo "== negative control: comments"
    printf '#![doc = "inner attribute"]\n// line\n/* block */\n/// outer\nfn f() {\n    //! inner\n}\nconst A: &str = "// in a string";\nconst B: &str = r#"/* in a raw string */"#;\n#[doc = "attribute"]\nstruct D;\n#[cfg_attr(all(), doc = "conditional")]\nstruct E;\n' >"$work/comments-negative.rs"
    python3 tools/comments.py --file "$work/comments-negative.rs" >"$work/check-comments.log" 2>&1
    status=$?
    grep '^FAIL comments: ' "$work/check-comments.log"
    failing="$(grep -c '^FAIL comments: ' "$work/check-comments.log")"
    strings="$(grep -c '^FAIL comments: .*in a \(raw \)\?string' "$work/check-comments.log")"
    printf '[MARV-S-001]\nclaim = "the register of the control"\n' >"$work/safety-one.toml"
    printf '// SAFETY: MARV-S-001\n' >"$work/comments-safety.rs"
    python3 tools/comments.py --file "$work/comments-safety.rs" --register "$work/safety-one.toml" >"$work/check-comments-safety.log" 2>&1
    safety=$?
    printf '// SAFETY: MARV-S-999999\n' >"$work/comments-unknown.rs"
    python3 tools/comments.py --file "$work/comments-unknown.rs" >"$work/check-comments-unknown.log" 2>&1
    unknown=$?
    grep '^FAIL comments: ' "$work/check-comments-unknown.log"
    unknown_named="$(grep -c '^FAIL comments: .*MARV-S-999999' "$work/check-comments-unknown.log")"
    printf 'fn f() {\n    let x = ;\n' >"$work/comments-broken.rs"
    python3 tools/comments.py --file "$work/comments-broken.rs" >"$work/check-comments-broken.log" 2>&1
    broken=$?
    cat "$work/check-comments-broken.log"
    if [ -n "$(crates_with comment-free yes)" ]; then
        { cat tools/safety.toml; printf '\n[MARV-S-999998]\nclaim = "unused"\n'; } >"$work/safety-unused.toml"
        python3 tools/comments.py --register "$work/safety-unused.toml" >"$work/check-comments-unused.log" 2>&1
        unused=$?
        grep '^FAIL comments: ' "$work/check-comments-unused.log"
        unused_named="$(grep -c '^FAIL comments: MARV-S-999998 ' "$work/check-comments-unused.log")"
        unused_line="an unused id: exit $unused (1 required), FAIL lines naming it $unused_named (1 required)"
    else
        unused=1
        unused_named=1
        unused_line="an unused id: SKIPPED, no crate declares comment-free, so tools/comments.py has no crate run to find the table unused in"
    fi
    echo "negative comments: comments.py --file exit $status (1 required), FAIL lines $failing (7 required), naming a string $strings (0 required); only a registered safety identifier: exit $safety (0 required); a syntax error: exit $broken (2 required); an unknown id: exit $unknown (1 required), FAIL lines naming it $unknown_named (1 required); $unused_line"
    { [ "$status" -eq 1 ] && [ "$failing" -eq 7 ] && [ "$strings" -eq 0 ] && [ "$safety" -eq 0 ] && [ "$broken" -eq 2 ] && [ "$unknown" -eq 1 ] && [ "$unknown_named" -eq 1 ] && [ "$unused" -eq 1 ] && [ "$unused_named" -eq 1 ]; } || fail "negative control comments"
    echo "== negative control: units"
    printf 'pub struct S {\n    pub speed: f32,\n    v_ms: f32,\n    pub alt_m: f32,\n    pub timeout_ms: u32,\n}\npub fn climb() -> f32 {\n    0.0\n}\nfn wait(delay_ms: f32) {}\npub fn hold(level: f32) {}\npub fn range_m() -> (f32, f32) {\n    (0.0, 0.0)\n}\nfn gain() -> f32 {\n    1.0\n}\npub fn x_mps() -> f32 {\n    0.0\n}\npub fn arm_after(timeout_ms: u64) {}\npub type Grid = [[f32; 3]; 3];\npub type Pair = (f32, f32);\npub type Slot = u32;\npub fn tuple((a, b_m): (f32, f32)) {}\npub fn tuple_ok((a_m, b_m): (f32, f32)) {}\npub fn skip(_: f32) {}\npub fn skip_ok(_speed_mps: f32) {}\npub fn matrix(p: &mut Grid) {}\npub fn slot(s: Slot) {}\npub fn span_m() -> Pair {\n    (0.0, 0.0)\n}\npub fn scale<T: Into<f32>>(v: T) {}\npub fn count<T: Into<u32>>(v: T) {}\nmacro_rules! make {\n    () => {\n        1.0f32\n    };\n}\nmacro_rules! plain {\n    () => {\n        1u8\n    };\n}\nmake_all!(f32);\npub struct Meters(pub f32);\npub struct Id(pub u8);\npub enum Reading {\n    Raw(f32),\n}\npub trait Limit {\n    const MAX: f32;\n    const SLOTS: u32;\n}\npub trait Source {\n    type Out;\n    fn read(&self) -> Self::Out;\n}\nimpl Source for Meters {\n    type Out = f32;\n    fn read(&self) -> Self::Out {\n        self.0\n    }\n}\nuse core::primitive::f32 as Real;\nuse core::primitive::u32 as Count;\npub trait Sup: Into<f32> {}\npub trait Whole: Into<u32> {}\npub fn bound<T: Sup>(v: T) {}\npub fn bound_ok<T: Whole>(v: T) {}\npub fn renamed(x: Real) {}\npub fn renamed_ok(x: Count) {}\n' >"$work/units-negative.rs"
    python3 tools/units.py --file "$work/units-negative.rs" >"$work/check-units.log" 2>&1
    status=$?
    grep '^FAIL units: ' "$work/check-units.log"
    failing="$(grep -c '^FAIL units: ' "$work/check-units.log")"
    named=0
    for want in 'speed: f32' 'v_ms: f32' 'climb: () -> f32' 'wait::delay_ms: f32' 'hold::level: f32' 'range_m: () -> (f32, f32)' \
        'tuple::a: (f32, f32)' 'skip::_: f32' 'matrix::p: &mut Grid' 'span_m: () -> Pair' 'scale::v: T' 'make: macro_rules!' \
        'make_all: macro invocation' 'Meters.0: f32' 'Raw.0: f32' 'MAX: f32' 'read: (&self) -> Self::Out' 'bound::v: T' 'renamed::x: Real'; do
        [ "$(grep -cF "FAIL units: $want | " "$work/check-units.log")" -eq 1 ] && named=$((named + 1))
    done
    printf 'pub struct S {\n    pub speed: f32\n' >"$work/units-broken.rs"
    python3 tools/units.py --file "$work/units-broken.rs" >"$work/check-units-broken.log" 2>&1
    broken=$?
    printf '[suffix]\nm = ""\n' >"$work/units-empty.toml"
    python3 tools/units.py --file "$work/units-negative.rs" --vocabulary "$work/units-empty.toml" >"$work/check-units-vocabulary.log" 2>&1
    vocabulary=$?
    echo "negative units: units.py --file exit $status (1 required), FAIL lines $failing (19 required), the nineteen violations each named once $named (19 required); a syntax error: exit $broken (2 required); an empty meaning: exit $vocabulary (2 required)"
    { [ "$status" -eq 1 ] && [ "$failing" -eq 19 ] && [ "$named" -eq 19 ] && [ "$broken" -eq 2 ] && [ "$vocabulary" -eq 2 ]; } || fail "negative control units"
    echo "== negative control: review"
    printf '#[test]\nfn edited() {\n    assert_eq!(1, 1);\n}\n#[test]\nfn removed() {\n    assert!(true);\n}\n#[test]\nfn reformatted() {\n    let a = 1; assert_eq!(a, 1);\n}\n#[test]\nfn moved() {\n    assert_eq!(2, 2);\n}\n#[test]\nfn other_name() {\n    assert_eq!(LIMIT, 3);\n}\n#[test]\nfn old_name() {\n    assert_eq!(4, 4);\n}\n#[test]\nfn commented() {\n    // a comment\n    assert_eq!(5, 5);\n}\n' >"$work/review-old.rs"
    printf '#[test]\nfn edited() {\n    assert_eq!(1, 2);\n}\n#[test]\nfn reformatted() {\n    let a   =\n        1;\n    assert_eq!(\n        a,\n        1\n    );\n}\nmod inner {\n    #[test]\n    fn moved() {\n        assert_eq!(2, 2);\n    }\n}\n#[test]\nfn added() {\n    assert_eq!(6, 6);\n}\n#[test]\nfn other_name() {\n    assert_eq!(LIMIT_M, 3);\n}\n#[test]\nfn new_name() {\n    assert_eq!(4, 4);\n}\n#[test]\nfn commented() {\n    assert_eq!(5, 5);\n}\n' >"$work/review-new.rs"
    python3 tools/review.py --files "$work/review-old.rs" "$work/review-new.rs" >"$work/check-review.log" 2>&1
    status=$?
    cat "$work/check-review.log"
    changed="$(grep -c '^REVIEW test changed: p edited | ' "$work/check-review.log")"
    gone="$(grep -c '^REVIEW test gone: p removed | ' "$work/check-review.log")"
    names="$(grep -c '^REVIEW test changed, names only: p other_name | ' "$work/check-review.log")"
    renamed="$(grep -c '^REVIEW test renamed: p old_name | ' "$work/check-review.log")"
    listed="$(grep -c '^REVIEW test ' "$work/check-review.log")"
    echo "negative review: review.py --files exit $status (0 required), changed line naming the edited test $changed, gone line naming the removed test $gone, names-only line naming the test with a renamed constant $names, renamed line naming the test with a new name $renamed (1 each required), REVIEW test lines $listed (4 required)"
    { [ "$status" -eq 0 ] && [ "$changed" -eq 1 ] && [ "$gone" -eq 1 ] && [ "$names" -eq 1 ] && [ "$renamed" -eq 1 ] && [ "$listed" -eq 4 ]; } || fail "negative control review"
    echo "== negative control: lint-contracts"
    cargo clippy -p marv-sim --example lint_negative --features lint-negative --locked -- -D warnings >"$work/check-lint-contracts.log" 2>&1
    status=$?
    grep -E '^error: `allow` attribute without' "$work/check-lint-contracts.log"
    named="$(grep -c 'requested on the command line with `-D clippy::allow-attributes-without-reason`' "$work/check-lint-contracts.log")"
    echo "negative lint-contracts: clippy on marv-sim/examples/lint_negative.rs exit $status (101 required), names allow_attributes_without_reason as the workspace lints request it: $named (1 required)"
    { [ "$status" -eq 101 ] && [ "$named" -eq 1 ]; } || fail "negative control lint-contracts passed clippy"
    echo "== negative control: deps"
    cargo check -p marv-card --features std --target "$target" --locked >"$work/check-deps.log" 2>&1
    status=$?
    grep -E '^error\[E0463\]' "$work/check-deps.log" | sort -u
    named="$(grep -c '^error\[E0463\]: can.t find crate for `std`' "$work/check-deps.log")"
    echo "negative deps: cargo check -p marv-card --features std --target $target exit $status (101 required), E0463 for std: $named (1 or more required)"
    { [ "$status" -eq 101 ] && [ "$named" -ge 1 ]; } || fail "negative control deps: the target builds std code, so step 5 proves nothing"
    if [ -d "$firmware" ]; then
        echo "== negative control: drift"
        mkdir "$work/drift"
        for tool in $copied; do
            cp "tools/$tool" "$work/drift/"
        done
        drift "$work/drift" >"$work/check-drift-clean.log"
        clean=$?
        for tool in comments.py review.py; do
            printf 'X' | dd of="$work/drift/$tool" bs=1 seek=200 conv=notrunc status=none
        done
        drift "$work/drift" >"$work/check-drift.log"
        status=$?
        cat "$work/check-drift.log"
        failing="$(grep -c '^FAIL drift: ' "$work/check-drift.log")"
        named="$(grep -c '^FAIL drift: tools/\(comments\|review\).py | ' "$work/check-drift.log")"
        echo "negative drift: an unchanged copy exit $clean (0 required); one byte of comments.py and of review.py changed exit $status (1 required), FAIL lines $failing (2 required), naming the two tools $named (2 required)"
        { [ "$clean" -eq 0 ] && [ "$status" -eq 1 ] && [ "$failing" -eq 2 ] && [ "$named" -eq 2 ]; } || fail "negative control drift"
    fi
    if [ "$golden_ran" -eq 1 ]; then
        echo "== negative control: golden"
        sed '/^hover /s/ PASS / FAIL /' "$work/sim-table.txt" >"$work/sim-table-fail.txt"
        cmp -s "$work/sim-table.txt" "$work/sim-table-fail.txt" && fail "negative golden: the hover row was not altered in the copy"
        golden_same "$work/sim-table.txt"
        clean=$?
        golden_same "$work/sim-table-fail.txt"
        altered=$?
        echo "negative golden: the unaltered table against the firmware's sim-table.txt exit $clean (0 required); the table with the first PASS of the hover row turned into FAIL exit $altered (1 required)"
        { [ "$clean" -eq 0 ] && [ "$altered" -eq 1 ]; } || fail "negative control golden"
    fi
fi
if [ "$golden_ran" -eq 0 ]; then
    echo "check: all steps passed, the golden table and the drift check SKIPPED"
else
    echo "check: all steps passed"
fi
