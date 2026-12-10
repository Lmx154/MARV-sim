#!/usr/bin/env bash
set -u
cd "$(dirname "$0")/.." || exit 1

pin="$(sed -n 's/^channel *= *"\(.*\)"/\1/p' rust-toolchain.toml)"
[ -n "$pin" ] || { echo "toolchain: no channel in rust-toolchain.toml" >&2; exit 1; }
got="$(rustc --version 2>/dev/null)"
case "$got" in
    "rustc $pin "*) exit 0 ;;
esac
echo "toolchain: rustc is '${got:-missing}', rust-toolchain.toml pins $pin${RUSTUP_TOOLCHAIN:+ (RUSTUP_TOOLCHAIN=$RUSTUP_TOOLCHAIN overrides the pin)}: every gate is measured on the pinned compiler, so nothing is built" >&2
exit 1
