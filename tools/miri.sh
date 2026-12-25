#!/usr/bin/env bash
# Miri (D-89, Aud-20) over the libraries of the core: it runs their tests looking for undefined
# behaviour. A test that needs what Miri does not emulate (shared mappings of files, futex,
# processes...) says so with #[cfg_attr(miri, ignore = "why")]: no lists of names here.
# Needs the nightly toolchain with miri: rustup toolchain install nightly --component miri,rust-src
# Usage: tools/miri.sh [crate...]   (by default crom-core, crom-idl, crom-formats, crom-shm and
# crom; the lib tests of each, and the tests of crom-formats, which are all outside its lib)
set -euo pipefail
cd "$(dirname "$0")/../crom"
export MIRIFLAGS="${MIRIFLAGS:--Zmiri-disable-isolation}"
crates=("$@")
[ ${#crates[@]} -gt 0 ] || crates=(crom-core crom-idl crom-formats crom-shm crom)
for crate in "${crates[@]}"; do
  which=--lib
  [ "$crate" = crom-formats ] && which=--tests
  cargo +nightly miri test -p "$crate" "$which"
done
