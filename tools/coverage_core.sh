#!/usr/bin/env bash
# Branch and condition coverage of the safety core (C-1, D-137 (7)): runs the tests of the
# crates of the core instrumented with -Zcoverage-options=condition, then tools/coverage_core.py
# fails if a branch is not taken one way and safety/coverage_exceptions.yaml does not say why.
# Needs the nightly toolchain with llvm-tools: rustup toolchain install nightly --component llvm-tools
# Usage: tools/coverage_core.sh [target dir]   (by default crom/target/coverage-core)
set -euo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
cd "$root/crom"
target="${1:-$root/crom/target/coverage-core}"
prof="$target/profiles"
rm -rf "$prof" && mkdir -p "$prof"
bin="$(rustc +nightly --print sysroot)/lib/rustlib/$(rustc +nightly -vV | sed -n 's/^host: //p')/bin"
crates=(-p crom-shm -p crom -p crom-sys -p cromd -p crom-cli)
export RUSTFLAGS="-Cinstrument-coverage -Zcoverage-options=condition"
export LLVM_PROFILE_FILE="$prof/%p-%m.profraw"
export CARGO_TARGET_DIR="$target"
# A test that fails fails the job, after the report.
tested=0
cargo +nightly test --no-fail-fast "${crates[@]}" || tested=$?
mapfile -t tests < <(cargo +nightly test --no-run --message-format=json "${crates[@]}" 2>/dev/null |
  python3 -c 'import sys, json
for line in sys.stdin:
    try: m = json.loads(line)
    except ValueError: continue
    if m.get("reason") == "compiler-artifact" and m.get("executable") and m.get("profile", {}).get("test"):
        print(m["executable"])')
"$bin/llvm-profdata" merge -sparse "$prof"/*.profraw -o "$target/core.profdata"
# Each test binary on its own: functions with one name in several of them (#[no_mangle], the
# C interface) would otherwise be read from one binary only. The files of the core only.
mapfile -t core < <(python3 -c "import sys; sys.path.insert(0, '$root/tools'); import coverage_core; print('\n'.join(coverage_core.CORE + coverage_core.INFORM))")
sources=()
for f in "${core[@]}"; do sources+=("$root/$f"); done
: > "$target/branches.txt"
for t in "${tests[@]}"; do
  "$bin/llvm-cov" show "$t" --instr-profile="$target/core.profdata" --show-branches=count --use-color=false \
    "${sources[@]}" >> "$target/branches.txt" 2>/dev/null || true
done
covered=0
python3 "$root/tools/coverage_core.py" "$target/branches.txt" "$root" || covered=$?
[ "$tested" -eq 0 ] || echo "some tests failed"
[ "$tested" -eq 0 ] && [ "$covered" -eq 0 ]
