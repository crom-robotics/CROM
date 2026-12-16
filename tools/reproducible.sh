#!/usr/bin/env bash
# Builds crom, cromd and libcrom_c twice, in two places, and compares them (D-114): the same
# sources give the same binaries, wherever and by whomever they are built. Paths do not get
# into them (--remap-path-prefix, -ffile-prefix-map); what dates uses SOURCE_DATE_EPOCH.
#   tools/reproducible.sh [crom workspace] [work directory]
set -euo pipefail
src=$(cd "${1:-$(dirname "$0")/../crom}" && pwd)
work=${2:-${TMPDIR:-/tmp}/crom-reproducible}
rm -rf "$work"
mkdir -p "$work"
export SOURCE_DATE_EPOCH=$(git -C "$src" log -1 --format=%ct 2>/dev/null || echo 0)
for side in a b; do
  place="$work/$side/somewhere-$side/crom"
  mkdir -p "$place"
  (cd "$src" && tar --exclude=./target -cf - .) | tar -xf - -C "$place"
  (
    cd "$place"
    export CARGO_TARGET_DIR="$work/$side/target"
    export RUSTFLAGS="--remap-path-prefix=$place=/crom --remap-path-prefix=$CARGO_TARGET_DIR=/target --remap-path-prefix=$HOME/.cargo=/cargo --remap-path-prefix=$HOME/.rustup=/rustup"
    export CFLAGS="-ffile-prefix-map=$place=/crom -ffile-prefix-map=$CARGO_TARGET_DIR=/target"
    cargo build -q --release --locked -p crom-cli -p cromd -p crom-sys
  )
done
fail=0
for f in crom cromd libcrom_c.so; do
  a=$(sha256sum "$work/a/target/release/$f" | cut -d' ' -f1)
  b=$(sha256sum "$work/b/target/release/$f" | cut -d' ' -f1)
  if [ "$a" = "$b" ]; then
    echo "same       $f  $a"
  else
    echo "DIFFERENT  $f  $a  $b"
    fail=1
  fi
done
[ "$fail" = 0 ] && echo "reproducible: the same sources gave the same binaries in two places"
exit "$fail"
