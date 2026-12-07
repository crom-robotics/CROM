#!/usr/bin/env bash
# Runs cargo inside the Pixi env: clean environment, memory cap, hard timeout.
# Usage: tools/cargo.sh <cargo args...>   (env: CROM_MEM=8G CROM_TIMEOUT=1800 CARGO_TARGET_DIR=...)
# CROM_PKG picks the package in src/ (default: crom).
set -euo pipefail
ws="$(cd "$(dirname "$0")/.." && pwd)"
exec env -i HOME="$HOME" PATH="$HOME/.pixi/bin:/usr/bin:/bin" \
  XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-/run/user/$(id -u)}" \
  DBUS_SESSION_BUS_ADDRESS="${DBUS_SESSION_BUS_ADDRESS:-unix:path=/run/user/$(id -u)/bus}" \
  ${CARGO_TARGET_DIR:+CARGO_TARGET_DIR="$CARGO_TARGET_DIR"} \
  ${LOOM_MAX_PREEMPTIONS:+LOOM_MAX_PREEMPTIONS="$LOOM_MAX_PREEMPTIONS"} \
  ${RUSTFLAGS:+RUSTFLAGS="$RUSTFLAGS"} \
  systemd-run --user --scope --quiet -p MemoryMax="${CROM_MEM:-8G}" -p MemorySwapMax=0 \
  timeout -s KILL "${CROM_TIMEOUT:-1800}" \
  pixi run --manifest-path "$ws/pixi.toml" bash -c 'cd "$0" && exec cargo "$@"' "$ws/src/${CROM_PKG:-crom}" "$@"
