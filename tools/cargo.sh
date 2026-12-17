#!/usr/bin/env bash
# Runs cargo inside the Pixi env: clean environment, memory cap, hard timeout.
# Usage: tools/cargo.sh <cargo args...>   (env: CROM_MEM=8G CROM_TIMEOUT=1800 CARGO_TARGET_DIR=...)
# CROM_PKG picks the package at the repository root (default: crom).
# CROM_NO_SCOPE=1 (set in CI) skips the systemd memory cap, which needs a user session.
set -euo pipefail
ws="$(cd "$(dirname "$0")/.." && pwd)"
pixi_dir="$(dirname "$(command -v pixi)")"
scope=(systemd-run --user --scope --quiet -p MemoryMax="${CROM_MEM:-8G}" -p MemorySwapMax=0)
if [ -n "${CROM_NO_SCOPE:-}" ]; then scope=(); fi
exec env -i HOME="$HOME" PATH="$pixi_dir:$HOME/.pixi/bin:/usr/bin:/bin" \
  XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-/run/user/$(id -u)}" \
  DBUS_SESSION_BUS_ADDRESS="${DBUS_SESSION_BUS_ADDRESS:-unix:path=/run/user/$(id -u)/bus}" \
  ${CARGO_TARGET_DIR:+CARGO_TARGET_DIR="$CARGO_TARGET_DIR"} \
  ${CROM_ABI_LAYOUT:+CROM_ABI_LAYOUT="$CROM_ABI_LAYOUT"} \
  ${LOOM_MAX_PREEMPTIONS:+LOOM_MAX_PREEMPTIONS="$LOOM_MAX_PREEMPTIONS"} \
  ${RUSTFLAGS:+RUSTFLAGS="$RUSTFLAGS"} \
  "${scope[@]}" \
  timeout -s KILL "${CROM_TIMEOUT:-1800}" \
  pixi run --manifest-path "$ws/pixi.toml" bash -c 'cd "$0" && exec cargo "$@"' "$ws/${CROM_PKG:-crom}" "$@"
