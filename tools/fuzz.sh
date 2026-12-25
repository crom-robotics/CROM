#!/usr/bin/env bash
# Copyright 2026 Intelligent Robotics Lab
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

# The fuzz targets of crom/fuzz (Aud-19, D-164), each for SECONDS (20 by default: the smoke of
# the CI; 600 for a real run), from its seeds (crom/fuzz/seeds/<target>) and what earlier runs
# found (crom/fuzz/corpus/<target>, not kept in git). What breaks one is left in
# crom/fuzz/artifacts/<target>. Needs nightly and cargo-fuzz (cargo +nightly install cargo-fuzz).
# Usage: tools/fuzz.sh [seconds] [target...]   (every target by default)
set -euo pipefail
cd "$(dirname "$0")/../crom/fuzz"
seconds="${1:-20}"
shift || true
targets=("$@")
[ ${#targets[@]} -gt 0 ] || targets=(cdr msg yaml abi system recording)
failed=()
for t in "${targets[@]}"; do
  mkdir -p "corpus/$t"
  seeds=()
  [ -d "seeds/$t" ] && seeds=("seeds/$t")
  echo "=== $t ($seconds s)"
  if ! cargo +nightly fuzz run "$t" "corpus/$t" "${seeds[@]}" -- \
      -max_total_time="$seconds" -rss_limit_mb=2048 -timeout=10 -print_final_stats=1; then
    failed+=("$t")
  fi
done
if [ ${#failed[@]} -gt 0 ]; then
  echo "broken: ${failed[*]} (crom/fuzz/artifacts)"
  exit 1
fi
