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

# The unsafe code of each crate against its budget (D-89): it may only go down. Counts
# `unsafe` blocks, functions, impls and extern blocks in the sources of each crate.
#
#   tools/unsafe_budget.sh                    check (fails if a crate is over its budget)
#   tools/unsafe_budget.sh --update           lower the budget to what there is now
#   tools/unsafe_budget.sh --raise "<why>"    set it to what there is now, even higher, saying
#                                             why in the budget file (one block per operation
#                                             counts more blocks for the same code, for example)
set -euo pipefail
cd "$(dirname "$0")/../crom"
budget=unsafe-budget.txt
count() {
  { grep -rhoE '\bunsafe (\{|fn|impl|extern)' "crates/$1/src" --include='*.rs' 2>/dev/null || true; } | wc -l
}
failed=0
declare -A allowed
while read -r crate n; do
  [[ -z "$crate" || "$crate" == \#* ]] && continue
  allowed[$crate]=$n
done < "$budget"
for dir in crates/*/; do
  crate=$(basename "$dir")
  now=$(count "$crate")
  max=${allowed[$crate]:-0}
  if [[ "${1:-}" == "--update" || "${1:-}" == "--raise" ]]; then
    if (( now > max )) && [[ "${1:-}" == "--update" ]]; then
      echo "$crate: $now is over its budget $max; the budget does not go up" >&2
      failed=1
    fi
    allowed[$crate]=$now
  elif (( now > max )); then
    echo "$crate: $now unsafe, over its budget of $max (D-89: it only goes down)" >&2
    failed=1
  else
    printf '%-12s %4d of %4d\n' "$crate" "$now" "$max"
  fi
done
if [[ "${1:-}" == "--raise" && -z "${2:-}" ]]; then
  echo "--raise needs the reason" >&2
  exit 1
fi
if [[ ( "${1:-}" == "--update" || "${1:-}" == "--raise" ) && $failed == 0 ]]; then
  reasons=$(grep '^# raised' "$budget" || true)
  {
    echo "# unsafe per crate (tools/unsafe_budget.sh): it may only go down (D-89)"
    [[ -n "$reasons" ]] && echo "$reasons"
    [[ "${1:-}" == "--raise" ]] && echo "# raised $(date +%F): ${2}"
    for crate in $(printf '%s\n' "${!allowed[@]}" | sort); do echo "$crate ${allowed[$crate]}"; done
  } > "$budget"
  cat "$budget"
fi
exit $failed
