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

# Sanitizers on the C interface and the C and C++ bindings (D-164, 8.28): libcrom_c built with
# the sanitizer of Rust (nightly -Zsanitizer), the C program of crom-sys and the gtests of
# crom_cpp built with the same one of gcc, and the Rust tests of crom-sys (they call every C
# function) under it too.
#   address: AddressSanitizer, LeakSanitizer and UndefinedBehaviorSanitizer (C and C++)
#   thread:  ThreadSanitizer (std rebuilt with it: -Zbuild-std)
# Usage: tools/sanitizers.sh [address|thread]...   (both by default)
# Needs: nightly with rust-src, gcc/g++ with libasan, libubsan and libtsan, the sources of
# googletest (/usr/src/googletest, Ubuntu's googletest), ROS sourced (message types to
# generate the C++ headers from). CROM_SANITIZER_TARGET: where to build (crom/target-san).
# Suppressions: tools/sanitizers/*.supp, each entry with why it is not CROM's.
set -euo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
cd "$root/crom"
host="$(rustc +nightly -vV | sed -n 's/^host: //p')"
base="${CROM_SANITIZER_TARGET:-$root/crom/target-san}"
gtest="${GTEST_SOURCES:-/usr/src/googletest/googletest}"
modes=("$@")
[ ${#modes[@]} -gt 0 ] || modes=(address thread)
supp="$root/tools/sanitizers"
failed=()
# Reports with file and line: llvm-symbolizer where there is one (the runtime of Rust needs it).
symbolizer="$(command -v llvm-symbolizer || ls /usr/lib/llvm-*/bin/llvm-symbolizer 2>/dev/null | tail -1 || true)"
if [ -n "$symbolizer" ]; then export ASAN_SYMBOLIZER_PATH="$symbolizer" TSAN_SYMBOLIZER_PATH="$symbolizer"; fi

for mode in "${modes[@]}"; do
  case "$mode" in
    address)
      rust=(-Zsanitizer=address)
      cflags=(-fsanitize=address,undefined -fno-sanitize-recover=undefined)
      build_std=()
      export ASAN_OPTIONS="detect_leaks=1:abort_on_error=1:detect_stack_use_after_return=1:suppressions=$supp/asan.supp"
      export LSAN_OPTIONS="suppressions=$supp/lsan.supp:print_suppressions=0"
      export UBSAN_OPTIONS="print_stacktrace=1:halt_on_error=1:suppressions=$supp/ubsan.supp"
      ;;
    thread)
      rust=(-Zsanitizer=thread)
      cflags=(-fsanitize=thread)
      build_std=(-Zbuild-std)
      # die_after_fork=0: the death tests of gtest fork a process with threads, which TSan
      # refuses by default (a limit of the tool, not a finding).
      export TSAN_OPTIONS="${TSAN_SYMBOLIZER_PATH:+external_symbolizer_path=$TSAN_SYMBOLIZER_PATH:}die_after_fork=0:halt_on_error=1:second_deadlock_stack=1:suppressions=$supp/tsan.supp"
      ;;
    *) echo "unknown sanitizer: $mode (address or thread)" >&2; exit 2 ;;
  esac
  echo "=== $mode"
  target="$base/$mode"
  export CARGO_TARGET_DIR="$target"
  export RUSTFLAGS="${rust[*]} -Cforce-frame-pointers=yes"
  export RUSTDOCFLAGS="$RUSTFLAGS"
  pre=(+nightly --config profile.dev.debug=1 "${build_std[@]}")
  post=(--target "$host")
  out="$target/$host/debug"

  # The library and the generator of the C++ headers, with the sanitizer.
  cargo "${pre[@]}" build "${post[@]}" -p crom-sys --lib
  cargo "${pre[@]}" build "${post[@]}" -p crom-cli --bin crom
  work="$target/c"
  rm -rf "$work" && mkdir -p "$work"
  ln -sf "$out/libcrom_c.so" "$work/libcrom_c.so.0"
  link=(-L"$out" -lcrom_c -Wl,-rpath,"$work" -fno-omit-frame-pointer -g)
  shm="/dev/shm/crom-sanitizers-$mode-$$"
  trap 'rm -rf "$shm"' EXIT

  # The C program of crom-sys: C, and the header as C++.
  inc=(-I"$root/crom/crates/crom-sys/include")
  gcc -std=c99 -Wall -Wextra -Werror "${cflags[@]}" "${inc[@]}" crates/crom-sys/tests/c/smoke.c "${link[@]}" -o "$work/smoke_c"
  g++ -x c++ -std=c++17 -Wall -Wextra -Werror "${cflags[@]}" "${inc[@]}" crates/crom-sys/tests/c/smoke.c "${link[@]}" -o "$work/smoke_cpp"
  for p in smoke_c smoke_cpp; do
    rm -rf "$shm" && mkdir -p "$shm"
    if [ "$("$work/$p" "$shm")" = "ok" ]; then echo "ok   $mode $p"; else echo "FAIL $mode $p"; failed+=("$mode $p"); fi
  done

  # The gtests of crom_cpp that need no other library (test_no_alloc replaces operator new,
  # test_watch is linked with libcrom_watch, test_fixtures compiles every installed type).
  g++ -std=c++17 "${cflags[@]}" -g -I"$gtest/include" -I"$gtest" -c "$gtest/src/gtest-all.cc" -o "$work/gtest-all.o"
  g++ -std=c++17 "${cflags[@]}" -g -I"$gtest/include" -c "$gtest/src/gtest_main.cc" -o "$work/gtest_main.o"
  gen() { "$out/crom" generate cpp --out "$work/gen" "$@" > /dev/null; }
  gen std_msgs/msg/String sensor_msgs/msg/Image geometry_msgs/msg/PoseWithCovariance \
    rcl_interfaces/msg/ParameterDescriptor sensor_msgs/msg/NavSatStatus std_msgs/msg/Empty std_msgs/msg/ColorRGBA \
    example_interfaces/srv/AddTwoInts example_interfaces/action/Fibonacci geometry_msgs/msg/PointStamped \
    geometry_msgs/msg/PoseStamped geometry_msgs/msg/Vector3Stamped geometry_msgs/msg/QuaternionStamped \
    geometry_msgs/msg/TransformStamped geometry_msgs/msg/WrenchStamped geometry_msgs/msg/PoseWithCovarianceStamped \
    geometry_msgs/msg/Twist
  for t in test_cdr test_api test_smart_ptr test_tf_parity; do
    g++ -std=c++17 "${cflags[@]}" -g -fno-omit-frame-pointer -I"$root/crom_cpp/include" "${inc[@]}" -I"$work/gen" \
      -I"$gtest/include" -DCROM_TF2_FIXTURES="\"$root/crom/crates/crom/tests/fixtures/tf2_parity.txt\"" \
      "$root/crom_cpp/test/$t.cpp" "$work/gtest-all.o" "$work/gtest_main.o" "${link[@]}" -pthread -o "$work/$t"
    rm -rf "$shm" && mkdir -p "$shm"
    # The tests that drive the command line (crom fault) find the one built here.
    if (cd "$work" && timeout -s KILL 900 env PATH="$out:$PATH" CROM_SHM_DIR="$shm" CROM_AUTOSTART=0 "./$t" --gtest_brief=1 > "$work/$t.log" 2>&1); then
      echo "ok   $mode $t"
    else
      echo "FAIL $mode $t (see $work/$t.log)"; tail -40 "$work/$t.log"; failed+=("$mode $t")
    fi
  done

  # The Rust tests of the C interface (the C program above stands for c_program.rs, which
  # builds its own library without the sanitizer's runtime).
  # Bounded: a test that hangs is a finding, not a job that never ends.
  if timeout -s KILL 1800 cargo "${pre[@]}" test "${post[@]}" -p crom-sys --no-fail-fast -- --test-threads=4 \
      --skip a_c_program_uses_the_library --skip the_header_is_valid_cpp_too; then
    echo "ok   $mode crom-sys tests"
  else
    failed+=("$mode crom-sys tests")
  fi
  rm -rf "$shm"
done

if [ ${#failed[@]} -gt 0 ]; then
  printf 'failed: %s\n' "${failed[@]}"
  exit 1
fi
echo "sanitizers: no findings"
