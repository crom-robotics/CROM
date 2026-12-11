#!/usr/bin/env bash
# Miri (D-89) over what runs without the operating system: codecs, protocols, words.
# Needs the nightly toolchain with miri: rustup toolchain install nightly --component miri,rust-src
# What touches mmap, futex or pidfd is left out (Miri does not emulate it): see roadmap D-89.
set -euo pipefail
cd "$(dirname "$0")/../crom"
export MIRIFLAGS="${MIRIFLAGS:--Zmiri-disable-isolation}"
cargo +nightly miri test -p crom-idl --lib
cargo +nightly miri test -p crom --lib -- \
  --skip control::tests::a_request_that_comes_while_a_cycle_begins_its_ports_waits_for_the_next_cycle_for_all \
  --skip control::tests::more_pages_than_room_in_one_cycle_are_read_live
cargo +nightly miri test -p crom-shm --lib -- --exact tests::a_process_reads_its_own_start_as_the_others_do tests::entry_word_packing_round_trips_at_the_edges tests::futex_wait_returns_for_every_benign_reason tests::geometry_rejects_out_of_range_values tests::geometry_strides_and_offsets tests::header_layout_is_stable_and_small tests::latest_word_packing_round_trips_at_the_edges tests::names_encode_without_dots_or_slashes tests::pick_free_across_bitmap_word_boundaries tests::pick_free_skips_latest_and_hazards tests::pin_on_empty_slot_clears_the_hazard tests::proc_stat_parsing tests::stale_tentative_hazard_cannot_starve_the_writer tests::wait_handshake_steps 
