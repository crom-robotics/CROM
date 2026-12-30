// Copyright 2026 Intelligent Robotics Lab
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

//! Pin/publish protocol: hazard pointers across processes.
//!
//! This module only uses `core`, so a `no_std` profile can reuse it.
//!
//! State per slot: `latest` (in the writer segment) packs the sequence number
//! and the index of the buffer holding the newest sample. Each reader owns one
//! `hazard` word (in its own segment) naming the buffer it is reading.
//!
//! **Reader ([`pin`])**: load `latest`, store its index in `hazard`, load
//! `latest` again; if unchanged the buffer is pinned, otherwise retry.
//!
//! **Writer**: (1) take the table of readers the discoverer of its process published last
//! (D-170), (2) [`pick_free`] a buffer that is neither `latest` nor in any hazard of the
//! table, (3) fill it, (4) [`publish`] it by storing `latest`.
//!
//! # Why a pinned buffer is never rewritten
//!
//! All accesses are `SeqCst`, so they form one total order. Let a reader hold
//! a valid pin on buffer `b`: it stored `hazard = b` at `t_h` and then
//! validated `latest == (s, b)` at `t_v > t_h`. Since sequence numbers never
//! repeat, `b` was the latest buffer during the whole interval `[t_h', t_v]`
//! for the load `t_h' < t_h`, in particular at `t_v`.
//!
//! Suppose the writer picks `b` in publication `k`. It only picks buffers
//! different from the current latest, so `latest` moved away from `b` in some
//! earlier publication `j < k`, at `store_j > t_v`. The hazard scan of `k`
//! runs after `store_{k-1} >= store_j > t_v > t_h`, so it observes the hazard
//! unless the reader cleared it (and then the pin is gone). Contradiction.
//!
//! The scan only covers the readers of the table the publication takes. A
//! reader pins only once its writer *took* it (its ack, in the registry, holds
//! its id): the discoverer of the writer's process maps its segment, publishes
//! a table with it (the table is made current), and only then stores the ack.
//! A publication takes the current table when it begins. The reader loads its
//! ack before `t_h < store_j`; publication `k` begins after `store_{k-1} >=
//! store_j`, so after the ack, hence after that table was made current: it
//! takes that table or a later one, and every later table holds the reader
//! while it is registered. (Before D-170 the writer mapped new readers itself,
//! inside the publication: system calls on the publishing path.)
//!
//! # Progress
//!
//! With `n >= readers + 2` buffers the writer is wait-free, provided it loads
//! each hazard **once** per publication: every reader then contributes at
//! most one busy buffer, plus the latest, so one is always free. Loading a
//! hazard several times breaks this: a reader that stores a stale tentative
//! index between two loads looks like two pins (found by the stress tests).
//! The tentative, not yet validated hazard is harmless for safety: it only
//! makes one more buffer look busy.
//!
//! A reader retries only when the writer publishes in between: it is lock-free.
//!
//! **Bounded readers ([`pin_within`], D-177).** A real-time reader of a slot without help
//! tries at most [`BOUNDED_ATTEMPTS`] times: if a publication overtakes every try it pins
//! nothing ([`Overtaken`]) and the caller counts the read as *busy*. Its step stays bounded;
//! the sample it missed is still the latest one at its next read.
//!
//! # Wait-free readers (Aud-1), for the slots that declare it
//!
//! In a slot of a real-time or `fixed` topic the reader ends in a bounded number of steps,
//! however fast the writer publishes. Nobody writes the memory of another (D-113): the
//! writer helps in its own memory. Each reader has, in its segment, `ann` (a token of its
//! own, never 0, while it pins); the writer has, in its, `help_token[r]` and `help_word[r]`.
//!
//! **Reader ([`pin_helped`])**: store `ann = t` (a new token); then at most twice: load
//! `latest`, store its index in `hazard`, load `latest` again, and if unchanged it is
//! pinned (`ann = 0`). If both fail: `help_token[r]` is `t` (below), and `help_word[r]` is
//! a buffer the writer keeps for it while `ann` stays `t`; the reader stores it in its
//! `hazard` and only then `ann = 0`. The writer loads `ann` before `hazard`: a scan that
//! loads `ann` after it went to 0 loads `hazard` after it holds the buffer.
//!
//! **Writer ([`pick_free_helping`])**: for each reader, `ann` then `hazard`, loaded once:
//! the hazard is busy; if `ann` is a token `t`, the buffer of `help_word[r]` is busy when
//! `help_token[r] == t`, otherwise the writer first stores `help_word[r] = latest` and then
//! `help_token[r] = t`, and that buffer is busy.
//!
//! **Why two tries are enough.** Let the reader store `ann = t` at `a`, and fail its second
//! validation: some publication `P2` stored `latest` between its second load of `latest`
//! and that validation, and some `P1` between its first load and the first validation,
//! which came after `a`. The writer is one thread: `P2` scanned after `P1` stored, so after
//! `a`, and saw `ann = t` (the reader changes it only when it is done). So `P2` stored
//! `help_token[r] = t` and `help_word[r]` (or an earlier scan did) before storing `latest`:
//! the reader loads them after its validation saw that `latest`, so it finds both. The
//! order of the two stores does not matter (a loom model checks it).
//!
//! **Why a helped buffer is never rewritten.** `help_word[r]` names the latest buffer when
//! the writer scanned: written whole and published (the writer gives nothing before its
//! first publication; `P2` scanned after `P1` stored, so it has one to give). From that scan on, every publication
//! finds `ann = t` and `help_token[r] = t`, and keeps the buffer busy, until the reader
//! changes `ann`, which it does only once its hazard holds the buffer. A scan loads `ann`
//! and then `hazard`: if it loads `ann = t` the help keeps the buffer, otherwise `ann` went
//! to 0 before, and the hazard, stored before that, keeps it. `help_word[r]` is never
//! written again while `ann = t`: it is only written when `help_token[r]` differs.
//!
//! **Progress of the writer.** A reader makes at most two buffers busy at once (its hazard
//! and its help, while it pins), plus the latest: with `n >= 2 * readers + 2` buffers one
//! is always free.
//!
//! # Blocking wait
//!
//! A reader can sleep until the next publication. Two more words take part:
//! `notify` (in the writer segment) is bumped on every publication and is the
//! word the reader sleeps on; `waiting` (in the reader's own segment) says
//! the reader is, or is about to be, asleep.
//!
//! **Waiter ([`prepare_wait`])**: store `waiting = 1`, load `notify` as the
//! value to sleep on, then check again whether there is something to read.
//! Only if there is nothing does it sleep, and the sleep itself is "block
//! unless `notify` differs from the value loaded" (a futex).
//!
//! **Writer ([`notify_publish`])**: after storing `latest`, bump `notify`,
//! then load every `waiting`; if any is set, wake the sleepers.
//!
//! No wake-up is lost. Take a publication `P` (store of `latest`, then bump
//! of `notify`) and a waiter that goes to sleep. If the bump precedes the
//! waiter's load of `notify`, so does the store of `latest`, and the waiter's
//! later check sees the sample and does not sleep. Otherwise the bump follows
//! that load: either the sleep finds `notify` changed and returns at once, or
//! the waiter is asleep (or will be) on the old value and the writer's load of
//! `waiting`, which comes after the bump and hence after the waiter's store,
//! sees it and wakes. The check for sleepers is atomic with the sleep inside
//! the kernel, so a wake issued between the comparison and the sleep is kept.
//!
//! `waiting` lives in the reader's segment, not in shared control memory:
//! readers never write the writer's memory, the writer already walks those
//! segments (same cache line as the hazard), and when a dead reader is
//! reclaimed its segment is dropped, so a stale flag cannot cost a wake-up per
//! publication for ever. `notify` wraps after 2^32 publications; a sleeper
//! would need exactly that many between its load and its sleep to be fooled.

#[cfg(not(loom))]
pub use core::sync::atomic::{AtomicU32, AtomicU64};
#[cfg(loom)]
pub use loom::sync::atomic::{AtomicU32, AtomicU64};

use core::sync::atomic::Ordering::SeqCst;

/// Store-load barrier of the Dekker-style handshakes of this protocol.
///
/// `SeqCst` accesses already provide it on real targets, so this compiles to
/// nothing. loom models `SeqCst` accesses as `AcqRel` (a documented
/// limitation) and only honours the total order through an explicit fence.
#[inline(always)]
pub fn barrier() {
    #[cfg(loom)]
    loom::sync::atomic::fence(SeqCst);
}

/// Hazard value meaning "nothing pinned".
pub const NO_HAZARD: u64 = u64::MAX;
/// Bits of `latest` used by the buffer index.
pub const IDX_BITS: u32 = 16;
/// Largest sequence number that fits in `latest`.
pub const MAX_SEQ: u64 = (1 << (64 - IDX_BITS)) - 1;

/// Packs a sequence number and a buffer index into a `latest` word.
#[must_use]
pub const fn pack(seq: u64, idx: u32) -> u64 {
    (seq << IDX_BITS) | (idx as u64 & ((1 << IDX_BITS) - 1))
}

/// Sequence number of a `latest` word; 0 means nothing published yet.
#[must_use]
pub const fn seq_of(word: u64) -> u64 {
    word >> IDX_BITS
}

/// Buffer index of a `latest` word.
#[must_use]
pub const fn idx_of(word: u64) -> u32 {
    (word & ((1 << IDX_BITS) - 1)) as u32
}

/// Pins the latest buffer. Returns its `latest` word, or `None` if empty.
pub fn pin(latest: &AtomicU64, hazard: &AtomicU64) -> Option<u64> {
    pin_counted(latest, hazard).0
}

/// [`pin`], and how many times it had to try again (a publication came in between).
pub fn pin_counted(latest: &AtomicU64, hazard: &AtomicU64) -> (Option<u64>, u64) {
    match pin_within(latest, hazard, u64::MAX) {
        Ok(pinned) => pinned,
        // u64::MAX tries are never all overtaken.
        Err(Overtaken) => (None, u64::MAX),
    }
}

/// Tries a real-time read of a slot without help makes before it gives *busy* (D-177).
/// Measured (`crom-shm/tests/bounded.rs`, release) against a writer publishing flat out
/// from another core, far more than any real topic: with 64-byte messages (8 million a
/// second) 0.3 % of reads needed more than 16 tries; with 4 KiB ones (7 million a second)
/// none of 50 million needed more than 10. A writer at a few kHz overtakes a try (some
/// 100 ns) about once in a thousand reads. Sixteen tries cost a step at most a few us.
pub const BOUNDED_ATTEMPTS: u64 = 16;

/// [`pin_counted`] that tries at most `attempts` times (at least once): [`Overtaken`] when
/// a publication came in between every time, with nothing pinned.
pub fn pin_within(latest: &AtomicU64, hazard: &AtomicU64, attempts: u64) -> Result<(Option<u64>, u64), Overtaken> {
    pin_within_by(|| latest.load(SeqCst), hazard, attempts)
}

/// [`pin_within`] with `latest` read by `load`: the same steps, so that a test can say what
/// each load sees (a publication between every two of them) instead of racing a writer.
pub fn pin_within_by(
    mut load: impl FnMut() -> u64,
    hazard: &AtomicU64,
    attempts: u64,
) -> Result<(Option<u64>, u64), Overtaken> {
    let mut retries = 0;
    loop {
        let word = load();
        if seq_of(word) == 0 {
            hazard.store(NO_HAZARD, SeqCst);
            return Ok((None, retries));
        }
        hazard.store(u64::from(idx_of(word)), SeqCst);
        barrier();
        // Validation: the buffer was still the latest after the hazard was visible.
        if load() == word {
            return Ok((Some(word), retries));
        }
        retries += 1;
        if retries >= attempts {
            hazard.store(NO_HAZARD, SeqCst);
            return Err(Overtaken);
        }
    }
}

/// Every try of a bounded pin was overtaken by a publication (D-177): nothing is pinned.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Overtaken;

/// Releases the pin held through `hazard`.
pub fn unpin(hazard: &AtomicU64) {
    hazard.store(NO_HAZARD, SeqCst);
}

/// Words of scratch space [`pick_free`] needs for `n_buffers` buffers.
#[must_use]
pub const fn busy_words(n_buffers: u32) -> usize {
    (n_buffers as usize).div_ceil(64)
}

/// Picks the lowest buffer that is neither the latest nor pinned.
///
/// `hazards` must yield the hazard word of every registered reader; each is
/// loaded exactly once (see the progress note in the module docs). `busy` is
/// scratch space of at least [`busy_words`] words; `None` if it is too small
/// or no buffer is free.
pub fn pick_free<'a, I>(n_buffers: u32, latest_idx: u32, hazards: I, busy: &mut [u64]) -> Option<u32>
where
    I: Iterator<Item = &'a AtomicU64>,
{
    let words = busy_words(n_buffers);
    let busy = busy.get_mut(..words)?;
    for word in busy.iter_mut() {
        *word = 0;
    }
    let mut mark = |idx: u64| {
        if idx < n_buffers as u64 {
            busy[(idx / 64) as usize] |= 1 << (idx % 64);
        }
    };
    mark(latest_idx as u64);
    for hazard in hazards {
        mark(hazard.load(SeqCst));
    }
    for (w, &word) in busy.iter().enumerate() {
        if word != u64::MAX {
            let idx = w as u32 * 64 + (!word).trailing_zeros();
            return if idx < n_buffers { Some(idx) } else { None };
        }
    }
    None
}

/// `ann` of a reader that is not pinning, and `help_token` of a reader not helped yet.
pub const NO_TOKEN: u64 = 0;

// The low bits of a token count the pins of its reader; the high ones are its id.
const TOKEN_COUNT: u64 = (1 << 24) - 1;

/// The token of the next helped pin of the reader `id` (never 0) after `last`: never
/// [`NO_TOKEN`], and never one of another reader of the slot (its id is in it), so a help
/// left for whoever had its registry entry before never matches it (D-170). Ids fit in 40
/// bits.
#[must_use]
pub const fn next_token(last: u64, id: u64) -> u64 {
    let count = (last & TOKEN_COUNT) % TOKEN_COUNT + 1;
    (id << 24) | count
}

/// Pins the latest buffer in a slot with help (see the module docs): bounded, whatever the
/// writer does. `token` is new for each pin and never [`NO_TOKEN`]. As [`pin_counted`]:
/// the `latest` word (`None` if empty) and the failed validations (0 to 2). Either way the
/// buffer ends pinned by `hazard`, so it is released with [`unpin`]. [`Unhelped`] when the
/// writer left no help (a writer that breaks the protocol): nothing is pinned then.
pub fn pin_helped(
    latest: &AtomicU64,
    hazard: &AtomicU64,
    ann: &AtomicU64,
    help_token: &AtomicU64,
    help_word: &AtomicU64,
    token: u64,
) -> Result<(Option<u64>, u64), Unhelped> {
    ann.store(token, SeqCst);
    barrier();
    for retries in 0..2 {
        let word = latest.load(SeqCst);
        if seq_of(word) == 0 {
            hazard.store(NO_HAZARD, SeqCst);
            ann.store(NO_TOKEN, SeqCst);
            return Ok((None, retries));
        }
        hazard.store(u64::from(idx_of(word)), SeqCst);
        barrier();
        if latest.load(SeqCst) == word {
            ann.store(NO_TOKEN, SeqCst);
            return Ok((Some(word), retries));
        }
    }
    // Two publications came in between: the second one left a buffer for this token.
    if help_token.load(SeqCst) != token {
        hazard.store(NO_HAZARD, SeqCst);
        ann.store(NO_TOKEN, SeqCst);
        return Err(Unhelped);
    }
    let word = help_word.load(SeqCst);
    // The help becomes a plain pin: hazard first, then `ann` goes. The writer loads `ann`
    // before `hazard`, so every scan sees one of the two.
    hazard.store(u64::from(idx_of(word)), SeqCst);
    barrier();
    ann.store(NO_TOKEN, SeqCst);
    Ok((Some(word), 2))
}

/// Two publications overtook a reader of a slot with help, and its writer left it nothing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Unhelped;

/// The words of one reader for [`pick_free_helping`]: its `hazard` and `ann` (its memory),
/// and the writer's `help_token` and `help_word` for it (the writer's memory).
pub struct Helped<'a> {
    /// The reader's hazard.
    pub hazard: &'a AtomicU64,
    /// The reader's announcement.
    pub ann: &'a AtomicU64,
    /// The token the writer last helped.
    pub help_token: &'a AtomicU64,
    /// The buffer it gave for that token.
    pub help_word: &'a AtomicU64,
}

/// [`pick_free`] for a slot with help: the writer also keeps, for each reader that
/// announces a pin, a buffer it can take (see the module docs). `latest` is the current
/// `latest` word. Each word of a reader is loaded once.
pub fn pick_free_helping<'a, I>(n_buffers: u32, latest: u64, readers: I, busy: &mut [u64]) -> Option<u32>
where
    I: Iterator<Item = Helped<'a>>,
{
    let words = busy_words(n_buffers);
    let busy = busy.get_mut(..words)?;
    for word in busy.iter_mut() {
        *word = 0;
    }
    let mut mark = |idx: u64| {
        if idx < n_buffers as u64 {
            busy[(idx / 64) as usize] |= 1 << (idx % 64);
        }
    };
    mark(u64::from(idx_of(latest)));
    for r in readers {
        // `ann` before `hazard`: a reader moving its help to its hazard is seen in one.
        let token = r.ann.load(SeqCst);
        mark(r.hazard.load(SeqCst));
        // Nothing published yet: nothing to give (a reader that sees it empty stops).
        if token == NO_TOKEN || seq_of(latest) == 0 {
            continue;
        }
        if r.help_token.load(SeqCst) != token {
            r.help_word.store(latest, SeqCst);
            r.help_token.store(token, SeqCst);
        }
        mark(u64::from(idx_of(r.help_word.load(SeqCst))));
    }
    for (w, &word) in busy.iter().enumerate() {
        if word != u64::MAX {
            let idx = w as u32 * 64 + (!word).trailing_zeros();
            return if idx < n_buffers { Some(idx) } else { None };
        }
    }
    None
}

/// Makes buffer `idx` the latest, with sequence number `seq`.
pub fn publish(latest: &AtomicU64, seq: u64, idx: u32) {
    latest.store(pack(seq, idx), SeqCst);
    barrier();
}

/// First half of a blocking wait: announces the waiter and decides whether to sleep.
///
/// `pending` says whether there is already something for the reader (a newer
/// sample, or the slot closed). Returns the `notify` value to sleep on, or
/// `None` if the reader must not sleep; `waiting` is then already cleared.
/// After sleeping, call [`finish_wait`].
pub fn prepare_wait(waiting: &AtomicU32, notify: &AtomicU32, pending: impl FnOnce() -> bool) -> Option<u32> {
    waiting.store(1, SeqCst);
    barrier();
    let expected = notify.load(SeqCst);
    // Checked after the announcement: a publication from here on sees `waiting`.
    if pending() {
        waiting.store(0, SeqCst);
        return None;
    }
    Some(expected)
}

/// Second half of a blocking wait: the reader is awake again.
pub fn finish_wait(waiting: &AtomicU32) {
    waiting.store(0, SeqCst);
}

/// Writer side, right after [`publish`]: bumps `notify` and reports whether
/// any reader in `waiters` must be woken. Each flag is loaded once.
pub fn notify_publish<'a, I>(notify: &AtomicU32, waiters: I) -> bool
where
    I: Iterator<Item = &'a AtomicU32>,
{
    notify.fetch_add(1, SeqCst);
    barrier();
    let mut any = false;
    for waiting in waiters {
        any |= waiting.load(SeqCst) != 0;
    }
    any
}
