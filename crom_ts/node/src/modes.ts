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

// The modes of the system (D-105, D-121), from a program (D-120): asked for never waiting,
// also in a step; how it went, looked at in later steps or waited for away from Node.

import { CromError, Status } from '@crom/types';
import { check, decodeList, koffi, lib, taken, text, toldError, waitNs } from './lib.ts';

const CStatus = koffi.struct('crom_mode_status_t', {
  size: 'size_t',
  number: 'uint64_t',
  asked: 'const char *',
  reached: 'const char *',
  phase: 'int32_t',
  cause: 'const char *',
  missing: 'const void *',
  missing_count: 'size_t',
  names: 'const void *',
  name_count: 'size_t',
});
const CEvent = koffi.struct('crom_mode_event_t', {
  size: 'size_t',
  wall_ns: 'int64_t',
  domain_ns: 'int64_t',
  from: 'const char *',
  to: 'const char *',
  cause: 'const char *',
  phase: 'int32_t',
  took_ns: 'int64_t',
  detail: 'const void *',
  detail_count: 'size_t',
});
export const MODES_LAYOUT: Record<string, unknown> = { crom_mode_status_t: CStatus, crom_mode_event_t: CEvent };

const modesCreate = lib.func('int crom_modes_create(void *, const char *, _Out_ void **)');
const modesDestroy = lib.func('void crom_modes_destroy(void *)');
const modesStatus = lib.func('int crom_modes_status(void *, _Out_ void **, _Out_ void **)');
const modesHistory = lib.func('int crom_modes_history(void *, size_t, _Out_ void **, _Out_ void **, _Out_ size_t *)');
const answerFree = lib.func('void crom_modes_answer_free(void *)');
const modesSet = lib.func('int crom_modes_set(void *, const char *, const char *, _Out_ void **)');
const requestOutcome = lib.func('int crom_mode_request_outcome(void *, _Out_ int32_t *, _Out_ void **, _Out_ void **, _Out_ int32_t *)');
const requestWait = lib.func(
  'int crom_mode_request_wait(void *, int64_t, _Out_ int32_t *, _Out_ void **, _Out_ void **, _Out_ int32_t *, _Out_ void **)',
);
const requestDestroy = lib.func('void crom_mode_request_destroy(void *)');

const CHANGING = 0;
const REACHED = 1;
/** @internal How a change or a request did not happen (CROM_MODE_HOW_*). */
export const HOW = ['', 'failed', 'withdrawn', 'in_progress', 'superseded'] as const;
const PHASES = ['changing', 'reached', 'failed'] as const;

/** How a change of mode ended. */
export interface ModeOutcome {
  /** Whether the requested mode was reached. */
  reached: boolean;
  /** The mode it is in after a failure (a fallback, or the safe one); undefined for none. */
  now?: string;
  /** Why it failed. */
  why?: string;
  /** How it failed: 'failed', 'withdrawn', 'in_progress' or 'superseded'. */
  how?: (typeof HOW)[number];
}

/** What the daemon says of the modes. */
export interface ModeStatus {
  /** Number of the latest mode request. */
  number: bigint;
  /** Mode requested by the latest request. */
  asked: string;
  /** Reached mode, or null when the change did not reach one. */
  reached?: string;
  /** Current phase or terminal state of the request. */
  phase: (typeof PHASES)[number];
  /** Reason recorded for the outcome. */
  cause: string;
  /** Items that prevented the change from completing. */
  missing: string[];
  /** The modes, from the most capable to the safest. */
  names: string[];
}

/** A change in the history of the modes. */
export interface ModeEvent {
  /** Time of the event on the wall clock in nanoseconds. */
  wallNs: bigint;
  /** Time of the event on the domain clock in nanoseconds. */
  domainNs: bigint;
  /** Mode at the start of the change, if any. */
  from?: string;
  /** Mode requested by the change. */
  to: string;
  /** Reason recorded for the outcome. */
  cause: string;
  /** Outcome of the change. */
  phase: (typeof PHASES)[number];
  /** Elapsed time of the change. */
  took: number;
  /** Additional messages recorded during the change. */
  detail: string[];
}

function texts(pointer: unknown, count: unknown): string[] {
  return Number(count) === 0 || !pointer ? [] : (koffi.decode(pointer, 'const char *', Number(count)) as string[]);
}

function given(pointer: unknown): string | undefined {
  return pointer ? taken(pointer) : undefined;
}

function outcomeOf(phase: number, now: unknown, why: unknown, how: number): ModeOutcome | undefined {
  // The texts are the caller's: taken (and freed) whatever the phase.
  const nowText = given(now);
  const whyText = given(why);
  if (phase === CHANGING) return undefined;
  if (phase === REACHED) return { reached: true };
  return { reached: false, ...(nowText !== undefined ? { now: nowText } : {}), ...(whyText !== undefined ? { why: whyText } : {}), how: HOW[how] ?? 'failed' };
}

// A request nobody closed goes when it is collected: the change goes on regardless.
const forgotten = new FinalizationRegistry((handle: unknown) => requestDestroy(handle));

/** A change asked for: how it ended, looked at never waiting, or waited for. */
export class ModeRequest {
  /** @internal */ handle: unknown;
  private waiting = false;

  /** @internal */
  constructor(handle: unknown) {
    this.handle = handle;
    forgotten.register(this, handle, this);
  }

  /** How it ended, once it has; undefined while it is made. Never waits. */
  outcome(): ModeOutcome | undefined {
    const phase = [0];
    const now: unknown[] = [null];
    const why: unknown[] = [null];
    const how = [0];
    check(requestOutcome(this.free(), phase, now, why, how));
    return outcomeOf(phase[0] as number, now[0], why[0], how[0] as number);
  }

  /** Waits at most `timeout` seconds for how it ended, away from the thread of Node; a
   * CromError with Status.Mode if no answer came in time. Not for a step. */
  wait(timeout = 10): Promise<ModeOutcome> {
    let handle: unknown;
    let ns: bigint;
    try {
      ns = waitNs(timeout, 'timeout');
      handle = this.free();
    } catch (e) {
      return Promise.reject(e);
    }
    this.waiting = true;
    return new Promise((resolve, reject) => {
      const phase = [0];
      const now: unknown[] = [null];
      const why: unknown[] = [null];
      const how = [0];
      const said: unknown[] = [null];
      requestWait.async(handle, ns, phase, now, why, how, said, (error: unknown, code: number) => {
        this.waiting = false;
        if (error) return reject(error);
        if (code !== Status.Ok) return reject(toldError(code, said[0]));
        resolve(outcomeOf(phase[0] as number, now[0], why[0], how[0] as number) ?? { reached: false, why: 'still changing' });
      });
    });
  }

  /** Lets go of it; the change goes on. */
  close(): void {
    if (this.waiting) throw new CromError(Status.WouldBlock, 'a wait for this change is in flight');
    if (this.handle) {
      forgotten.unregister(this);
      requestDestroy(this.handle);
    }
    this.handle = null;
  }

  private free(): unknown {
    if (!this.handle) throw new CromError(Status.Closed, 'the request is closed');
    if (this.waiting) throw new CromError(Status.WouldBlock, 'a wait for this change is in flight');
    return this.handle;
  }
}

/** The modes of the domain of the environment, without being a component: for a tool, a
 * console (D-149); a change is asked in the name of its actor (CROM_ACTOR). */
export function systemModes(machine?: string): Modes {
  return new Modes(null, machine);
}

/** The modes of the system, for a component: made before it runs (it has a thread of its
 * own that sends what is asked). */
export class Modes {
  /** @internal */ handle: unknown;

  /** @internal */
  constructor(component: unknown, machine?: string) {
    const out: unknown[] = [null];
    check(modesCreate(component, machine === undefined ? null : text(machine, 'the machine'), out));
    this.handle = out[0];
  }

  /** Asks for `mode`, never waiting, also in a step; `reason` goes into the cause of the
   * change (`crom mode log`). */
  set(mode: string, reason?: string): ModeRequest {
    const out: unknown[] = [null];
    check(modesSet(this.open(), text(mode, 'the mode'), reason === undefined ? null : text(reason, 'the reason'), out));
    return new ModeRequest(out[0]);
  }

  /** The modes and what the daemon says of them. It asks the daemon: not for a step. */
  status(): ModeStatus {
    const answer: unknown[] = [null];
    const status: unknown[] = [null];
    try {
      check(modesStatus(this.open(), answer, status));
      const s = koffi.decode(status[0], CStatus) as Record<string, unknown>;
      return {
        number: BigInt(s['number'] as number | bigint),
        asked: (s['asked'] as string | null) ?? '',
        ...(s['reached'] ? { reached: s['reached'] as string } : {}),
        phase: PHASES[s['phase'] as number] ?? 'failed',
        cause: (s['cause'] as string | null) ?? '',
        missing: texts(s['missing'], s['missing_count']),
        names: texts(s['names'], s['name_count']),
      };
    } finally {
      if (answer[0]) answerFree(answer[0]);
    }
  }

  /** The last `last` changes, oldest first. It asks the daemon: not for a step. */
  history(last = 10): ModeEvent[] {
    if (!Number.isSafeInteger(last) || last < 0) throw new CromError(Status.Argument, `last: ${String(last)} is not a count`);
    const answer: unknown[] = [null];
    const events: unknown[] = [null];
    const count = [0];
    try {
      check(modesHistory(this.open(), last, answer, events, count));
      const n = Number(count[0]);
      const list = decodeList(events[0], CEvent, n);
      return list.map((e) => ({
        wallNs: BigInt(e['wall_ns'] as number | bigint),
        domainNs: BigInt(e['domain_ns'] as number | bigint),
        ...(e['from'] ? { from: e['from'] as string } : {}),
        to: (e['to'] as string | null) ?? '',
        cause: (e['cause'] as string | null) ?? '',
        phase: PHASES[e['phase'] as number] ?? 'failed',
        took: Number(e['took_ns']) / 1e9,
        detail: texts(e['detail'], e['detail_count']),
      }));
    } finally {
      if (answer[0]) answerFree(answer[0]);
    }
  }

  /** Releases the mode management handle. */
  close(): void {
    if (this.handle) modesDestroy(this.handle);
    this.handle = null;
  }

  private open(): unknown {
    if (!this.handle) throw new CromError(Status.Closed, 'the modes are closed');
    return this.handle;
  }
}
