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

// What the system looks like, as `crom ps`, `top` and `graph` say it (D-120: their answers
// are the contract), through @crom/node, only while a page looks.

import type { Answer, Command, GraphAnswer, PsAnswer, Sample, TopAnswer, UsageAnswer } from './protocol';

export type { Command, Sample } from './protocol';

/** A watch of the system, look after look: one for top, one for the map, one for usage. */
export interface SourceWatch {
  look(): Promise<TopAnswer>;
  graph(all: boolean): Promise<GraphAnswer>;
  usage(): Promise<UsageAnswer>;
  close(): Promise<void>;
}

/** Where the answers come from: @crom/node, or what a test gives. */
export interface Source {
  ps(): Promise<PsAnswer>;
  watch(): Promise<SourceWatch>;
}

/** The real one: @crom/node, whose calls that wait go to its worker (D-149). */
export function cromSource(): Source {
  const crom = require('@crom/node') as typeof import('@crom/node');
  return {
    ps: () => crom.systemViewAsync('ps'),
    watch: () => crom.systemWatchAsync(),
  };
}

// The lists each answer must have.
const LISTS: Record<Command, string[]> = {
  ps: ['nodes', 'silent'],
  top: ['topics', 'machines', 'silent'],
  graph: ['connections', 'boxes', 'links', 'silent'],
  'graph-all': ['connections', 'boxes', 'links', 'silent'],
  usage: ['machines', 'silent'],
};

/** The answer, or why it is not one this console reads. */
export function accept(command: Command, value: unknown): { answer: Answer | null; error: string | null } {
  const o = value as Record<string, unknown> | null;
  if (typeof o !== 'object' || o === null || typeof o['version'] !== 'number') {
    return { answer: null, error: `crom ${command} gave something that is not an answer` };
  }
  if (o['version'] !== 1) return { answer: null, error: `crom ${command} answers in version ${o['version']}; this console reads version 1` };
  const missing = LISTS[command].find((k) => !Array.isArray(o[k]));
  if (missing) {
    // An older crom: its graph had only the connections, not the map.
    const older = command.startsWith('graph') && Array.isArray(o['connections']) ? ': this crom is older than the map (D-149)' : '';
    return { answer: null, error: `crom ${command} gave an answer without '${missing}'${older}` };
  }
  return { answer: o as unknown as Answer, error: null };
}

export interface WatchOptions {
  /** Time between two looks of each. */
  periodMs?: number;
}

const why = (e: unknown) => (e instanceof Error ? e.message : String(e));

// How each look is taken from a watch of its own; ps asks the source each time.
const WATCHED: Record<Exclude<Command, 'ps'>, (w: SourceWatch) => Promise<unknown>> = {
  top: (w) => w.look(),
  graph: (w) => w.graph(false),
  'graph-all': (w) => w.graph(true),
  usage: (w) => w.usage(),
};

// Taken at once: ps has nothing to compare, usage needs a look before its first rates. The
// first look of top and of the map is the picture the next compares with: a period later.
const AT_ONCE: ReadonlySet<Command> = new Set<Command>(['ps', 'usage']);

// Always looked at while started; the others only while a page asks for them.
const ALWAYS: readonly Command[] = ['ps', 'top', 'graph'];

/** One generation of a look: its watch and its next timer. A newer one, or none, makes every
 * answer, retry and watch of this one void. */
interface Lane {
  watch: SourceWatch | null;
  timer: ReturnType<typeof setTimeout> | null;
}

/**
 * Looks at the system while started: ps, top and the map every period, and the map with every
 * topic and what the system costs while a page asks for them; each one look at a time (never
 * piling up), each failing on its own. A look that needs a watch makes it when it starts, and
 * until it can be made says why and tries again a period later; it is closed when the look
 * stops: nothing is asked of the system while nobody looks.
 */
export class Watcher {
  private readonly latest = new Map<Command, Sample>();
  private running = false;
  private readonly lanes = new Map<Command, Lane>();
  private readonly demanded = new Set<Command>();
  private readonly periodMs: number;

  constructor(
    private readonly source: Source,
    private readonly sampled: (s: Sample) => void,
    options: WatchOptions = {},
  ) {
    this.periodMs = options.periodMs ?? 1000;
  }

  get watching(): boolean {
    return this.running;
  }

  /** The last look of each command (kept after stopping: it says when it was taken). */
  last(command: Command): Sample | null {
    return this.latest.get(command) ?? null;
  }

  /** Forgets every look: what was said of another domain must not be shown for this one. */
  forget(): void {
    this.latest.clear();
  }

  start(): void {
    if (this.running) return;
    this.running = true;
    for (const command of [...ALWAYS, ...this.demanded]) this.open(command);
  }

  stop(): void {
    this.running = false;
    for (const command of [...this.lanes.keys()]) this.close(command);
  }

  /** Whether a page asks for the map with every topic: looked at only while one does. */
  setAll(all: boolean): void {
    this.setDemand('graph-all', all);
  }

  /** Whether a page shows what the system costs (D-154): read only while one does. */
  setUsage(usage: boolean): void {
    this.setDemand('usage', usage);
  }

  private setDemand(command: Command, wanted: boolean): void {
    if (wanted === this.demanded.has(command)) return;
    if (wanted) {
      this.demanded.add(command);
      if (this.running) this.open(command);
    } else {
      this.demanded.delete(command);
      this.close(command);
    }
  }

  private open(command: Command): void {
    this.close(command);
    const lane: Lane = { watch: null, timer: null };
    this.lanes.set(command, lane);
    if (command === 'ps') this.begin(lane, command, () => this.source.ps());
    else this.connect(lane, command);
  }

  private close(command: Command): void {
    const lane = this.lanes.get(command);
    if (!lane) return;
    this.lanes.delete(command);
    if (lane.timer) clearTimeout(lane.timer);
    if (lane.watch) void lane.watch.close().catch(() => undefined);
  }

  private current(lane: Lane, command: Command): boolean {
    return this.lanes.get(command) === lane;
  }

  // The watch of a look; until it can be made, the reason, and again a period later.
  private connect(lane: Lane, command: Exclude<Command, 'ps'>): void {
    this.source.watch().then(
      (watch) => {
        if (!this.current(lane, command)) {
          void watch.close().catch(() => undefined);
          return;
        }
        lane.watch = watch;
        this.begin(lane, command, () => WATCHED[command](watch));
      },
      (e) => {
        if (!this.current(lane, command)) return;
        this.emit(command, null, why(e));
        this.later(lane, command, () => this.connect(lane, command));
      },
    );
  }

  private begin(lane: Lane, command: Command, look: () => Promise<unknown>): void {
    if (AT_ONCE.has(command)) this.loop(lane, command, look);
    else this.later(lane, command, () => this.loop(lane, command, look));
  }

  // One look every period, the next once this one is over.
  private loop(lane: Lane, command: Command, look: () => Promise<unknown>): void {
    look()
      .then(
        (value) => {
          if (!this.current(lane, command)) return;
          const got = accept(command, value);
          this.emit(command, got.answer, got.error);
        },
        (e) => {
          if (this.current(lane, command)) this.emit(command, null, why(e));
        },
      )
      .finally(() => this.later(lane, command, () => this.loop(lane, command, look)));
  }

  // `f` a period later, unless the lane is no longer the current one by then.
  private later(lane: Lane, command: Command, f: () => void): void {
    if (!this.current(lane, command)) return;
    lane.timer = setTimeout(() => {
      lane.timer = null;
      if (this.current(lane, command)) f();
    }, this.periodMs);
  }

  private emit(command: Command, answer: Answer | null, error: string | null) {
    const s: Sample = { version: 1, command, taken_ms: Date.now(), answer, error };
    this.latest.set(command, s);
    this.sampled(s);
  }
}
