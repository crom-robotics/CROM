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

/**
 * Looks at the system while started: ps, top and the map every period, each one look at a
 * time (never piling up), each failing on its own. Its watches are made when it starts and
 * closed when it stops: nothing is asked of the system while nobody looks.
 */
export class Watcher {
  private readonly latest = new Map<Command, Sample>();
  private running = false;
  private generation = 0;
  private readonly timers = new Set<{ unref(): void }>();
  private watches: SourceWatch[] = [];
  // Looks a page asks for (the map with every topic, what the system costs): a watch of
  // their own each, only while a page asks for them.
  private readonly demands = new Map<Command, { generation: number; watch: SourceWatch | null }>();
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
    const generation = ++this.generation;
    this.loop(generation, 'ps', () => this.source.ps());
    void this.withWatch(generation, 'top', (w) => w.look());
    void this.withWatch(generation, 'graph', (w) => w.graph(false));
    for (const command of this.demands.keys()) this.startDemand(command);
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
    if (wanted === this.demands.has(command)) return;
    if (wanted) {
      this.demands.set(command, { generation: 0, watch: null });
      if (this.running) this.startDemand(command);
    } else {
      this.stopDemand(command);
      this.demands.delete(command);
    }
  }

  // What each look asked on demand is, on its own watch.
  private demanded(command: Command, watch: SourceWatch): Promise<unknown> {
    return command === 'usage' ? watch.usage() : watch.graph(true);
  }

  private startDemand(command: Command): void {
    const demand = this.demands.get(command);
    if (!demand) return;
    const generation = ++demand.generation;
    const current = () => this.demands.get(command)?.generation === generation;
    void this.source.watch().then(
      (watch) => {
        if (!current() || !this.running) {
          void watch.close().catch(() => undefined);
          return;
        }
        demand.watch = watch;
        const look = () =>
          this.demanded(command, watch).then(
            (value) => {
              if (!current()) return;
              const got = accept(command, value);
              this.emit(command, got.answer, got.error);
            },
            (e) => {
              if (current()) this.emit(command, null, why(e));
            },
          );
        const next = () => {
          if (!current()) return;
          const t = setTimeout(() => {
            this.timers.delete(t);
            // No longer asked for: not even one more look.
            if (current()) void look().finally(next);
          }, this.periodMs);
          this.timers.add(t);
        };
        // What it costs needs a look before the first rates: taken at once.
        if (command === 'usage') void look().finally(next);
        else next();
      },
      (e) => {
        if (current()) this.emit(command, null, why(e));
      },
    );
  }

  private stopDemand(command: Command): void {
    const demand = this.demands.get(command);
    if (!demand) return;
    demand.generation++;
    const w = demand.watch;
    demand.watch = null;
    if (w) void w.close().catch(() => undefined);
  }

  stop(): void {
    this.running = false;
    this.generation++;
    for (const command of this.demands.keys()) this.stopDemand(command);
    for (const t of this.timers) clearTimeout(t);
    this.timers.clear();
    const closing = this.watches;
    this.watches = [];
    for (const w of closing) void w.close().catch(() => undefined);
  }

  private emit(command: Command, answer: Answer | null, error: string | null) {
    const s: Sample = { version: 1, command, taken_ms: Date.now(), answer, error };
    this.latest.set(command, s);
    this.sampled(s);
  }

  // A watch of its own for top or the map; until it can be made, the reason, and again.
  private async withWatch(generation: number, command: Command, look: (w: SourceWatch) => Promise<unknown>): Promise<void> {
    let watch: SourceWatch;
    try {
      watch = await this.source.watch();
    } catch (e) {
      if (generation !== this.generation) return;
      this.emit(command, null, why(e));
      this.later(generation, () => void this.withWatch(generation, command, look));
      return;
    }
    if (generation !== this.generation) {
      void watch.close().catch(() => undefined);
      return;
    }
    this.watches.push(watch);
    // The first look is the picture the next compares with: wait a period first.
    this.later(generation, () => this.loop(generation, command, () => look(watch)));
  }

  // One look every period, the next once this one is over.
  private loop(generation: number, command: Command, look: () => Promise<unknown>): void {
    look().then(
      (value) => {
        if (generation !== this.generation) return;
        const got = accept(command, value);
        this.emit(command, got.answer, got.error);
      },
      (e) => {
        if (generation !== this.generation) return;
        this.emit(command, null, why(e));
      },
    ).finally(() => {
      if (generation === this.generation) this.later(generation, () => this.loop(generation, command, look));
    });
  }

  private later(generation: number, f: () => void): void {
    const t = setTimeout(() => {
      this.timers.delete(t);
      if (generation === this.generation) f();
    }, this.periodMs);
    this.timers.add(t);
  }
}
