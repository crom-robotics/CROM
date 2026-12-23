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

// What the system looks like, as `crom ps --json` and `crom top --json` say it (D-120: the
// answers of the commands are the contract), only while a page looks.

import * as child from 'node:child_process';
import type { Command, PsAnswer, Sample, TopAnswer } from './protocol';

export type { Command, Sample } from './protocol';

/** How the commands are run: `crom` itself, or what a test gives. */
export interface Runner {
  /** Runs `crom <args>` and gives what it printed; rejects with the reason. */
  once(args: string[], timeoutMs: number): Promise<string>;
  /** Runs `crom <args>` and gives each line it prints, until it ends or is stopped. */
  stream(args: string[], line: (text: string) => void, ended: (why: string) => void): { stop(): void };
}

/** The longest answer taken: more is a broken command, not a system. */
export const MOST_BYTES = 16 * 1024 * 1024;

function reason(e: Error & { code?: string | number; killed?: boolean; stderr?: string }, program: string): string {
  if (e.code === 'ENOENT') return `${program} was not found (CROM_CLI, or crom on the PATH)`;
  if (e.killed) return `${program} did not answer in time`;
  const said = (e.stderr ?? '').trim().split('\n').pop();
  return said ? said : e.message;
}

/** The real one: the `crom` that ran this extension (CROM_CLI), or the one on the PATH. */
export function cromRunner(env: Record<string, string | undefined> = process.env): Runner {
  const program = env['CROM_CLI'] || 'crom';
  return {
    once(args, timeoutMs) {
      return new Promise((resolve, reject) => {
        child.execFile(program, args, { timeout: timeoutMs, maxBuffer: MOST_BYTES, env, killSignal: 'SIGKILL' }, (error, stdout, stderr) => {
          if (error) reject(new Error(reason(Object.assign(error, { stderr }), program)));
          else resolve(stdout);
        });
      });
    },
    stream(args, line, ended) {
      const p = child.spawn(program, args, { stdio: ['ignore', 'pipe', 'pipe'], env });
      let buffered = '';
      let stderr = '';
      let over = false;
      const decoder = new TextDecoder();
      p.stdout?.on('data', (chunk: Uint8Array) => {
        buffered += decoder.decode(chunk);
        if (buffered.length > MOST_BYTES) {
          over = true;
          p.kill('SIGKILL');
          return;
        }
        let at: number;
        while ((at = buffered.indexOf('\n')) >= 0) {
          const text = buffered.slice(0, at);
          buffered = buffered.slice(at + 1);
          if (text.trim()) line(text);
        }
      });
      p.stderr?.on('data', (chunk: Uint8Array) => {
        stderr = (stderr + decoder.decode(chunk)).slice(-4096);
      });
      let done = false;
      const finish = (why: string) => {
        if (done) return;
        done = true;
        ended(why);
      };
      p.on('error', (e) => finish(reason(e as Error & { code?: string }, program)));
      p.on('exit', (code, signal) => {
        if (over) return finish(`${program} ${args[0]} gave a line longer than ${MOST_BYTES} bytes`);
        const said = stderr.trim().split('\n').pop();
        finish(said || `${program} ${args[0]} ended (${signal ?? `exit ${code}`})`);
      });
      return {
        stop() {
          done = true;
          p.kill('SIGTERM');
        },
      };
    },
  };
}

/** The answer in a line of `crom <command> --json`, or why it is not one this console reads. */
export function parse(command: Command, text: string): { answer: PsAnswer | TopAnswer | null; error: string | null } {
  let v: unknown;
  try {
    v = JSON.parse(text);
  } catch {
    return { answer: null, error: `crom ${command} did not answer JSON` };
  }
  const o = v as Record<string, unknown> | null;
  if (typeof o !== 'object' || o === null || typeof o['version'] !== 'number') {
    return { answer: null, error: `crom ${command} gave something that is not an answer` };
  }
  if (o['version'] !== 1) return { answer: null, error: `crom ${command} answers in version ${o['version']}; this console reads version 1` };
  const lists = command === 'ps' ? ['nodes', 'silent'] : ['topics', 'machines', 'silent'];
  const missing = lists.find((k) => !Array.isArray(o[k]));
  if (missing) return { answer: null, error: `crom ${command} gave an answer without '${missing}'` };
  return { answer: o as unknown as PsAnswer | TopAnswer, error: null };
}

export interface WatchOptions {
  /** Time between two looks of `ps`, and the period of `top`. */
  periodMs?: number;
  /** The longest a look of `ps` may take. */
  timeoutMs?: number;
  /** The longest wait before `top` is started again after it ended. */
  mostBackoffMs?: number;
}

/**
 * Looks at the system while started: `ps` every period (one at a time, never piling up), and
 * one `top` that reports every period, started again (waiting longer each time) if it ends.
 */
export class Watcher {
  private readonly latest = new Map<Command, Sample>();
  private running = false;
  private psTimer: { unref(): void } | null = null;
  private topTimer: { unref(): void } | null = null;
  private top: { stop(): void } | null = null;
  private failures = 0;
  private readonly periodMs: number;
  private readonly timeoutMs: number;
  private readonly mostBackoffMs: number;

  constructor(
    private readonly runner: Runner,
    private readonly sampled: (s: Sample) => void,
    options: WatchOptions = {},
  ) {
    this.periodMs = options.periodMs ?? 1000;
    this.timeoutMs = options.timeoutMs ?? 5000;
    this.mostBackoffMs = options.mostBackoffMs ?? 10000;
  }

  get watching(): boolean {
    return this.running;
  }

  /** The last look of each command (kept after stopping: it says when it was taken). */
  last(command: Command): Sample | null {
    return this.latest.get(command) ?? null;
  }

  start(): void {
    if (this.running) return;
    this.running = true;
    this.failures = 0;
    void this.lookPs();
    this.startTop();
  }

  stop(): void {
    this.running = false;
    if (this.psTimer) clearTimeout(this.psTimer);
    if (this.topTimer) clearTimeout(this.topTimer);
    this.psTimer = this.topTimer = null;
    this.top?.stop();
    this.top = null;
  }

  private emit(command: Command, answer: PsAnswer | TopAnswer | null, error: string | null) {
    const s: Sample = { version: 1, command, taken_ms: Date.now(), answer, error };
    this.latest.set(command, s);
    this.sampled(s);
  }

  private async lookPs(): Promise<void> {
    let got: { answer: PsAnswer | TopAnswer | null; error: string | null };
    try {
      got = parse('ps', await this.runner.once(['ps', '--json'], this.timeoutMs));
    } catch (e) {
      got = { answer: null, error: (e as Error).message };
    }
    if (!this.running) return;
    this.emit('ps', got.answer, got.error);
    this.psTimer = setTimeout(() => void this.lookPs(), this.periodMs);
  }

  private startTop(): void {
    const period = String(this.periodMs / 1000);
    this.top = this.runner.stream(
      ['top', '--json', '--period', period],
      (text) => {
        const got = parse('top', text);
        if (got.answer) this.failures = 0;
        this.emit('top', got.answer, got.error);
      },
      (why) => {
        if (!this.running) return;
        this.top = null;
        this.emit('top', null, why);
        const wait = Math.min(this.mostBackoffMs, this.periodMs * 2 ** this.failures++);
        this.topTimer = setTimeout(() => {
          this.topTimer = null;
          if (this.running) this.startTop();
        }, wait);
      },
    );
  }
}
