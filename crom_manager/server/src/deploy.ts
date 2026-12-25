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

// Deploying from the console (D-149, M5): with `crom deploy` itself, as its --json says what
// it finds and does. Only the system file given at start (`--system`), only its machines,
// fixed arguments and no shell: the browser never runs a command nor names a path. The
// credentials are those of the user who started the console (ssh), never sent to a page.

import * as child from 'node:child_process';
import * as path from 'node:path';
import type { DeployEventAnswer, DeployStatusAnswer, DeployTargetsAnswer, DoctorAnswer } from '@crom/types';
import { BadRequest } from './rewire';
import type { DeployFound, DeployJob, DeployKind, DeployProgress, DeployTargetState } from './protocol';

/** The most a command may say before it is cut (its last lines are kept). */
export const MOST_OUTPUT = 4 * 1024 * 1024;
/** The longest line read as it comes: a longer one is dropped up to its end, and counted. */
export const MOST_LINE = 64 * 1024;
/** How long a look (check, doctor, status, logs) may take. */
export const LOOK_MS = 120_000;
/** How long a deploy or a rollback of one machine may take. */
export const RUN_MS = 3_600_000;
/** How long reading back what runs on a machine may take, after a deploy that did not end well. */
export const READ_BACK_MS = 30_000;
/** After SIGTERM, how long the process group has before SIGKILL. */
export const GRACE_MS = 5_000;
/** After SIGKILL, or after `crom` exited, how long its output may take to close. */
export const SETTLE_MS = 1_000;
/** The most lines of logs a page may ask for. */
export const MOST_LOG_LINES = 1000;
/** The most lines a job keeps of each machine. */
export const KEPT_LINES = 200;
/** The most machines of one deploy. */
export const MOST_TARGETS = 32;

/** What `crom` ended with: its code, what it said, whether it was stopped for time, and how
 * many lines too long to read were dropped. */
export interface Ran {
  code: number | null;
  stdout: string;
  stderr: string;
  timedOut: boolean;
  cut: number;
}

/** How `crom` is run: the real one, or what a test gives. Each line of stdout as it comes. */
export type Runner = (args: string[], cwd: string, ms: number, line?: (text: string) => void) => Promise<Ran>;

/** Splits text that comes in pieces into lines, none longer than `most`: the rest of a longer
 * one is dropped up to its end and counted, and the next line is read as any other. */
export class Lines {
  private pending = '';
  private dropping = false;
  cut = 0;

  constructor(
    private readonly line: (text: string) => void,
    private readonly most = MOST_LINE,
  ) {}

  push(piece: string): void {
    let from = 0;
    for (;;) {
      const at = piece.indexOf('\n', from);
      const part = at < 0 ? piece.slice(from) : piece.slice(from, at);
      if (!this.dropping) {
        if (this.pending.length + part.length > this.most) {
          this.dropping = true;
          this.pending = '';
          this.cut++;
        } else {
          this.pending += part;
        }
      }
      if (at < 0) return;
      if (!this.dropping) this.line(this.pending);
      this.pending = '';
      this.dropping = false;
      from = at + 1;
    }
  }

  /** The last line, said without its end. */
  end(): void {
    if (!this.dropping && this.pending) this.line(this.pending);
    this.pending = '';
    this.dropping = false;
  }
}

export interface RunnerOptions {
  graceMs?: number;
  settleMs?: number;
}

/** The real one: the `crom` of the console's environment, without a shell, in a process group
 * of its own. At `ms` the group gets SIGTERM, after the grace SIGKILL, and the answer is given
 * at most a little later, whatever the group or what it left behind does. */
export function cromRunner(program = process.env['CROM_MANAGER_CROM'] || 'crom', options: RunnerOptions = {}): Runner {
  const graceMs = options.graceMs ?? GRACE_MS;
  const settleMs = options.settleMs ?? SETTLE_MS;
  return (args, cwd, ms, line) =>
    new Promise((resolve) => {
      const p = child.spawn(program, args, { cwd, env: process.env, stdio: ['ignore', 'pipe', 'pipe'], detached: true });
      let stdout = '';
      let stderr = '';
      let timedOut = false;
      let code: number | null = null;
      let settled = false;
      const lines = line ? new Lines(line) : null;
      const timers: ReturnType<typeof setTimeout>[] = [];
      const after = (t: number, f: () => void) => void timers.push(setTimeout(f, t));
      const keep = (s: string, more: string) => (s.length + more.length > MOST_OUTPUT ? (s + more).slice(-MOST_OUTPUT) : s + more);
      // The whole group: what `crom` started (ssh, rsync) goes with it.
      const signal = (sig: 'SIGTERM' | 'SIGKILL') => {
        try {
          if (p.pid !== undefined) process.kill(-p.pid, sig);
        } catch {
          // Already gone.
        }
      };
      const out = p.stdout as child.Readable;
      const err = p.stderr as child.Readable;
      const settle = (why = '') => {
        if (settled) return;
        settled = true;
        for (const t of timers) clearTimeout(t);
        out.destroy();
        err.destroy();
        lines?.end();
        resolve({ code, stdout, stderr: `${stderr}${why}`, timedOut, cut: lines?.cut ?? 0 });
      };
      after(ms, () => {
        timedOut = true;
        signal('SIGTERM');
        after(graceMs, () => {
          signal('SIGKILL');
          after(settleMs, () => settle());
        });
      });
      out.setEncoding('utf8');
      err.setEncoding('utf8');
      out.on('data', (d: string) => {
        stdout = keep(stdout, d);
        lines?.push(d);
      });
      err.on('data', (d: string) => (stderr = keep(stderr, d)));
      p.on('error', (e) => settle(e.message));
      // Its code is known; what it left holding its output gets a moment, not more.
      p.on('exit', (c) => {
        code = c;
        after(settleMs, () => settle());
      });
      p.on('close', (c) => {
        code = c;
        settle();
      });
    });
}

/** What `crom` said went wrong: its error (from its last `crom: ` line on), without `crom: `. */
export function failure(ran: Ran, what: string): Error {
  if (ran.timedOut) return new Error(`${what}: no answer in time`);
  const lines = ran.stderr.trimEnd().split('\n');
  let from = lines.length - 1;
  for (let i = lines.length - 1; i >= 0; i--) {
    if ((lines[i] as string).startsWith('crom: ')) {
      from = i;
      break;
    }
  }
  const said = lines.slice(from).map((l) => l.trim()).join('\n').replace(/^crom: /, '');
  return new Error(said || `${what} failed (exit ${ran.code})`);
}

function firstJson<T>(ran: Ran, what: string): T {
  const line = ran.stdout.split('\n').find((l) => l.startsWith('{'));
  if (!line) throw failure(ran, what);
  return JSON.parse(line) as T;
}

/** What the console asks of `crom deploy`, for the system of `file`. */
export class Deployer {
  constructor(
    readonly file: string,
    private readonly run: Runner = cromRunner(),
  ) {}

  private get cwd(): string {
    return path.dirname(this.file);
  }

  private args(...words: string[]): string[] {
    return [...words, '--file', this.file];
  }

  /** The system and its machines, as the file says them. */
  async targets(): Promise<DeployTargetsAnswer> {
    const ran = await this.run(this.args('deploy', 'check', '--no-check', '--json'), this.cwd, LOOK_MS);
    if (ran.code !== 0) throw failure(ran, 'crom deploy check');
    return firstJson(ran, 'crom deploy check');
  }

  /** A machine of the file, or why not. */
  async machine(name: unknown): Promise<string> {
    if (typeof name !== 'string' || !/^[A-Za-z0-9_.-]{1,64}$/.test(name)) throw new BadRequest('target: a machine of the system file');
    const known = (await this.targets()).machines.map((m) => m.name);
    if (!known.includes(name)) throw new BadRequest(`target: ${name} is not a machine of ${this.file} (${known.join(', ')})`);
    return name;
  }

  /** Whether the machine can take the system, check by check (ready or not). */
  async doctor(target: string): Promise<DoctorAnswer> {
    return firstJson(await this.run(this.args('doctor', '--target', target, '--json'), this.cwd, LOOK_MS), 'crom doctor');
  }

  /** What runs there. */
  async status(target: string, ms = LOOK_MS): Promise<DeployStatusAnswer> {
    const ran = await this.run(this.args('deploy', 'status', '--target', target, '--json'), this.cwd, ms);
    if (ran.code !== 0) throw failure(ran, 'crom deploy status');
    return firstJson(ran, 'crom deploy status');
  }

  /** What its processes said lately. */
  async logs(target: string, lines: number): Promise<string> {
    const ran = await this.run(this.args('deploy', 'logs', '-n', String(lines), '--target', target), this.cwd, LOOK_MS);
    if (ran.code !== 0) throw failure(ran, 'crom deploy logs');
    return ran.stdout;
  }

  /** A deploy or a rollback of one machine, each event as it comes; how it ended, judged. */
  async go(kind: DeployKind, target: string, event: (e: DeployEventAnswer) => void): Promise<Outcome> {
    const words = kind === 'deploy' ? ['deploy', '--target', target, '--json'] : ['deploy', 'rollback', '--target', target, '--json'];
    const ends: DeployEventAnswer[] = [];
    const ran = await this.run(this.args(...words), this.cwd, RUN_MS, (text) => {
      if (!text.startsWith('{')) return;
      let e: DeployEventAnswer;
      try {
        e = JSON.parse(text) as DeployEventAnswer;
      } catch {
        return;
      }
      if (e?.event === 'done' || e?.event === 'failed') ends.push(e);
      event(e);
    });
    return { ...judge(ends, ran, `crom deploy${kind === 'rollback' ? ' rollback' : ''}`, RUN_MS), cut: ran.cut };
  }

  /** What runs on the machine, read back; what is not known says why. */
  async found(target: string): Promise<DeployFound> {
    try {
      const s = await this.status(target, READ_BACK_MS);
      return { release: s.release, active: s.active, error: null, read_ms: Date.now() };
    } catch (e) {
      return { release: null, active: null, error: (e as Error).message, read_ms: Date.now() };
    }
  }
}

/** How a deploy or a rollback of one machine ended, as the console says it. */
export interface Outcome {
  state: 'done' | 'failed' | 'contradicted' | 'timed_out';
  /** The release it said runs, only when done. */
  release: number | null;
  why: string | null;
  /** Lines too long to read that were dropped. */
  cut: number;
}

const exit = (code: number | null) => (code === null ? 'no exit code' : `exit code ${code}`);

/** What the end `crom deploy` said and how it ended mean together: done only with a `done`,
 * exit code 0 and in time; anything that does not agree is a contradiction, said as such. */
export function judge(ends: DeployEventAnswer[], ran: Ran, what: string, ms: number): Omit<Outcome, 'cut'> {
  const end = ends[ends.length - 1] ?? null;
  if (ran.timedOut) {
    const said = end ? ` (it had said ${end.event})` : '';
    return { state: 'timed_out', release: null, why: `${what}: no end within ${Math.round(ms / 1000)} s: stopped${said}` };
  }
  if (new Set(ends.map((e) => e.event)).size > 1) {
    return { state: 'contradicted', release: null, why: `${what} said both done and failed, and ended with ${exit(ran.code)}` };
  }
  if (end?.event === 'done') {
    if (ran.code === 0) return { state: 'done', release: end.release ?? null, why: null };
    const release = end.release === undefined ? '' : ` (release ${end.release})`;
    return { state: 'contradicted', release: null, why: `${what} said done${release} but ended with ${exit(ran.code)}` };
  }
  if (end?.event === 'failed') {
    if (ran.code !== 0) return { state: 'failed', release: null, why: end.why ?? failure(ran, what).message };
    return { state: 'contradicted', release: null, why: `${what} said it failed (${end.why ?? 'no reason'}) but ended with exit code 0` };
  }
  // It ended without saying how: what it said on the way out.
  if (ran.code !== 0) return { state: 'failed', release: null, why: failure(ran, what).message };
  return { state: 'contradicted', release: null, why: `${what} ended with exit code 0 without saying how it ended` };
}

const UNITS: readonly string[] = ['packages', 'bytes', 'processes'];
const count = (v: unknown): v is number => typeof v === 'number' && Number.isFinite(v) && v >= 0;

/** The progress an event says, if it is one and well formed; anything else, null. */
export function progressOf(e: unknown): Omit<DeployProgress, 'at_ms'> | null {
  const p = e as Partial<DeployEventAnswer> | null;
  if (!p || p.event !== 'progress' || !count(p.done) || !UNITS.includes(p.unit as string)) return null;
  return {
    done: p.done,
    total: count(p.total) ? p.total : null,
    unit: p.unit!,
    what: typeof p.what === 'string' ? p.what : null,
    quiet_s: count(p.quiet_s) ? p.quiet_s : 0,
    seconds: count(p.seconds) ? p.seconds : null,
  };
}

/** A deploy as a page asked it: the machines, in order (the first goes alone first). */
export function deployRequest(body: unknown): { targets: string[] } {
  const o = body as Record<string, unknown> | null;
  const t = o && typeof o === 'object' && !Array.isArray(o) ? o['targets'] : undefined;
  if (!Array.isArray(t) || t.length === 0) throw new BadRequest('targets: the machines, at least one');
  if (t.length > MOST_TARGETS) throw new BadRequest(`targets: at most ${MOST_TARGETS}`);
  if (new Set(t).size !== t.length) throw new BadRequest('targets: each machine once');
  return { targets: t as string[] };
}

/** One deploy (or rollback) of the console at a time: its machines one after another, the
 * first alone, and none after one that failed. What it does goes to `told` as it changes. */
export class Deployments {
  private job: DeployJob | null = null;
  private next = 1;

  constructor(private readonly told: (job: DeployJob) => void) {}

  /** The last job, running or ended. */
  get current(): DeployJob | null {
    return this.job;
  }

  get running(): boolean {
    return this.job?.running ?? false;
  }

  /** Starts it; refused while another runs. The job, as it begins. */
  start(deployer: Deployer, kind: DeployKind, targets: string[]): DeployJob {
    if (this.running) throw Object.assign(new Error('a deploy is in progress: wait for it'), { busyOperation: true });
    const job: DeployJob = {
      version: 1,
      id: this.next++,
      kind,
      system: deployer.file,
      started_ms: Date.now(),
      running: true,
      targets: targets.map((name) => ({ name, state: 'pending', step: null, n: null, total: null, step_started_ms: null, progress: null, release: null, found: null, why: null, lines: [] })),
    };
    this.job = job;
    this.told(job);
    void this.run(deployer, job);
    return job;
  }

  private async run(deployer: Deployer, job: DeployJob): Promise<void> {
    let before: DeployTargetState | null = null;
    for (const t of job.targets) {
      if (before && before.state !== 'done') {
        t.state = 'skipped';
        t.why = `not tried: ${before.name}, before it, ended ${before.state.replace('_', ' ')}`;
        continue;
      }
      before = t;
      t.state = 'running';
      this.told(job);
      let outcome: Outcome;
      try {
        outcome = await deployer.go(job.kind, t.name, (e) => this.took(job, t, e));
      } catch (e) {
        outcome = { state: 'failed', release: null, why: (e as Error).message, cut: 0 };
      }
      if (outcome.cut > 0) this.keep(t, `(${outcome.cut} lines longer than ${MOST_LINE / 1024} KiB were not read)`);
      // Anything but a clean done: what runs there, read back, is the result.
      if (outcome.state !== 'done') {
        t.step = 'reading what runs there';
        t.progress = null;
        this.told(job);
        t.found = await deployer.found(t.name);
      }
      this.ended(t, outcome);
      this.told(job);
    }
    job.running = false;
    this.told(job);
  }

  private took(job: DeployJob, t: DeployTargetState, e: DeployEventAnswer): void {
    if (e.event === 'start' && e.total !== undefined) t.total = e.total;
    if (e.event === 'step') {
      t.step = e.what ?? null;
      t.n = e.n ?? null;
      t.total = e.total ?? t.total;
      t.step_started_ms = Date.now();
      t.progress = null;
      this.keep(t, `[${e.n}/${e.total}] ${e.what}`);
    }
    // Progress of the step: kept as its last value, not as a line.
    const p = progressOf(e);
    if (p && t.step !== null) t.progress = { ...p, at_ms: Date.now() };
    if (e.event === 'stepped') {
      t.progress = null;
      this.keep(t, `  ${e.said} (${(e.seconds ?? 0).toFixed(1)} s)`);
    }
    if (e.event === 'line' && e.text !== undefined) this.keep(t, e.text);
    this.told(job);
  }

  private ended(t: DeployTargetState, o: Outcome): void {
    t.step = null;
    t.step_started_ms = null;
    t.progress = null;
    t.state = o.state;
    t.release = o.release;
    t.why = o.why;
  }

  private keep(t: DeployTargetState, line: string): void {
    t.lines.push(line);
    if (t.lines.length > KEPT_LINES) t.lines.splice(0, t.lines.length - KEPT_LINES);
  }
}
