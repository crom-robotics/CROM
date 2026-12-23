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
import type { DeployJob, DeployKind, DeployProgress, DeployTargetState } from './protocol';

/** The most a command may say before it is cut (its last lines are kept). */
export const MOST_OUTPUT = 4 * 1024 * 1024;
/** How long a look (check, doctor, status, logs) may take. */
export const LOOK_MS = 120_000;
/** How long a deploy or a rollback of one machine may take. */
export const RUN_MS = 3_600_000;
/** The most lines of logs a page may ask for. */
export const MOST_LOG_LINES = 1000;
/** The most lines a job keeps of each machine. */
export const KEPT_LINES = 200;
/** The most machines of one deploy. */
export const MOST_TARGETS = 32;

/** What `crom` ended with: its code, what it said, and whether it was stopped for time. */
export interface Ran {
  code: number | null;
  stdout: string;
  stderr: string;
  timedOut: boolean;
}

/** How `crom` is run: the real one, or what a test gives. Each line of stdout as it comes. */
export type Runner = (args: string[], cwd: string, ms: number, line?: (text: string) => void) => Promise<Ran>;

/** The real one: the `crom` of the console's environment, without a shell. */
export function cromRunner(program = process.env['CROM_MANAGER_CROM'] || 'crom'): Runner {
  return (args, cwd, ms, line) =>
    new Promise((resolve) => {
      const p = child.spawn(program, args, { cwd, env: process.env, stdio: ['ignore', 'pipe', 'pipe'] });
      let stdout = '';
      let stderr = '';
      let pending = '';
      let timedOut = false;
      const keep = (s: string, more: string) => (s.length + more.length > MOST_OUTPUT ? (s + more).slice(-MOST_OUTPUT) : s + more);
      const timer = setTimeout(() => {
        timedOut = true;
        p.kill('SIGTERM');
      }, ms);
      const out = p.stdout as child.Readable;
      const err = p.stderr as child.Readable;
      out.setEncoding('utf8');
      err.setEncoding('utf8');
      out.on('data', (d: string) => {
        stdout = keep(stdout, d);
        if (!line) return;
        pending += d;
        let at: number;
        while ((at = pending.indexOf('\n')) >= 0) {
          line(pending.slice(0, at));
          pending = pending.slice(at + 1);
        }
      });
      err.on('data', (d: string) => (stderr = keep(stderr, d)));
      p.on('error', (e) => {
        clearTimeout(timer);
        resolve({ code: null, stdout, stderr: `${stderr}${e.message}`, timedOut });
      });
      p.on('close', (code) => {
        clearTimeout(timer);
        if (line && pending) line(pending);
        resolve({ code, stdout, stderr, timedOut });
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
  async status(target: string): Promise<DeployStatusAnswer> {
    const ran = await this.run(this.args('deploy', 'status', '--target', target, '--json'), this.cwd, LOOK_MS);
    if (ran.code !== 0) throw failure(ran, 'crom deploy status');
    return firstJson(ran, 'crom deploy status');
  }

  /** What its processes said lately. */
  async logs(target: string, lines: number): Promise<string> {
    const ran = await this.run(this.args('deploy', 'logs', '-n', String(lines), '--target', target), this.cwd, LOOK_MS);
    if (ran.code !== 0) throw failure(ran, 'crom deploy logs');
    return ran.stdout;
  }

  /** A deploy or a rollback of one machine, each event as it comes; how it ended. */
  async go(kind: DeployKind, target: string, event: (e: DeployEventAnswer) => void): Promise<DeployEventAnswer> {
    const words = kind === 'deploy' ? ['deploy', '--target', target, '--json'] : ['deploy', 'rollback', '--target', target, '--json'];
    let last: DeployEventAnswer | null = null;
    const ran = await this.run(this.args(...words), this.cwd, RUN_MS, (text) => {
      if (!text.startsWith('{')) return;
      try {
        last = JSON.parse(text) as DeployEventAnswer;
      } catch {
        return;
      }
      event(last);
    });
    const ended = last as DeployEventAnswer | null;
    if (ended && (ended.event === 'done' || ended.event === 'failed')) return ended;
    // It ended without saying how: what it said on the way out.
    const why = failure(ran, `crom deploy${kind === 'rollback' ? ' rollback' : ''}`).message;
    const failed: DeployEventAnswer = { version: 1, event: 'failed', why };
    event(failed);
    return failed;
  }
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
      targets: targets.map((name) => ({ name, state: 'pending', step: null, n: null, total: null, step_started_ms: null, progress: null, release: null, why: null, lines: [] })),
    };
    this.job = job;
    this.told(job);
    void this.run(deployer, job);
    return job;
  }

  private async run(deployer: Deployer, job: DeployJob): Promise<void> {
    for (const t of job.targets) {
      if (job.targets.some((x) => x.state === 'failed')) {
        t.state = 'skipped';
        t.why = 'not tried: a machine before it failed';
        continue;
      }
      t.state = 'running';
      this.told(job);
      try {
        const ended = await deployer.go(job.kind, t.name, (e) => this.took(job, t, e));
        this.ended(t, ended);
      } catch (e) {
        this.ended(t, { version: 1, event: 'failed', why: (e as Error).message });
      }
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

  private ended(t: DeployTargetState, e: DeployEventAnswer): void {
    t.step = null;
    t.step_started_ms = null;
    t.progress = null;
    if (e.event === 'done') {
      t.state = 'done';
      t.release = e.release ?? null;
    } else {
      t.state = 'failed';
      t.why = e.why ?? 'it failed';
    }
  }

  private keep(t: DeployTargetState, line: string): void {
    t.lines.push(line);
    if (t.lines.length > KEPT_LINES) t.lines.splice(0, t.lines.length - KEPT_LINES);
  }
}
