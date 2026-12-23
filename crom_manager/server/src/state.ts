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

// Where a running Crom Manager is written down: one per user, in a private directory.

import * as fs from 'node:fs';
import * as os from 'node:os';
import * as path from 'node:path';

/** What a running server writes once it listens; removed when it stops. */
export interface State {
  version: 1;
  /** Random, also in its command line: a reused pid is never taken for it. */
  instance: string;
  pid: number;
  host: string;
  port: number;
  /** The address without the token. */
  url: string;
  /** Opens a session: only in this file (mode 0600) and in what `start`/`status` print. */
  token: string;
  started_ms: number;
}

function uid(): number {
  return process.getuid ? process.getuid() : os.userInfo().uid;
}

/** The directory of the user's Crom Manager, made private (0700) and checked to be. */
export function stateDir(env: Record<string, string | undefined> = process.env): string {
  const runtime = env['XDG_RUNTIME_DIR'];
  const dir = runtime ? path.join(runtime, 'crom') : path.join(os.tmpdir(), `crom-${uid()}`);
  // Only the last one: the runtime directory is the system's (and a recursive mkdir can
  // loop forever on a pseudo file system such as /proc).
  try {
    fs.mkdirSync(dir, { mode: 0o700 });
  } catch (e) {
    if ((e as { code?: string }).code !== 'EEXIST') throw new Error(`cannot make ${dir}: ${(e as Error).message}`);
  }
  const s = fs.lstatSync(dir);
  if (!s.isDirectory()) throw new Error(`${dir} is not a directory`);
  if (s.uid !== uid()) throw new Error(`${dir} belongs to another user: refused`);
  if (s.mode & 0o077) fs.chmodSync(dir, 0o700);
  return dir;
}

export const stateFile = (dir: string) => path.join(dir, 'manager.json');
export const logFile = (dir: string) => path.join(dir, 'manager.log');

/** The address to open in a browser: it carries the token. */
export const loginUrl = (s: State) => `${s.url}?token=${s.token}`;

function valid(x: unknown): x is State {
  if (typeof x !== 'object' || x === null) return false;
  const s = x as Record<string, unknown>;
  return (
    s['version'] === 1 &&
    typeof s['instance'] === 'string' && /^[0-9a-f]{32}$/.test(s['instance']) &&
    Number.isInteger(s['pid']) && (s['pid'] as number) > 0 &&
    typeof s['host'] === 'string' &&
    Number.isInteger(s['port']) && (s['port'] as number) > 0 && (s['port'] as number) < 65536 &&
    typeof s['url'] === 'string' &&
    typeof s['token'] === 'string' && s['token'].length >= 32 &&
    typeof s['started_ms'] === 'number'
  );
}

/** What the file says, or null if there is none or it is not one of ours. */
export function readState(dir: string): State | null {
  let text: string;
  try {
    text = fs.readFileSync(stateFile(dir), 'utf8');
  } catch {
    return null;
  }
  try {
    const parsed: unknown = JSON.parse(text);
    return valid(parsed) ? parsed : null;
  } catch {
    return null;
  }
}

/** Written whole or not at all (a reader never sees half of it), readable only by its user. */
export function writeState(dir: string, s: State): void {
  const tmp = `${stateFile(dir)}.${process.pid}.tmp`;
  fs.writeFileSync(tmp, JSON.stringify(s), { mode: 0o600 });
  fs.renameSync(tmp, stateFile(dir));
}

/** Removes the file, if it is still the one of this instance (a newer server keeps its own). */
export function removeState(dir: string, instance: string | null): void {
  if (instance !== null && readState(dir)?.instance !== instance) return;
  fs.rmSync(stateFile(dir), { force: true });
}

/** Whether a process with this pid exists (one of another user counts: it is there). */
export function alive(pid: number): boolean {
  try {
    process.kill(pid, 0);
    return true;
  } catch (e) {
    return (e as { code?: string }).code === 'EPERM';
  }
}

/**
 * Whether the process of the state is that server: alive and, where /proc says it, with its
 * instance in its command line. Elsewhere, its address answering with it is what tells
 * (`probe`).
 */
export function isOurs(s: State, proc = '/proc'): boolean {
  if (!alive(s.pid)) return false;
  let cmdline: string;
  try {
    cmdline = fs.readFileSync(path.join(proc, String(s.pid), 'cmdline'), 'utf8');
  } catch {
    // No /proc (macOS): alive is all that can be told here.
    return !fs.existsSync(proc);
  }
  return cmdline.split('\0').some((arg, i, all) => arg === s.instance && all[i - 1] === '--instance');
}
