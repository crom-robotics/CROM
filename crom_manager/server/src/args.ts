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

// What `crom manager` is asked.

import { resolve } from 'node:path';

/** The port tried first; another free one if it is taken and none was asked. */
export const DEFAULT_PORT = 7420;
/** Only this machine: the console is reached from elsewhere through `ssh -L`. */
export const LOOPBACK = ['127.0.0.1', '::1', 'localhost'];

export interface Where {
  host: string;
  port: number;
  /** A port asked with --port: no other one if it is taken. */
  strict: boolean;
  /** The system file deployed from the console (--system), as an absolute path; none: no deploys. */
  system?: string | null;
}

export type Request =
  | { kind: 'help' }
  | ({ kind: 'start' } & Where)
  | { kind: 'stop'; timeoutMs: number }
  | { kind: 'status'; json: boolean }
  | ({ kind: 'serve'; instance: string } & Where);

export const HELP = `Crom Manager: the console of CROM in a browser, off until started
usage: crom manager <command>

  start [--port N] [--host H] [--system F]
                                start it and say the address to open in a browser; it
                                runs on after the terminal is given back. --port: this
                                port or none (default: ${DEFAULT_PORT}, or a free one);
                                --host: 127.0.0.1 (default), ::1 or localhost;
                                --system: the crom.system.yaml it deploys (crom deploy)
  stop [--timeout T]            stop it (T: 10 s by default, then it is killed)
  status [--json]               whether it runs, and at which address
`;

/** A duration as CROM's commands take it: `2.5` (seconds), `500ms`, `3s`, `1min`. */
export function parseDuration(text: string): number {
  const m = /^(\d+(?:\.\d+)?)(ms|s|min)?$/.exec(text);
  if (!m) throw new Error(`not a duration: '${text}' (e.g. 2.5, 500ms, 3s, 1min)`);
  const value = Number(m[1]) * ({ ms: 1, s: 1000, min: 60000 } as const)[(m[2] ?? 's') as 'ms' | 's' | 'min'];
  if (!(value > 0)) throw new Error(`a duration must be more than zero: '${text}'`);
  return Math.round(value);
}

function parsePort(text: string): number {
  if (!/^\d+$/.test(text) || Number(text) > 65535) throw new Error(`not a port: '${text}' (0 to 65535; 0: any free one)`);
  return Number(text);
}

// The flags of a command, each with a value: refuses the unknown, repeated and missing.
function flags(args: string[], known: string[], noValue: string[] = []): Map<string, string> {
  const out = new Map<string, string>();
  for (let i = 0; i < args.length; i++) {
    const flag = args[i] as string;
    if (!known.includes(flag) && !noValue.includes(flag)) throw new Error(`unknown argument: '${flag}'`);
    if (out.has(flag)) throw new Error(`${flag} given twice`);
    if (noValue.includes(flag)) {
      out.set(flag, '');
      continue;
    }
    const value = args[++i];
    if (value === undefined) throw new Error(`${flag} needs a value`);
    out.set(flag, value);
  }
  return out;
}

function where(f: Map<string, string>): Where {
  const host = f.get('--host') ?? '127.0.0.1';
  if (!LOOPBACK.includes(host)) {
    throw new Error(`--host ${host}: only this machine (${LOOPBACK.join(', ')}); from another one, use ssh -L`);
  }
  const port = f.get('--port');
  const system = f.get('--system');
  if (system !== undefined && (system === '' || system.includes('\0'))) throw new Error('--system: a file');
  return {
    host,
    port: port === undefined ? DEFAULT_PORT : parsePort(port),
    strict: port !== undefined,
    // Where the command was typed: the server runs elsewhere.
    system: system === undefined ? null : resolve(system),
  };
}

/** The request in the arguments after `crom manager`; throws with the reason. */
export function parse(args: string[]): Request {
  const [command, ...rest] = args;
  switch (command) {
    case undefined:
    case 'help':
    case '--help':
    case '-h':
      if (rest.length) throw new Error(`unknown argument: '${rest[0]}'`);
      return { kind: 'help' };
    case 'start':
      return { kind: 'start', ...where(flags(rest, ['--port', '--host', '--system'])) };
    case 'stop': {
      const timeout = flags(rest, ['--timeout']).get('--timeout');
      return { kind: 'stop', timeoutMs: timeout === undefined ? 10000 : parseDuration(timeout) };
    }
    case 'status':
      return { kind: 'status', json: flags(rest, [], ['--json']).has('--json') };
    // What `start` runs in the background; not for people.
    case 'serve': {
      const f = flags(rest, ['--port', '--host', '--instance', '--system'], ['--strict-port']);
      const instance = f.get('--instance');
      if (!instance || !/^[0-9a-f]{32}$/.test(instance)) throw new Error('serve needs --instance <32 hex digits>');
      return { kind: 'serve', instance, ...where(f), strict: f.has('--strict-port') };
    }
    default:
      throw new Error(`unknown command: '${command}' (crom manager help says them)`);
  }
}
