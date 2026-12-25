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

// What the tests use of Node, declared here instead of depending on @types/node.
declare module 'node:test' {
  export function test(name: string, body: () => void | Promise<void>): void;
  export function after(body: () => void | Promise<void>): void;
}
declare module 'node:assert/strict' {
  const assert: {
    (value: unknown, message?: string): asserts value;
    equal(actual: unknown, expected: unknown, message?: string): void;
    notEqual(actual: unknown, expected: unknown, message?: string): void;
    deepEqual(actual: unknown, expected: unknown, message?: string): void;
    throws(body: () => unknown, check?: (error: unknown) => boolean, message?: string): void;
    ok(value: unknown, message?: string): void;
    rejects(promise: Promise<unknown>, check?: RegExp | ((error: unknown) => boolean), message?: string): Promise<void>;
  };
  export = assert;
}
declare module 'node:child_process' {
  export function execFileSync(command: string, args: string[], options: { stdio: 'ignore'; timeout: number }): unknown;
  export function spawn(
    command: string,
    args: string[],
    options: { env: Record<string, string | undefined> },
  ): {
    pid: number;
    stdout: { on(event: 'data', f: (chunk: unknown) => void): void };
    kill(signal: string): boolean;
    on(event: 'exit', f: (code: number | null, signal: string | null) => void): void;
  };
  export function spawnSync(
    command: string,
    args: string[],
    options: { env: Record<string, string | undefined>; encoding: 'utf8'; timeout: number },
  ): { status: number | null; stdout: string; stderr: string };
}
declare const Buffer: { from(text: string, encoding: 'hex'): Uint8Array };
declare function setInterval(f: () => void, ms: number): unknown;
declare function clearInterval(t: unknown): void;
declare function setTimeout(f: (value?: unknown) => void, ms: number): unknown;
