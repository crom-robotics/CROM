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

// What this package uses of Node, declared here instead of depending on @types/node: only
// what it uses. A program that has @types/node gets the same names, compatible.
declare module 'node:fs' {
  export function existsSync(path: string): boolean;
  export function readdirSync(path: string): string[];
  export function readFileSync(path: string, encoding: 'utf8'): string;
  export function rmSync(path: string, options?: { recursive?: boolean; force?: boolean }): void;
}
declare module 'node:async_hooks' {
  export class AsyncLocalStorage<T> {
    getStore(): T | undefined;
    run<R>(store: T, f: () => R): R;
  }
}
declare module 'node:net' {
  export class Socket {
    constructor(options?: { fd?: number; readable?: boolean; writable?: boolean });
    on(event: 'data', f: (data: Uint8Array) => void): this;
    on(event: 'error', f: (error: Error) => void): this;
    destroy(): this;
    ref(): this;
    unref(): this;
  }
}
declare function structuredClone<T>(value: T): T;
declare module 'node:path' {
  export function join(...parts: string[]): string;
  export function dirname(path: string): string;
}
declare module 'node:worker_threads' {
  export const isMainThread: boolean;
  export const parentPort: {
    on(event: 'message', f: (value: unknown) => void): unknown;
    postMessage(value: unknown): void;
  } | null;
  export class Worker {
    constructor(filename: string, options?: { env?: Record<string, string | undefined> });
    postMessage(value: unknown): void;
    on(event: 'message', f: (value: unknown) => void): this;
    on(event: 'error', f: (error: Error) => void): this;
    on(event: 'exit', f: (code: number) => void): this;
    ref(): void;
    unref(): void;
    terminate(): Promise<number>;
  }
}
declare const __dirname: string;
declare function require(id: string): unknown;
declare const process: {
  env: Record<string, string | undefined>;
  pid: number;
  execPath: string;
  argv: string[];
  stderr: { write(text: string): unknown };
  exit(code?: number): never;
  on(event: 'SIGINT' | 'SIGTERM', handler: () => void): unknown;
  on(event: 'uncaughtException', handler: (error: unknown) => void): unknown;
  once(event: 'exit', handler: () => void): unknown;
  off(event: 'SIGINT' | 'SIGTERM' | 'exit', handler: () => void): unknown;
};
declare class TextEncoder {
  encode(input?: string): Uint8Array;
}
