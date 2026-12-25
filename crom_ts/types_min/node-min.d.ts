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

// The little of Node a program of crom_examples uses, for its type check without
// @types/node (which is not kept here). A program with @types/node uses those instead.
declare const console: { log(...items: unknown[]): void; error(...items: unknown[]): void };
declare const process: {
  argv: string[];
  env: Record<string, string | undefined>;
  exitCode?: number;
  pid: number;
  on(event: 'SIGINT' | 'SIGTERM', handler: () => void): unknown;
  off(event: 'SIGINT' | 'SIGTERM', handler: () => void): unknown;
};
declare function setTimeout(f: () => void, ms: number): unknown;
declare function clearTimeout(t: unknown): void;
declare function setInterval(f: () => void, ms: number): unknown;
declare function clearInterval(t: unknown): void;
declare function require(id: string): unknown;
// What the declarations of @crom/node name of Node (the view of a step's transforms, 8.25).
declare module 'node:async_hooks' {
  export class AsyncLocalStorage<T> {
    getStore(): T | undefined;
    run<R>(store: T, f: () => R): R;
  }
}
