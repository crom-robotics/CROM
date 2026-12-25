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

// What Crom Manager uses of Node (18 and later), declared here instead of @types/node.
declare module 'node:fs' {
  export interface Stats {
    uid: number;
    mode: number;
    size: number;
    isDirectory(): boolean;
    isFile(): boolean;
  }
  export function existsSync(path: string): boolean;
  export function readFileSync(path: string): Uint8Array;
  export function readFileSync(path: string, encoding: 'utf8'): string;
  export function writeFileSync(path: string, data: string, options?: { mode?: number; flag?: string }): void;
  export function renameSync(from: string, to: string): void;
  export function rmSync(path: string, options?: { recursive?: boolean; force?: boolean }): void;
  export function mkdirSync(path: string, options?: { recursive?: boolean; mode?: number }): void;
  export function lstatSync(path: string): Stats;
  export function statSync(path: string): Stats;
  export function realpathSync(path: string): string;
  export function chmodSync(path: string, mode: number): void;
  export function openSync(path: string, flags: string, mode?: number): number;
  export function closeSync(fd: number): void;
  export function mkdtempSync(prefix: string): string;
  export function readdirSync(path: string): string[];
  export function symlinkSync(target: string, path: string): void;
}
declare module 'node:path' {
  export function join(...parts: string[]): string;
  export function resolve(...parts: string[]): string;
  export function dirname(path: string): string;
  export function extname(path: string): string;
  export const sep: string;
}
declare module 'node:os' {
  export function tmpdir(): string;
  export function userInfo(): { uid: number; username: string };
}
declare module 'node:crypto' {
  export function randomBytes(size: number): { toString(encoding: 'hex' | 'base64url'): string };
  export function timingSafeEqual(a: Uint8Array, b: Uint8Array): boolean;
}
declare module 'node:child_process' {
  export interface Readable {
    on(event: 'data', f: (chunk: Uint8Array) => void): this;
    on(event: 'data', f: (chunk: string) => void): this;
    setEncoding(encoding: 'utf8'): this;
    destroy(): this;
  }
  export interface ChildProcess {
    pid?: number;
    exitCode: number | null;
    stdout: Readable | null;
    stderr: Readable | null;
    unref(): void;
    kill(signal?: string): boolean;
    on(event: 'exit', f: (code: number | null, signal: string | null) => void): this;
    on(event: 'error', f: (error: Error) => void): this;
    on(event: 'close', f: (code: number | null, signal: string | null) => void): this;
  }
  export function spawn(
    command: string,
    args: string[],
    options: {
      detached?: boolean;
      stdio?: (string | number)[];
      env?: Record<string, string | undefined>;
      cwd?: string;
    },
  ): ChildProcess;
  export function execFile(
    command: string,
    args: string[],
    options: { timeout?: number; maxBuffer?: number; env?: Record<string, string | undefined>; killSignal?: string },
    callback: (error: (Error & { code?: string | number; killed?: boolean }) | null, stdout: string, stderr: string) => void,
  ): ChildProcess;
}
declare module 'node:net' {
  export interface AddressInfo {
    address: string;
    port: number;
  }
}
declare module 'node:http' {
  export interface IncomingMessage {
    method?: string;
    url?: string;
    headers: Record<string, string | string[] | undefined>;
    on(event: 'data', f: (chunk: Uint8Array) => void): this;
    on(event: 'end' | 'close', f: () => void): this;
    on(event: 'error', f: (error: Error) => void): this;
    resume(): void;
    pause(): void;
    destroy(): void;
  }
  export interface ServerResponse {
    statusCode: number;
    headersSent: boolean;
    writableLength: number;
    setHeader(name: string, value: string | number | string[]): this;
    writeHead(status: number, headers?: Record<string, string | number | string[]>): this;
    write(chunk: string | Uint8Array): boolean;
    end(chunk?: string | Uint8Array): this;
    on(event: 'close', f: () => void): this;
  }
  export interface Server {
    listen(port: number, host: string, callback?: () => void): this;
    close(callback?: (error?: Error) => void): this;
    address(): import('node:net').AddressInfo | string | null;
    closeAllConnections?(): void;
    once(event: 'error', f: (error: Error & { code?: string }) => void): this;
    once(event: 'listening', f: () => void): this;
    removeListener(event: string, f: (...args: never[]) => void): this;
    on(event: 'error', f: (error: Error) => void): this;
  }
  export function createServer(handler: (req: IncomingMessage, res: ServerResponse) => void): Server;
  export function request(
    options: { host: string; port: number; path: string; method?: string; headers?: Record<string, string>; timeout?: number },
    callback: (res: IncomingMessage & { statusCode?: number }) => void,
  ): {
    on(event: 'error', f: (error: Error) => void): unknown;
    on(event: 'timeout', f: () => void): unknown;
    destroy(error?: Error): void;
    end(body?: string): void;
  };
}
declare const __dirname: string;
declare const __filename: string;
declare const require: { (id: string): unknown; main: unknown };
declare const module: unknown;
declare const console: { log(...items: unknown[]): void; error(...items: unknown[]): void };
declare const process: {
  env: Record<string, string | undefined>;
  pid: number;
  platform: string;
  version: string;
  execPath: string;
  argv: string[];
  exitCode?: number;
  stdout: { write(text: string): unknown };
  stderr: { write(text: string): unknown };
  exit(code?: number): never;
  kill(pid: number, signal?: string | number): boolean;
  getuid?(): number;
  on(event: 'SIGINT' | 'SIGTERM', handler: () => void): unknown;
  off(event: 'SIGINT' | 'SIGTERM', handler: () => void): unknown;
};
declare function setTimeout(f: () => void, ms: number): { unref(): void };
declare function clearTimeout(t: unknown): void;
declare function setInterval(f: () => void, ms: number): { unref(): void };
declare function clearInterval(t: unknown): void;
declare class TextEncoder {
  encode(input?: string): Uint8Array;
}
declare class TextDecoder {
  decode(input?: Uint8Array): string;
}
declare class URLSearchParams {
  get(name: string): string | null;
  delete(name: string): void;
  toString(): string;
}
declare class URL {
  constructor(input: string, base?: string);
  pathname: string;
  searchParams: URLSearchParams;
}
declare const Buffer: {
  concat(chunks: Uint8Array[]): Uint8Array;
  byteLength(text: string): number;
};
