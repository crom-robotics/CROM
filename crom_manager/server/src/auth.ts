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

// Who may talk to the server: whoever opened the address with the token, from this machine.

import * as crypto from 'node:crypto';

const encoder = new TextEncoder();

/** A secret of 256 bits, as it goes in a URL or a cookie. */
export const secret = () => crypto.randomBytes(32).toString('base64url');

/** The same text, compared in a time that does not tell how much of it matched. */
export function same(a: string, b: string): boolean {
  const x = encoder.encode(a);
  const y = encoder.encode(b);
  return x.length === y.length && crypto.timingSafeEqual(x, y);
}

/** The names the server answers to: a page of another name (DNS rebinding) is refused. */
export function hosts(port: number): string[] {
  return [`127.0.0.1:${port}`, `localhost:${port}`, `[::1]:${port}`];
}

/** Whether the Host header is one of ours. */
export function hostAllowed(host: string | undefined, port: number): boolean {
  return host !== undefined && hosts(port).includes(host.toLowerCase());
}

/** A change may only come from a page of the server itself (CSRF): its Origin must be ours. */
export function originAllowed(origin: string | undefined, port: number): boolean {
  return origin !== undefined && hosts(port).some((h) => origin.toLowerCase() === `http://${h}`);
}

/** The cookie of a session: one name per port, so that two servers do not mix them. */
export const cookieName = (port: number) => `crom_manager_${port}`;

/** The value of a cookie in a Cookie header, or null. */
export function cookie(header: string | undefined, name: string): string | null {
  for (const part of (header ?? '').split(';')) {
    const at = part.indexOf('=');
    if (at > 0 && part.slice(0, at).trim() === name) return part.slice(at + 1).trim();
  }
  return null;
}

/** The sessions opened with the token; the oldest is dropped beyond a few. */
export class Sessions {
  private readonly open: string[] = [];
  constructor(private readonly most = 32) {}

  create(): string {
    const id = secret();
    this.open.push(id);
    if (this.open.length > this.most) this.open.shift();
    return id;
  }

  has(id: string | null): boolean {
    return id !== null && this.open.some((s) => same(s, id));
  }

  get size(): number {
    return this.open.length;
  }
}
