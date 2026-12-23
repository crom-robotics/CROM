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

// A server for the tests of rewiring: its ports change as the requests say, as CROM would.

import { vi } from 'vitest';
import type { RemoteComponent } from '../live';

export interface Asked {
  url: string;
  body: Record<string, unknown> | null;
}

/** The server of Crom Manager as fetch sees it, with what it answers decided by the test. */
export class FakeServer {
  asked: Asked[] = [];
  components: RemoteComponent[];
  /** What a route answers instead, as status and body. */
  refuse = new Map<string, { status: number; body: unknown }>();
  /** A change the server says it made but the ports never show. */
  unseen = false;
  /** fetch fails, as when the server is gone. */
  down = false;

  constructor(components: RemoteComponent[]) {
    this.components = structuredClone(components);
  }

  install(): void {
    vi.stubGlobal('fetch', (url: string, init?: { body?: string }) => this.fetch(url, init));
  }

  private respond(status: number, body: unknown, text = false) {
    return Promise.resolve({
      ok: status >= 200 && status < 300,
      status,
      statusText: status === 200 ? 'OK' : 'Refused',
      json: () => (text ? Promise.reject(new Error('not JSON')) : Promise.resolve(body)),
    });
  }

  fetch(url: string, init?: { body?: string }) {
    if (this.down) return Promise.reject(new TypeError('failed to fetch'));
    const body = init?.body ? (JSON.parse(init.body) as Record<string, unknown>) : null;
    this.asked.push({ url, body });
    const refused = this.refuse.get(url);
    if (refused) return this.respond(refused.status, refused.body, refused.body === null);
    if (url === '/api/v1/ports') return this.respond(200, { version: 1, components: structuredClone(this.components) });
    const node = String(body?.['node'] ?? '').replace(/^[^:]*:/, '');
    const c = this.components.find((x) => x.node === node);
    if (!c) return this.respond(422, { version: 1, error: `no component called ${node}` });
    const rules = (body?.['rules'] ?? {}) as Record<string, string>;
    if (url === '/api/v1/remap/reset') {
      const done = c.ports.filter((p) => p.current !== p.declared).map((p) => ({ kind: p.kind, port: p.declared, before: p.current, now: p.declared }));
      if (!this.unseen) for (const p of c.ports) p.current = p.declared;
      return this.respond(200, { version: 1, node: body?.['node'], done: true, rules: done });
    }
    const changes = Object.entries(rules).map(([port, topic]) => {
      const p = c.ports.find((x) => x.declared === port)!;
      return { kind: p.kind, port, before: p.current, now: topic };
    });
    if (url === '/api/v1/remap/apply' && !this.unseen) {
      for (const [port, topic] of Object.entries(rules)) c.ports.find((x) => x.declared === port)!.current = topic;
    }
    return this.respond(200, { version: 1, node: body?.['node'], done: url.endsWith('apply'), rules: changes });
  }
}
