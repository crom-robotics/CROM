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

// Rewiring from the pages (D-149): the ports of a component, and a change asked in four
// steps: prepared, checked, confirmed and applied, verified. CROM checks and does it.

import type { PortsAnswer, PsNode, RemapResult, RemoteComponent, RemotePort, TopAnswer, TopTopic } from './live';

/** A refusal of the server or of CROM: its HTTP status and its reason. */
export class Refused extends Error {
  constructor(
    readonly status: number,
    message: string,
  ) {
    super(message);
  }
}

async function answered<T>(response: Promise<Response>): Promise<T> {
  let r: Response;
  try {
    r = await response;
  } catch {
    throw new Refused(0, 'Crom Manager does not answer');
  }
  const value = (await r.json().catch(() => null)) as (T & { error?: string }) | null;
  if (!r.ok || value === null) throw new Refused(r.status, value?.error ?? `${r.status} ${r.statusText}`);
  return value;
}

/** The components that can be rewired, of every machine. */
export const fetchPorts = (): Promise<PortsAnswer> => answered(fetch('/api/v1/ports'));

/** A change asked of the server: check, apply or reset. */
export function change(what: 'check' | 'apply' | 'reset', body: Record<string, unknown>): Promise<RemapResult> {
  return answered(
    fetch(`/api/v1/remap/${what}`, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body) }),
  );
}

/** How CROM names it in a rule, on any machine: `machine:/node`. */
export const address = (c: RemoteComponent) => `${c.machine}:${c.node}`;

/** The component of the ports a node of crom ps is: by its pid here, by its machine there. */
export function componentOf(ports: RemoteComponent[], node: PsNode): RemoteComponent | null {
  if (node.where === 'ros2') return null;
  if (node.where === 'local') return ports.find((c) => c.node === node.node && c.pid === node.pid) ?? null;
  const machine = node.where.replace(/^crom@/, '');
  return ports.find((c) => c.node === node.node && c.machine === machine) ?? null;
}

/** Ports that carry topics: the others (services, actions) take names, not topics of top. */
export const takesTopics = (p: RemotePort) => p.kind === 'in' || p.kind === 'out';

/** The topics of this machine with the type of the port, but the one it reads or writes. */
export function compatible(top: TopAnswer | null, port: RemotePort): string[] {
  if (!top || !takesTopics(port)) return [];
  return top.topics
    .filter((t) => t.type === port.rosType && t.topic !== port.current)
    .map((t) => t.topic)
    .sort();
}

/** What a page should know before it asks: who writes and reads where the port would go. */
export function effects(top: TopAnswer | null, port: RemotePort, target: string): string[] {
  if (!takesTopics(port)) return [];
  const t: TopTopic | undefined = top?.topics.find((x) => x.topic === target);
  if (!t) return [`${target} is not seen on this machine yet: nobody writes or reads it here`];
  const out = [`${target} is written by ${t.writers} here and ${t.outside_writers} outside, read by ${t.readers} here and ${t.outside_readers} outside`];
  if (port.kind === 'in' && t.writers + t.outside_writers === 0) out.push('nobody writes it: the input would have no data (wait until ready, or point a writer there first)');
  if (port.kind === 'out' && t.writers + t.outside_writers > 0) out.push('it has writers already: its readers would get both');
  return out;
}
