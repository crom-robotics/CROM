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

// What the server says, live, from /api/v1/events: who it is, and the looks at the system.

import { createContext, useContext, useEffect, useState } from 'react';
import type { ManagerInfo, Sample } from '../../server/src/protocol';
import { IDENTITY_HEADER, identityOf } from '../../server/src/protocol';

export type {
  CycleStatus,
  GraphAnswer,
  ManagerInfo,
  MapBox,
  MapLink,
  PortsAnswer,
  PsAnswer,
  PsNode,
  RemapResult,
  RemoteChange,
  RemoteComponent,
  RemotePort,
  Sample,
  SilentMachine,
  TopAnswer,
  TopTopic,
  UsageAnswer,
  UsageCore,
  UsageCycle,
  UsageMachine,
  UsageProcess,
} from '../../server/src/protocol';

/** The transport: connecting (not yet), live (events arrive), lost (the server is gone or
 * stopped answering). Who the server is on it is said apart: `Live.confirmed`. */
export type Connection = 'connecting' | 'live' | 'lost';

/** The looks of the system, by command. */
export type Look = Sample['command'];
const LOOKS: readonly Look[] = ['ps', 'top', 'graph', 'graph-all', 'usage'];

export function parseInfo(text: string): ManagerInfo | null {
  try {
    const v = JSON.parse(text) as Partial<ManagerInfo>;
    return v.version === 1 && typeof v.instance === 'string' && typeof v.domain === 'number' ? (v as ManagerInfo) : null;
  } catch {
    return null;
  }
}

export function parseSample(text: string): Sample | null {
  try {
    const v = JSON.parse(text) as Partial<Sample>;
    const known = v.version === 1 && LOOKS.includes(v.command as Look) && typeof v.taken_ms === 'number';
    return known && (v.answer !== undefined || v.error !== undefined) ? (v as Sample) : null;
  } catch {
    return null;
  }
}

/** Everything the pages show: what is known now. */
export interface Live {
  connection: Connection;
  info: ManagerInfo | null;
  /** The server said who it is (its `manager` event) on this connection: until then, the
   * domain is not known and nothing is changed from the pages. */
  confirmed: boolean;
  ps: Sample | null;
  top: Sample | null;
  graph: Sample | null;
  /** The map with every topic, while the page asks for it. */
  'graph-all': Sample | null;
  /** What the system costs (D-154), while the Dashboard is shown. */
  usage: Sample | null;
  /** The looks kept from before this connection: shown, labelled old, until a new one comes. */
  old: Look[];
}

export const NOTHING: Live = {
  connection: 'connecting',
  info: null,
  confirmed: false,
  ps: null,
  top: null,
  graph: null,
  'graph-all': null,
  usage: null,
  old: [],
};

/** What the event stream says, in order. */
export type Told = { kind: 'open' } | { kind: 'lost' } | { kind: 'manager'; info: ManagerInfo | null } | { kind: 'sample'; sample: Sample };

/** What is known after `e`: a new connection makes every look old and the identity not known;
 * the server saying who it is confirms it (another domain drops the looks of the one before);
 * a look is of this connection. */
export function told(l: Live, e: Told): Live {
  switch (e.kind) {
    case 'open':
      return { ...l, connection: 'live', confirmed: false, old: LOOKS.filter((c) => l[c] !== null) };
    case 'lost':
      return { ...l, connection: 'lost', confirmed: false };
    case 'manager': {
      if (e.info === null) return l;
      // Another domain: what was said of the one before is not of this one.
      const moved = l.info !== null && e.info.domain !== l.info.domain;
      const looks = moved ? { ps: null, top: null, graph: null, 'graph-all': null, usage: null, old: [] } : {};
      return { ...l, ...looks, connection: 'live', confirmed: true, info: e.info };
    }
    case 'sample':
      return { ...l, connection: 'live', [e.sample.command]: e.sample, old: l.old.filter((c) => c !== e.sample.command) };
  }
}

/** Why the pages may not change the system now, or null: a change needs the server and its
 * domain confirmed on this connection. */
export function waiting(l: Live): string | null {
  if (l.connection !== 'live') return 'Not connected to Crom Manager: changes wait until it answers again.';
  if (!l.confirmed) return 'Waiting for Crom Manager to say which domain it looks at: changes wait until then.';
  return null;
}

/** A look older than this says nothing of now: the server looks every second. */
export const FRESH_MS = 5000;

/** How much a look says of now: none, failed (no answer), old (from before this connection),
 * stale (older than FRESH_MS), current. */
export type Evidence = 'none' | 'failed' | 'old' | 'stale' | 'current';

/** What the views judge looks with: the time now (null: not judged by age), the old looks,
 * and why changes wait. App gives it; a view shown alone judges nothing by age. */
export interface Seen {
  now: number | null;
  old: readonly Look[];
  waiting: string | null;
}

export const SeenContext = createContext<Seen>({ now: null, old: [], waiting: null });

export function evidenceOf(s: Sample | null, seen: Seen): Evidence {
  if (!s) return 'none';
  if (s.answer === null) return 'failed';
  if (seen.old.includes(s.command)) return 'old';
  if (seen.now !== null && seen.now - s.taken_ms > FRESH_MS) return 'stale';
  return 'current';
}

/** How much a look says of now, in the view that shows it. */
export const useEvidence = (s: Sample | null): Evidence => evidenceOf(s, useContext(SeenContext));

/** Why changes wait, in the view that asks for one; null when they may be asked. */
export const useWaiting = (): string | null => useContext(SeenContext).waiting;

/** The time now, a tick each `ms`: what ages the looks when none come. */
export function useNow(ms = 1000): number {
  const [now, setNow] = useState(() => Date.now());
  useEffect(() => {
    const t = setInterval(() => setNow(Date.now()), ms);
    return () => clearInterval(t);
  }, [ms]);
  return now;
}

// The identity of the server confirmed on this connection, or null: what every change carries.
let confirmedAs: string | null = null;

/** The identity every change carries from now on: the server and domain confirmed, or none. */
export function confirmIdentity(info: ManagerInfo | null): void {
  confirmedAs = info === null ? null : identityOf(info);
}

/** A change (POST) asked of the server, with the identity the page confirmed: the server refuses
 * it (409) if it is not the one it serves (D-169), or if none was confirmed. */
export function post(route: string, body: unknown): Promise<Response> {
  const headers: Record<string, string> = { 'Content-Type': 'application/json' };
  if (confirmedAs !== null) headers[IDENTITY_HEADER] = confirmedAs;
  return fetch(route, { method: 'POST', headers, body: JSON.stringify(body) });
}

/** The connection to the server and what it last said. */
export function useLive(url = '/api/v1/events'): Live {
  const [live, setLive] = useState<Live>(NOTHING);
  useEffect(() => {
    const source = new EventSource(url);
    source.addEventListener('manager', (e) => setLive((l) => told(l, { kind: 'manager', info: parseInfo((e as MessageEvent<string>).data) })));
    source.addEventListener('sample', (e) => {
      const s = parseSample((e as MessageEvent<string>).data);
      if (s) setLive((l) => told(l, { kind: 'sample', sample: s }));
    });
    source.addEventListener('open', () => setLive((l) => told(l, { kind: 'open' })));
    // The browser tries again by itself; until then, what is shown is not live.
    source.addEventListener('error', () => setLive((l) => told(l, { kind: 'lost' })));
    return () => source.close();
  }, [url]);
  // What changes carry: the identity confirmed on this connection, and none while it is not.
  useEffect(() => confirmIdentity(live.confirmed ? live.info : null), [live.confirmed, live.info]);
  return live;
}
