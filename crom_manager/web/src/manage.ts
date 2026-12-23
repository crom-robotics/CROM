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

// Managing from the pages (D-149, M4): what is read of the domain and what is asked of it.
// CROM judges every change; the page says what it answered.

import { useCallback, useEffect, useRef, useState } from 'react';
import type { CycleStatus, PsNode } from './live';
import { Refused } from './rewire';

export type {
  AuditAnswer,
  AuditEntry,
  BlackboxAnswer,
  BlackboxEvent,
  BlackboxIncidentsAnswer,
  BlackboxShowAnswer,
  LifecycleListAnswer,
  ModeAnswer,
  ModeEvent,
  ModeStatus,
  ModeTable,
  ParamDescribeAnswer,
  ParamDescribed,
  TransitionName,
} from '../../server/src/protocol';
import type { TransitionName } from '../../server/src/protocol';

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

/** What a GET of the API answers. */
export const read = <T>(route: string): Promise<T> => answered(fetch(route));

/** A change asked of the server: done, or refused with the reason of CROM. */
export const ask = (route: string, body: Record<string, unknown>): Promise<{ version: 1; done: true }> =>
  answered(fetch(route, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body) }));

export const why = (e: unknown) => (e instanceof Refused ? e.message : String(e));

/** How often an open view reads again what the domain kept. */
export const READ_EVERY_MS = 3000;

/** What `route` answers, read now and every `ms` while shown; `again` reads it at once. */
export function useRead<T>(route: string | null, ms = READ_EVERY_MS): { value: T | null; error: string | null; again: () => void } {
  const [value, setValue] = useState<T | null>(null);
  const [error, setError] = useState<string | null>(null);
  const shown = useRef(route);
  shown.current = route;
  const again = useCallback(() => {
    if (route === null) return;
    read<T>(route).then(
      (v) => {
        if (shown.current !== route) return;
        setValue(v);
        setError(null);
      },
      (e) => {
        if (shown.current === route) setError(why(e));
      },
    );
  }, [route]);
  useEffect(() => {
    setValue(null);
    setError(null);
    again();
    if (ms <= 0) return;
    const t = setInterval(again, ms);
    return () => clearInterval(t);
  }, [again, ms]);
  return { value, error, again };
}

/** The transitions a component may be taken through from `state` (its word in crom ps). */
export function transitionsFrom(state: string | null | undefined): TransitionName[] {
  switch (state) {
    case 'unconfigured':
      return ['configure', 'shutdown'];
    case 'inactive':
      return ['activate', 'cleanup', 'shutdown'];
    case 'active':
      return ['deactivate', 'shutdown'];
    default:
      return [];
  }
}

/** The life cycle of a component, as its cycle says it; null if it has none here. */
export const lifecycleOf = (node: PsNode): CycleStatus['lifecycle'] | null => node.cycle?.lifecycle ?? null;

/** A wall-clock time in ns as the time of day, with milliseconds. */
export function stamp(wallNs: number): string {
  // To the microsecond first (past the error of a float), then truncated to the millisecond.
  const d = new Date(Math.floor(Math.round(wallNs / 1e3) / 1e3));
  const two = (n: number) => String(n).padStart(2, '0');
  return `${d.getFullYear()}-${two(d.getMonth() + 1)}-${two(d.getDate())} ${two(d.getHours())}:${two(d.getMinutes())}:${two(d.getSeconds())}.${String(d.getMilliseconds()).padStart(3, '0')}`;
}
