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

import { useEffect, useState } from 'react';
import type { ManagerInfo, Sample } from '../../server/src/protocol';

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

/** connecting: not yet; live: events arrive; lost: the server is gone or stopped answering. */
export type Connection = 'connecting' | 'live' | 'lost';

export function parseInfo(text: string): ManagerInfo | null {
  try {
    const v = JSON.parse(text) as Partial<ManagerInfo>;
    return v.version === 1 && typeof v.instance === 'string' ? (v as ManagerInfo) : null;
  } catch {
    return null;
  }
}

export function parseSample(text: string): Sample | null {
  try {
    const v = JSON.parse(text) as Partial<Sample>;
    const known = v.version === 1 && ['ps', 'top', 'graph', 'graph-all', 'usage'].includes(v.command as string) && typeof v.taken_ms === 'number';
    return known && (v.answer !== undefined || v.error !== undefined) ? (v as Sample) : null;
  } catch {
    return null;
  }
}

/** Everything the pages show: what is known now. */
export interface Live {
  connection: Connection;
  info: ManagerInfo | null;
  ps: Sample | null;
  top: Sample | null;
  graph: Sample | null;
  /** The map with every topic, while the page asks for it. */
  'graph-all': Sample | null;
  /** What the system costs (D-154), while the Dashboard is shown. */
  usage: Sample | null;
}

/** The connection to the server and what it last said. */
export function useLive(url = '/api/v1/events'): Live {
  const [live, setLive] = useState<Live>({
    connection: 'connecting',
    info: null,
    ps: null,
    top: null,
    graph: null,
    'graph-all': null,
    usage: null,
  });
  useEffect(() => {
    const source = new EventSource(url);
    source.addEventListener('manager', (e) => {
      const info = parseInfo((e as MessageEvent<string>).data);
      setLive((l) => {
        // Another domain: what was said of the one before is not of this one.
        const moved = info !== null && l.info !== null && info.domain !== l.info.domain;
        const looks = moved ? { ps: null, top: null, graph: null, 'graph-all': null, usage: null } : {};
        return { ...l, ...looks, connection: 'live', info: info ?? l.info };
      });
    });
    source.addEventListener('sample', (e) => {
      const s = parseSample((e as MessageEvent<string>).data);
      if (s) setLive((l) => ({ ...l, connection: 'live', [s.command]: s }));
    });
    source.addEventListener('open', () => setLive((l) => ({ ...l, connection: 'live' })));
    // The browser tries again by itself; until then, what is shown is not live.
    source.addEventListener('error', () => setLive((l) => ({ ...l, connection: 'lost' })));
    return () => source.close();
  }, [url]);
  return live;
}
