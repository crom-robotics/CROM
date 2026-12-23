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

// What the server says, live: the events of /api/v1/events.

import { useEffect, useState } from 'react';

/** GET /api/v1/manager, and the first event. */
export interface ManagerInfo {
  version: 1;
  manager: string;
  instance: string;
  pid: number;
  started_ms: number;
  node: string;
  domain: string | null;
}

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

/** The connection to the server and what it last said of itself. */
export function useManager(url = '/api/v1/events'): { connection: Connection; info: ManagerInfo | null } {
  const [connection, setConnection] = useState<Connection>('connecting');
  const [info, setInfo] = useState<ManagerInfo | null>(null);
  useEffect(() => {
    const source = new EventSource(url);
    source.addEventListener('manager', (e) => {
      const parsed = parseInfo((e as MessageEvent<string>).data);
      if (parsed) setInfo(parsed);
      setConnection('live');
    });
    source.addEventListener('open', () => setConnection('live'));
    // The browser tries again by itself; until then, what is shown is not live.
    source.addEventListener('error', () => setConnection('lost'));
    return () => source.close();
  }, [url]);
  return { connection, info };
}
