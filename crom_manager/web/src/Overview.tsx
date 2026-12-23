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

// Overview: for now, the Crom Manager itself. What is not known is said so, never made up.

import type { Connection, ManagerInfo } from './api';
import { clock, duration } from './format';

function Row({ name, value }: { name: string; value: string | null }) {
  return (
    <>
      <dt>{name}</dt>
      <dd className={value === null ? 'unknown' : undefined}>{value ?? 'not known'}</dd>
    </>
  );
}

export function Overview({ connection, info, now = Date.now() }: { connection: Connection; info: ManagerInfo | null; now?: number }) {
  return (
    <section aria-labelledby="overview-title">
      <h1 id="overview-title">Overview</h1>
      <article className="card">
        <h2>This Crom Manager</h2>
        {connection === 'lost' && (
          <p className="warning" role="alert">
            The server does not answer: what follows is what it said last. Is it still running? <code>crom manager status</code>
          </p>
        )}
        <dl className="facts">
          <Row name="Version" value={info?.manager ?? null} />
          <Row name="Running since" value={info ? `${clock(info.started_ms)} (${duration(now - info.started_ms)})` : null} />
          <Row name="Process" value={info ? `pid ${info.pid}, Node ${info.node}` : null} />
          <Row name="CROM domain" value={info?.domain ?? null} />
        </dl>
      </article>
    </section>
  );
}
