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

// Overview: the system at a glance, and what should be looked at. Only what crom says.

import type { Connection, Live, ManagerInfo } from './live';
import { useEvidence } from './live';
import { Known, Source, staleClass } from './parts';
import { attention, counts, psOf, topicCounts, topOf } from './system';
import { bytes, clock, duration } from './units';

function Manager({ info, now }: { info: ManagerInfo | null; now: number }) {
  return (
    <article className="card">
      <h2>This Crom Manager</h2>
      <dl className="facts">
        <dt>Version</dt>
        <dd><Known value={info?.manager} /></dd>
        <dt>Running since</dt>
        <dd><Known value={info} show={(i) => `${clock(i.started_ms)} (${duration(now - i.started_ms)})`} /></dd>
        <dt>Process</dt>
        <dd><Known value={info} show={(i) => `pid ${i.pid}, Node ${i.node}`} /></dd>
        <dt>CROM domain</dt>
        <dd><Known value={info} show={(i) => `${i.domain}${i.fixed_dir ? ` (${i.fixed_dir})` : ''}`} /></dd>
      </dl>
    </article>
  );
}

function Figure({ value, label, href }: { value: number | null; label: string; href?: string }) {
  const body = (
    <>
      <span className="figure-value">
        <Known value={value} />
      </span>
      <span className="figure-label">{label}</span>
    </>
  );
  return href ? <a className="figure" href={href}>{body}</a> : <div className="figure">{body}</div>;
}

export function Overview({ live, connection, now = Date.now() }: { live: Live; connection: Connection; now?: number }) {
  const ps = psOf(live.ps);
  const top = topOf(live.top);
  const c = ps ? counts(ps) : null;
  const t = top ? topicCounts(top) : null;
  const notes = attention(live.ps, live.top);
  // Nothing to look at is said only of looks of now.
  const psSays = useEvidence(live.ps);
  const topSays = useEvidence(live.top);
  const current = psSays === 'current' && topSays === 'current';
  return (
    <section aria-labelledby="overview-title" className={staleClass(current)}>
      <h1 id="overview-title">Overview</h1>
      {connection === 'lost' && (
        <p className="warning" role="alert">
          The server does not answer: what follows is what it said last. Is it still running? <code>crom manager status</code>
        </p>
      )}
      <p className="sources">
        <Source sample={live.ps} label="Components" /> · <Source sample={live.top} label="Topics" />
      </p>
      <div className="figures">
        <Figure value={c?.local ?? null} label="CROM components here" href="#components" />
        <Figure value={c?.ros2 ?? null} label="ROS 2 nodes" href="#components" />
        <Figure value={c?.machines ?? null} label="on other machines" href="#components" />
        <Figure value={t?.topics ?? null} label="topics here" href="#topics" />
        <Figure value={t?.flowing ?? null} label="with data flowing" href="#topics" />
      </div>
      <div className="columns">
        <article className="card">
          <h2>Needs a look</h2>
          {!ps && !top && !notes.length ? (
            <p className="unknown">Nothing known yet.</p>
          ) : notes.length === 0 && !current ? (
            <p className="unknown">Not known now: the last looks are not current.</p>
          ) : notes.length === 0 ? (
            <p>Nothing that crom ps and crom top report.</p>
          ) : (
            <ul className="notes">
              {notes.map((n, i) => (
                <li key={i} className={n.tone}>
                  {n.text}
                </li>
              ))}
            </ul>
          )}
        </article>
        <article className="card">
          <h2>CROM components by state</h2>
          {c === null ? (
            <p className="unknown">Not known.</p>
          ) : c.states.length === 0 ? (
            <p>No CROM component runs on this machine.</p>
          ) : (
            <dl className="facts">
              {c.states.map(([state, n]) => (
                <div key={state} className="fact">
                  <dt>{state}</dt>
                  <dd>{n}</dd>
                </div>
              ))}
            </dl>
          )}
          <p className="small">
            Shared memory of the topics: <Known value={t?.memory} show={bytes} />
          </p>
        </article>
      </div>
      <Manager info={live.info} now={now} />
    </section>
  );
}
