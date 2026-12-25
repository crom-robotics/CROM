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

// Components: every CROM component and ROS 2 node crom ps sees, and one of them in detail.

import { useState } from 'react';
import type { CycleStatus, PsNode, Sample, TopAnswer } from './live';
import { LifeCycle, Parameters } from './Managed';
import { Ports } from './Ports';
import { useEvidence } from './live';
import { Known, Source, staleClass, State } from './parts';
import { Place, placeOf, psOf, stateOf } from './system';
import { hz, seconds } from './units';

const PLACES: Record<Place | 'all', string> = { all: 'Everywhere', local: 'This machine', ros2: 'ROS 2 nodes', machine: 'Other machines' };

export function matches(n: PsNode, text: string, place: Place | 'all'): boolean {
  const t = text.trim().toLowerCase();
  return (place === 'all' || placeOf(n.where) === place) && (!t || n.node.toLowerCase().includes(t) || stateOf(n).includes(t));
}

const rate = (c: CycleStatus) => (c.period > 0 ? hz(1 / c.period) : null);

function Inspector({ node, top }: { node: PsNode; top: TopAnswer | null }) {
  const c = node.cycle;
  return (
    <aside className="card inspector" aria-label={`Details of ${node.node}`}>
      <h2>{node.node}</h2>
      <dl className="facts">
        <dt>Where</dt>
        <dd>{node.where}</dd>
        <dt>Process</dt>
        <dd><Known value={node.pid} /></dd>
        <dt>State</dt>
        <dd><State state={stateOf(node)} /></dd>
        <dt>Inputs, outputs</dt>
        <dd>{node.inputs} topics in, {node.outputs} out{placeOf(node.where) === 'local' ? '' : `, ${node.services} services`}</dd>
        <dt>Reads looked again</dt>
        <dd>{node.retries}</dd>
        <dt>Messages lost</dt>
        <dd>{node.lost}</dd>
      </dl>
      <h3>Cycle</h3>
      {!c ? (
        <p className="small">It does not hand a cycle to CROM{placeOf(node.where) === 'local' ? '' : ', or it is not on this machine (figures are only seen here)'}.</p>
      ) : (
        <dl className="facts">
          <dt>Life cycle</dt>
          <dd><Known value={c.lifecycle} /></dd>
          <dt>Role</dt>
          <dd><Known value={c.role} /></dd>
          <dt>Real time</dt>
          <dd>{c.rt_priority === null ? 'no' : `priority ${c.rt_priority}`}</dd>
          <dt>Period, rate</dt>
          <dd>{seconds(c.period)} (<Known value={rate(c)} />)</dd>
          <dt>Deadline</dt>
          <dd>{seconds(c.deadline)}</dd>
          <dt>Cycles</dt>
          <dd>{c.cycle} (steps {c.steps}, held {c.held}, skipped {c.skipped})</dd>
          <dt>Finished after the deadline</dt>
          <dd>{c.deadline_misses}</dd>
          <dt>Last step, longest</dt>
          <dd>{seconds(c.last_step)}, {seconds(c.max_step)} (observed, not a proven worst case)</dd>
          <dt>Start delay, longest</dt>
          <dd>{seconds(c.last_late)}, {seconds(c.max_late)}</dd>
          <dt>Waits on locks</dt>
          <dd>{c.lock_waits} (longest wait {seconds(c.lock_max_wait)}, longest hold {seconds(c.lock_max_hold)})</dd>
          <dt>Allocations in steps</dt>
          <dd><Known value={c.allocations} /></dd>
          <dt>Real-time reads busy</dt>
          <dd>{c.busy} (overtaken by a writer without help at every try)</dd>
          <dt>Cause</dt>
          <dd><Known value={c.cause} /></dd>
        </dl>
      )}
      <h3>Life cycle</h3>
      <LifeCycle key={`${node.where} ${node.node} ${node.pid}`} node={node} />
      <h3>Parameters</h3>
      <Parameters key={`${node.where} ${node.node} ${node.pid}`} node={node} />
      <h3>Ports</h3>
      <Ports node={node} top={top} />
    </aside>
  );
}

export function Components({ sample, top = null, initial = null }: { sample: Sample | null; top?: TopAnswer | null; initial?: string | null }) {
  const [text, setText] = useState('');
  const [place, setPlace] = useState<Place | 'all'>('all');
  const [chosen, setChosen] = useState<string | null>(initial);
  const ps = psOf(sample);
  const current = useEvidence(sample) === 'current';
  const nodes = (ps?.nodes ?? []).filter((n) => matches(n, text, place)).sort((a, b) => a.node.localeCompare(b.node) || a.where.localeCompare(b.where));
  const key = (n: PsNode) => `${n.where} ${n.node}`;
  const selected = ps?.nodes.find((n) => key(n) === chosen) ?? null;
  return (
    <section aria-labelledby="components-title" className={staleClass(current)}>
      <h1 id="components-title">Components</h1>
      <p className="sources">
        <Source sample={sample} label="crom ps" />
      </p>
      <div className="filters">
        <input type="search" placeholder="Filter by name or state" aria-label="Filter by name or state" value={text} onChange={(e) => setText(e.target.value)} />
        <select aria-label="Where" value={place} onChange={(e) => setPlace(e.target.value as Place | 'all')}>
          {Object.entries(PLACES).map(([k, v]) => (
            <option key={k} value={k}>
              {v}
            </option>
          ))}
        </select>
      </div>
      <div className="split">
        <div className="table-wrap">
          <table>
            <thead>
              <tr>
                <th>Component</th>
                <th>Where</th>
                <th>State</th>
                <th className="num">Rate</th>
                <th className="num">Last step</th>
                <th className="num">Deadline</th>
                <th className="num">Late</th>
                <th className="num">Held</th>
                <th className="num">Skipped</th>
                <th className="num">In</th>
                <th className="num">Out</th>
              </tr>
            </thead>
            <tbody>
              {nodes.map((n) => (
                <tr key={key(n)} className={key(n) === chosen ? 'chosen' : undefined} onClick={() => setChosen(key(n))}>
                  <td>
                    <button type="button" className="link" onClick={() => setChosen(key(n))}>
                      {n.node}
                    </button>
                  </td>
                  <td>{n.where}</td>
                  <td>
                    <State state={stateOf(n)} />
                    {n.cycle?.rt_priority != null && <span className="tag">rt{n.cycle.rt_priority}</span>}
                  </td>
                  <td className="num"><Known value={n.cycle ? rate(n.cycle) : null} /></td>
                  <td className="num"><Known value={n.cycle?.last_step} show={seconds} /></td>
                  <td className="num"><Known value={n.cycle?.deadline} show={seconds} /></td>
                  <td className="num"><Known value={n.cycle?.deadline_misses} /></td>
                  <td className="num"><Known value={n.cycle?.held} /></td>
                  <td className="num"><Known value={n.cycle?.skipped} /></td>
                  <td className="num">{n.inputs}</td>
                  <td className="num">{n.outputs}</td>
                </tr>
              ))}
            </tbody>
          </table>
          {ps === null ? <p className="unknown">Not known yet.</p> : nodes.length === 0 && <p>None {text || place !== 'all' ? 'matches' : 'is running'}.</p>}
        </div>
        {selected && <Inspector node={selected} top={top} />}
      </div>
    </section>
  );
}
