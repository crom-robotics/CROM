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

// Machines: every machine of the domain at a glance (D-149, M5): its components, the worst
// health the core gives any of them, its topics, and the machines that stopped answering.
// Only gathered here: the health is the core's, from the map.

import type { GraphAnswer, MapBox, PsAnswer, PsNode, Sample, SilentMachine, TopAnswer } from './live';
import { useEvidence } from './live';
import { Known, Source, staleClass } from './parts';
import { graphOf, placeOf, psOf, stateOf, topOf } from './system';

/** The words of health, from best to worst, as the core orders them. */
export const HEALTH: MapBox['health'][] = ['ok', 'idle', 'outside', 'warn', 'bad'];

export interface MachineRow {
  /** `this machine`, or the host of another one. */
  name: string;
  /** As crom ps says where a component is: `local` or `crom@<host>`. */
  where: string;
  components: PsNode[];
  dead: number;
  /** The worst health of its components in the map; null if the map has none of them. */
  worst: MapBox['health'] | null;
  topics: number | null;
  silent: SilentMachine | null;
}

// The machine a box of the map is on: `local`, or `crom@<host>` from its `[crom@<host>]`.
function boxWhere(b: MapBox): string | null {
  if (b.kind !== 'component') return null;
  const m = b.id.match(/ \[(crom@[^\]]+)\]$/);
  return m ? (m[1] as string) : 'local';
}

/** The machines of the domain: this one first, then the others by name. */
export function machinesOf(ps: PsAnswer | null, graph: GraphAnswer | null, top: TopAnswer | null): MachineRow[] {
  const rows = new Map<string, MachineRow>();
  const row = (where: string): MachineRow => {
    let r = rows.get(where);
    if (!r) {
      const host = where.replace(/^crom@/, '');
      r = { name: where === 'local' ? 'this machine' : host, where, components: [], dead: 0, worst: null, topics: null, silent: null };
      rows.set(where, r);
    }
    return r;
  };
  row('local');
  for (const n of ps?.nodes ?? []) {
    if (placeOf(n.where) === 'ros2') continue;
    const r = row(n.where);
    r.components.push(n);
    if (stateOf(n) === 'dead') r.dead++;
  }
  for (const b of graph?.boxes ?? []) {
    const where = boxWhere(b);
    if (where === null) continue;
    const r = row(where);
    if (r.worst === null || HEALTH.indexOf(b.health) > HEALTH.indexOf(r.worst)) r.worst = b.health;
  }
  if (top) {
    row('local').topics = top.topics.length;
    for (const m of top.machines) row(`crom@${m.machine}`).topics = m.topics.length;
  }
  for (const s of ps?.silent ?? []) row(`crom@${s.host}`).silent = s;
  const [local, ...others] = [...rows.values()];
  return [local as MachineRow, ...others.sort((a, b) => a.name.localeCompare(b.name))];
}

export function Machines({ ps, graph, top }: { ps: Sample | null; graph: Sample | null; top: Sample | null }) {
  const p = psOf(ps);
  // The worst health only from a map of now: an old one says nothing of now.
  const current = useEvidence(graph) === 'current';
  const psCurrent = useEvidence(ps) === 'current';
  const rows = machinesOf(p, current ? graphOf(graph) : null, topOf(top));
  const ros2 = (p?.nodes ?? []).filter((n) => n.where === 'ros2').length;
  return (
    <section aria-labelledby="machines-title" className={staleClass(psCurrent && current)}>
      <h1 id="machines-title">Machines</h1>
      <p className="sources">
        <Source sample={ps} label="crom ps" /> <Source sample={graph} label="crom graph" />
      </p>
      <p className="small">
        Every machine of this domain that CROM sees: this one, and the others through their daemons. The health is that of the map (crom graph): the worst of
        its components.
      </p>
      {p && !p.daemon && <p className="warning">cromd is not running here: only this machine is seen.</p>}
      <div className="table-wrap">
        <table>
          <thead>
            <tr>
              <th>Machine</th>
              <th className="num">Components</th>
              <th className="num">Dead</th>
              <th>Worst health</th>
              <th className="num">Topics</th>
              <th>Answering</th>
            </tr>
          </thead>
          <tbody>
            {rows.map((r) => (
              <tr key={r.where}>
                <td>{r.name}</td>
                <td className="num">{r.components.length}</td>
                <td className={`num${r.dead > 0 ? ' bad' : ''}`}>{r.dead}</td>
                <td>{r.worst ? <span className={`state ${r.worst === 'outside' ? 'idle' : r.worst}`}>{r.worst}</span> : <Known value={null} />}</td>
                <td className="num"><Known value={r.topics} /></td>
                <td>
                  {r.silent ? (
                    <span className="warning">
                      no{r.silent.gone_for === null ? '' : `, for ${Math.round(r.silent.gone_for)} s`}: {r.silent.why}
                    </span>
                  ) : (
                    'yes'
                  )}
                </td>
              </tr>
            ))}
          </tbody>
        </table>
      </div>
      <p className="small">ROS 2 nodes seen: {ros2}.</p>
    </section>
  );
}
