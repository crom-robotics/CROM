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

// The modes of the system and their changes, who changed what (audit trail), and the black
// box: read while the view is open, as the core says them (D-149, M4).

import { useState } from 'react';
import type { AuditAnswer, BlackboxAnswer, BlackboxIncidentsAnswer, BlackboxShowAnswer, ModeAnswer, ModeEvent } from './manage';
import { ask, stamp, useRead, why } from './manage';
import { Known, State } from './parts';

const SINCE: Record<string, string> = { '5min': 'Last 5 minutes', '1h': 'Last hour', '24h': 'Last day', '': 'All kept' };

function Since({ value, onChange, keep = Object.keys(SINCE) }: { value: string; onChange: (v: string) => void; keep?: string[] }) {
  return (
    <select aria-label="How far back" value={value} onChange={(e) => onChange(e.target.value)}>
      {keep.map((k) => (
        <option key={k} value={k}>
          {SINCE[k]}
        </option>
      ))}
    </select>
  );
}

function Failed({ error }: { error: string | null }) {
  return error ? <p className="warning" role="status">{error}</p> : null;
}

function ModeLog({ log }: { log: ModeEvent[] }) {
  if (log.length === 0) return <p className="small">No changes of mode yet.</p>;
  return (
    <table>
      <thead>
        <tr>
          <th>When</th>
          <th>From</th>
          <th>To</th>
          <th>Cause</th>
          <th>How</th>
          <th className="num">Took</th>
        </tr>
      </thead>
      <tbody>
        {[...log].reverse().map((e) => (
          <tr key={`${e.wall_ns} ${e.to}`}>
            <td>{stamp(e.wall_ns)}</td>
            <td><Known value={e.from} /></td>
            <td>{e.to}</td>
            <td>
              {e.cause}
              {e.detail.map((d) => (
                <div key={d} className="small">{d}</div>
              ))}
            </td>
            <td><State state={e.phase} /></td>
            <td className="num">{e.took_ms.toFixed(0)} ms</td>
          </tr>
        ))}
      </tbody>
    </table>
  );
}

/** The modes of each machine, the one it is in, a change asked with its reason, and the log. */
export function Modes() {
  const { value, error, again } = useRead<ModeAnswer>('/api/v1/modes');
  const [asking, setAsking] = useState<{ mode: string; reason: string } | null>(null);
  const [said, setSaid] = useState<{ ok: boolean; text: string } | null>(null);
  const [busy, setBusy] = useState(false);
  const change = async () => {
    if (!asking) return;
    setBusy(true);
    try {
      await ask('/api/v1/mode/set', { mode: asking.mode, reason: asking.reason });
      setSaid({ ok: true, text: `${asking.mode}: reached` });
    } catch (e) {
      setSaid({ ok: false, text: `${asking.mode}: ${why(e)}` });
    }
    setBusy(false);
    setAsking(null);
    again();
  };
  return (
    <section aria-labelledby="modes-title">
      <h1 id="modes-title">Modes</h1>
      <p className="small">The modes of the system (crom mode): which components run in each, the one it is in, and every change.</p>
      {error && <p className="small">{error}</p>}
      {said && <p className={said.ok ? 'ok' : 'bad'} role={said.ok ? 'status' : 'alert'}>{said.text}</p>}
      {asking && (
        <div className="confirm" role="alertdialog" aria-label="Confirm the change of mode">
          <p>Change the system to {asking.mode}? Components start and stop as the mode says.</p>
          <label>
            Why (for the log){' '}
            <input value={asking.reason} onChange={(e) => setAsking({ ...asking, reason: e.target.value })} maxLength={200} />
          </label>
          <button type="button" className="primary" disabled={busy} onClick={() => void change()}>
            {busy ? 'Changing…' : 'Change'}
          </button>
          <button type="button" disabled={busy} onClick={() => setAsking(null)}>
            Cancel
          </button>
        </div>
      )}
      {value?.machines.map((m) => {
        const now = m.status?.reached ?? null;
        return (
          <div className="card" key={m.machine}>
            <h2>{m.machine}</h2>
            <p>
              In: {now ? <State state={now} /> : <Known value={null} />}
              {m.status && m.status.phase !== 'reached' && (
                <span>
                  {' '}
                  ({m.status.phase} to {m.status.asked}: {m.status.cause})
                </span>
              )}
            </p>
            {m.status?.missing.map((x) => (
              <p key={x} className="warning small">{x}</p>
            ))}
            <table>
              <thead>
                <tr>
                  <th>Mode</th>
                  <th>Components that run</th>
                  <th>Parameters</th>
                  <th />
                </tr>
              </thead>
              <tbody>
                {m.table.modes.map((mode) => (
                  <tr key={mode.name} className={mode.name === now ? 'chosen' : undefined}>
                    <td>
                      {mode.name}
                      {mode.name === m.table.initial && <span className="tag">initial</span>}
                      {mode.name === m.table.safe && <span className="tag">safe</span>}
                    </td>
                    <td>{mode.active.join(', ') || '—'}</td>
                    <td className="small">{mode.parameters.map((p) => `${p.component} ${p.name}=${p.value}`).join('; ')}</td>
                    <td>
                      {mode.name !== now && (
                        <button type="button" className="link small-button" disabled={asking !== null} onClick={() => setAsking({ mode: mode.name, reason: '' })}>
                          Change to…
                        </button>
                      )}
                    </td>
                  </tr>
                ))}
              </tbody>
            </table>
            {m.table.rules.length > 0 && (
              <p className="small">Rules: {m.table.rules.map((r) => `when ${r.when} → ${r.go}`).join('; ')}</p>
            )}
            <h3>Changes</h3>
            <ModeLog log={m.log ?? []} />
          </div>
        );
      })}
    </section>
  );
}

/** Who changed what in the running system, newest first. */
export function Audit() {
  const [since, setSince] = useState('1h');
  const [text, setText] = useState('');
  const { value, error } = useRead<AuditAnswer>(`/api/v1/audit${since ? `?since=${since}` : ''}`);
  const t = text.trim().toLowerCase();
  const entries = [...(value?.entries ?? [])]
    .reverse()
    .filter((e) => !t || [e.op, e.target, e.detail, e.result, e.by, e.actor ?? ''].some((x) => x.toLowerCase().includes(t)));
  return (
    <section aria-labelledby="audit-title">
      <h1 id="audit-title">Audit trail</h1>
      <p className="small">Every request that changed the running system, where it was asked and where it was made (crom audit).</p>
      <div className="filters">
        <input type="search" placeholder="Filter" aria-label="Filter the audit trail" value={text} onChange={(e) => setText(e.target.value)} />
        <Since value={since} onChange={setSince} />
      </div>
      <Failed error={error} />
      <div className="table-wrap">
        <table>
          <thead>
            <tr>
              <th>When</th>
              <th>What</th>
              <th>On</th>
              <th>Asked</th>
              <th>Result</th>
              <th>By</th>
              <th>For</th>
            </tr>
          </thead>
          <tbody>
            {entries.map((e, i) => (
              <tr key={`${e.wall_ns} ${e.pid} ${i}`}>
                <td>{stamp(e.wall_ns)}</td>
                <td>{e.op}</td>
                <td>{e.target}</td>
                <td className="small">{e.detail}</td>
                <td className={e.result.startsWith('refused') ? 'bad' : undefined}>{e.result}</td>
                <td className="small">{e.by}</td>
                <td><Known value={e.actor} /></td>
              </tr>
            ))}
          </tbody>
        </table>
        {value && entries.length === 0 && <p>Nothing {t ? 'matches' : 'was changed in this time'}.</p>}
        {!value && !error && <p className="unknown">Reading…</p>}
      </div>
    </section>
  );
}

function Events({ events }: { events: BlackboxShowAnswer['events'] }) {
  if (events.length === 0) return <p className="small">Nothing in this time.</p>;
  return (
    <table>
      <thead>
        <tr>
          <th>When</th>
          <th>Level</th>
          <th>Who</th>
          <th>Kind</th>
          <th>What</th>
        </tr>
      </thead>
      <tbody>
        {[...events].reverse().map((e, i) => (
          <tr key={`${e.mono_ns} ${e.pid} ${i}`}>
            <td>{stamp(e.wall_ns)}</td>
            <td><State state={e.level.toLowerCase()} /></td>
            <td>{e.source}</td>
            <td>{e.kind}</td>
            <td>{e.text}</td>
          </tr>
        ))}
      </tbody>
    </table>
  );
}

/** The black box: what it kept lately, its incidents, and one of them. */
export function Blackbox() {
  const [since, setSince] = useState('5min');
  const [chosen, setChosen] = useState<string | null>(null);
  const box = useRead<BlackboxAnswer>(`/api/v1/blackbox?since=${since}`);
  const incidents = useRead<BlackboxIncidentsAnswer>('/api/v1/blackbox/incidents');
  const one = useRead<BlackboxShowAnswer>(chosen ? `/api/v1/blackbox/incident?name=${encodeURIComponent(chosen)}` : null, 0);
  return (
    <section aria-labelledby="blackbox-title">
      <h1 id="blackbox-title">Black box</h1>
      <p className="small">What went wrong and around it, kept by the black box (crom blackbox): warnings, errors, missed deadlines, changes of mode.</p>
      {box.value && (
        <p>
          {box.value.on ? <span className="ok">On</span> : <span className="warning">Off (crom blackbox on, or blackbox: in the system file)</span>}, kept in{' '}
          <code>{box.value.dir}</code>
        </p>
      )}
      <Failed error={box.error} />
      <div className="filters">
        <Since value={since} onChange={setSince} keep={['5min', '1h', '24h']} />
      </div>
      <div className="table-wrap">{box.value && <Events events={box.value.events} />}</div>
      <h2>Incidents</h2>
      <Failed error={incidents.error} />
      {incidents.value && incidents.value.incidents.length === 0 && <p className="small">No incidents kept.</p>}
      <ul className="port-list">
        {incidents.value?.incidents.map((i) => (
          <li key={i.name}>
            <button type="button" className="link" onClick={() => setChosen(i.name)} aria-pressed={chosen === i.name}>
              {i.name}
            </button>{' '}
            <span className="small">{i.events} events</span>
          </li>
        ))}
      </ul>
      {chosen && (
        <div className="card">
          <h3>{chosen}</h3>
          <Failed error={one.error} />
          {one.value ? <Events events={one.value.events} /> : !one.error && <p className="unknown">Reading…</p>}
        </div>
      )}
    </section>
  );
}
