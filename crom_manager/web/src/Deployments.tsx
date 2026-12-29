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

// Deployments (D-149, M5): the machines of the system file the console was started with,
// what runs on each, and a deploy with crom deploy: chosen, checked by crom doctor, planned
// (the first alone first; none after one that fails), confirmed by typing the system's name,
// and followed as it goes. A rollback, its logs, one machine at a time.

import { useEffect, useState } from 'react';
import type { DeployFound, DeployJob, DeployProgress, DeploySystemAnswer, DeployTargetState } from '../../server/src/protocol';
import type { DeployStatusAnswer, DoctorAnswer } from '../../server/src/protocol';
import { ask, read, useRead, why } from './manage';
import { Confirm, Known, State } from './parts';
import { Refused } from './rewire';

/** How often a deploy that runs is looked at again. */
export const JOB_EVERY_MS = 1000;

/** After this long with nothing heard from the tool below, the step is said to be quiet. */
export const QUIET_WARN_S = 20;

/** A span of time, as a person reads it. */
export function span(s: number): string {
  const t = Math.max(0, Math.floor(s));
  if (t < 60) return `${t} s`;
  if (t < 3600) return `${Math.floor(t / 60)} min ${t % 60} s`;
  return `${Math.floor(t / 3600)} h ${Math.floor((t % 3600) / 60)} min`;
}

/** An amount of a progress unit. */
export function amount(n: number, unit: DeployProgress['unit']): string {
  if (unit === 'bytes') {
    const units = ['B', 'KiB', 'MiB', 'GiB', 'TiB'];
    let v = n;
    let i = 0;
    while (v >= 1024 && i < units.length - 1) {
      v /= 1024;
      i++;
    }
    return i === 0 ? `${v} B` : `${v.toFixed(1)} ${units[i]}`;
  }
  return `${n}`;
}

/** How far a long step is: a bar (with a percentage only when the total is known), what it is
 * on, how long the step has taken, and a warning when the tool below has gone quiet. A new
 * unit in the same step is another phase of it: the bar starts again. */
export function Progress({ t, nowMs }: { t: DeployTargetState; nowMs: number }) {
  const p = t.progress;
  // How long the step has taken: as crom deploy counts it when said, else by the server's clock.
  const took =
    p !== null && p.seconds !== null
      ? p.seconds + Math.max(0, nowMs - p.at_ms) / 1000
      : t.step_started_ms === null
        ? null
        : (nowMs - t.step_started_ms) / 1000;
  const known = p !== null && p.total !== null && p.total > 0;
  const pct = known ? Math.min(100, Math.floor((p.done / p.total!) * 100)) : null;
  const quiet = p === null ? 0 : p.quiet_s + Math.max(0, nowMs - p.at_ms) / 1000;
  const label = `Progress of ${t.name}`;
  let said = '';
  if (p !== null) {
    const of = p.unit === 'bytes' ? '' : ` ${p.unit}`;
    said = known ? `${amount(p.done, p.unit)} of ${amount(p.total!, p.unit)}${of}` : `${amount(p.done, p.unit)}${of}`;
  }
  return (
    <div className="deploy-progress">
      {known ? (
        <progress aria-label={label} max={p.total!} value={Math.min(p.done, p.total!)} />
      ) : (
        <progress aria-label={label} />
      )}
      <span className="small">
        {t.n !== null && t.total !== null && `step ${t.n} of ${t.total}`}
        {said && ` · ${said}`}
        {pct !== null && ` · ${pct} %`}
        {p?.what && ` · ${p.what}`}
        {took !== null && ` · ${span(took)}`}
      </span>
      {quiet >= QUIET_WARN_S && (
        <p className="warning" role="status">
          Nothing heard from it for {span(quiet)}: it may be busy on a long piece, or stuck.
        </p>
      )}
    </div>
  );
}

type Look<T> = { value: T } | { error: string } | 'asking';

const TONE: Record<DeployTargetState['state'], string> = {
  pending: 'idle',
  running: 'warn',
  done: 'ok',
  failed: 'bad',
  contradicted: 'bad',
  timed_out: 'bad',
  skipped: 'idle',
};

/** What runs on a machine, read back after a deploy that did not end done; not known, and why. */
function Found({ name, found }: { name: string; found: DeployFound }) {
  if (found.error !== null) {
    return (
      <p className="bad">
        What runs on {name} now: not known ({found.error})
      </p>
    );
  }
  return (
    <p>
      Read back from {name}: {found.release === null ? 'no release' : `release ${found.release}`} {found.active && <State state={found.active} />}
    </p>
  );
}

function Status({ look }: { look: Look<DeployStatusAnswer> | undefined }) {
  if (look === undefined || look === 'asking') return <span className="unknown">asking…</span>;
  if ('error' in look) return <span className="bad">{look.error}</span>;
  const s = look.value;
  if (s.release === null) return <span className="small">nothing deployed</span>;
  const good = s.releases.filter((r) => r.good).length;
  return (
    <span>
      release {s.release} {s.active && <State state={s.active} />}
      {s.signature === 'invalid' && <span className="bad"> signature NOT VALID</span>}
      {s.signature === 'valid' && s.covers === 'configuration' && (
        <span className="warning"> signature of its configuration only</span>
      )}
      <span className="small">
        {' '}
        · {good} good kept{s.made ? ` · made ${s.made}` : ''}
        {s.journal ? ` · last switch: ${s.journal}` : ''}
      </span>
      {s.units
        .filter((u) => u.crash)
        .map((u) => {
          // crom-<system>-<process>.service: the process, as crom deploy core takes it (D-192).
          const process = u.unit.replace(`crom-${s.system}-`, '').replace(/\.service$/, '');
          return (
            <span key={u.unit} className="bad crash">
              {' '}
              · {process} dumped core ({u.crash!.signal}) at {u.crash!.at}: crom deploy core {process}
            </span>
          );
        })}
    </span>
  );
}

function Doctor({ look }: { look: Look<DoctorAnswer> }) {
  if (look === 'asking') return <p className="unknown">crom doctor…</p>;
  if ('error' in look) return <p className="bad">{look.error}</p>;
  return (
    <div>
      <p className={look.value.ready ? 'ok' : 'bad'}>{look.value.ready ? 'ready' : 'not ready'}</p>
      <ul className="port-list">
        {look.value.checks.map((c) => (
          <li key={c.text} className={c.level === 'fail' ? 'bad' : c.level === 'warn' ? 'warning' : undefined}>
            {c.level === 'ok' ? '✓' : c.level === 'warn' ? '!' : '✗'} {c.text}
          </li>
        ))}
      </ul>
    </div>
  );
}

/** A deploy of the console, as it goes. */
export function Job({ job, nowMs }: { job: DeployJob; nowMs: number }) {
  return (
    <div className="card" aria-label="The deploy">
      <h2>
        {job.kind === 'deploy' ? 'Deploy' : 'Rollback'} {job.id} {job.running ? <span className="warning">running</span> : <span className="small">ended</span>}
        {job.running && <span className="small"> · {span((nowMs - job.started_ms) / 1000)}</span>}
      </h2>
      {job.targets.map((t) => (
        <div key={t.name} className="deploy-target">
          <p>
            <strong>{t.name}</strong> <span className={`state ${TONE[t.state]}`}>{t.state.replace('_', ' ')}</span>
            {t.step && (
              <span className="small">
                {' '}
                {t.step}
              </span>
            )}
            {t.release !== null && <span> · release {t.release} runs</span>}
          </p>
          {t.state === 'running' && t.step && <Progress t={t} nowMs={nowMs} />}
          {t.why && <p className={TONE[t.state] === 'bad' ? 'bad' : 'small'}>{t.why}</p>}
          {t.found && <Found name={t.name} found={t.found} />}
          {t.lines.length > 0 && <pre className="deploy-lines">{t.lines.join('\n')}</pre>}
        </div>
      ))}
    </div>
  );
}

type Phase = 'choose' | 'checking' | 'planned' | 'started';

export function Deployments({ jobEveryMs = JOB_EVERY_MS }: { jobEveryMs?: number }) {
  const system = useRead<DeploySystemAnswer>('/api/v1/deploy', 0);
  const jobRead = useRead<{ version: 1; job: DeployJob | null; now_ms: number }>('/api/v1/deploy/job', jobEveryMs);
  const [status, setStatus] = useState<Record<string, Look<DeployStatusAnswer>>>({});
  const [chosen, setChosen] = useState<string[]>([]);
  const [phase, setPhase] = useState<Phase>('choose');
  const [doctors, setDoctors] = useState<Record<string, Look<DoctorAnswer>>>({});
  const [typed, setTyped] = useState('');
  const [said, setSaid] = useState<string | null>(null);
  const [logs, setLogs] = useState<{ target: string; text: string } | null>(null);
  const [back, setBack] = useState<string | null>(null);
  const machines = system.value?.targets.machines ?? [];
  const job = jobRead.value?.job ?? null;
  const running = job?.running ?? false;

  const readStatus = (name: string) => {
    setStatus((s) => ({ ...s, [name]: 'asking' }));
    read<DeployStatusAnswer>(`/api/v1/deploy/status?target=${encodeURIComponent(name)}`).then(
      (value) => setStatus((s) => ({ ...s, [name]: { value } })),
      (e) => setStatus((s) => ({ ...s, [name]: { error: why(e) } })),
    );
  };
  const names = machines.map((m) => m.name).join(' ');
  useEffect(() => {
    for (const n of names ? names.split(' ') : []) readStatus(n);
  }, [names]);
  // When a deploy ends, what runs is read again.
  const ended = job && !job.running ? job.id : null;
  useEffect(() => {
    if (ended === null) return;
    for (const n of names ? names.split(' ') : []) readStatus(n);
    setPhase((p) => (p === 'started' ? 'choose' : p));
    setChosen((c) => (phase === 'started' ? [] : c));
  }, [ended]);

  if (system.error) {
    return (
      <section aria-labelledby="deploy-title">
        <h1 id="deploy-title">Deployments</h1>
        <p className="warning">{system.error}</p>
      </section>
    );
  }
  const toggle = (name: string) => {
    setPhase('choose');
    setChosen((c) => (c.includes(name) ? c.filter((x) => x !== name) : [...c, name]));
  };
  const check = async () => {
    setPhase('checking');
    setSaid(null);
    const out: Record<string, Look<DoctorAnswer>> = Object.fromEntries(chosen.map((n) => [n, 'asking']));
    setDoctors({ ...out });
    await Promise.all(
      chosen.map(async (n) => {
        try {
          out[n] = { value: await read<DoctorAnswer>(`/api/v1/deploy/doctor?target=${encodeURIComponent(n)}`) };
        } catch (e) {
          out[n] = { error: why(e) };
        }
        setDoctors({ ...out });
      }),
    );
    setPhase('planned');
  };
  const blocked = chosen.filter((n) => {
    const d = doctors[n];
    return d === undefined || d === 'asking' || 'error' in d || !d.value.ready;
  });
  const deploy = async () => {
    try {
      await ask('/api/v1/deploy/apply', { targets: chosen });
      setPhase('started');
      setTyped('');
      jobRead.again();
    } catch (e) {
      setSaid(why(e));
    }
  };
  const rollback = async (target: string) => {
    try {
      await ask('/api/v1/deploy/rollback', { target });
      setBack(null);
      jobRead.again();
    } catch (e) {
      setSaid(why(e));
      setBack(null);
    }
  };
  const showLogs = async (target: string) => {
    try {
      setLogs({ target, text: (await read<{ text: string }>(`/api/v1/deploy/logs?target=${encodeURIComponent(target)}&lines=100`)).text });
    } catch (e) {
      setLogs({ target, text: e instanceof Refused ? e.message : String(e) });
    }
  };
  return (
    <section aria-labelledby="deploy-title">
      <h1 id="deploy-title">Deployments</h1>
      <p className="small">
        The machines of <code>{system.value?.file ?? '…'}</code> (system {system.value?.targets.system ?? '…'}), deployed with crom deploy as you would from a
        terminal, with your ssh credentials, which never reach this page.
      </p>
      {said && <p className="bad" role="alert">{said}</p>}
      <div className="table-wrap">
        <table>
          <thead>
            <tr>
              <th />
              <th>Machine</th>
              <th>Reached as</th>
              <th>Processes</th>
              <th>What runs</th>
              <th />
            </tr>
          </thead>
          <tbody>
            {machines.map((m) => (
              <tr key={m.name}>
                <td>
                  <input
                    type="checkbox"
                    aria-label={`Deploy to ${m.name}`}
                    checked={chosen.includes(m.name)}
                    disabled={running || phase === 'checking'}
                    onChange={() => toggle(m.name)}
                  />
                  {chosen.includes(m.name) && <span className="tag">{chosen.indexOf(m.name) + 1}</span>}
                </td>
                <td>{m.name}</td>
                <td className="small">
                  {m.ssh} · {m.platform}
                </td>
                <td className="small">{m.processes.join(', ')}</td>
                <td>
                  <Status look={status[m.name]} />
                </td>
                <td>
                  <button type="button" className="link small-button" onClick={() => readStatus(m.name)}>
                    Read again
                  </button>{' '}
                  <button type="button" className="link small-button" onClick={() => void showLogs(m.name)}>
                    Logs
                  </button>{' '}
                  <button type="button" className="link small-button" disabled={running} onClick={() => setBack(m.name)}>
                    Rollback…
                  </button>
                </td>
              </tr>
            ))}
          </tbody>
        </table>
        {!system.value && <p className="unknown">Reading the system file…</p>}
      </div>
      {back && (
        <Confirm label="Confirm the rollback" act="Roll back" onAct={() => void rollback(back)} onCancel={() => setBack(null)}>
          <p>Go back on {back} to the good release before the one that runs? The system there stops and starts again.</p>
        </Confirm>
      )}
      {chosen.length > 0 && !running && phase !== 'started' && (
        <div className="card">
          <h2>Deploy to {chosen.join(', ')}</h2>
          {phase === 'choose' && (
            <button type="button" className="primary" onClick={() => void check()}>
              Check the machines (crom doctor)
            </button>
          )}
          {(phase === 'checking' || phase === 'planned') &&
            chosen.map((n) => (
              <div key={n}>
                <h3>{n}</h3>
                <Doctor look={doctors[n] ?? 'asking'} />
              </div>
            ))}
          {phase === 'planned' && blocked.length > 0 && (
            <p className="bad">Not ready: {blocked.join(', ')}. Fix what crom doctor says there, or leave them out.</p>
          )}
          {phase === 'planned' && blocked.length === 0 && (
            <Confirm
              label="Confirm the deploy"
              act="Deploy"
              ready={typed === system.value?.targets.system}
              onAct={() => void deploy()}
              cancel="Back"
              onCancel={() => setPhase('choose')}
            >
              <p>
                The plan: crom deploy to {chosen.map((n, i) => `${i + 1}. ${n}`).join(', ')}, one after another.{' '}
                {chosen.length > 1 && `${chosen[0]} goes first, alone: if it fails, the others are not tried. `}
                Each machine checks the system (crom check), builds, signs and starts its release, and goes back by itself if it does not come up.
              </p>
              <label>
                Type the name of the system, {system.value?.targets.system}, to deploy{' '}
                <input aria-label="The name of the system" value={typed} onChange={(e) => setTyped(e.target.value)} />
              </label>
            </Confirm>
          )}
        </div>
      )}
      {job && <Job job={job} nowMs={jobRead.value?.now_ms ?? Date.now()} />}
      {logs && (
        <div className="card">
          <h3>
            Logs of {logs.target}{' '}
            <button type="button" className="link small-button" onClick={() => setLogs(null)}>
              Close
            </button>
          </h3>
          <pre className="deploy-lines">{logs.text || <Known value={null} />}</pre>
        </div>
      )}
    </section>
  );
}
