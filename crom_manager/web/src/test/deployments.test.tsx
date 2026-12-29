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

// Deployments: the machines of the system file, what runs on each, and a deploy chosen,
// checked, planned, confirmed by the system's name and followed; a rollback and the logs.

import { cleanup, fireEvent, render, screen, within } from '@testing-library/react';
import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import { amount, Deployments, Job, Progress, QUIET_WARN_S, span } from '../Deployments';
import type { DeployJob, DeployTargetState } from '../../../server/src/protocol';
import { SeenContext } from '../live';

type Answer = { status: number; body: unknown };
let routes: Map<string, (body: Record<string, unknown> | null) => Answer>;
let asked: { url: string; body: Record<string, unknown> | null }[];

const ok = (body: unknown): Answer => ({ status: 200, body });
const SYSTEM = {
  version: 1,
  file: '/ws/crom.system.yaml',
  targets: {
    version: 1,
    system: 'nav',
    file: '/ws/crom.system.yaml',
    build_on: 'here',
    machines: ['kobuki', 'arm'].map((name) => ({ name, ssh: `crom@${name}`, platform: 'linux-aarch64', root: '~/crom', processes: ['driver', 'lidar'] })),
    checked: null,
  },
};
const status = (machine: string, over: Record<string, unknown> = {}) => ({
  version: 1, system: 'nav', machine, ssh: `crom@${machine}`, root: '/home/crom/crom', release: 3, from: 'ana@pc', workspace: 'abc', made: '2026-12-23 10:00:00',
  environment: 'robot', signature: 'valid', fingerprint: '0123', covers: 'all', journal: null, active: 'active', boot: 'enabled', units: [],
  releases: [{ number: 2, good: true, bad: false, current: false }, { number: 3, good: true, bad: false, current: true }], space: '1G', ...over,
});
const doctor = (machine: string, ready: boolean) => ({
  version: 1, machine, ssh: `crom@${machine}`, ready, checks: [{ level: 'ok', text: 'linux-aarch64, as described' }, ...(ready ? [] : [{ level: 'fail', text: 'systemd does not run services' }])],
});
const JOB: DeployJob = {
  version: 1, id: 1, kind: 'deploy', system: '/ws/crom.system.yaml', started_ms: 1, running: true,
  targets: [
    { name: 'kobuki', state: 'running', step: 'sending the sources', n: 2, total: 8, step_started_ms: 31_002, progress: null, release: null, found: null, why: null, lines: ['[1/8] checking the machine', '  ready (0.3 s)'] },
    { name: 'arm', state: 'pending', step: null, n: null, total: null, step_started_ms: null, progress: null, release: null, found: null, why: null, lines: [] },
  ],
};

beforeEach(() => {
  asked = [];
  routes = new Map([
    ['/api/v1/deploy', () => ok(SYSTEM)],
    ['/api/v1/deploy/job', () => ok({ version: 1, job: null })],
    ['/api/v1/deploy/status?target=kobuki', () => ok(status('kobuki'))],
    ['/api/v1/deploy/status?target=arm', () => ok(status('arm', { release: null, active: null, releases: [] }))],
    ['/api/v1/deploy/doctor?target=kobuki', () => ok(doctor('kobuki', true))],
    ['/api/v1/deploy/doctor?target=arm', () => ok(doctor('arm', false))],
    ['/api/v1/deploy/logs?target=kobuki&lines=100', () => ok({ version: 1, target: 'kobuki', text: 'driver: started\n' })],
    ['/api/v1/deploy/apply', () => ({ status: 202, body: JOB })],
    ['/api/v1/deploy/rollback', () => ({ status: 202, body: { ...JOB, kind: 'rollback' } })],
  ]);
  vi.stubGlobal('fetch', (url: string, init?: { body?: string }) => {
    const body = init?.body ? (JSON.parse(init.body) as Record<string, unknown>) : null;
    asked.push({ url, body });
    const a = routes.get(url)?.(body) ?? { status: 404, body: { version: 1, error: `${url}: not found` } };
    return Promise.resolve({ ok: a.status >= 200 && a.status < 300, status: a.status, statusText: 'x', json: () => Promise.resolve(a.body) });
  });
});

afterEach(() => {
  cleanup();
  vi.unstubAllGlobals();
});

describe('deployments', () => {
  it('without a system file, how to give one', async () => {
    routes.set('/api/v1/deploy', () => ({ status: 404, body: { version: 1, error: 'Crom Manager was started without a system to deploy: crom manager start --system <crom.system.yaml>' } }));
    render(<Deployments jobEveryMs={0} />);
    await screen.findByText(/crom manager start --system/);
  });

  it('the machines and what runs on each', async () => {
    render(<Deployments jobEveryMs={0} />);
    await screen.findByText('/ws/crom.system.yaml');
    await screen.findByText(/release 3/);
    expect(screen.getByText('nothing deployed')).toBeTruthy();
    expect(screen.getAllByText('driver, lidar')).toHaveLength(2);
    expect(screen.getByText(/2 good kept · made 2026-12-23 10:00:00/)).toBeTruthy();
  });

  it('a process that dumped core, with how to bring its core here (D-192)', async () => {
    const units = [
      { unit: 'crom-nav-cromd.service', state: 'active', restarts: 1, since: 'x', crash: { at: '2026-12-29T19:37:26+01:00', signal: 'SEGV' } },
      { unit: 'crom-nav-driver.service', state: 'active', restarts: 0, since: 'x', crash: null },
    ];
    routes.set('/api/v1/deploy/status?target=kobuki', () => ok(status('kobuki', { units })));
    render(<Deployments jobEveryMs={0} />);
    await screen.findByText(/release 3/);
    expect(screen.getByText(/cromd dumped core \(SEGV\) at 2026-12-29T19:37:26\+01:00: crom deploy core cromd/)).toBeTruthy();
    expect(screen.queryByText(/driver dumped core/)).toBeNull();
  });

  it('chosen, checked by crom doctor, blocked while one is not ready, then planned and confirmed by the name', async () => {
    render(<Deployments jobEveryMs={0} />);
    await screen.findByText(/release 3/);
    fireEvent.click(screen.getByLabelText('Deploy to kobuki'));
    fireEvent.click(screen.getByLabelText('Deploy to arm'));
    expect(screen.getByRole('heading', { name: 'Deploy to kobuki, arm' })).toBeTruthy();
    fireEvent.click(screen.getByRole('button', { name: 'Check the machines (crom doctor)' }));
    await screen.findByText(/Not ready: arm/);
    expect(screen.getByText(/systemd does not run services/)).toBeTruthy();
    expect(screen.queryByRole('alertdialog', { name: 'Confirm the deploy' })).toBeNull();
    // arm left out: kobuki alone, ready.
    fireEvent.click(screen.getByLabelText('Deploy to arm'));
    fireEvent.click(screen.getByRole('button', { name: 'Check the machines (crom doctor)' }));
    const dialog = await screen.findByRole('alertdialog', { name: 'Confirm the deploy' });
    expect(dialog.textContent).toContain('crom deploy to 1. kobuki');
    const go = within(dialog).getByRole('button', { name: 'Deploy' }) as HTMLButtonElement;
    expect(go.disabled).toBe(true);
    fireEvent.change(screen.getByLabelText('The name of the system'), { target: { value: 'na' } });
    expect(go.disabled).toBe(true);
    fireEvent.change(screen.getByLabelText('The name of the system'), { target: { value: 'nav' } });
    routes.set('/api/v1/deploy/job', () => ok({ version: 1, job: JOB }));
    fireEvent.click(go);
    await screen.findByText('sending the sources');
    expect(asked.find((a) => a.url === '/api/v1/deploy/apply')?.body).toEqual({ targets: ['kobuki'] });
  });

  it('two machines: the first goes alone; a refused deploy says why', async () => {
    routes.set('/api/v1/deploy/doctor?target=arm', () => ok(doctor('arm', true)));
    routes.set('/api/v1/deploy/apply', () => ({ status: 409, body: { version: 1, error: 'a deploy is in progress: wait for it' } }));
    render(<Deployments jobEveryMs={0} />);
    await screen.findByText(/release 3/);
    fireEvent.click(screen.getByLabelText('Deploy to arm'));
    fireEvent.click(screen.getByLabelText('Deploy to kobuki'));
    fireEvent.click(screen.getByRole('button', { name: 'Check the machines (crom doctor)' }));
    const dialog = await screen.findByRole('alertdialog', { name: 'Confirm the deploy' });
    expect(dialog.textContent).toContain('1. arm, 2. kobuki');
    expect(dialog.textContent).toContain('arm goes first, alone: if it fails, the others are not tried');
    fireEvent.change(screen.getByLabelText('The name of the system'), { target: { value: 'nav' } });
    fireEvent.click(within(dialog).getByRole('button', { name: 'Deploy' }));
    expect((await screen.findByRole('alert')).textContent).toBe('a deploy is in progress: wait for it');
    fireEvent.click(within(dialog).getByRole('button', { name: 'Back' }));
    expect(screen.getByRole('button', { name: 'Check the machines (crom doctor)' })).toBeTruthy();
  });

  it('a rollback after a confirmation, and the logs of a machine', async () => {
    render(<Deployments jobEveryMs={0} />);
    await screen.findByText(/release 3/);
    fireEvent.click(screen.getAllByRole('button', { name: 'Rollback…' })[0]!);
    expect(screen.getByRole('alertdialog', { name: 'Confirm the rollback' }).textContent).toContain('Go back on kobuki');
    fireEvent.click(screen.getByRole('button', { name: 'Cancel' }));
    expect(asked.some((a) => a.url === '/api/v1/deploy/rollback')).toBe(false);
    fireEvent.click(screen.getAllByRole('button', { name: 'Rollback…' })[0]!);
    fireEvent.click(screen.getByRole('button', { name: 'Roll back' }));
    await vi.waitFor(() => expect(asked.find((a) => a.url === '/api/v1/deploy/rollback')?.body).toEqual({ target: 'kobuki' }));
    fireEvent.click(screen.getAllByRole('button', { name: 'Logs' })[0]!);
    await screen.findByText('driver: started');
    fireEvent.click(screen.getByRole('button', { name: 'Close' }));
    expect(screen.queryByText('driver: started')).toBeNull();
    fireEvent.click(screen.getAllByRole('button', { name: 'Logs' })[1]!);
    await screen.findByText(/logs\?target=arm&lines=100: not found/);
    routes.set('/api/v1/deploy/rollback', () => ({ status: 502, body: { version: 1, error: 'nothing to go back to' } }));
    fireEvent.click(screen.getAllByRole('button', { name: 'Rollback…' })[1]!);
    fireEvent.click(screen.getByRole('button', { name: 'Roll back' }));
    expect((await screen.findByRole('alert')).textContent).toBe('nothing to go back to');
  });

  it('a machine that cannot be reached, said; read again on asking', async () => {
    routes.set('/api/v1/deploy/status?target=arm', () => ({ status: 502, body: { version: 1, error: 'ssh: connect to host arm: refused' } }));
    render(<Deployments jobEveryMs={0} />);
    await screen.findByText('ssh: connect to host arm: refused');
    routes.set('/api/v1/deploy/status?target=arm', () => ok(status('arm', { release: 7, signature: 'invalid' })));
    fireEvent.click(screen.getAllByRole('button', { name: 'Read again' })[1]!);
    await screen.findByText(/signature NOT VALID/);
    // A release signed before D-169 covers only its configuration; the last switch is said.
    routes.set('/api/v1/deploy/status?target=arm', () =>
      ok(status('arm', { release: 7, covers: 'configuration', journal: 'reverted from=6 to=7 at=5 restore=restored' })),
    );
    fireEvent.click(screen.getAllByRole('button', { name: 'Read again' })[1]!);
    await screen.findByText(/signature of its configuration only/);
    await screen.findByText(/last switch: reverted from=6 to=7 at=5 restore=restored/);
  });

  it('a deploy, machine by machine, as it goes and as it ended', () => {
    const { rerender } = render(<Job job={JOB} nowMs={61_002} />);
    expect(screen.getByRole('heading').textContent).toBe('Deploy 1 running · 1 min 1 s');
    // The step without progress yet: a bar that moves, its number and how long it takes.
    expect(screen.getByLabelText('Progress of kobuki').getAttribute('value')).toBeNull();
    expect(screen.getByText('step 2 of 8 · 30 s')).toBeTruthy();
    expect(screen.getAllByText('running')).toHaveLength(2);
    expect(screen.getByText(/\[1\/8\] checking the machine/)).toBeTruthy();
    rerender(
      <Job
        job={{
          ...JOB,
          kind: 'rollback',
          running: false,
          targets: [
            { ...JOB.targets[0]!, state: 'failed', step: null, why: 'no room on kobuki' },
            { ...JOB.targets[1]!, state: 'skipped', why: 'not tried: kobuki, before it, ended failed' },
          ],
        }}
        nowMs={61_002}
      />,
    );
    expect(screen.getByRole('heading').textContent).toContain('Rollback 1');
    expect(screen.queryByRole('progressbar')).toBeNull();
    expect(screen.getByText('ended')).toBeTruthy();
    expect(screen.getByText('no room on kobuki').className).toBe('bad');
    expect(screen.getByText('not tried: kobuki, before it, ended failed').className).toBe('small');
    rerender(<Job job={{ ...JOB, running: false, targets: [{ ...JOB.targets[0]!, state: 'done', step: null, release: 4, lines: [] }] }} nowMs={61_002} />);
    expect(screen.getByText(/release 4 runs/)).toBeTruthy();
  });

  it('what did not end done: contradicted or stopped, with what was read back from the machine', () => {
    const t = JOB.targets[0]!;
    const ended = (over: Partial<DeployTargetState>) => ({ ...JOB, running: false, targets: [{ ...t, step: null, lines: [], ...over }] });
    const found = { release: 3, active: 'active', error: null, read_ms: 61_000 };
    const { rerender } = render(
      <Job job={ended({ state: 'contradicted', why: 'crom deploy said done (release 4) but ended with exit code 1', found })} nowMs={61_002} />,
    );
    expect(screen.getByText('contradicted').className).toBe('state bad');
    expect(screen.getByText(/said done \(release 4\) but ended with exit code 1/).className).toBe('bad');
    expect(screen.getByText(/^Read back from kobuki: release 3/)).toBeTruthy();
    expect(screen.queryByText(/release 4 runs/)).toBeNull();
    rerender(<Job job={ended({ state: 'timed_out', why: 'crom deploy: no end within 3600 s: stopped', found: { ...found, release: null, active: null } })} nowMs={61_002} />);
    expect(screen.getByText('timed out').className).toBe('state bad');
    expect(screen.getByText(/^Read back from kobuki: no release/)).toBeTruthy();
    rerender(
      <Job job={ended({ state: 'timed_out', why: 'stopped', found: { release: null, active: null, error: 'ssh: connect to host kobuki: timed out', read_ms: 1 } })} nowMs={61_002} />,
    );
    expect(screen.getByText('What runs on kobuki now: not known (ssh: connect to host kobuki: timed out)').className).toBe('bad');
    // While it is read: still running, and said.
    rerender(<Job job={{ ...JOB, targets: [{ ...t, step: 'reading what runs there', found: null }] }} nowMs={61_002} />);
    expect(screen.getByText('reading what runs there')).toBeTruthy();
  });

  it('a deploy or a rollback waits while the identity of Crom Manager is not confirmed', async () => {
    const waiting = 'Not connected to Crom Manager: changes wait until it answers again.';
    render(
      <SeenContext.Provider value={{ now: null, old: [], waiting }}>
        <Deployments jobEveryMs={0} />
      </SeenContext.Provider>,
    );
    await screen.findByText(/release 3/);
    fireEvent.click(screen.getAllByRole('button', { name: 'Rollback…' })[0]!);
    const dialog = screen.getByRole('alertdialog', { name: 'Confirm the rollback' });
    expect((within(dialog).getByRole('button', { name: 'Roll back' }) as HTMLButtonElement).disabled).toBe(true);
    expect(within(dialog).getByRole('status').textContent).toBe(waiting);
  });

  it('the time and amounts of a step, as a person reads them', () => {
    expect([span(0), span(59.9), span(60), span(3599), span(3600), span(7322), span(-3)]).toEqual(['0 s', '59 s', '1 min 0 s', '59 min 59 s', '1 h 0 min', '2 h 2 min', '0 s']);
    expect([amount(0, 'bytes'), amount(1023, 'bytes'), amount(1024, 'bytes'), amount(5 * 1024 ** 3, 'bytes'), amount(3 * 1024 ** 5, 'bytes')]).toEqual(['0 B', '1023 B', '1.0 KiB', '5.0 GiB', '3072.0 TiB']);
    expect([amount(6, 'packages'), amount(2, 'processes')]).toEqual(['6', '2']);
  });

  it('a long step: a bar with a percentage only when the total is known, and a warning when quiet', () => {
    const at = 100_000;
    const t = (progress: DeployTargetState['progress']): DeployTargetState => ({ ...JOB.targets[0]!, step_started_ms: at - 12_000, progress });
    const { rerender } = render(<Progress t={t({ done: 6, total: 33, unit: 'packages', what: 'crom_std_msgs', quiet_s: 3, seconds: null, at_ms: at })} nowMs={at} />);
    const bar = screen.getByLabelText('Progress of kobuki');
    expect([bar.getAttribute('max'), bar.getAttribute('value')]).toEqual(['33', '6']);
    expect(screen.getByText('step 2 of 8 · 6 of 33 packages · 18 % · crom_std_msgs · 12 s')).toBeTruthy();
    expect(screen.queryByRole('status')).toBeNull();
    // No total: no percentage, a bar that moves; bytes as bytes.
    rerender(<Progress t={t({ done: 3 * 1024 * 1024, total: null, unit: 'bytes', what: null, quiet_s: 0, seconds: null, at_ms: at })} nowMs={at} />);
    expect(screen.getByLabelText('Progress of kobuki').getAttribute('value')).toBeNull();
    expect(screen.getByText('step 2 of 8 · 3.0 MiB · 12 s')).toBeTruthy();
    // A total of zero is not known either; more done than the total stays full.
    rerender(<Progress t={t({ done: 4, total: 0, unit: 'processes', what: null, quiet_s: 0, seconds: null, at_ms: at })} nowMs={at} />);
    expect(screen.getByText('step 2 of 8 · 4 processes · 12 s')).toBeTruthy();
    rerender(<Progress t={t({ done: 40, total: 30, unit: 'packages', what: 'cargo', quiet_s: 0, seconds: null, at_ms: at })} nowMs={at} />);
    expect(screen.getByLabelText('Progress of kobuki').getAttribute('value')).toBe('30');
    expect(screen.getByText('step 2 of 8 · 40 of 30 packages · 100 % · cargo · 12 s')).toBeTruthy();
    // The time of the step as crom deploy counts it, growing between its events.
    rerender(<Progress t={t({ done: 1, total: 2, unit: 'bytes', what: null, quiet_s: 0, seconds: 95, at_ms: at })} nowMs={at + 5_000} />);
    expect(screen.getByText('step 2 of 8 · 1 B of 2 B · 50 % · 1 min 40 s')).toBeTruthy();
    // Another phase of the same step: a new unit, the count from the start again.
    rerender(<Progress t={t({ done: 1, total: 10, unit: 'packages', what: null, quiet_s: 0, seconds: 100, at_ms: at })} nowMs={at} />);
    expect(screen.getByLabelText('Progress of kobuki').getAttribute('value')).toBe('1');
    expect(screen.getByText('step 2 of 8 · 1 of 10 packages · 10 % · 1 min 40 s')).toBeTruthy();
    // Quiet: as said, and growing while nothing new comes.
    rerender(<Progress t={t({ done: 6, total: 33, unit: 'packages', what: null, quiet_s: QUIET_WARN_S, seconds: null, at_ms: at })} nowMs={at} />);
    expect(screen.getByRole('status').textContent).toContain(`Nothing heard from it for ${QUIET_WARN_S} s`);
    rerender(<Progress t={t({ done: 6, total: 33, unit: 'packages', what: null, quiet_s: 15, seconds: null, at_ms: at })} nowMs={at + 4_000} />);
    expect(screen.queryByRole('status')).toBeNull();
    rerender(<Progress t={t({ done: 6, total: 33, unit: 'packages', what: null, quiet_s: 15, seconds: null, at_ms: at })} nowMs={at + 30_000} />);
    expect(screen.getByRole('status').textContent).toContain('Nothing heard from it for 45 s');
    // A step without its number, nor a start: only what is known.
    rerender(<Progress t={{ ...t(null), n: null, step_started_ms: null }} nowMs={at} />);
    expect(screen.getByLabelText('Progress of kobuki')).toBeTruthy();
  });
});
