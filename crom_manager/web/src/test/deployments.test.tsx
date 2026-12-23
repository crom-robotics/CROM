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
import { Deployments, Job } from '../Deployments';
import type { DeployJob } from '../../../server/src/protocol';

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
  environment: 'robot', signature: 'valid', fingerprint: '0123', active: 'active', boot: 'enabled', units: [],
  releases: [{ number: 2, good: true, bad: false, current: false }, { number: 3, good: true, bad: false, current: true }], space: '1G', ...over,
});
const doctor = (machine: string, ready: boolean) => ({
  version: 1, machine, ssh: `crom@${machine}`, ready, checks: [{ level: 'ok', text: 'linux-aarch64, as described' }, ...(ready ? [] : [{ level: 'fail', text: 'systemd does not run services' }])],
});
const JOB: DeployJob = {
  version: 1, id: 1, kind: 'deploy', system: '/ws/crom.system.yaml', started_ms: 1, running: true,
  targets: [
    { name: 'kobuki', state: 'running', step: 'sending the sources', total: 8, release: null, why: null, lines: ['[1/8] checking the machine', '  ready (0.3 s)'] },
    { name: 'arm', state: 'pending', step: null, total: null, release: null, why: null, lines: [] },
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
  });

  it('a deploy, machine by machine, as it goes and as it ended', () => {
    const { rerender } = render(<Job job={JOB} />);
    expect(screen.getByRole('heading').textContent).toBe('Deploy 1 running');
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
            { ...JOB.targets[1]!, state: 'skipped', why: 'not tried: a machine before it failed' },
          ],
        }}
      />,
    );
    expect(screen.getByRole('heading').textContent).toContain('Rollback 1');
    expect(screen.getByText('ended')).toBeTruthy();
    expect(screen.getByText('no room on kobuki').className).toBe('bad');
    expect(screen.getByText('not tried: a machine before it failed').className).toBe('small');
    rerender(<Job job={{ ...JOB, running: false, targets: [{ ...JOB.targets[0]!, state: 'done', step: null, release: 4, lines: [] }] }} />);
    expect(screen.getByText(/release 4 runs/)).toBeTruthy();
  });
});
