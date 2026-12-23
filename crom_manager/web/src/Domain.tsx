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

// The CROM domain the console looks at: said in the bar on top, and chosen there.

import { useState } from 'react';
import type { ManagerInfo } from './live';
import { Refused } from './rewire';

/** The highest ROS_DOMAIN_ID. */
export const MOST_DOMAIN = 232;

async function lookAt(domain: number): Promise<void> {
  let r: Response;
  try {
    r = await fetch('/api/v1/domain', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify({ domain }) });
  } catch {
    throw new Refused(0, 'Crom Manager does not answer');
  }
  if (!r.ok) {
    const v = (await r.json().catch(() => null)) as { error?: string } | null;
    throw new Refused(r.status, v?.error ?? `${r.status} ${r.statusText}`);
  }
}

export function Domain({ info }: { info: ManagerInfo | null }) {
  const [open, setOpen] = useState(false);
  const [value, setValue] = useState('');
  const [error, setError] = useState<string | null>(null);
  const [busy, setBusy] = useState(false);
  if (!info) return null;
  const fixed = info.fixed_dir;
  const n = Number(value);
  const valid = /^\d+$/.test(value) && n <= MOST_DOMAIN;
  const go = async () => {
    setBusy(true);
    setError(null);
    try {
      await lookAt(n);
      setOpen(false);
    } catch (e) {
      setError(e instanceof Refused ? e.message : String(e));
    } finally {
      setBusy(false);
    }
  };
  return (
    <span className="domain">
      <button
        type="button"
        className="pause"
        disabled={fixed !== null}
        title={fixed ? `Fixed by CROM_SHM_DIR=${fixed}` : 'Look at another domain of this machine'}
        aria-expanded={open}
        onClick={() => {
          setValue(String(info.domain));
          setError(null);
          setOpen(!open);
        }}
      >
        Domain {info.domain}
      </button>
      {open && (
        <span className="domain-pick" role="dialog" aria-label="Choose the domain">
          <input
            type="number"
            min={0}
            max={MOST_DOMAIN}
            value={value}
            aria-label="Domain (ROS_DOMAIN_ID)"
            onChange={(e) => setValue(e.target.value.trim())}
            onKeyDown={(e) => {
              if (e.key === 'Enter' && valid && !busy) void go();
              if (e.key === 'Escape') setOpen(false);
            }}
          />
          <button type="button" disabled={!valid || busy || n === info.domain} onClick={() => void go()}>
            Look at it
          </button>
          {error && (
            <span className="bad" role="alert">
              {error}
            </span>
          )}
        </span>
      )}
    </span>
  );
}
