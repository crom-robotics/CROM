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

// The frame of every page: the bar on top, the sections on the side, the page in the middle.

import { useState } from 'react';
import { Components } from './Components';
import { Dashboard, useHistory } from './Dashboard';
import { Deployments } from './Deployments';
import { Domain } from './Domain';
import { Graph } from './graph/Graph';
import { Machines } from './Machines';
import { Audit, Blackbox, Modes } from './Journal';
import type { Live, Sample, Seen } from './live';
import { SeenContext, useLive, useNow, waiting } from './live';
import { Overview } from './Overview';
import { topOf } from './system';
import type { Choice } from './theme';
import { useTheme } from './theme';
import { Topics } from './Topics';
import { Traces } from './Traces';
import { timeOfDay } from './units';
import { TITLES, useView, VIEWS } from './view';

// The transport, and whether the server said who it is on it.
const connectionWord = (l: Live) => (l.connection === 'connecting' ? 'Connecting' : l.connection === 'lost' ? 'Not connected' : l.confirmed ? 'Live' : 'Connected, not confirmed');

const THEME: Record<Choice, string> = {
  auto: 'Theme: as the system',
  light: 'Theme: light',
  dark: 'Theme: dark',
};

export function App() {
  const { choice, theme, cycle } = useTheme();
  // The map with every topic (`a`): asked of the server only while it is shown.
  const [all, setAll] = useState(false);
  const { view, select } = useView();
  // The map with every topic is asked of the server only while it is shown; what the system
  // costs, while the page is open, so that the Dashboard shows what happened while away.
  const live = useLive(all && view === 'graph' ? '/api/v1/events?all=1&usage=1' : '/api/v1/events?usage=1');
  const domain = live.info?.domain ?? -1;
  const kept = { usage: useHistory(live.usage, domain), top: useHistory(live.top, domain) };
  // Paused: what is shown stays as it was; the connection goes on underneath.
  const [frozen, setFrozen] = useState<{ at: number; live: Live; kept: { usage: Sample[]; top: Sample[] } } | null>(null);
  const shown = frozen?.live ?? live;
  const shownKept = frozen?.kept ?? kept;
  const pause = () => setFrozen(frozen ? null : { at: Date.now(), live, kept });
  // What ages the looks when none come; paused, the time it was paused at.
  const now = useNow();
  const seen: Seen = { now: frozen?.at ?? now, old: shown.old, waiting: waiting(live) };
  return (
    <div className="shell">
      <header className="top">
        <img className="brand-icon" src={theme === 'dark' ? '/static/crom_icon_dark.png' : '/static/crom_icon.png'} alt="" />
        <span className="brand">Crom Manager</span>
        <Domain info={live.info} />
        <span className={`connection ${live.connection}${live.confirmed ? '' : ' unconfirmed'}`} role="status" aria-live="polite">
          <span className="dot" aria-hidden="true" />
          {connectionWord(live)}
        </span>
        <button
          type="button"
          className={`pause${frozen ? ' on' : ''}`}
          aria-pressed={frozen !== null}
          onClick={pause}
        >
          {frozen ? 'Resume' : 'Pause'}
        </button>
        <button type="button" className="theme" onClick={cycle} title={THEME[choice]} aria-label={THEME[choice]}>
          {choice === 'auto' ? '◐' : choice === 'light' ? '☀' : '☾'}
        </button>
      </header>
      <nav className="side" aria-label="Sections">
        {VIEWS.map((v) => (
          <a key={v} className={v === view ? 'current' : undefined} href={`#${v}`} aria-current={v === view ? 'page' : undefined}>
            {TITLES[v]}
          </a>
        ))}
      </nav>
      <SeenContext.Provider value={seen}>
        <main className="page">
          {frozen && (
            <p className="paused" role="note">
              Paused at {timeOfDay(frozen.at)}: what is shown does not change until you resume.
            </p>
          )}
          {view === 'overview' && <Overview live={shown} connection={live.connection} />}
          {view === 'graph' && (
            <Graph
              sample={all ? shown['graph-all'] : shown.graph}
              theme={theme}
              ps={shown.ps}
              top={topOf(shown.top)}
              paused={frozen !== null}
              onPause={pause}
              all={all}
              onAll={() => setAll(!all)}
            />
          )}
          {view === 'dashboard' && (
            <Dashboard
              key={domain}
              usage={shownKept.usage}
              top={shownKept.top}
              error={shown.usage && shown.usage.answer === null ? shown.usage.error : null}
              paused={frozen !== null}
            />
          )}
          {view === 'machines' && <Machines ps={shown.ps} graph={shown.graph} top={shown.top} />}
          {view === 'components' && <Components key={select ?? ''} sample={shown.ps} top={topOf(shown.top)} initial={select} />}
          {view === 'topics' && <Topics sample={shown.top} />}
          {view === 'modes' && <Modes key={domain} />}
          {view === 'traces' && <Traces key={domain} />}
          {view === 'audit' && <Audit key={domain} />}
          {view === 'blackbox' && <Blackbox key={domain} />}
          {view === 'deployments' && <Deployments />}
        </main>
      </SeenContext.Provider>
    </div>
  );
}
